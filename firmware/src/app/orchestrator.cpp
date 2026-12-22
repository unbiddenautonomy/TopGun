#include "tg_build.h"
#include "orchestrator.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "camera_zoom.h"
#include "hal_policy.h"
#include "packet_codec.h"
#include "param_views.h"
#include "telemetry_builder.h"
#include "tg_version.h"
#if defined(TARGET_SPLIT_FC)
#include "tg_pins_split_fc.h"
#else
#include "tg_pins_single_esp32.h"
#endif
#include "driver/uart.h"        // UART port numbers: FC link, physical controller
#include "driver/spi_master.h"  // SPI2_HOST: the IMU bus on single_esp32, the microSD bus with TG_FEATURE_SD

#ifndef TG_STA_SSID
#define TG_STA_SSID ""
#endif
#ifndef TG_STA_PSK
#define TG_STA_PSK ""
#endif

namespace tg {

namespace {
constexpr const char* kTag = "tg";
constexpr uint8_t kSevInfo = 1, kSevWarning = 2, kSevError = 3;
constexpr uint32_t kStatePeriodMs = 10;
constexpr uint32_t kTelemPeriodMs = T_TELEMETRY_PERIOD_MS;   // 40
constexpr uint32_t kStatusPeriodMs = T_STATUS_PERIOD_MS;     // 500
constexpr uint32_t kMonitorPeriodMs = 200;
constexpr uint32_t kLateStartMs = 5;
constexpr uint32_t kRebootDelayMs = 200;
constexpr uint8_t kHistoryFlag = 0x80;   // arg_count bit: this EventLog record is already in EventHistory

uint16_t sat16(uint32_t v) { return static_cast<uint16_t>(v > 65535u ? 65535u : v); }

#if defined(TARGET_SPLIT_FC)
constexpr TargetType kTarget = TargetType::SPLIT_FC;
#else
constexpr TargetType kTarget = TargetType::SINGLE_ESP32;
#endif

#if TG_FEATURE_PHYS_CTRL
#if defined(TARGET_SPLIT_FC)
constexpr int kPhysUart = UART_NUM_2;
#else
constexpr int kPhysUart = UART_NUM_1;
#endif
#endif

struct Core1Call { Status (*fn)(void*); void* arg; Status result; TaskHandle_t caller; };

void core1Trampoline(void* p) {
    auto* call = static_cast<Core1Call*>(p);
    call->result = call->fn(call->arg);
    xTaskNotifyGive(call->caller);
    vTaskDelete(nullptr);
}

void printHistoryEntry(const EventHistory::Entry& e) {
    std::printf("#%lu t=%lu code=0x%04X sev=%u args=%ld,%ld,%ld\n", static_cast<unsigned long>(e.serial),
                static_cast<unsigned long>(e.event.t_ms), e.event.code, e.event.severity, static_cast<long>(e.event.arg[0]),
                static_cast<long>(e.event.arg[1]), static_cast<long>(e.event.arg[2]));
}
}  // namespace

Orchestrator& Orchestrator::instance() {
    static Orchestrator o;
    return o;
}

Orchestrator::Orchestrator()
    : params_(nvs_, kTarget),
      session_(clock_, kTarget, static_cast<uint16_t>(esp_random() & 0xFFFF), esp_random()),
      camera_(video_socket_, clock_, shared_.video_ctrl_mutex, shared_.video_control, shared_.session_mailbox,
              shared_.event_log),
      degrade_(kTarget),
      console_(consoleHooks(this)),
#if TG_FEATURE_PHYS_CTRL
      phys_(CrsfControllerInput::Config{kPhysUart, TG_PIN_PHYS_RX, 420000}, clock_),
#endif
      mux_(phys_),
      fsm_(FsmConfig{kTarget, 0.92f, 3000}),
      router_(params_, *this, kTarget),
#if defined(TARGET_SPLIT_FC)
      vehicle_(SplitFcSerialOutput::Config{UART_NUM_1, TG_PIN_FC_TX, TG_PIN_FC_RX, 420000}, clock_, params_,
               shared_.estop_latch, shared_.feedback_mailbox)
#else
      imu_(Icm42688::Config{SPI2_HOST, TG_PIN_IMU_SCK, TG_PIN_IMU_MISO, TG_PIN_IMU_MOSI, TG_PIN_IMU_CS, TG_PIN_IMU_INT, 8000000}),
      motors_(SingleEsp32DshotOutput::Config{{TG_PIN_M1, TG_PIN_M2, TG_PIN_M3, TG_PIN_M4}, 40000000, 133, 100, 50}),
      vehicle_(imu_, motors_, vbat_, params_, clock_, shared_.estop_latch, shared_.flash_busy, shared_.ctrl_alive,
               shared_.out_mailbox, shared_.feedback_mailbox)
#endif
#if TG_FEATURE_SD
      , sd_(clock_, shared_.event_log)
#endif
#if TG_FEATURE_TOF
      , tof_(clock_)
#endif
#if TG_FEATURE_WEB
      , web_(webHooks(this), clock_, kTarget)
#endif
{
}

// ---------------------------------------------------------------- begin()

void Orchestrator::createPrimitives() {
    SharedState& s = shared_;
    s.sp_mailbox = xQueueCreate(1, sizeof(RxSetpoint));
    s.hb_mailbox = xQueueCreate(1, sizeof(RxHeartbeat));
    s.cmd_queue = xQueueCreate(8, sizeof(RxCommand));
    s.ack_queue = xQueueCreate(8, sizeof(TxItem));
    s.snapshot_mailbox = xQueueCreate(1, sizeof(StateSnapshot));
    s.session_mailbox = xQueueCreate(1, sizeof(SessionInfo));
    s.stats_mailbox = xQueueCreate(1, sizeof(SystemStats));
    s.feedback_mailbox = xQueueCreate(1, sizeof(VehicleFeedback));
#if defined(TARGET_SINGLE_ESP32)
    s.out_mailbox = xQueueCreate(1, sizeof(OutputCommand));
    if (s.out_mailbox == nullptr) abort();
#endif
    s.video_ctrl_mutex = xSemaphoreCreateMutex();
    if (!s.sp_mailbox || !s.hb_mailbox || !s.cmd_queue || !s.ack_queue || !s.snapshot_mailbox || !s.session_mailbox ||
        !s.stats_mailbox || !s.feedback_mailbox || !s.video_ctrl_mutex)
        abort();
    if (s.event_history.begin() != Status::OK) abort();
    SessionInfo unbound{};
    xQueueOverwrite(s.session_mailbox, &unbound);
}

void Orchestrator::rebuildConfigs() {
    shaper_.setLimits(shaperLimitsFrom(params_));
    mux_.setLimits(muxLimitsFrom(params_));
    battery_.configure(batteryConfigFrom(params_));
    fsm_.setConfig(fsmConfigFrom(params_));
    hover_.configure(hoverDefaultFrom(params_));
}

Status Orchestrator::onCore1(Status (*fn)(void*), void* arg) {
    Core1Call call{fn, arg, Status::ERR_IO, xTaskGetCurrentTaskHandle()};
    if (xTaskCreatePinnedToCore(core1Trampoline, "tg_init1", 4096, &call, 23, nullptr, 1) != pdPASS) return Status::ERR_NO_MEM;
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    return call.result;
}

TaskHandle_t Orchestrator::spawn(const cfg::TaskDef& def, TaskFunction_t fn) {
    TaskHandle_t h = nullptr;
    if (xTaskCreatePinnedToCore(fn, def.name, def.stack_bytes, this, def.priority, &h, def.core) != pdPASS) abort();
    sysmon_.registerTask(h);
    return h;
}

void Orchestrator::begin() {
    // 1. Reset reason and heap at entry.
    const esp_reset_reason_t rr = esp_reset_reason();
    ESP_LOGI(kTag, "TopGun %d.%d.%d target %d, reset reason %d, heap at entry %lu KB", TG_FW_MAJOR, TG_FW_MINOR, TG_FW_PATCH,
             TG_TARGET_TYPE, static_cast<int>(rr), static_cast<unsigned long>(SystemMonitor::heapAtEntryKb()));
    shared_.system_fault_bits.store(SystemMonitor::resetFaultBits());

    // 2. Queues, mailboxes, mutex, event history.
    createPrimitives();

    // 3. Parameters. A failure keeps the defaults and latches NVS_FAULT.
    if (nvs_.open() != Status::OK || params_.loadAll() != Status::OK) {
        nvs_fault_ = true;
        shared_.system_fault_bits.fetch_or(fault::NVS_FAULT);
        ESP_LOGE(kTag, "NVS failed: parameter defaults in use");
    }
    rebuildConfigs();
    param_generation_ = params_.generation();
    saved_generation_.store(params_.generation());
    shared_.video_control = VideoControl{static_cast<uint8_t>(params_.value(ParamId::VIDEO_PROFILE_DEFAULT)), 0, 0xFF, 0, 0,
                                         true, 1, static_cast<uint8_t>(params_.value(ParamId::CAM_ZOOM))};
    shared_.capabilities.store(capability::ATTITUDE_25HZ);

    // 4. Vehicle output, on core 1 so its UART, SPI, and RMT interrupts are serviced there. Outputs are stopped on return.
    const Status vs = onCore1([](void* v) { return static_cast<IVehicleOutput*>(v)->begin(); },
                              static_cast<IVehicleOutput*>(&vehicle_));
    if (vs != Status::OK) {
        shared_.init_failed.store(true);
        ESP_LOGE(kTag, "vehicle output begin failed");
    }

    // 5. Control tasks, then tg_state. The state machine now runs in BOOT.
#if defined(TARGET_SINGLE_ESP32)
    spawn(cfg::kCtrl, &Orchestrator::ctrlTask);
    spawn(cfg::kWdt, &Orchestrator::wdtTask);
#else
    spawn(cfg::kFcRx, &Orchestrator::fcRxTask);
#endif
    spawn(cfg::kState, &Orchestrator::stateTask);

    // 6. Wi-Fi.
    WifiLinkManager::Config wc{};
    wc.psk = TG_WIFI_PSK;
    wc.channel = static_cast<uint8_t>(params_.value(ParamId::WIFI_CHANNEL));
    wc.tx_power_qdbm = static_cast<int8_t>(params_.value(ParamId::WIFI_TX_POWER_QDBM));
    wc.bench_sta = params_.value(ParamId::BENCH_STA_MODE) != 0;
    wc.sta_ssid = TG_STA_SSID;
    wc.sta_psk = TG_STA_PSK;
    last_tx_power_ = wc.tx_power_qdbm;
    const bool wifi_ok = wifi_.begin(wc) == Status::OK;
    if (!wifi_ok) {
        shared_.init_failed.store(true);
        ESP_LOGE(kTag, "Wi-Fi start failed");
    } else {
        ESP_LOGI(kTag, "%s %s channel %u", wc.bench_sta ? "station" : "access point", wifi_.ssid(), wifi_.channel());
    }

    // 7. Sockets, then tg_net_rx and tg_telem.
    if (control_socket_.open(cfg::kControlPort, 100) != Status::OK || video_socket_.open(cfg::kVideoPort, 0) != Status::OK) {
        shared_.init_failed.store(true);
        ESP_LOGE(kTag, "socket open failed");
    } else {
        spawn(cfg::kNetRx, &Orchestrator::netRxTask);
        spawn(cfg::kTelem, &Orchestrator::telemTask);
    }

    // 8. T1 follows on the next tick.
    if (!shared_.init_failed.load()) shared_.init_ok.store(true);

    // 9. Camera. A failure sets CAM_FAULT and flight continues without video.
    CameraStreamer::Config cc{};
    cc.xclk_hz = static_cast<uint32_t>(params_.value(ParamId::CAM_XCLK_KHZ)) * 1000u;
    cc.vflip = params_.value(ParamId::CAM_VFLIP) != 0;
    cc.hmirror = params_.value(ParamId::CAM_HMIRROR) != 0;
    cc.default_profile = static_cast<uint8_t>(params_.value(ParamId::VIDEO_PROFILE_DEFAULT));
    cam_ok_ = camera_.begin(cc) == Status::OK;

    // 10. microSD.
#if TG_FEATURE_SD
    shared_.capabilities.fetch_or(capability::SD_SLOT);
    const Status sds = sd_.begin(SdRecorder::Config{SPI2_HOST, TG_PIN_SD_SCK, TG_PIN_SD_MISO, TG_PIN_SD_MOSI, TG_PIN_SD_CS, 20000});
    if (sds == Status::OK) shared_.capabilities.fetch_or(capability::SD_CARD_MOUNTED);
    if (sds == Status::OK || sds == Status::ERR_NOT_FOUND) {
        if (cam_ok_) camera_.setFrameTap(&SdRecorder::frameTap, &sd_);
        spawn(cfg::kSd, &Orchestrator::sdTask);
    }
#endif
    // 10b. Forward rangefinder (I-9). Without it ForwardStandoff stays at FAULT: assist never pitches forward, and the
    // app is told so. TOF_FORWARD is set by tg_state once the sensor runs.
#if TG_FEATURE_TOF
    tof_begin_ms_ = clock_.nowMs();
    const Status tofs = tof_.begin(TofVl53l1x::Config{I2C_NUM_0, TG_PIN_I2C_SDA, TG_PIN_I2C_SCL, 400000});
    if (tofs == Status::OK || tofs == Status::ERR_TIMEOUT || tofs == Status::ERR_IO) spawn(cfg::kTof, &Orchestrator::tofTask);
    else ESP_LOGE(kTag, "no VL53L1X at 0x29 (%u): assist keeps from flying forward", static_cast<unsigned>(tofs));
#endif
    // 10c. Bench-check page (I-27). The page works without video when the frame buffer cannot be allocated.
#if TG_FEATURE_WEB
    if (web_.begin() != Status::OK) ESP_LOGE(kTag, "bench page: no memory for video");
    camera_.setBenchTap(&BenchWebServer::frameTap, &web_);
    if (wifi_ok) spawn(cfg::kWeb, &Orchestrator::webTask);
#endif
    if (cam_ok_) {
        shared_.capabilities.fetch_or(capability::CAMERA);
        spawn(cfg::kVideo, &Orchestrator::videoTask);
    } else {
        ESP_LOGE(kTag, "camera init failed");
    }

    // 11. Physical controller hook.
#if TG_FEATURE_PHYS_CTRL
    if (onCore1([](void* p) { return static_cast<CrsfControllerInput*>(p)->begin(); }, &phys_) == Status::OK) {
        shared_.capabilities.fetch_or(capability::PHYS_CONTROLLER_PORT);
        spawn(cfg::kPhys, &Orchestrator::physTask);
    } else {
        ESP_LOGE(kTag, "controller hook UART failed: the controller is never present");
    }
#endif

    // 12. System monitor, console, tg_monitor, BOOT_INFO.
    sysmon_.begin();
    console_.begin();
    spawn(cfg::kMonitor, &Orchestrator::monitorTask);
    pushEvent(makeEvent(event_code::BOOT_INFO, kSevInfo, static_cast<int32_t>(rr),
                        static_cast<int32_t>(SystemMonitor::heapAtEntryKb()), camera_.stats().sensor_pid, clock_.nowMs()));
}

// ---------------------------------------------------------------- task bodies

void Orchestrator::netRxTask(void* p) {
    auto* self = static_cast<Orchestrator*>(p);
    esp_task_wdt_add(nullptr);
    for (;;) {
        esp_task_wdt_reset();
        self->netRxIteration();
    }
}

void Orchestrator::stateTask(void* p) {
    auto* self = static_cast<Orchestrator*>(p);
    esp_task_wdt_add(nullptr);
    TickType_t wake = xTaskGetTickCount();
    uint32_t expected = self->clock_.nowMs();
    uint32_t window_start = expected;
    uint16_t late = 0;
    for (;;) {
        esp_task_wdt_reset();
        const uint32_t now = self->clock_.nowMs();
        if (static_cast<int32_t>(now - expected) > static_cast<int32_t>(kLateStartMs)) ++late;   // step 1: late start
        if (now - window_start >= 1000) { self->late_ticks_1s_ = late; late = 0; window_start = now; }
        self->stateTick(now);
        expected = now + kStatePeriodMs;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(kStatePeriodMs));
    }
}

void Orchestrator::telemTask(void* p) {
    auto* self = static_cast<Orchestrator*>(p);
    self->next_telem_ms_ = self->clock_.nowMs() + kTelemPeriodMs;
    for (;;) self->telemIteration(self->clock_.nowMs());
}

void Orchestrator::monitorTask(void* p) {
    auto* self = static_cast<Orchestrator*>(p);
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        self->monitorIteration(self->clock_.nowMs());
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(kMonitorPeriodMs));
    }
}

void Orchestrator::videoTask(void* p) { static_cast<Orchestrator*>(p)->camera_.taskLoop(); }

#if defined(TARGET_SPLIT_FC)
void Orchestrator::fcRxTask(void* p) { static_cast<Orchestrator*>(p)->vehicle_.rxTaskLoop(); }
#endif
#if defined(TARGET_SINGLE_ESP32)
void Orchestrator::ctrlTask(void* p) { static_cast<Orchestrator*>(p)->vehicle_.ctrlTaskLoop(); }
void Orchestrator::wdtTask(void* p) { static_cast<Orchestrator*>(p)->vehicle_.wdtTaskLoop(); }
#endif
#if TG_FEATURE_PHYS_CTRL
void Orchestrator::physTask(void* p) { static_cast<Orchestrator*>(p)->phys_.taskLoop(); }
#endif
#if TG_FEATURE_SD
void Orchestrator::sdTask(void* p) { static_cast<Orchestrator*>(p)->sd_.taskLoop(); }
#endif
#if TG_FEATURE_TOF
void Orchestrator::tofTask(void* p) { static_cast<Orchestrator*>(p)->tof_.taskLoop(); }

StandoffLevel Orchestrator::updateStandoff(uint32_t now) {
    if (tof_.running()) shared_.capabilities.fetch_or(capability::TOF_FORWARD);
    RangeReading r{};
    if (tof_.latest(r) && r.seq != tof_seq_seen_) {
        tof_seq_seen_ = r.seq;
        standoff_.feed(r.status, r.range_mm, r.t_ms);
    }
    const StandoffLevel sensed = standoff_.level(now);
    const StandoffLevel level = params_.value(ParamId::TOF_STANDOFF) != 0 ? sensed : StandoffLevel::CLEAR;
    // EVENT STANDOFF on each change, and once for every new session. The first second after boot is quiet, since
    // the sensor reports FAULT until its first reading.
    if (static_cast<uint32_t>(now - tof_begin_ms_) >= 1000 && (level != standoff_reported_ || standoff_resend_)) {
        standoff_reported_ = level;
        standoff_resend_ = false;
        pushEvent(makeEvent(event_code::STANDOFF, level == StandoffLevel::CLEAR ? kSevInfo : kSevWarning,
                            static_cast<int32_t>(level), standoff_.lastRangeMm(), 0, now));
    }
    return level;
}
#endif

#if TG_FEATURE_WEB
void Orchestrator::webTask(void* p) {
    auto* self = static_cast<Orchestrator*>(p);
    web::BenchGate gate;
    for (;;) {
        SessionInfo si{};
        RxHeartbeat hb{};
        if (xQueuePeek(self->shared_.session_mailbox, &si, 0) != pdTRUE) si.generation = 0;
        if (xQueuePeek(self->shared_.hb_mailbox, &hb, 0) != pdTRUE) hb.valid = false;
        const web::GateInput in{static_cast<FlightState>(self->shared_.flight_state.load()), hb.valid, hb.rx_ms, si.generation,
                                self->shared_.degrade_level.load()};
        self->web_.setAllowed(gate.step(in, self->clock_.nowMs()));
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
#endif

// ---------------------------------------------------------------- tg_net_rx

void Orchestrator::netRxIteration() {
    uint8_t buf[cfg::kMaxControlDatagram];
    size_t len = 0;
    PeerAddr from{};
    // 1. A timeout starts the next iteration.
    if (control_socket_.recvFrom(buf, sizeof buf, len, from) != Status::OK) return;

    // 2. Validation and session rules.
    const FlightState state = static_cast<FlightState>(shared_.flight_state.load());
    const HelloAckLimits limits = helloAckLimitsFrom(params_, camera_.stats().profile, shared_.capabilities.load());
    RxResult r{};
    session_.onDatagram(buf, len, from, state, wifi_.benchMode(), limits, r);

    // 3. ESTOP before anything else.
    if (r.estop) shared_.estop_latch.store(true);

    switch (r.kind) {
        case RxKind::HELLO: {          // 4
            if (r.send_hello_ack) {
                uint8_t out[64];
                const size_t n = codec::encodeHelloAck(out, sizeof out, r.hello_ack_session_id, seq_hello_ack_++,
                                                       clock_.nowMs(), r.hello_ack);
                if (n > 0) control_socket_.sendTo(r.hello_reply_to, out, n);
            }
            if (r.session_changed) {
                const SessionInfo si = session_.info();
                xQueueOverwrite(shared_.session_mailbox, &si);
                RxSetpoint no_sp{};
                no_sp.valid = false;
                xQueueOverwrite(shared_.sp_mailbox, &no_sp);
                RxHeartbeat no_hb{};
                no_hb.valid = false;
                xQueueOverwrite(shared_.hb_mailbox, &no_hb);
                if (xSemaphoreTake(shared_.video_ctrl_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
                    shared_.video_control.requested_profile = r.video_profile_req;
                    ++shared_.video_control.generation;
                    xSemaphoreGive(shared_.video_ctrl_mutex);
                }
                pushEvent(makeEvent(event_code::SESSION, kSevInfo, r.session_event_kind, si.session_id, 0, clock_.nowMs()));
            }
            break;
        }
        case RxKind::SETPOINT:         // 5
            xQueueOverwrite(shared_.sp_mailbox, &r.setpoint);
            break;
        case RxKind::HEARTBEAT:        // 6
            xQueueOverwrite(shared_.hb_mailbox, &r.heartbeat);
            break;
        case RxKind::COMMAND: {        // 7
            CommandAck busy{r.command.id, CommandResult::ERR_BUSY, r.command.cmd_seq, 0, state, prearm_mask_.load()};
            if (r.reject_command_busy) {
                busy.value = r.command.delay_est_ms;
                pushAck(busy);
            } else if (xQueueSend(shared_.cmd_queue, &r.command, 0) != pdTRUE) {
                pushAck(busy);
            }
            break;
        }
        case RxKind::STALE_SETPOINT:   // only counted
        case RxKind::DROPPED:
        default:
            break;
    }
}

// ---------------------------------------------------------------- tg_state

void Orchestrator::pushAck(const CommandAck& ack) {
    TxItem item{};
    item.kind = TxItem::Kind::ACK;
    item.ack = ack;
    if (xQueueSend(shared_.ack_queue, &item, 0) != pdTRUE) acks_dropped_.fetch_add(1);
}

void Orchestrator::pushEvent(const EventRecord& e) {
    TxItem item{};
    item.kind = TxItem::Kind::EVENT;
    item.event = e;
    if (xQueueSend(shared_.ack_queue, &item, 0) != pdTRUE) shared_.event_log.post(e);
}

EventRecord Orchestrator::makeEvent(uint16_t code, uint8_t severity, int32_t a0, int32_t a1, int32_t a2, uint32_t t_ms) {
    EventRecord e{};
    e.code = code;
    e.severity = severity;
    e.arg_count = 3;
    e.arg[0] = a0;
    e.arg[1] = a1;
    e.arg[2] = a2;
    e.t_ms = t_ms;
    return e;
}

void Orchestrator::stateTick(uint32_t now) {
    // 2. Vehicle feedback. The vehicle layer fills every field even before its first snapshot.
    VehicleFeedback fb{};
    vehicle_.readFeedback(fb);
    if (fb.alt_valid) shared_.capabilities.fetch_or(capability::BARO);
    if (fb.current_valid) shared_.capabilities.fetch_or(capability::CURRENT_SENSOR);

    // 3. Session, setpoint, heartbeat, mux.
    SessionInfo si{};
    if (xQueuePeek(shared_.session_mailbox, &si, 0) != pdTRUE) si.bound = false;
    if (si.bound && si.session_id != session_id_seen_) {
        deduper_.reset();
        session_id_seen_ = si.session_id;
#if TG_FEATURE_TOF
        standoff_resend_ = true;
#endif
    }
    RxSetpoint app_sp{};
    if (xQueuePeek(shared_.sp_mailbox, &app_sp, 0) != pdTRUE) app_sp.valid = false;
    RxHeartbeat hb{};
    if (xQueuePeek(shared_.hb_mailbox, &hb, 0) != pdTRUE) hb.valid = false;
    const uint16_t hb_age = hb.valid ? sat16(now - hb.rx_ms) : 0xFFFF;
    RxSetpoint sp{};
    const bool phys = mux_.select(app_sp, now, sp);
    const uint16_t sp_age = sp.valid ? sat16(now - sp.rx_ms) : 0xFFFF;

    // 4. Parameter changes.
    if (params_.generation() != param_generation_) {
        param_generation_ = params_.generation();
        rebuildConfigs();
        zoom_push_pending_ = true;
    }
    if (zoom_push_pending_ && xSemaphoreTake(shared_.video_ctrl_mutex, 0) == pdTRUE) {   // I-25, retried next tick if busy
        const uint8_t zoom = static_cast<uint8_t>(params_.value(ParamId::CAM_ZOOM));
        if (shared_.video_control.zoom != zoom) {
            shared_.video_control.zoom = zoom;
            ++shared_.video_control.generation;
        }
        xSemaphoreGive(shared_.video_ctrl_mutex);
        zoom_push_pending_ = false;
    }

    // 5. Battery, then hover with the shaper output of the previous tick.
    BatteryInput bi{};
    bi.now_ms = now;
    bi.vbat_valid = fb.vbat_valid;
    bi.vbat_mv = fb.vbat_mv;
    bi.vbat_fast_mv = fb.vbat_fast_mv;
    bi.vbat_sample_count = fb.vbat_sample_count;
    bi.current_valid = fb.current_valid;
    bi.current_ca = fb.current_ca;
    bi.u_mean = fb.u_mean;
    const BatteryState batt = battery_.step(bi, kStatePeriodMs * 0.001f);
    HoverInput hi{};
    hi.state = fsm_.state();
    hi.now_ms = now;
    hi.flight_time_ms = last_out_.flight_time_ms;
    hi.tilt_rad = last_out_.tilt_rad;
    hi.thr_relative = (sp.flags & sp_flag::THR_RELATIVE) != 0;
    hi.c = sp.throttle;
    hi.thr_pre_tilt = last_shaper_.thr_pre_tilt;
    hi.inertial_valid = fb.inertial_valid;
    hi.a_up_g = fb.a_up_g;
    hi.alt_valid = fb.alt_valid;
    hi.alt_cm = fb.alt_cm;
    hi.alt_sample_count = fb.alt_sample_count;
    hover_.step(hi, kStatePeriodMs * 0.001f);

    // 6. Begin the tick: T18 and T19.
    FsmInputs in{};
    in.now_ms = now;
    in.init_ok = shared_.init_ok.load();
    in.init_failed = shared_.init_failed.load();
    in.session_bound = si.bound;
    in.hb_age_ms = hb_age;
    in.app_flags = hb.valid ? hb.app_flags : 0;
    in.sp = sp;
    in.sp_age_ms = sp_age;
    in.phys_active = phys;
    in.estop_latched = shared_.estop_latch.load();
    in.fb = fb;
    in.batt = batt;
    in.degrade_level = shared_.degrade_level.load();
    in.hover_valid = hover_.valid();
    in.bench_mode = wifi_.benchMode();
    in.flash_busy = shared_.flash_busy.load();
    in.system_fault_bits = shared_.system_fault_bits.load();
    fsm_.beginTick(in);

    // 7. Commands, oldest first, at most 4 per tick.
    while (pending_count_ < 4) {
        RxCommand c{};
        if (xQueueReceive(shared_.cmd_queue, &c, 0) != pdTRUE) break;
        pending_[pending_count_++] = c;
    }
    uint8_t handled = 0;
    for (; handled < pending_count_; ++handled) {
        const RxCommand& c = pending_[handled];
        CommandAck stored{};
        const CommandDeduper::Hit hit = deduper_.lookup(c.cmd_seq, stored);
        if (hit == CommandDeduper::Hit::DONE) { pushAck(stored); continue; }
        if (hit == CommandDeduper::Hit::PENDING) continue;
        if (CommandRouter::isServiceCommand(c.id)) {
            RouterResult rr = router_.handle(c, fsm_.state(), now);
            if (rr.deferred) {
                deduper_.storePending(c.cmd_seq, c.id);
                save_cmd_seq_ = c.cmd_seq;
                continue;
            }
            rr.ack.state_after = fsm_.state();
            rr.ack.prearm_fail_mask = last_out_.prearm_fail_mask;
            deduper_.store(rr.ack);
            pushAck(rr.ack);
            if (rr.has_event) pushEvent(rr.event);
            continue;
        }
        if (!fsm_.acceptsCommand()) break;      // this one and the rest wait for the next tick
        const CommandAck a = fsm_.onCommand(c);
        deduper_.store(a);
        pushAck(a);
    }
    for (uint8_t i = handled; i < pending_count_; ++i) pending_[i - handled] = pending_[i];
    pending_count_ = static_cast<uint8_t>(pending_count_ - handled);

    // 8. Automatic transitions.
    const FsmOutputs o = fsm_.endTick();

    // 9. Side effects.
    if (o.took_off) hover_.onTakeoff();
    if (o.entered_disarmed) battery_.clearLatches();
    if (o.entered_emergency) vehicle_.forceStop();
    if (o.cal_cancel) vehicle_.startCalibration(CalKind::NONE);
    if (o.cal_start) vehicle_.startCalibration(o.cal_kind);
    if (o.clear_estop_latch) shared_.estop_latch.store(false);
    if (o.request_reboot && reboot_at_ms_ == 0) reboot_at_ms_ = (now + kRebootDelayMs) | 1u;
    int32_t trim_roll = 0, trim_pitch = 0;
    if (vehicle_.takeLevelTrim(trim_roll, trim_pitch)) {
        int32_t cur = 0;
        if (params_.set(static_cast<uint8_t>(ParamId::LEVEL_TRIM_ROLL), trim_roll, o.state, cur) == CommandResult::OK)
            pushEvent(makeEvent(event_code::PARAM_CHANGED, kSevInfo, static_cast<int32_t>(ParamId::LEVEL_TRIM_ROLL), trim_roll, 0, now));
        if (params_.set(static_cast<uint8_t>(ParamId::LEVEL_TRIM_PITCH), trim_pitch, o.state, cur) == CommandResult::OK)
            pushEvent(makeEvent(event_code::PARAM_CHANGED, kSevInfo, static_cast<int32_t>(ParamId::LEVEL_TRIM_PITCH), trim_pitch, 0, now));
    }

    // 9b. Forward stand-off (I-9). CLEAR without the option.
#if TG_FEATURE_TOF
    const StandoffLevel standoff = updateStandoff(now);
#else
    const StandoffLevel standoff = StandoffLevel::CLEAR;
#endif

    // 10. Shaper in states 4, 5, 6, then the vehicle output.
    ShaperOutput so{};
    if (o.state == FlightState::MANUAL_FLIGHT || o.state == FlightState::ASSISTED_TRACKING ||
        o.state == FlightState::FAILSAFE_HOLD_OR_DESCEND) {
        ShaperInput shi{};
        shi.state = o.state;
        shi.fs_phase = o.fs_phase;
        shi.sp = sp;
        shi.sp_age_ms = sp_age;
        shi.usable_track = o.usable_track;
        shi.hover_est = hover_.value();
        shi.thr_ceiling = batt.thr_ceiling;
        shi.fs_descend_k = o.fs_descend_k;
        shi.fs_pilot_lateral = o.fs_pilot_lateral;
        shi.standoff = standoff;
        so = shaper_.step(shi, kStatePeriodMs * 0.001f);
    } else {
        shaper_.reset();
        so.sp = AttitudeSetpoint{0.0f, 0.0f, 0.0f, 0.0f};
    }
    last_shaper_ = so;
    vehicle_.write(OutputCommand{o.gate, so.sp, now});

    // 11. Deferred SAVE_PARAMS ack.
    const SaveState ss = static_cast<SaveState>(shared_.save_state.load());
    if (ss == SaveState::DONE_OK || ss == SaveState::DONE_FAILED) {
        const bool good = ss == SaveState::DONE_OK;
        const CommandAck a{CommandId::SAVE_PARAMS, good ? CommandResult::OK : CommandResult::ERR_STORAGE, save_cmd_seq_, 0,
                           o.state, o.prearm_fail_mask};
        deduper_.store(a);
        pushAck(a);
        if (good) pushEvent(makeEvent(event_code::PARAM_CHANGED, kSevInfo, 0, 0, 1, now));
        shared_.save_state.store(static_cast<uint8_t>(SaveState::IDLE));
    }

    // 12. Publish.
    shared_.flight_state.store(static_cast<uint8_t>(o.state));
    prearm_mask_.store(o.prearm_fail_mask);
    StateSnapshot snap{};
    snap.t_ms = now;
    snap.state = o.state;
    snap.last_reason = o.last_reason;
    snap.fs_phase = o.fs_phase;
    snap.status_flags = static_cast<uint16_t>(o.status_flags | (so.assist_limits ? status_flag::ASSIST_LIMITS_ACTIVE : 0));
    snap.prearm_fail_mask = o.prearm_fail_mask;
    snap.fault_flags = o.fault_flags;
    snap.fb = fb;
    snap.vbat_comp_mv = batt.vbat_comp_mv;
    snap.thr_out = so.sp.thr;
    snap.hover_est = hover_.value();
    snap.thr_ceiling = batt.thr_ceiling;
    snap.last_sp_seq = app_sp.seq;
    snap.sp_age_ms = sp_age;
    snap.sp_loss_permille = app_sp.loss_permille;
    snap.echo_hb_valid = hb.valid;
    snap.echo_hb_seq = hb.seq;
    snap.echo_hb_rx_ms = hb.rx_ms;
    snap.degrade_level = shared_.degrade_level.load();
    xQueueOverwrite(shared_.snapshot_mailbox, &snap);
    for (uint8_t i = 0; i < o.event_count; ++i) pushEvent(o.events[i]);
    if (batt.new_event != 0)
        pushEvent(makeEvent(event_code::BATTERY, batt.new_event == 1 ? kSevWarning : kSevError, batt.new_event,
                            batt.vbat_comp_mv, fb.vbat_mv, now));
    if (batt.ceiling_event)
        pushEvent(makeEvent(event_code::THR_CEILING, kSevWarning, static_cast<int32_t>(batt.thr_ceiling * 10000.0f + 0.5f),
                            fb.vbat_mv, 0, now));
    last_out_ = o;

    // 13. Reboot when due.
    if (reboot_at_ms_ != 0 && static_cast<int32_t>(now - reboot_at_ms_) >= 0) {
        vehicle_.forceStop();
        esp_restart();
    }
}

// ---------------------------------------------------------------- IServiceCommands

CommandResult Orchestrator::setVideoProfile(uint8_t profile, uint8_t fps_cap, int32_t& value_out) {
    if (xSemaphoreTake(shared_.video_ctrl_mutex, 0) != pdTRUE) return CommandResult::ERR_BUSY;
    shared_.video_control.requested_profile = profile;
    shared_.video_control.requested_fps_cap = fps_cap;
    ++shared_.video_control.generation;
    value_out = resolveVideo(shared_.video_control).profile;
    xSemaphoreGive(shared_.video_ctrl_mutex);
    return CommandResult::OK;
}

bool Orchestrator::paramSupported(uint8_t id, int32_t value) const {
    if (id == static_cast<uint8_t>(ParamId::CAM_ZOOM) && value == 2)
        return !camera_.faulted() && cameraZoomSupported(camera_.stats().sensor_pid);
    return true;
}

CommandResult Orchestrator::sdRecord(bool start, int32_t& value_out) {
#if TG_FEATURE_SD
    const CommandResult r = start ? sd_.start(session_.bootId()) : sd_.stop();
    value_out = static_cast<int32_t>(sd_.state());
    return r;
#else
    (void)start;
    value_out = static_cast<int32_t>(SdState::NO_SLOT);
    return CommandResult::ERR_UNSUPPORTED;
#endif
}

CommandResult Orchestrator::requestSaveParams() {
    uint8_t expected = static_cast<uint8_t>(SaveState::IDLE);
    if (!shared_.save_state.compare_exchange_strong(expected, static_cast<uint8_t>(SaveState::REQUESTED)))
        return CommandResult::ERR_BUSY;
    return CommandResult::OK;
}

// ---------------------------------------------------------------- tg_telem

bool Orchestrator::sendControl(const SessionInfo& s, const uint8_t* buf, size_t len) {
    if (!s.bound || len == 0) return false;
    return control_socket_.sendTo(s.control_peer, buf, len) == Status::OK;
}

void Orchestrator::sendEventNow(const SessionInfo& s, const EventRecord& e, uint32_t now_ms) {
    EventMsg m{};
    m.event_code = e.code;
    m.severity = e.severity;
    m.arg_count = static_cast<uint8_t>(e.arg_count & ~kHistoryFlag);
    m.arg0 = e.arg[0];
    m.arg1 = e.arg[1];
    m.arg2 = e.arg[2];
    uint8_t out[64];
    const size_t n = codec::encodeEvent(out, sizeof out, s.session_id, seq_event_++, now_ms, m);
    sendControl(s, out, n);
    event_rate_.onSend(now_ms);
}

void Orchestrator::telemIteration(uint32_t now) {
    // 1. Wait for an ack or event until the next period boundary.
    const int32_t wait = static_cast<int32_t>(next_telem_ms_ - now);
    TxItem item{};
    const bool got = xQueueReceive(shared_.ack_queue, &item, wait > 0 ? pdMS_TO_TICKS(wait) : 0) == pdTRUE;
    now = clock_.nowMs();
    SessionInfo s{};
    if (xQueuePeek(shared_.session_mailbox, &s, 0) != pdTRUE) s.bound = false;

    // 2. Acks and events. With no session, acks are discarded and events wait in EventLog.
    if (got) {
        if (item.kind == TxItem::Kind::ACK) {
            if (s.bound) {
                CommandAckMsg m{};
                m.cmd_id = static_cast<uint8_t>(item.ack.id);
                m.result = static_cast<uint8_t>(item.ack.result);
                m.cmd_seq = item.ack.cmd_seq;
                m.value = item.ack.value;
                m.state_after = static_cast<uint8_t>(item.ack.state_after);
                m.prearm_fail_mask = item.ack.prearm_fail_mask;
                uint8_t out[64];
                sendControl(s, out, codec::encodeCommandAck(out, sizeof out, s.session_id, seq_ack_++, now, m));
            }
        } else {
            shared_.event_history.append(item.event);
            if (s.bound && event_rate_.canSend(now)) {
                sendEventNow(s, item.event, now);
            } else {
                EventRecord e = item.event;
                e.arg_count |= kHistoryFlag;
                shared_.event_log.post(e);
            }
        }
    }

    // 3. TELEMETRY at each period boundary. 4. STATUS every 500 ms.
    if (static_cast<int32_t>(now - next_telem_ms_) >= 0) {
        next_telem_ms_ += kTelemPeriodMs;
        if (static_cast<int32_t>(now - next_telem_ms_) >= 0) next_telem_ms_ = now + kTelemPeriodMs;   // fell behind
        StateSnapshot snap{};
        SystemStats sys{};
        const bool have_snap = xQueuePeek(shared_.snapshot_mailbox, &snap, 0) == pdTRUE;
        const bool have_sys = xQueuePeek(shared_.stats_mailbox, &sys, 0) == pdTRUE;
        if (s.bound && have_snap) {
            TelemetryMsg t{};
            telemetry::buildTelemetry(snap, now, have_sys ? sys.rssi_dbm : 0, t);
            uint8_t out[64];
            sendControl(s, out, codec::encodeTelemetry(out, sizeof out, s.session_id, seq_telemetry_++, now, t));
        }
        if (static_cast<uint32_t>(now - last_status_ms_) >= kStatusPeriodMs) {
            last_status_ms_ = now;
            if (s.bound && have_snap && have_sys) {
                StatusMsg st{};
                telemetry::buildStatus(sys, snap, st);
                uint8_t out[64];
                sendControl(s, out, codec::encodeStatus(out, sizeof out, s.session_id, seq_status_++, now, st));
            }
        }
    }

    // 5. Drain EventLog while bound, at most 20 EVENT datagrams per second in total.
    if (s.bound) {
        EventRecord e{};
        while (event_rate_.canSend(now) && shared_.event_log.take(e)) {
            if ((e.arg_count & kHistoryFlag) == 0) shared_.event_history.append(e);
            e.arg_count = static_cast<uint8_t>(e.arg_count & ~kHistoryFlag);
            sendEventNow(s, e, now);
        }
    }
}

// ---------------------------------------------------------------- tg_monitor

void Orchestrator::monitorIteration(uint32_t now) {
    // 1. System statistics.
    SystemStats st{};
    sysmon_.sample(st);
    st.rssi_dbm = wifi_.pollRssi();
    const CameraStreamer::Stats cam = camera_.stats();
    st.cam_fps_x10 = cam.cam_fps_x10;
    st.tx_fps_x10 = cam.tx_fps_x10;
    st.frames_dropped = cam.frames_dropped;
    st.video_profile = cam.profile;
    st.jpeg_quality = cam.jpeg_quality;
#if TG_FEATURE_SD
    st.sd_state = sd_.state();
#else
    st.sd_state = SdState::NO_SLOT;
#endif
    st.wifi_channel = wifi_.channel();
    xQueueOverwrite(shared_.stats_mailbox, &st);

    // 2. System fault bits, with an event per edge.
    uint16_t bits = sysmon_.faultBits();
    if (!cam_ok_ || camera_.faulted()) bits |= fault::CAM_FAULT;
#if TG_FEATURE_SD
    if (sd_.state() == SdState::ERROR) bits |= fault::SD_FAULT;
#endif
    if (nvs_fault_) bits |= fault::NVS_FAULT;
    const uint16_t changed = static_cast<uint16_t>(bits ^ last_fault_bits_);
    for (int b = 0; b < 16; ++b) {
        if (!(changed & (1u << b))) continue;
        const bool raised = (bits & (1u << b)) != 0;
        pushEvent(makeEvent(raised ? event_code::FAULT_RAISED : event_code::FAULT_CLEARED, raised ? kSevError : kSevInfo, b,
                            0, 0, now));
    }
    last_fault_bits_ = bits;
    shared_.system_fault_bits.store(bits);

    // 3. Degrade manager.
    StateSnapshot snap{};
    const bool have_snap = xQueuePeek(shared_.snapshot_mailbox, &snap, 0) == pdTRUE;
    DegradeInputs di{};
    di.now_ms = now;
    di.state = have_snap ? snap.state : FlightState::BOOT;
    di.chunk_fail_permille = cam.chunk_fail_permille;
    di.frame_send_ms_mean = cam.frame_send_ms_mean;
    di.station_connected = wifi_.stationConnected();
    di.rssi_dbm = st.rssi_dbm;
    di.sp_loss_permille = have_snap ? snap.sp_loss_permille : 0;
    di.heap_free_bytes = sysmon_.heapFreeBytes();
    di.heap_largest_block_bytes = sysmon_.heapLargestBlockBytes();
    di.ctrl_overruns_1s = have_snap ? snap.fb.loop_overruns_1s : 0;
    di.ctrl_max_gap_us = have_snap ? snap.fb.loop_max_gap_us : 0;
    di.temp_c = st.temp_c;
    const DegradeOutputs d = degrade_.step(di);
    shared_.degrade_level.store(d.level);
    if (d.changed) {
        if (xSemaphoreTake(shared_.video_ctrl_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            VideoControl& vc = shared_.video_control;
            vc.forced_profile = d.forced_profile;
            vc.forced_fps_cap = d.fps_cap;
            vc.quality_offset = d.quality_offset;
            vc.enabled = d.video_enabled;
            ++vc.generation;
            xSemaphoreGive(shared_.video_ctrl_mutex);
        }
#if TG_FEATURE_SD
        sd_.setAllowed(d.sd_allowed);
        if (d.level >= 3) sd_.stop();
#endif
        pushEvent(makeEvent(event_code::DEGRADE_CHANGE, d.level > d.level_before ? kSevWarning : kSevInfo, d.level_before,
                            d.level, d.trigger, now));
    }

    // 4. CTRL_OVERRUN, at most once per 1000 ms.
    if (have_snap && snap.fb.loop_overruns_1s >= kDegOverrunCount && now - last_overrun_event_ms_ >= 1000) {
        last_overrun_event_ms_ = now;
        pushEvent(makeEvent(event_code::CTRL_OVERRUN, kSevWarning, snap.fb.loop_max_us, snap.fb.loop_overruns_1s,
                            snap.fb.loop_max_gap_us, now));
    }

    // 5. Parameter save. Only here, only in states 2 and 7, and only with flash_busy set.
    if (static_cast<SaveState>(shared_.save_state.load()) == SaveState::REQUESTED) {
        const FlightState fs = static_cast<FlightState>(shared_.flight_state.load());
        bool good = false;
        if (fs == FlightState::DISARMED_SAFE || fs == FlightState::EMERGENCY_DISARMED) {
            shared_.flash_busy.store(true);
            const uint32_t generation = params_.generation();   // read first: a change during the save stays unsaved
            good = params_.saveAll() == Status::OK;
            if (good) saved_generation_.store(generation);
        }
        last_save_ok_.store(good);
        saves_done_.fetch_add(1);
        shared_.save_state.store(static_cast<uint8_t>(good ? SaveState::DONE_OK : SaveState::DONE_FAILED));
        if (shared_.flash_busy.load()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            shared_.flash_busy.store(false);
        }
    }

    // 6. Transmit power.
    const int32_t txp = params_.value(ParamId::WIFI_TX_POWER_QDBM);
    if (txp != last_tx_power_) {
        last_tx_power_ = txp;
        wifi_.setTxPower(static_cast<int8_t>(txp));
    }

    // 7. Console.
    console_.poll();
}

// ---------------------------------------------------------------- console hooks

UsbConsole::Hooks Orchestrator::consoleHooks(Orchestrator* self) {
    UsbConsole::Hooks h{};
    h.ctx = self;
    h.printStats = &hookPrintStats;
    h.paramGet = &hookParamGet;
    h.paramSet = &hookParamSet;
    h.paramSave = &hookParamSave;
#if defined(TARGET_SINGLE_ESP32)
    h.motorTest = &hookMotorTest;
    h.motorDir = &hookMotorDir;
#else
    h.motorTest = nullptr;
    h.motorDir = nullptr;
#endif
    h.dumpEvents = &hookDumpEvents;
    h.reboot = &hookReboot;
    return h;
}

void Orchestrator::hookPrintStats(void* ctx) {
    auto* self = static_cast<Orchestrator*>(ctx);
    const RxCounters& c = self->session_.counters();   // diagnostic read of tg_net_rx counters
    SystemStats s{};
    xQueuePeek(self->shared_.stats_mailbox, &s, 0);
    std::printf("rx ok=%lu short=%lu magic=%lu ver=%lu type=%lu len=%lu crc=%lu peer=%lu sess=%lu rsv=%lu seq=%lu stale=%lu | "
                "up=%lus heap=%uK min=%uK blk=%uK psram=%uK cpu=%u/%u%% temp=%dC rssi=%d cam=%u.%u tx=%u.%u drop=%u | "
                "state=%u degrade=%u faults=0x%04X acks_dropped=%lu late_ticks=%u\n",
                static_cast<unsigned long>(c.accepted), static_cast<unsigned long>(c.drop_short),
                static_cast<unsigned long>(c.drop_magic), static_cast<unsigned long>(c.drop_version),
                static_cast<unsigned long>(c.drop_type), static_cast<unsigned long>(c.drop_len),
                static_cast<unsigned long>(c.drop_crc), static_cast<unsigned long>(c.drop_peer),
                static_cast<unsigned long>(c.drop_session), static_cast<unsigned long>(c.drop_reserved),
                static_cast<unsigned long>(c.drop_seq), static_cast<unsigned long>(c.stale_setpoint),
                static_cast<unsigned long>(s.uptime_s), s.heap_free_kb, s.heap_min_kb, s.heap_largest_kb, s.psram_free_kb,
                s.cpu0_pct, s.cpu1_pct, s.temp_c, s.rssi_dbm, s.cam_fps_x10 / 10, s.cam_fps_x10 % 10, s.tx_fps_x10 / 10,
                s.tx_fps_x10 % 10, s.frames_dropped, self->shared_.flight_state.load(), self->shared_.degrade_level.load(),
                self->shared_.system_fault_bits.load(), static_cast<unsigned long>(self->acks_dropped_.load()),
                self->late_ticks_1s_);
    // Vehicle feedback sample counters, for Gate 1 test 6: on split they count CRSF attitude, battery, and
    // barometer frames (alt counts up only when the flight controller sends 0x09, option I-7).
    VehicleFeedback fb{};
    if (xQueuePeek(self->shared_.feedback_mailbox, &fb, 0) == pdTRUE) {
        // fc_arm (I-22): the flight controller's arming-disable flags and their count; 0/0 without MSP replies.
        std::printf("fb healthy=%u att=%lu vbat=%lu alt=%lu alt_cm=%d fc_mode=%u fc_arm=0x%08lx/%u\n",
                    fb.healthy ? 1u : 0u, static_cast<unsigned long>(fb.attitude_sample_count),
                    static_cast<unsigned long>(fb.vbat_sample_count), static_cast<unsigned long>(fb.alt_sample_count),
                    fb.alt_valid ? fb.alt_cm : 0x7FFF, static_cast<unsigned>(fb.fc_mode_code),
                    static_cast<unsigned long>(fb.fc_arming_flags), static_cast<unsigned>(fb.fc_arming_flag_count));
    }
#if TG_FEATURE_TOF
    // Forward rangefinder (I-9), for Gate 4: the newest reading and its RangeStatus (0 OK, 1 no target, 2 error).
    RangeReading r{};
    const bool have = self->tof_.latest(r);
    std::printf("tof running=%u readings=%lu range_mm=%u status=%u io_err=%lu\n", self->tof_.running() ? 1u : 0u,
                static_cast<unsigned long>(have ? r.seq : 0), have ? r.range_mm : 0u,
                have ? static_cast<unsigned>(r.status) : 2u, static_cast<unsigned long>(self->tof_.ioErrors()));
#endif
}

CommandResult Orchestrator::hookParamGet(void* ctx, uint8_t id, int32_t& value_out) {
    return static_cast<Orchestrator*>(ctx)->params_.get(id, value_out);
}

CommandResult Orchestrator::hookParamSet(void* ctx, uint8_t id, int32_t value) {
    auto* self = static_cast<Orchestrator*>(ctx);
    int32_t cur = 0;
    const FlightState fs = static_cast<FlightState>(self->shared_.flight_state.load());
    const CommandResult r = self->params_.set(id, value, fs, cur);
    if (r == CommandResult::OK)
        self->pushEvent(makeEvent(event_code::PARAM_CHANGED, kSevInfo, id, value, 0, self->clock_.nowMs()));
    return r;
}

CommandResult Orchestrator::hookParamSave(void* ctx) {
    auto* self = static_cast<Orchestrator*>(ctx);
    const FlightState fs = static_cast<FlightState>(self->shared_.flight_state.load());
    if (fs != FlightState::DISARMED_SAFE && fs != FlightState::EMERGENCY_DISARMED) return CommandResult::ERR_STATE;
    // The console has no COMMAND_ACK: tg_state acks with the stored cmd_seq, which the app ignores.
    return self->requestSaveParams();
}

Status Orchestrator::hookMotorTest(void* ctx, uint8_t motor) {
#if defined(TARGET_SINGLE_ESP32)
    auto* self = static_cast<Orchestrator*>(ctx);
    if (static_cast<FlightState>(self->shared_.flight_state.load()) != FlightState::DISARMED_SAFE) return Status::ERR_STATE;
    return self->vehicle_.consoleMotorTest(motor);
#else
    (void)ctx; (void)motor;
    return Status::ERR_UNSUPPORTED;
#endif
}

Status Orchestrator::hookMotorDir(void* ctx, uint8_t motor, bool reversed) {
#if defined(TARGET_SINGLE_ESP32)
    auto* self = static_cast<Orchestrator*>(ctx);
    if (static_cast<FlightState>(self->shared_.flight_state.load()) != FlightState::DISARMED_SAFE) return Status::ERR_STATE;
    return self->vehicle_.consoleMotorDirection(motor, reversed);
#else
    (void)ctx; (void)motor; (void)reversed;
    return Status::ERR_UNSUPPORTED;
#endif
}

void Orchestrator::hookDumpEvents(void* ctx) {
    static_cast<Orchestrator*>(ctx)->shared_.event_history.dump(&printHistoryEntry);
}

CommandResult Orchestrator::hookReboot(void* ctx) {
    auto* self = static_cast<Orchestrator*>(ctx);
    const FlightState fs = static_cast<FlightState>(self->shared_.flight_state.load());
    if (fs != FlightState::CALIBRATING && fs != FlightState::DISARMED_SAFE && fs != FlightState::EMERGENCY_DISARMED)
        return CommandResult::ERR_STATE;
    std::printf("reboot in 200 ms\n");
    vTaskDelay(pdMS_TO_TICKS(kRebootDelayMs));   // motors are stopped in states 1, 2, and 7
    esp_restart();
    return CommandResult::OK;
}

// ---------------------------------------------------------------- bench page hooks (I-27)

#if TG_FEATURE_WEB
BenchWebServer::Hooks Orchestrator::webHooks(Orchestrator* self) {
    return BenchWebServer::Hooks{self, &hookWebStatus, &hookWebParamValue, &hookWebParamSet, &hookWebParamSave};
}

bool Orchestrator::hookWebStatus(void* ctx, web::StatusView& out) {
    auto* self = static_cast<Orchestrator*>(ctx);
    if (xQueuePeek(self->shared_.snapshot_mailbox, &out.snap, 0) != pdTRUE) return false;
    if (xQueuePeek(self->shared_.stats_mailbox, &out.sys, 0) != pdTRUE) return false;
    out.target = kTarget;
    out.fw_major = TG_FW_MAJOR;
    out.fw_minor = TG_FW_MINOR;
    out.fw_patch = TG_FW_PATCH;
    out.save_busy = static_cast<SaveState>(self->shared_.save_state.load()) != SaveState::IDLE || self->shared_.flash_busy.load();
    out.can_edit = web::editAllowed(out.snap.state) && !out.save_busy;
    out.unsaved = self->params_.generation() != self->saved_generation_.load();
    out.save_count = self->saves_done_.load();
    out.save_ok = self->last_save_ok_.load();
    return true;
}

int32_t Orchestrator::hookWebParamValue(void* ctx, uint8_t id) {
    return static_cast<Orchestrator*>(ctx)->params_.value(static_cast<ParamId>(id));
}

// SET_PARAM as CommandRouter handles it, but only while disarmed, also for the parameters the app may change in flight.
CommandResult Orchestrator::hookWebParamSet(void* ctx, uint8_t id, int32_t value, int32_t& current_out) {
    auto* self = static_cast<Orchestrator*>(ctx);
    current_out = 0;
    if (paramDef(id) == nullptr) return CommandResult::ERR_ARG;
    self->params_.get(id, current_out);
    if (!web::editAllowed(static_cast<FlightState>(self->shared_.flight_state.load()))) return CommandResult::ERR_STATE;
    if (self->shared_.flash_busy.load()) return CommandResult::ERR_BUSY;
    if (!self->paramSupported(id, value)) return CommandResult::ERR_UNSUPPORTED;
    const CommandResult r = hookParamSet(ctx, id, value);
    self->params_.get(id, current_out);
    return r;
}

CommandResult Orchestrator::hookWebParamSave(void* ctx) { return hookParamSave(ctx); }
#endif

}  // namespace tg
