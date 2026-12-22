#include "tg_build.h"
#if defined(TARGET_SPLIT_FC)
#include "split_fc_serial_output.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_system.h"
#include "hal_policy.h"
#include "imu_math.h"

namespace tg {

namespace {
constexpr uint32_t kHealthyMs = T_FC_TELEM_STALE_MS;        // 300
constexpr uint32_t kLinkFaultMs = T_FC_LINK_LOSS_MS;        // 1000
constexpr uint32_t kLateGapUs = 15000;                      // a write more than 15 ms after the previous one is late
constexpr uint32_t kNominalPeriodUs = 10000;
constexpr uint8_t  kTxFailsForFault = 3;
constexpr uint8_t  kCalFrames = 10;                         // boot rule of 3.3.3: 10 valid frames within 3000 ms
constexpr uint32_t kCalFrameWindowMs = 3000;
// I-22. Requests go out only while the flight controller reports disarmed, so no MSP byte shares the UART with RC
// frames in flight. A reply older than kMspStaleMs no longer counts.
constexpr uint32_t kMspPeriodMs = 500;
constexpr uint32_t kMspStaleMs = 2000;

uart_port_t port(int n) { return static_cast<uart_port_t>(n); }
}  // namespace

SplitFcSerialOutput::SplitFcSerialOutput(const Config& cfg, const IClock& clock, const ParamStore& params,
                                         const std::atomic<bool>& estop_latch, QueueHandle_t& feedback_mailbox)
    : cfg_(cfg), clock_(clock), params_(params), estop_latch_(estop_latch), feedback_mailbox_(feedback_mailbox) {}

Status SplitFcSerialOutput::begin() {
    uart_config_t uc{};
    uc.baud_rate = static_cast<int>(cfg_.baud);
    uc.data_bits = UART_DATA_8_BITS;
    uc.parity = UART_PARITY_DISABLE;
    uc.stop_bits = UART_STOP_BITS_1;
    uc.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uc.source_clk = UART_SCLK_DEFAULT;
    if (uart_driver_install(port(cfg_.uart_num), 1024, 512, 16, &uart_events_, 0) != ESP_OK) return Status::ERR_IO;
    if (uart_param_config(port(cfg_.uart_num), &uc) != ESP_OK) return Status::ERR_IO;
    if (uart_set_pin(port(cfg_.uart_num), cfg_.tx_gpio, cfg_.rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK)
        return Status::ERR_IO;
    gpio_pullup_en(static_cast<gpio_num_t>(cfg_.rx_gpio));

    begin_ms_ = clock_.nowMs();
    late_window_ms_ = begin_ms_;
    rx_fb_ = VehicleFeedback{};
    rx_fb_.cal_kind = CalKind::NONE;
    // After any reset other than power-on the FC may be flying its own failsafe landing: transmit nothing yet.
    quarantine_.store(esp_reset_reason() != ESP_RST_POWERON);
    if (!quarantine_.load()) {
        uint16_t ch[16];
        rcDisarmedChannels(ch);
        for (int i = 0; i < 3; ++i) sendFrame(ch);
    }
    return Status::OK;
}

bool SplitFcSerialOutput::sendFrame(const uint16_t ch_us[16]) {
    size_t free_bytes = 0;
    if (uart_get_tx_buffer_free_size(port(cfg_.uart_num), &free_bytes) != ESP_OK ||
        free_bytes < CrsfCodec::kRcFrameLen)
        return false;
    uint8_t frame[CrsfCodec::kRcFrameLen];
    CrsfCodec::encodeRcFrame(ch_us, frame);
    return uart_write_bytes(port(cfg_.uart_num), frame, sizeof frame) == static_cast<int>(sizeof frame);
}

void SplitFcSerialOutput::buildChannels(const OutputCommand& cmd, MotorGate gate, uint16_t ch_us[16]) const {
    const uint32_t now = clock_.nowMs();
    const bool gyro_cal = static_cast<CalKind>(cal_kind_.load()) == CalKind::GYRO &&
                          static_cast<CalStatus>(cal_status_.load()) == CalStatus::RUNNING &&
                          static_cast<uint32_t>(now - cal_start_ms_.load()) < kGyroCalFrameMs;
    rcChannelsFor(gate, estop_latch_.load(), gyro_cal, cmd.sp, ch_us);
}

void SplitFcSerialOutput::write(const OutputCommand& cmd) {
    const uint32_t now_ms = clock_.nowMs();
    const int64_t now_us = static_cast<int64_t>(clock_.nowUs());

    // Timing: a call more than 15 ms after the previous one is a late frame. Counts are published per 1000 ms.
    if (last_write_us_ != 0) {
        const int64_t gap = now_us - last_write_us_;
        if (gap > kLateGapUs) {
            if (late_count_1s_ < 0xFFFF) ++late_count_1s_;
            const int64_t late = gap - kNominalPeriodUs;
            if (late > late_max_us_) late_max_us_ = static_cast<uint16_t>(late > 0xFFFF ? 0xFFFF : late);
        }
    }
    last_write_us_ = now_us;
    if (static_cast<uint32_t>(now_ms - late_window_ms_) >= 1000) {
        late_count_pub_.store(late_count_1s_);
        late_max_pub_.store(late_max_us_);
        late_count_1s_ = 0;
        late_max_us_ = 0;
        late_window_ms_ = now_ms;
    }

    // Quarantine ends after 5500 ms with no telemetry at all. A flight-mode frame ending in '*' ends it in tg_fc_rx.
    if (quarantine_.load() && frames_total_.load() == 0 && static_cast<uint32_t>(now_ms - begin_ms_) >= T_BOOT_QUARANTINE_MS)
        quarantine_.store(false);

    const MotorGate gate = estop_latch_.load() ? MotorGate::STOP : cmd.gate;
    if (last_gate_ == MotorGate::STOP && gate == MotorGate::IDLE) rezero_alt_.store(true);   // alt_cm is 0 at arming
    last_gate_ = gate;
    last_thr_ = gate == MotorGate::RUN ? cmd.sp.thr : 0.0f;

    if (quarantine_.load()) return;
    uint16_t ch[16];
    buildChannels(cmd, gate, ch);
    if (sendFrame(ch)) {
        tx_fail_streak_ = 0;
        maybeRequestFcStatus(now_ms);     // right behind an RC frame, never in place of one
    } else if (++tx_fail_streak_ >= kTxFailsForFault) {
        motor_out_fault_.store(true);     // latched until reboot
    }
}

void SplitFcSerialOutput::maybeRequestFcStatus(uint32_t now_ms) {
    if (params_.value(ParamId::FC_MSP_STATUS) == 0 || fc_armed_pub_.load() || frames_total_.load() == 0) return;
    if (static_cast<int32_t>(now_ms - msp_next_ms_) < 0) return;
    size_t free_bytes = 0;
    if (uart_get_tx_buffer_free_size(port(cfg_.uart_num), &free_bytes) != ESP_OK ||
        free_bytes < CrsfCodec::kRcFrameLen + msp::kRequestFrameLen)
        return;                           // keep room for the next RC frame
    uint8_t f[msp::kRequestFrameLen];
    encodeMspRequest(msp::kCmdStatusEx, msp_seq_++, f);
    if (uart_write_bytes(port(cfg_.uart_num), f, sizeof f) == static_cast<int>(sizeof f)) msp_next_ms_ = now_ms + kMspPeriodMs;
}

void SplitFcSerialOutput::forceStop() {
    last_gate_ = MotorGate::STOP;
    last_thr_ = 0.0f;
    if (quarantine_.load()) return;       // the boot quarantine covers every transmission
    uint16_t ch[16];
    rcDisarmedChannels(ch);
    for (int i = 0; i < 3; ++i) sendFrame(ch);
}

bool SplitFcSerialOutput::readFeedback(VehicleFeedback& out) {
    const bool have = xQueuePeek(feedback_mailbox_, &out, 0) == pdTRUE;
    if (!have) {
        out = VehicleFeedback{};
        out.cal_kind = CalKind::NONE;
    }
    const uint32_t now = clock_.nowMs();
    const uint32_t last = last_frame_ms_.load();
    const bool any = frames_total_.load() > 0;
    out.healthy = have && any && static_cast<uint32_t>(now - out.t_ms) <= kHealthyMs;
    uint16_t bits = 0;
    if (motor_out_fault_.load()) bits |= fault::MOTOR_OUT_FAULT;
    const uint32_t silent_since = any ? last : begin_ms_;
    if (static_cast<uint32_t>(now - silent_since) >= kLinkFaultMs) bits |= fault::FC_LINK_FAULT;
    out.fault_bits = bits;
    out.u_mean = 0.055f + 0.945f * last_thr_;
    out.loop_max_us = late_max_pub_.load();
    out.loop_overruns_1s = late_count_pub_.load();
    out.loop_max_gap_us = 0;
    out.ctrl_wdt_tripped = false;
    out.yaw_rate_valid = false;
    out.inertial_valid = false;
    out.cal_kind = static_cast<CalKind>(cal_kind_.load());
    out.cal_status = static_cast<CalStatus>(cal_status_.load());
    out.cal_fail_detail = cal_fail_detail_.load();
    const uint8_t count = arming_count_.load();
    const bool fresh = count != 0 && static_cast<uint32_t>(now - arming_rx_ms_.load()) <= kMspStaleMs;
    out.fc_arming_flags = fresh ? arming_flags_.load() : 0;
    out.fc_arming_flag_count = fresh ? count : 0;
    return have;
}

Status SplitFcSerialOutput::startCalibration(CalKind kind) {
    switch (kind) {
        case CalKind::ACCEL_LEVEL: return Status::ERR_UNSUPPORTED;   // done in Betaflight Configurator
        case CalKind::NONE:
            cal_status_.store(static_cast<uint8_t>(CalStatus::IDLE));
            cal_kind_.store(static_cast<uint8_t>(CalKind::NONE));
            return Status::OK;
        case CalKind::BOOT:
        case CalKind::GYRO:
        default:
            if (last_gate_ != MotorGate::STOP) return Status::ERR_STATE;
            cal_start_ms_.store(clock_.nowMs());
            cal_fail_detail_.store(0);
            cal_kind_.store(static_cast<uint8_t>(kind));
            cal_status_.store(static_cast<uint8_t>(CalStatus::RUNNING));   // last, so tg_fc_rx sees a complete request
            return Status::OK;
    }
}

bool SplitFcSerialOutput::takeLevelTrim(int32_t&, int32_t&) { return false; }
TargetType SplitFcSerialOutput::target() const { return TargetType::SPLIT_FC; }

void SplitFcSerialOutput::evaluateCalibration(uint32_t now) {
    if (static_cast<CalStatus>(cal_status_.load()) != CalStatus::RUNNING) return;
    const CalKind kind = static_cast<CalKind>(cal_kind_.load());
    const uint32_t start = cal_start_ms_.load();
    // CALIBRATE(1): the gyro-cal stick frame is sent for 600 ms first, then the boot rule applies.
    const uint32_t rule_start = kind == CalKind::GYRO ? start + kGyroCalFrameMs : start;
    if (static_cast<int32_t>(now - rule_start) < 0) return;
    // 10 valid frames within 3000 ms, all received after the rule started.
    bool frames_ok = frame_count_ >= kCalFrames;
    if (frames_ok) {
        const uint32_t oldest = frame_ms_[frame_head_];                 // the 10th newest frame
        frames_ok = static_cast<uint32_t>(now - oldest) <= kCalFrameWindowMs &&
                    static_cast<int32_t>(oldest - rule_start) >= 0;
    }
    if (frames_ok && have_mode_ && last_mode_star_) {
        rezero_yaw_.store(true);
        cal_fail_detail_.store(0);
        cal_status_.store(static_cast<uint8_t>(CalStatus::PASS));
        return;
    }
    cal_fail_detail_.store(cal_detail::FC_TELEMETRY);
}

void SplitFcSerialOutput::handleFrame(uint8_t type, const uint8_t* p, uint8_t len, uint32_t now) {
    if (type == msp::kCrsfTypeResponse) {   // I-22. Not telemetry: it does not count for health or calibration.
        const MspResponseAssembler::Response* r = nullptr;
        FcArmingStatus st{};
        if (msp_rx_.feed(p, len, r) && r->cmd == msp::kCmdStatusEx && !r->error &&
            decodeStatusEx(r->data, r->len, st) == Status::OK) {
            arming_flags_.store(st.disable_flags);
            arming_rx_ms_.store(now);
            arming_count_.store(st.flag_count);   // last: readFeedback checks it first
        }
        return;
    }
    bool valid = false;
    switch (static_cast<CrsfCodec::FrameType>(type)) {
        case CrsfCodec::FrameType::BATTERY: {
            CrsfCodec::Battery b{};
            if (CrsfCodec::decodeBattery(p, len, b) != Status::OK) break;
            rx_fb_.vbat_valid = true;
            rx_fb_.vbat_mv = b.vbat_mv;
            rx_fb_.vbat_fast_mv = b.vbat_mv;      // the FC already filters its reading
            ++rx_fb_.vbat_sample_count;
            rx_fb_.current_ca = b.current_ca;
            rx_fb_.mah_used = static_cast<uint16_t>(b.mah_used > 0xFFFF ? 0xFFFF : b.mah_used);
            if (b.current_ca > 0) rx_fb_.current_valid = true;   // latches
            valid = true;
            break;
        }
        case CrsfCodec::FrameType::ATTITUDE: {
            CrsfCodec::Attitude a{};
            if (CrsfCodec::decodeAttitude(p, len, a) != Status::OK) break;
            float roll = a.roll_rad, pitch = a.pitch_rad, yaw = a.yaw_rad;
            applyAttSigns(static_cast<uint8_t>(params_.value(ParamId::FC_ATT_SIGNS)), roll, pitch, yaw);
            if (rezero_yaw_.exchange(false)) yaw_zero_rad_ = yaw;   // yaw relative to its value at calibration
            rx_fb_.attitude_valid = true;
            rx_fb_.roll_rad = roll;
            rx_fb_.pitch_rad = pitch;
            rx_fb_.yaw_rad = wrapPi(yaw - yaw_zero_rad_);
            ++rx_fb_.attitude_sample_count;
            valid = true;
            break;
        }
        case CrsfCodec::FrameType::FLIGHT_MODE: {
            CrsfCodec::FlightMode m{};
            if (CrsfCodec::decodeFlightMode(p, len, m) != Status::OK) break;
            rx_fb_.fc_armed = !m.disarmed_star;
            fc_armed_pub_.store(!m.disarmed_star);
            rx_fb_.fc_mode_code = m.mode_code;
            last_mode_star_ = m.disarmed_star;
            have_mode_ = true;
            if (m.disarmed_star) quarantine_.store(false);   // the FC is disarmed: the quarantine ends
            valid = true;
            break;
        }
        case CrsfCodec::FrameType::BARO_ALTITUDE: {
            int32_t alt = 0;
            if (CrsfCodec::decodeBaroAltitude(p, len, alt) != Status::OK) break;
            if (rezero_alt_.exchange(false) || !rx_fb_.alt_valid) alt_zero_cm_ = alt;
            const int32_t rel = alt - alt_zero_cm_;
            rx_fb_.alt_cm = static_cast<int16_t>(rel > 32767 ? 32767 : (rel < -32767 ? -32767 : rel));
            rx_fb_.alt_valid = true;                          // latches
            ++rx_fb_.alt_sample_count;
            valid = true;
            break;
        }
        default:
            break;                                            // counted and ignored
    }
    if (!valid) return;
    frame_ms_[frame_head_] = now;
    frame_head_ = static_cast<uint8_t>((frame_head_ + 1) % kCalFrames);
    if (frame_count_ < kCalFrames) ++frame_count_;
    frames_total_.fetch_add(1);
    last_frame_ms_.store(now);
    rx_fb_.t_ms = now;
    rx_fb_.healthy = true;
    xQueueOverwrite(feedback_mailbox_, &rx_fb_);
}

void SplitFcSerialOutput::rxTaskLoop() {
    uint8_t buf[128];
    for (;;) {
        uart_event_t ev{};
        if (xQueueReceive(uart_events_, &ev, pdMS_TO_TICKS(100)) == pdTRUE) {
            if (ev.type == UART_FIFO_OVF || ev.type == UART_BUFFER_FULL) {
                uart_flush_input(port(cfg_.uart_num));
                xQueueReset(uart_events_);
                parser_.reset();
            } else if (ev.type == UART_DATA) {
                size_t left = ev.size;
                while (left > 0) {
                    const int n = uart_read_bytes(port(cfg_.uart_num), buf, left < sizeof buf ? left : sizeof buf, 0);
                    if (n <= 0) break;
                    left -= static_cast<size_t>(n);
                    const uint32_t now = clock_.nowMs();
                    for (int i = 0; i < n; ++i) {
                        uint8_t type = 0, plen = 0;
                        const uint8_t* payload = nullptr;
                        if (parser_.feed(buf[i], type, payload, plen)) handleFrame(type, payload, plen, now);
                    }
                }
            }
        }
        evaluateCalibration(clock_.nowMs());
    }
}

}  // namespace tg
#endif
