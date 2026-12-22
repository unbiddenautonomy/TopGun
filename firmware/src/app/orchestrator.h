#pragma once
// Owns every object, creates every task, and holds the task bodies (blueprint 5.8).
#include "tg_build.h"
#include <atomic>
#include "battery_monitor.h"
#include "command_router.h"
#include "command_shaper.h"
#include "degrade_manager.h"
#include "flight_state_machine.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hover_estimator.h"
#include "param_store.h"
#include "session_manager.h"
#include "setpoint_mux.h"
#include "shared_state.h"
#include "tg_config.h"
#include "hal/common/bench_web_server.h"
#include "hal/common/camera_streamer.h"
#include "hal/common/clock_esp.h"
#include "hal/common/crsf_controller_input.h"
#include "hal/common/nvs_param_backend.h"
#include "hal/common/sd_recorder.h"
#include "hal/common/system_monitor.h"
#include "hal/common/udp_endpoint.h"
#include "hal/common/usb_console.h"
#include "hal/common/wifi_link_manager.h"
#if defined(TARGET_SPLIT_FC)
#include "hal/split_fc/split_fc_serial_output.h"
#include "hal/split_fc/tof_vl53l1x.h"
#else
#include "hal/single_esp32/icm42688.h"
#include "hal/single_esp32/single_esp32_dshot_output.h"
#include "hal/single_esp32/single_esp32_flight_control.h"
#include "hal/single_esp32/vbat_adc.h"
#endif

namespace tg {

class Orchestrator final : public IServiceCommands {
public:
    static Orchestrator& instance();
    void begin();                                   // once, from app_main(). Returns after every task exists.

    // IServiceCommands. Called from tg_state. The mutex is taken with a 0-tick wait; a busy mutex gives ERR_BUSY.
    CommandResult setVideoProfile(uint8_t profile, uint8_t fps_cap, int32_t& value_out) override;
    CommandResult sdRecord(bool start, int32_t& value_out) override;
    CommandResult requestSaveParams() override;
    bool          paramSupported(uint8_t id, int32_t value) const override;   // CAM_ZOOM 2 needs a camera window (I-25)
private:
    Orchestrator();
    TaskHandle_t spawn(const cfg::TaskDef& def, TaskFunction_t fn);   // xTaskCreatePinnedToCore, then SystemMonitor::registerTask()
    static void netRxTask(void* self);
    static void telemTask(void* self);
    static void videoTask(void* self);              // CameraStreamer::taskLoop()
    static void monitorTask(void* self);
    static void stateTask(void* self);
#if defined(TARGET_SPLIT_FC)
    static void fcRxTask(void* self);               // SplitFcSerialOutput::rxTaskLoop()
#endif
#if defined(TARGET_SINGLE_ESP32)
    static void ctrlTask(void* self);               // SingleEsp32FlightControl::ctrlTaskLoop()
    static void wdtTask(void* self);                // SingleEsp32FlightControl::wdtTaskLoop()
#endif
#if TG_FEATURE_PHYS_CTRL
    static void physTask(void* self);               // CrsfControllerInput::taskLoop()
#endif
#if TG_FEATURE_SD
    static void sdTask(void* self);                 // SdRecorder::taskLoop()
#endif
#if TG_FEATURE_TOF
    static void tofTask(void* self);                // TofVl53l1x::taskLoop()
    StandoffLevel updateStandoff(uint32_t now_ms);  // tg_state step 9b (I-9)
#endif
#if TG_FEATURE_WEB
    static void webTask(void* self);                // web::BenchGate, then BenchWebServer::setAllowed() (I-27)
    static BenchWebServer::Hooks webHooks(Orchestrator* self);
    static bool hookWebStatus(void* ctx, web::StatusView& out);
    static int32_t hookWebParamValue(void* ctx, uint8_t id);
    static CommandResult hookWebParamSet(void* ctx, uint8_t id, int32_t value, int32_t& current_out);
    static CommandResult hookWebParamSave(void* ctx);
#endif
    void netRxIteration();
    void stateTick(uint32_t now_ms);
    void telemIteration(uint32_t now_ms);
    void monitorIteration(uint32_t now_ms);
    void pushAck(const CommandAck& ack);            // ack_queue, no wait. A full queue drops the ack and counts it.
    void pushEvent(const EventRecord& e);           // ack_queue, no wait. A full queue falls back to EventLog::post().

    // Helpers
    void createPrimitives();                        // begin() step 2
    void rebuildConfigs();                          // tg_state step 4, and once in begin()
    Status onCore1(Status (*fn)(void*), void* arg); // runs fn in a short-lived task on core 1, so its interrupts land there
    bool sendControl(const SessionInfo& s, const uint8_t* buf, size_t len);
    void sendEventNow(const SessionInfo& s, const EventRecord& e, uint32_t now_ms);
    static EventRecord makeEvent(uint16_t code, uint8_t severity, int32_t a0, int32_t a1, int32_t a2, uint32_t t_ms);
    static UsbConsole::Hooks consoleHooks(Orchestrator* self);
    static void hookPrintStats(void* ctx);
    static CommandResult hookParamGet(void* ctx, uint8_t id, int32_t& value_out);
    static CommandResult hookParamSet(void* ctx, uint8_t id, int32_t value);
    static CommandResult hookParamSave(void* ctx);
    static Status hookMotorTest(void* ctx, uint8_t motor);
    static Status hookMotorDir(void* ctx, uint8_t motor, bool reversed);
    static void hookDumpEvents(void* ctx);
    static CommandResult hookReboot(void* ctx);

    SharedState shared_; ClockEsp clock_; NvsParamBackend nvs_; ParamStore params_;
    WifiLinkManager wifi_; UdpEndpoint control_socket_, video_socket_; SessionManager session_;
    CameraStreamer camera_; SystemMonitor sysmon_; DegradeManager degrade_; UsbConsole console_;
#if TG_FEATURE_PHYS_CTRL
    CrsfControllerInput phys_;
#else
    NullControllerInput phys_;
#endif
    SetpointMux mux_; CommandShaper shaper_; HoverEstimator hover_; BatteryMonitor battery_;
    FlightStateMachine fsm_; CommandRouter router_; CommandDeduper deduper_;
#if defined(TARGET_SPLIT_FC)
    SplitFcSerialOutput vehicle_;
#else
    Icm42688 imu_; SingleEsp32DshotOutput motors_; VbatAdc vbat_; SingleEsp32FlightControl vehicle_;
#endif
#if TG_FEATURE_SD
    SdRecorder sd_;
#endif
#if TG_FEATURE_TOF
    TofVl53l1x tof_;
    // tg_state only
    ForwardStandoff standoff_; uint32_t tof_seq_seen_ = 0, tof_begin_ms_ = 0;
    StandoffLevel standoff_reported_ = StandoffLevel::CLEAR; bool standoff_resend_ = false;
#endif
#if TG_FEATURE_WEB
    BenchWebServer web_;
#endif
    // tg_state only
    RxCommand pending_[4]{}; uint8_t pending_count_ = 0; ShaperOutput last_shaper_{}; uint32_t param_generation_ = 0;
    uint32_t reboot_at_ms_ = 0; uint16_t save_cmd_seq_ = 0; uint16_t session_id_seen_ = 0; uint16_t late_ticks_1s_ = 0;
    bool zoom_push_pending_ = false;                  // CAM_ZOOM changed and VideoControl has not taken it yet
    FsmOutputs last_out_{};
    // one counter per message type, each used by one task
    uint16_t seq_hello_ack_ = 0;                    // tg_net_rx
    uint16_t seq_telemetry_ = 0, seq_status_ = 0, seq_ack_ = 0, seq_event_ = 0;   // tg_telem
    // tg_telem only
    uint32_t next_telem_ms_ = 0, last_status_ms_ = 0; EventRateLimiter event_rate_;
    // tg_monitor only
    uint16_t last_fault_bits_ = 0; uint32_t last_overrun_event_ms_ = 0; int32_t last_tx_power_ = 0;
    // begin(), then read-only
    bool nvs_fault_ = false, cam_ok_ = false;
    std::atomic<uint32_t> acks_dropped_{0};
    // For the bench page (I-27). saved_generation_: params_.generation() at the last boot or good save.
    std::atomic<uint32_t> saved_generation_{0}, saves_done_{0}; std::atomic<bool> last_save_ok_{true};
    std::atomic<uint16_t> prearm_mask_{0};          // tg_state, for ERR_BUSY acks sent by tg_net_rx
};

}  // namespace tg
