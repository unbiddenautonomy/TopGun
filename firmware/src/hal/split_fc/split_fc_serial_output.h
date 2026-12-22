#pragma once
#include "tg_build.h"
#if defined(TARGET_SPLIT_FC)
#include <atomic>
#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "crsf_codec.h"
#include "msp_codec.h"
#include "param_store.h"
#include "vehicle_output.h"

namespace tg {

// Mailbox handles are taken by reference: Orchestrator constructs this object before begin() creates the queues.
class SplitFcSerialOutput final : public IVehicleOutput {
public:
    struct Config {
        int      uart_num;            // UART_NUM_1
        int      tx_gpio, rx_gpio;    // TG_PIN_FC_TX, TG_PIN_FC_RX
        uint32_t baud;                // 420000. 8 data bits, no parity, 1 stop bit, no flow control, not inverted.
    };
    SplitFcSerialOutput(const Config& cfg, const IClock& clock, const ParamStore& params,
                        const std::atomic<bool>& estop_latch, QueueHandle_t& feedback_mailbox);

    Status     begin() override;
    void       write(const OutputCommand& cmd) override;
    void       forceStop() override;
    bool       readFeedback(VehicleFeedback& out) override;
    Status     startCalibration(CalKind kind) override;
    bool       takeLevelTrim(int32_t& roll_cdeg, int32_t& pitch_cdeg) override;   // always false
    TargetType target() const override;                                           // SPLIT_FC

    void rxTaskLoop();                // body of tg_fc_rx. Never returns.
private:
    void buildChannels(const OutputCommand& cmd, MotorGate gate, uint16_t ch_us[16]) const;   // tables of 3.3.4 and 4.5
    bool sendFrame(const uint16_t ch_us[16]);                // false when the TX ring had no room
    void maybeRequestFcStatus(uint32_t now_ms);              // I-22: MSP_STATUS_EX every 500 ms while the FC is disarmed
    void handleFrame(uint8_t type, const uint8_t* payload, uint8_t len, uint32_t now_ms);
    void evaluateCalibration(uint32_t now_ms);
    Config cfg_; const IClock& clock_; const ParamStore& params_; const std::atomic<bool>& estop_latch_;
    QueueHandle_t& feedback_mailbox_; QueueHandle_t uart_events_ = nullptr;
    // tg_fc_rx only
    CrsfCodec parser_; VehicleFeedback rx_fb_{}; float yaw_zero_rad_ = 0.0f; int32_t alt_zero_cm_ = 0; uint32_t frame_ms_[10] = {};
    uint8_t frame_head_ = 0, frame_count_ = 0; bool last_mode_star_ = false; bool have_mode_ = false;
    MspResponseAssembler msp_rx_;
    // shared, lock-free
    std::atomic<bool> quarantine_{false}, rezero_alt_{false}, rezero_yaw_{true}; std::atomic<uint32_t> frames_total_{0};
    std::atomic<uint8_t> cal_kind_{static_cast<uint8_t>(CalKind::NONE)}, cal_status_{static_cast<uint8_t>(CalStatus::IDLE)},
        cal_fail_detail_{0};
    std::atomic<uint32_t> cal_start_ms_{0}, last_frame_ms_{0};
    std::atomic<uint16_t> late_count_pub_{0}, late_max_pub_{0};
    std::atomic<bool> fc_armed_pub_{false};
    std::atomic<uint32_t> arming_flags_{0}, arming_rx_ms_{0}; std::atomic<uint8_t> arming_count_{0};
    // tg_state only
    uint32_t begin_ms_ = 0; int64_t last_write_us_ = 0; float last_thr_ = 0.0f; MotorGate last_gate_ = MotorGate::STOP;
    uint16_t late_count_1s_ = 0, late_max_us_ = 0; uint32_t late_window_ms_ = 0; uint8_t tx_fail_streak_ = 0;
    uint32_t msp_next_ms_ = 0; uint8_t msp_seq_ = 0;
    std::atomic<bool> motor_out_fault_{false};
};

}  // namespace tg
#endif
