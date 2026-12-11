#pragma once
#include "tg_build.h"
#if defined(TARGET_SINGLE_ESP32)
#include <atomic>
#include <cstdint>
#include "control_law.h"
#include "filters.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "icm42688.h"
#include "imu_math.h"
#include "motor_output.h"
#include "param_store.h"
#include "vbat_adc.h"
#include "vehicle_output.h"

namespace tg {

// Owns tg_ctrl and tg_wdt. The math of steps 4 to 9 lives in core/control_law (ControlLaw), which the host SITL test
// runs too. Mailbox handles are taken by reference: Orchestrator constructs this object before begin() creates the queues.
class SingleEsp32FlightControl final : public IVehicleOutput {
public:
    SingleEsp32FlightControl(Icm42688& imu, IMotorOutput& motors, VbatAdc& vbat, const ParamStore& params, const IClock& clock,
                             const std::atomic<bool>& estop_latch, const std::atomic<bool>& flash_busy,
                             std::atomic<uint32_t>& ctrl_alive, QueueHandle_t& out_mailbox, QueueHandle_t& feedback_mailbox);

    Status     begin() override;                         // IImu::begin(), IMotorOutput::begin(), VbatAdc::begin()
    void       write(const OutputCommand& cmd) override; // xQueueOverwrite(out_mailbox)
    void       forceStop() override;                     // sets kill_request_. The next tg_ctrl iteration sends value 0.
    bool       readFeedback(VehicleFeedback& out) override;
    Status     startCalibration(CalKind kind) override;  // posts the request to tg_ctrl. ERR_STATE unless the gate is STOP.
    bool       takeLevelTrim(int32_t& roll_cdeg, int32_t& pitch_cdeg) override;
    TargetType target() const override;                  // SINGLE_ESP32

    void   ctrlTaskLoop();                               // body of tg_ctrl. Never returns.
    void   wdtTaskLoop();                                // body of tg_wdt. Never returns.
    Status consoleMotorTest(uint8_t motor);              // motor 1..4. Posts a request that tg_ctrl runs while the gate is STOP.
    Status consoleMotorDirection(uint8_t motor, bool reversed);
private:
    enum class Tool : uint8_t { NONE = 0, TEST = 1, DIR_NORMAL = 2, DIR_REVERSED = 3 };
    void loadParams(bool rebuild_matrix);                // gains, filter cut-offs, and the matrix M of 4.2
    void calibrationStep(const Vec3& gyro_align_rad_s, const Vec3& accel_align_g);   // rules of 3.3.3
    void setFault(uint16_t bit);
    void publishCal(CalKind kind, CalStatus status, uint8_t detail);
    void handleRequests();
    bool runTool(MotorGate commanded, uint16_t out[4]);  // true when a DShot command frame replaced this iteration's write
    Icm42688& imu_; IMotorOutput& motors_; VbatAdc& vbat_; const ParamStore& params_; const IClock& clock_;
    const std::atomic<bool>& estop_latch_; const std::atomic<bool>& flash_busy_; std::atomic<uint32_t>& ctrl_alive_;
    QueueHandle_t& out_mailbox_; QueueHandle_t& feedback_mailbox_;
    // tg_ctrl only
    ControlLaw law_; StillnessCalibrator cal_; Pt1 a_up_lpf_, vbat_fast_lpf_;
    Boxcar<16> vbat_box_; Mat3 m_{}, align_{}; Vec3 gyro_bias_{0, 0, 0}; OutputCommand cmd_{}; bool have_cmd_ = false;
    VehicleFeedback fb_{};
    uint32_t iteration_ = 0, param_generation_ = 0; float u_hist_[100] = {}; uint8_t u_head_ = 0; float u_sum_ = 0.0f;
    uint8_t imu_error_streak_ = 0, same_sample_streak_ = 0, motor_error_streak_ = 0; uint8_t prev_raw_[12] = {};
    int64_t prev_drdy_us_ = 0; uint8_t align_code_ = 0; bool matrix_pending_ = false; float trim_roll_rad_ = 0, trim_pitch_rad_ = 0;
    uint32_t init_samples_ = 0; Vec3 init_accel_sum_{0, 0, 0}; bool attitude_ready_ = false; uint32_t fast_gain_until_ms_ = 0;
    int32_t scale_ppm_ = 1000000, offset_mv_ = 0; bool vbat_ok_ = false, vbat_seeded_ = false;
    uint32_t win_start_ms_ = 0, last_flash_busy_ms_ = 0; bool flash_seen_ = false;
    uint16_t win_overruns_ = 0, win_max_us_ = 0, win_max_gap_us_ = 0, pub_overruns_ = 0, pub_max_us_ = 0, pub_max_gap_us_ = 0;
    uint16_t last_out_[4] = {0, 0, 0, 0};
    Tool tool_ = Tool::NONE; uint8_t tool_motor_ = 0; uint32_t tool_step_ = 0;
    // shared, lock-free
    std::atomic<bool> kill_request_{false}, wdt_tripped_{false}, trim_ready_{false}, tool_active_{false};
    std::atomic<uint8_t> cal_request_{0}; std::atomic<uint32_t> console_request_{0}, kill_ms_{0};
    std::atomic<int32_t> trim_roll_cdeg_{0}, trim_pitch_cdeg_{0}; std::atomic<uint16_t> fault_bits_{0};
    std::atomic<uint32_t> cal_word_{0};                  // kind | status << 8 | detail << 16
    // tg_state only
    MotorGate last_written_gate_ = MotorGate::STOP;
};

}  // namespace tg
#endif
