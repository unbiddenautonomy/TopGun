#include "tg_build.h"
#if defined(TARGET_SINGLE_ESP32)
#include "single_esp32_flight_control.h"
#include <cmath>
#include <cstring>
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "param_views.h"

namespace tg {

namespace {
constexpr uint32_t kImuWaitMs = 5;              // no data-ready edge for 5 ms: IMU_FAULT
constexpr float    kDtMin = 0.0005f, kDtMax = 0.005f;
constexpr uint8_t  kImuErrorsForFault = 3;
constexpr uint8_t  kSameSamplesForFault = 20;
constexpr uint8_t  kMotorErrorsForFault = 3;
constexpr uint32_t kCmdHoldMs = 100;            // older: roll, pitch, and yaw rate 0
constexpr uint32_t kCmdStopMs = 1000;           // older: STOP
constexpr uint32_t kOverrunUs = 800;
constexpr uint32_t kFeedbackStaleMs = 50;
constexpr uint32_t kInitSamples = 100;          // initial attitude from the first 100 accelerometer samples
constexpr uint32_t kFastGainMs = 2000;
constexpr uint32_t kFlashQuietMs = 100;
constexpr uint32_t kWdtPeriodMs = 5;
constexpr uint8_t  kCalCancel = 0xFF;
constexpr uint16_t kToolTestSteps = 2000;       // motor_test: value 158 for 2000 ms
constexpr uint16_t kToolDirCmdSteps = 10;       // motor_dir: 10 frames of 20 or 21, then 10 of 12, 1 ms apart
constexpr uint16_t kToolDirWaitSteps = 50;      // then 50 ms of value 0
constexpr float    kRadToCdeg = 18000.0f / 3.14159265358979323846f;

Vec3 sub(const Vec3& a, const Vec3& b) { return Vec3{a.x - b.x, a.y - b.y, a.z - b.z}; }
uint16_t sat16(int64_t v) { return static_cast<uint16_t>(v < 0 ? 0 : (v > 65535 ? 65535 : v)); }
uint32_t packCal(CalKind k, CalStatus s, uint8_t d) {
    return static_cast<uint32_t>(static_cast<uint8_t>(k)) | (static_cast<uint32_t>(static_cast<uint8_t>(s)) << 8) |
           (static_cast<uint32_t>(d) << 16);
}
}  // namespace

SingleEsp32FlightControl::SingleEsp32FlightControl(Icm42688& imu, IMotorOutput& motors, VbatAdc& vbat, const ParamStore& params,
                                                   const IClock& clock, const std::atomic<bool>& estop_latch,
                                                   const std::atomic<bool>& flash_busy, std::atomic<uint32_t>& ctrl_alive,
                                                   QueueHandle_t& out_mailbox, QueueHandle_t& feedback_mailbox)
    : imu_(imu), motors_(motors), vbat_(vbat), params_(params), clock_(clock), estop_latch_(estop_latch),
      flash_busy_(flash_busy), ctrl_alive_(ctrl_alive), out_mailbox_(out_mailbox), feedback_mailbox_(feedback_mailbox) {
    cal_word_.store(packCal(CalKind::NONE, CalStatus::IDLE, 0));
}

Status SingleEsp32FlightControl::begin() {
    align_code_ = static_cast<uint8_t>(params_.value(ParamId::IMU_ALIGN));   // a boot parameter
    align_ = imuAlignMatrix(align_code_);
    loadParams(true);
    param_generation_ = params_.generation();
    Status result = Status::OK;
    if (imu_.begin() != Status::OK) { setFault(fault::IMU_FAULT); result = Status::ERR_IO; }
    if (motors_.begin() != Status::OK) { setFault(fault::MOTOR_OUT_FAULT); result = Status::ERR_IO; }
    // A battery ADC failure leaves vbat_valid false, which blocks arming through VBAT_TOO_LOW.
    vbat_ok_ = vbat_.begin() == Status::OK;
    return result;
}

void SingleEsp32FlightControl::write(const OutputCommand& cmd) {
    last_written_gate_ = cmd.gate;
    xQueueOverwrite(out_mailbox_, &cmd);
}

void SingleEsp32FlightControl::forceStop() {
    kill_ms_.store(clock_.nowMs());
    kill_request_.store(true);
}

bool SingleEsp32FlightControl::readFeedback(VehicleFeedback& out) {
    const bool have = xQueuePeek(feedback_mailbox_, &out, 0) == pdTRUE;
    if (!have) out = VehicleFeedback{};
    out.fault_bits = fault_bits_.load();
    out.ctrl_wdt_tripped = wdt_tripped_.load();
    const uint32_t now = clock_.nowMs();
    out.healthy = have && static_cast<uint32_t>(now - out.t_ms) <= kFeedbackStaleMs && out.fault_bits == 0 &&
                  !out.ctrl_wdt_tripped;
    const uint32_t w = cal_word_.load();
    out.cal_kind = static_cast<CalKind>(w & 0xFF);
    out.cal_status = static_cast<CalStatus>((w >> 8) & 0xFF);
    out.cal_fail_detail = static_cast<uint8_t>((w >> 16) & 0xFF);
    return have;
}

Status SingleEsp32FlightControl::startCalibration(CalKind kind) {
    if (kind == CalKind::NONE) {
        cal_request_.store(kCalCancel);
        publishCal(CalKind::NONE, CalStatus::IDLE, 0);
        return Status::OK;
    }
    if (last_written_gate_ != MotorGate::STOP) return Status::ERR_STATE;
    publishCal(kind, CalStatus::RUNNING, 0);   // so no stale result of an earlier calibration is read
    cal_request_.store(static_cast<uint8_t>(1 + static_cast<uint8_t>(kind)));
    return Status::OK;
}

bool SingleEsp32FlightControl::takeLevelTrim(int32_t& roll_cdeg, int32_t& pitch_cdeg) {
    if (!trim_ready_.exchange(false)) return false;
    roll_cdeg = trim_roll_cdeg_.load();
    pitch_cdeg = trim_pitch_cdeg_.load();
    return true;
}

TargetType SingleEsp32FlightControl::target() const { return TargetType::SINGLE_ESP32; }

Status SingleEsp32FlightControl::consoleMotorTest(uint8_t motor) {
    if (motor < 1 || motor > 4) return Status::ERR_ARG;
    if (tool_active_.load() || console_request_.load() != 0) return Status::ERR_BUSY;
    console_request_.store((static_cast<uint32_t>(Tool::TEST) << 8) | static_cast<uint32_t>(motor - 1));
    return Status::OK;
}

Status SingleEsp32FlightControl::consoleMotorDirection(uint8_t motor, bool reversed) {
    if (motor < 1 || motor > 4) return Status::ERR_ARG;
    if (tool_active_.load() || console_request_.load() != 0) return Status::ERR_BUSY;
    const Tool t = reversed ? Tool::DIR_REVERSED : Tool::DIR_NORMAL;
    console_request_.store((static_cast<uint32_t>(t) << 8) | static_cast<uint32_t>(motor - 1));
    return Status::OK;
}

void SingleEsp32FlightControl::setFault(uint16_t bit) { fault_bits_.fetch_or(bit); }   // latched until reboot

void SingleEsp32FlightControl::publishCal(CalKind kind, CalStatus status, uint8_t detail) {
    cal_word_.store(packCal(kind, status, detail));
}

void SingleEsp32FlightControl::loadParams(bool rebuild_matrix) {
    law_.configure(controlLawConfigFrom(params_));
    scale_ppm_ = params_.value(ParamId::VBAT_ADC_SCALE_PPM);
    offset_mv_ = params_.value(ParamId::VBAT_ADC_OFFSET_MV);
    const float tr = static_cast<float>(params_.value(ParamId::LEVEL_TRIM_ROLL)) * kCdegToRad;
    const float tp = static_cast<float>(params_.value(ParamId::LEVEL_TRIM_PITCH)) * kCdegToRad;
    if (rebuild_matrix) {
        trim_roll_rad_ = tr;
        trim_pitch_rad_ = tp;
        m_ = imuBodyMatrix(align_code_, tr, tp);
        matrix_pending_ = false;
    } else {
        matrix_pending_ = tr != trim_roll_rad_ || tp != trim_pitch_rad_;   // rebuilt once the gate is STOP
    }
}

void SingleEsp32FlightControl::calibrationStep(const Vec3& g, const Vec3& a) {
    CalWindowResult r{};
    const CalKind kind = cal_.kind();
    if (!cal_.step(g, a, r)) {
        if (cal_.running()) publishCal(kind, CalStatus::RUNNING, cal_.failDetail());
        return;
    }
    if (kind == CalKind::ACCEL_LEVEL) {
        trim_roll_rad_ = r.trim_roll_rad;
        trim_pitch_rad_ = r.trim_pitch_rad;
        m_ = imuBodyMatrix(align_code_, trim_roll_rad_, trim_pitch_rad_);
        trim_roll_cdeg_.store(static_cast<int32_t>(std::lround(r.trim_roll_rad * kRadToCdeg)));
        trim_pitch_cdeg_.store(static_cast<int32_t>(std::lround(r.trim_pitch_rad * kRadToCdeg)));
        trim_ready_.store(true);          // tg_state writes parameters 39 and 40
    }
    // Gyro bias is the window mean, rotated by the level trim into the body frame. Then the estimator restarts.
    const Mat3 t = mat3Mul(rotY(trim_pitch_rad_), rotX(trim_roll_rad_));
    gyro_bias_ = mat3Apply(t, r.gyro_mean_rad_s);
    law_.resetAttitude(mat3Apply(t, r.accel_mean_g));
    attitude_ready_ = true;
    fast_gain_until_ms_ = clock_.nowMs() + kFastGainMs;
    publishCal(kind, CalStatus::PASS, 0);
}

void SingleEsp32FlightControl::handleRequests() {
    const uint8_t req = cal_request_.exchange(0);
    if (req == kCalCancel) cal_.cancel();
    else if (req != 0) cal_.start(static_cast<CalKind>(req - 1));

    const uint32_t creq = console_request_.exchange(0);
    if (creq != 0 && tool_ == Tool::NONE) {
        tool_ = static_cast<Tool>((creq >> 8) & 0xFF);
        tool_motor_ = static_cast<uint8_t>(creq & 0x03);
        tool_step_ = 0;
        tool_active_.store(true);
    }
}

bool SingleEsp32FlightControl::runTool(MotorGate commanded, uint16_t out[4]) {
    if (tool_ == Tool::NONE) return false;
    const bool allowed = commanded == MotorGate::STOP && !estop_latch_.load() && !kill_request_.load() &&
                         !wdt_tripped_.load() && fault_bits_.load() == 0;
    if (!allowed) {                       // any arming, stop request, or fault ends the tool at once
        tool_ = Tool::NONE;
        tool_active_.store(false);
        return false;
    }
    bool sent_command = false;
    for (int i = 0; i < 4; ++i) out[i] = dshot_cmd::MOTOR_STOP;
    if (tool_ == Tool::TEST) {
        out[tool_motor_] = kDshotIdle;
        if (++tool_step_ >= kToolTestSteps) tool_ = Tool::NONE;
    } else {
        if (tool_step_ < kToolDirCmdSteps) {
            const uint16_t cmd = tool_ == Tool::DIR_REVERSED ? dshot_cmd::SPIN_DIRECTION_REVERSED : dshot_cmd::SPIN_DIRECTION_NORMAL;
            motors_.sendCommand(tool_motor_, cmd, 1);
            sent_command = true;
        } else if (tool_step_ < 2u * kToolDirCmdSteps) {
            motors_.sendCommand(tool_motor_, dshot_cmd::SAVE_SETTINGS, 1);
            sent_command = true;
        }
        if (++tool_step_ >= 2u * kToolDirCmdSteps + kToolDirWaitSteps) tool_ = Tool::NONE;
    }
    if (tool_ == Tool::NONE) tool_active_.store(false);
    return sent_command;
}

void SingleEsp32FlightControl::ctrlTaskLoop() {
    esp_task_wdt_add(nullptr);
    // Installed from this task, so the data-ready interrupt is serviced on core 1.
    if (imu_.attachDataReady(xTaskGetCurrentTaskHandle()) != Status::OK) setFault(fault::IMU_FAULT);
    win_start_ms_ = clock_.nowMs();
    vbat_fast_lpf_.setCutoff(10.0f, 0.005f);
    std::memcpy(prev_raw_, imu_.lastRaw(), sizeof prev_raw_);

    for (;;) {
        esp_task_wdt_reset();
        // 1. Wait for data ready. Flash writes stall this task, so a timeout right after one is not an IMU fault.
        const bool notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(kImuWaitMs)) > 0;
        const int64_t t0 = esp_timer_get_time();
        const uint32_t now = clock_.nowMs();
        if (flash_busy_.load()) { last_flash_busy_ms_ = now; flash_seen_ = true; }
        const bool flash_recent = flash_seen_ && static_cast<uint32_t>(now - last_flash_busy_ms_) < kFlashQuietMs;
        if (!notified && !flash_recent) setFault(fault::IMU_FAULT);

        // 2. Step from the data-ready time stamps.
        float dt = 0.001f;
        if (notified) {
            const int64_t drdy = imu_.lastDataReadyUs();
            if (prev_drdy_us_ != 0) {
                const int64_t gap = drdy - prev_drdy_us_;
                if (sat16(gap) > win_max_gap_us_) win_max_gap_us_ = sat16(gap);
                dt = clampf(static_cast<float>(gap) * 1e-6f, kDtMin, kDtMax);
            }
            prev_drdy_us_ = drdy;
        }
        ctrl_alive_.fetch_add(1);
        ++iteration_;

        // 3. Read one sample. 3 bus errors, or 20 identical samples, in a row are an IMU fault.
        ImuSample s{};
        bool have_sample = false;
        if (notified) {
            if (imu_.read(s) == Status::OK) {
                imu_error_streak_ = 0;
                if (imu_.lastRawEquals(prev_raw_)) {
                    if (++same_sample_streak_ >= kSameSamplesForFault) setFault(fault::IMU_FAULT);
                } else {
                    same_sample_streak_ = 0;
                }
                std::memcpy(prev_raw_, imu_.lastRaw(), sizeof prev_raw_);
                have_sample = true;
            } else if (++imu_error_streak_ >= kImuErrorsForFault) {
                setFault(fault::IMU_FAULT);
            }
        }

        // 4 and 5. Body frame, peaks, calibration on the A-aligned sample, initial attitude.
        Vec3 gyro_b{0, 0, 0}, accel_b{0, 0, 0};
        handleRequests();
        if (have_sample) {
            gyro_b = sub(mat3Apply(m_, s.gyro_s_rad_s), gyro_bias_);
            accel_b = mat3Apply(m_, s.accel_s_g);
            const float an = vec3Norm(accel_b), gn = vec3Norm(gyro_b);
            if (an > fb_.accel_peak_g) fb_.accel_peak_g = an;
            if (gn > fb_.gyro_peak_rad_s) fb_.gyro_peak_rad_s = gn;
            if (cal_.running()) calibrationStep(mat3Apply(align_, s.gyro_s_rad_s), mat3Apply(align_, s.accel_s_g));
            if (!attitude_ready_ && init_samples_ < kInitSamples) {
                init_accel_sum_ = Vec3{init_accel_sum_.x + accel_b.x, init_accel_sum_.y + accel_b.y, init_accel_sum_.z + accel_b.z};
                if (++init_samples_ == kInitSamples) {
                    const float k = 1.0f / static_cast<float>(kInitSamples);
                    law_.resetAttitude(Vec3{init_accel_sum_.x * k, init_accel_sum_.y * k, init_accel_sum_.z * k});
                    attitude_ready_ = true;
                    fast_gain_until_ms_ = now + kFastGainMs;
                }
            }
        }

        // 7. Newest command. Older than 100 ms: level, keep thr. Older than 1000 ms: STOP.
        OutputCommand oc{};
        if (xQueuePeek(out_mailbox_, &oc, 0) == pdTRUE) { cmd_ = oc; have_cmd_ = true; }
        MotorGate commanded = MotorGate::STOP;
        AttitudeSetpoint sp{0.0f, 0.0f, 0.0f, 0.0f};
        if (have_cmd_) {
            const uint32_t age = now - cmd_.t_ms;
            commanded = cmd_.gate;
            sp = cmd_.sp;
            if (age > kCmdStopMs) commanded = MotorGate::STOP;
            else if (age > kCmdHoldMs) { sp.roll_rad = 0.0f; sp.pitch_rad = 0.0f; sp.yaw_rate_rad_s = 0.0f; }
        }
        // A kill request ends once a STOP command written after it has arrived.
        if (kill_request_.load() && have_cmd_ && cmd_.gate == MotorGate::STOP &&
            static_cast<int32_t>(cmd_.t_ms - kill_ms_.load()) >= 0)
            kill_request_.store(false);

        // 8. Effective gate.
        const bool forced_stop = estop_latch_.load() || kill_request_.load() || wdt_tripped_.load() ||
                                 fault_bits_.load() != 0 || !attitude_ready_;
        const MotorGate gate = forced_stop ? MotorGate::STOP : commanded;

        // 6 and 9. Estimator and control law, then DShot values per gate.
        uint16_t out[4] = {0, 0, 0, 0};
        float u_iter = 0.0f;
        if (have_sample && attitude_ready_) {
            law_.setMahonyGain(static_cast<int32_t>(now - fast_gain_until_ms_) < 0 ? kMahonyGainFast : kMahonyGain);
            ControlLawInput in{};
            in.gyro_b_rad_s = gyro_b;
            in.accel_b_g = accel_b;
            in.dt_s = dt;
            in.gate = gate;
            in.sp = sp;
            in.vbat_fast_v = fb_.vbat_valid ? static_cast<float>(fb_.vbat_fast_mv) * 0.001f : 0.0f;
            const ControlLawOutput o = law_.step(in);
            for (int i = 0; i < 4; ++i) out[i] = o.dshot[i];
            fb_.attitude_valid = true;
            fb_.roll_rad = o.roll_rad;
            fb_.pitch_rad = o.pitch_rad;
            fb_.yaw_rad = o.yaw_rad;
            ++fb_.attitude_sample_count;
            fb_.yaw_rate_valid = true;
            fb_.yaw_rate_rad_s = o.gyro_f.z;
            fb_.inertial_valid = true;
            a_up_lpf_.setCutoff(2.0f, dt);
            fb_.a_up_g = a_up_lpf_.apply(o.a_up_raw_g);
            if (gate == MotorGate::RUN) u_iter = (o.u[0] + o.u[1] + o.u[2] + o.u[3]) * 0.25f;
            else if (gate == MotorGate::IDLE) u_iter = 0.055f;
        } else if (gate != MotorGate::STOP) {
            for (int i = 0; i < 4; ++i) out[i] = last_out_[i];   // one missing sample: hold the previous values
        }
        const bool command_sent = runTool(commanded, out);

        // 10. Motor output. 3 errors in a row are MOTOR_OUT_FAULT.
        if (!command_sent) {
            if (motors_.writeDshot(out) != Status::OK) {
                if (++motor_error_streak_ >= kMotorErrorsForFault) setFault(fault::MOTOR_OUT_FAULT);
            } else {
                motor_error_streak_ = 0;
            }
        }
        for (int i = 0; i < 4; ++i) last_out_[i] = out[i];
        u_sum_ += u_iter - u_hist_[u_head_];
        u_hist_[u_head_] = u_iter;
        u_head_ = static_cast<uint8_t>((u_head_ + 1) % 100);

        // 11. Battery: every 5th iteration, 16-sample mean (V_meas) and 10 Hz low-pass (V_fast).
        if (vbat_ok_ && iteration_ % 5 == 0) {
            uint16_t pin_mv = 0;
            if (vbat_.sampleMv(pin_mv) == Status::OK) {
                const float mv = static_cast<float>(VbatAdc::packMv(pin_mv, scale_ppm_, offset_mv_));
                vbat_box_.push(mv);
                if (!vbat_seeded_) { vbat_fast_lpf_.reset(mv); vbat_seeded_ = true; }
                const float fast = vbat_fast_lpf_.apply(mv);
                fb_.vbat_valid = true;
                fb_.vbat_mv = static_cast<uint16_t>(std::lround(vbat_box_.mean()));
                fb_.vbat_fast_mv = static_cast<uint16_t>(std::lround(fast));
                ++fb_.vbat_sample_count;
            }
        }

        // 12. Feedback every 10th iteration.
        if (iteration_ % 10 == 0) {
            fb_.t_ms = now;
            fb_.u_mean = u_sum_ * 0.01f;
            fb_.fc_armed = gate != MotorGate::STOP;
            fb_.fc_mode_code = 0;
            fb_.current_valid = false;
            fb_.alt_valid = false;
            fb_.fault_bits = fault_bits_.load();
            fb_.ctrl_wdt_tripped = wdt_tripped_.load();
            fb_.loop_max_us = pub_max_us_;
            fb_.loop_overruns_1s = pub_overruns_;
            fb_.loop_max_gap_us = pub_max_gap_us_;
            fb_.healthy = fb_.fault_bits == 0;
            xQueueOverwrite(feedback_mailbox_, &fb_);
            fb_.accel_peak_g = 0.0f;
            fb_.gyro_peak_rad_s = 0.0f;
        }

        // 13. Parameters every 100th iteration. M is rebuilt only while the gate is STOP.
        if (iteration_ % 100 == 0) {
            const uint32_t gen = params_.generation();
            if (gen != param_generation_) {
                param_generation_ = gen;
                loadParams(gate == MotorGate::STOP);
            } else if (matrix_pending_ && gate == MotorGate::STOP) {
                loadParams(true);
            }
        }

        // 14. Iteration time. Above 800 us is an overrun. Published per 1000 ms window.
        const int64_t dur = esp_timer_get_time() - t0;
        if (dur > kOverrunUs && win_overruns_ < 0xFFFF) ++win_overruns_;
        if (sat16(dur) > win_max_us_) win_max_us_ = sat16(dur);
        if (static_cast<uint32_t>(now - win_start_ms_) >= 1000) {
            pub_overruns_ = win_overruns_;
            pub_max_us_ = win_max_us_;
            pub_max_gap_us_ = win_max_gap_us_;
            win_overruns_ = win_max_us_ = win_max_gap_us_ = 0;
            win_start_ms_ = now;
        }
    }
}

void SingleEsp32FlightControl::wdtTaskLoop() {
    TickType_t wake = xTaskGetTickCount();
    uint32_t seen = ctrl_alive_.load();
    uint32_t changed_ms = clock_.nowMs();
    uint32_t flash_ms = 0;
    bool flash_seen = false;
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(kWdtPeriodMs));
        const uint32_t now = clock_.nowMs();
        const uint32_t alive = ctrl_alive_.load();
        if (alive != seen) { seen = alive; changed_ms = now; }
        if (flash_busy_.load()) { flash_ms = now; flash_seen = true; }
        const bool flash_quiet = !flash_seen || static_cast<uint32_t>(now - flash_ms) >= kFlashQuietMs;
        if (!wdt_tripped_.load() && alive > 0 && static_cast<uint32_t>(now - changed_ms) >= T_CTRL_WDT_MS && flash_quiet) {
            motors_.killFromWatchdog();
            wdt_tripped_.store(true);     // latched until reboot
        }
    }
}

}  // namespace tg
#endif
