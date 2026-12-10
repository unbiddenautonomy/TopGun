#pragma once
// Steps 4 to 9 of one tg_ctrl iteration (blueprint 5.6), shared by SingleEsp32FlightControl and the host SITL test,
// so the closed-loop simulation runs the same code as the drone: gyro low-pass, Mahony, angle loop, rate PIDs,
// voltage compensation k_v, mixer, and DShot values per motor gate.
#include "attitude_controller.h"
#include "dshot_frame.h"
#include "filters.h"
#include "mahony_filter.h"
#include "quad_x_mixer.h"
#include "rate_pid.h"
#include "tg_types.h"

namespace tg {

struct ControlLawConfig {
    PidGains roll, pitch, yaw;          // parameters 23 to 31, converted
    float    angle_kp;                  // ANGLE_KP / 1000, 1/s
    float    gyro_lpf_hz, dterm_lpf_hz; // parameters 33 and 34
    float    u_max;                     // THR_CEIL / 10000
};

struct ControlLawInput {
    Vec3      gyro_b_rad_s;             // body frame, bias removed
    Vec3      accel_b_g;                // body frame
    float     dt_s;                     // 0.0005 .. 0.005
    MotorGate gate;                     // effective gate: the caller already applied estop, kill, watchdog, and faults
    AttitudeSetpoint sp;
    float     vbat_fast_v;              // V_fast, for k_v
};

struct ControlLawOutput {
    uint16_t dshot[4];                  // values 0, 158, or 48 + round(u * 1999)
    float    u[4];                      // mixer output, 0 when not RUN
    bool     saturated;
    float    roll_rad, pitch_rad, yaw_rad;
    Vec3     gyro_f;
    float    a_up_raw_g;                // before the 2 Hz low-pass
    float    k_v;
};

constexpr float kVNominal = 7.6f;
float voltageCompensation(float vbat_fast_v);   // clamp(7.6 / V_fast, 0.85, 1.25)

ControlLawConfig controlLawDefaults();         // the starting values of 4.4

class ControlLaw {
public:
    void configure(const ControlLawConfig& cfg);
    void resetAttitude(const Vec3& accel_mean_g);
    void setMahonyGain(float k_m);
    ControlLawOutput step(const ControlLawInput& in);
    const MahonyFilter& mahony() const { return mahony_; }
    float integrator(int axis) const { return pid_[axis].integrator(); }
private:
    ControlLawConfig cfg_{};
    MahonyFilter mahony_; AttitudeController angle_; RatePid pid_[3]; Pt1 gyro_lpf_[3];
    bool saturated_prev_ = false;
};

}  // namespace tg
