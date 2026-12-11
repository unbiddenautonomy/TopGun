#include "control_law.h"

namespace tg {

float voltageCompensation(float v) {
    if (!(v > 0.1f)) return 1.0f;
    return clampf(kVNominal / v, 0.85f, 1.25f);
}

ControlLawConfig controlLawDefaults() {
    ControlLawConfig c{};
    c.roll = PidGains{0.030f, 0.150f, 0.00030f};
    c.pitch = PidGains{0.030f, 0.150f, 0.00030f};
    c.yaw = PidGains{0.040f, 0.200f, 0.0f};
    c.angle_kp = 6.0f;
    c.gyro_lpf_hz = 100.0f;
    c.dterm_lpf_hz = 60.0f;
    c.u_max = 0.80f;
    return c;
}

void ControlLaw::configure(const ControlLawConfig& cfg) {
    cfg_ = cfg;
    angle_.setGain(cfg.angle_kp);
    pid_[0].configure(cfg.roll, kRatePidILimit, kRatePidOutLimitRp, cfg.dterm_lpf_hz);
    pid_[1].configure(cfg.pitch, kRatePidILimit, kRatePidOutLimitRp, cfg.dterm_lpf_hz);
    pid_[2].configure(cfg.yaw, kRatePidILimit, kRatePidOutLimitYaw, cfg.dterm_lpf_hz);
}

void ControlLaw::resetAttitude(const Vec3& a) { mahony_.reset(a); }
void ControlLaw::setMahonyGain(float k) { mahony_.setGain(k); }

ControlLawOutput ControlLaw::step(const ControlLawInput& in) {
    ControlLawOutput o{};
    const float dt = in.dt_s;
    const float g[3] = {in.gyro_b_rad_s.x, in.gyro_b_rad_s.y, in.gyro_b_rad_s.z};
    float gf[3];
    for (int i = 0; i < 3; ++i) {
        gyro_lpf_[i].setCutoff(cfg_.gyro_lpf_hz, dt);
        gf[i] = gyro_lpf_[i].apply(g[i]);
    }
    o.gyro_f = Vec3{gf[0], gf[1], gf[2]};
    mahony_.update(in.gyro_b_rad_s, in.accel_b_g, dt);
    mahony_.euler(o.roll_rad, o.pitch_rad, o.yaw_rad);
    o.a_up_raw_g = mahony_.aUp(in.accel_b_g);
    o.k_v = voltageCompensation(in.vbat_fast_v);

    if (in.gate == MotorGate::RUN) {
        AngleLoopInput al{};
        al.q = mahony_.q();
        al.roll_rad = o.roll_rad;
        al.pitch_rad = o.pitch_rad;
        al.yaw_rad = o.yaw_rad;
        al.roll_sp_rad = in.sp.roll_rad;
        al.pitch_sp_rad = in.sp.pitch_rad;
        al.yaw_rate_sp_rad_s = in.sp.yaw_rate_rad_s;
        const Vec3 w = angle_.rateSetpoint(al);
        const bool integrate = in.sp.thr >= kRatePidMinThr;
        const float ox = pid_[0].step(w.x, gf[0], dt, integrate, saturated_prev_);
        const float oy = pid_[1].step(w.y, gf[1], dt, integrate, saturated_prev_);
        const float oz = pid_[2].step(w.z, gf[2], dt, integrate, saturated_prev_);
        const MixOutput m = QuadXMixer::mix(MixInput{in.sp.thr, ox, oy, oz, o.k_v, cfg_.u_max});
        saturated_prev_ = m.saturated;
        o.saturated = m.saturated;
        for (int i = 0; i < 4; ++i) {
            o.u[i] = m.u[i];
            o.dshot[i] = throttleToDshot(m.u[i]);
        }
    } else {
        for (auto& p : pid_) p.reset();
        saturated_prev_ = false;
        const uint16_t v = in.gate == MotorGate::IDLE ? kDshotIdle : dshot_cmd::MOTOR_STOP;
        for (int i = 0; i < 4; ++i) {
            o.u[i] = 0.0f;
            o.dshot[i] = v;
        }
    }
    return o;
}

}  // namespace tg
