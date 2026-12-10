#include "param_views.h"

namespace tg {

namespace {
float v(const ParamStore& p, ParamId id) { return static_cast<float>(p.value(id)); }
uint16_t u16(const ParamStore& p, ParamId id) {
    const int32_t x = p.value(id);
    return static_cast<uint16_t>(x < 0 ? 0 : (x > 65535 ? 65535 : x));
}
}  // namespace

ShaperLimits shaperLimitsFrom(const ParamStore& p) {
    ShaperLimits l{};
    l.tilt_max_manual_rad = v(p, ParamId::TILT_MAX_MANUAL) * kCdegToRad;
    l.tilt_max_assist_rad = v(p, ParamId::TILT_MAX_ASSIST) * kCdegToRad;
    l.yaw_rate_max_manual_rad_s = v(p, ParamId::YAW_RATE_MAX_MANUAL) * kDdpsToRadS;
    l.yaw_rate_max_assist_rad_s = v(p, ParamId::YAW_RATE_MAX_ASSIST) * kDdpsToRadS;
    l.thr_rel_up = v(p, ParamId::THR_REL_UP) / 10000.0f;
    l.thr_rel_down = v(p, ParamId::THR_REL_DOWN) / 10000.0f;
    return l;
}

MuxLimits muxLimitsFrom(const ParamStore& p) {
    return MuxLimits{v(p, ParamId::TILT_MAX_MANUAL) * kCdegToRad, v(p, ParamId::YAW_RATE_MAX_MANUAL) * kDdpsToRadS};
}

BatteryConfig batteryConfigFrom(const ParamStore& p) {
    BatteryConfig c{};
    c.target = p.target();
    c.warn_mv = u16(p, ParamId::VBAT_WARN_MV);
    c.land_mv = u16(p, ParamId::VBAT_LAND_MV);
    c.crit_mv = u16(p, ParamId::VBAT_CRIT_MV);
    c.arm_min_mv = u16(p, ParamId::VBAT_ARM_MIN_MV);
    c.r_comp_mohm = u16(p, ParamId::BATT_R_COMP_MOHM);
    c.thr_ceil = v(p, ParamId::THR_CEIL) / 10000.0f;
    return c;
}

FsmConfig fsmConfigFrom(const ParamStore& p) {
    FsmConfig c{};
    c.target = p.target();
    c.fs_descend_factor = v(p, ParamId::FS_DESCEND_FACTOR) / 10000.0f;
    c.fs_descend_hold_ms = static_cast<uint32_t>(p.value(ParamId::FS_DESCEND_HOLD_MS));
    return c;
}

float hoverDefaultFrom(const ParamStore& p) { return v(p, ParamId::HOVER_THR_DEFAULT) / 10000.0f; }

HelloAckLimits helloAckLimitsFrom(const ParamStore& p, uint8_t active_profile, uint32_t capabilities) {
    HelloAckLimits l{};
    l.tilt_max_manual = u16(p, ParamId::TILT_MAX_MANUAL);
    l.tilt_max_assist = u16(p, ParamId::TILT_MAX_ASSIST);
    l.yaw_rate_max_manual = u16(p, ParamId::YAW_RATE_MAX_MANUAL);
    l.yaw_rate_max_assist = u16(p, ParamId::YAW_RATE_MAX_ASSIST);
    l.thr_rel_up = u16(p, ParamId::THR_REL_UP);
    l.thr_rel_down = u16(p, ParamId::THR_REL_DOWN);
    l.video_profile = active_profile > 2 ? 2 : active_profile;
    l.capabilities = capabilities;
    return l;
}

ControlLawConfig controlLawConfigFrom(const ParamStore& p) {
    ControlLawConfig c{};
    constexpr float k = 1e-6f;
    c.roll = PidGains{v(p, ParamId::RATE_ROLL_KP) * k, v(p, ParamId::RATE_ROLL_KI) * k, v(p, ParamId::RATE_ROLL_KD) * k};
    c.pitch = PidGains{v(p, ParamId::RATE_PITCH_KP) * k, v(p, ParamId::RATE_PITCH_KI) * k, v(p, ParamId::RATE_PITCH_KD) * k};
    c.yaw = PidGains{v(p, ParamId::RATE_YAW_KP) * k, v(p, ParamId::RATE_YAW_KI) * k, v(p, ParamId::RATE_YAW_KD) * k};
    c.angle_kp = v(p, ParamId::ANGLE_KP) / 1000.0f;
    c.gyro_lpf_hz = v(p, ParamId::GYRO_LPF_HZ);
    c.dterm_lpf_hz = v(p, ParamId::DTERM_LPF_HZ);
    c.u_max = v(p, ParamId::THR_CEIL) / 10000.0f;
    return c;
}

}  // namespace tg
