#include "hal_policy.h"
#include <cmath>
#include "tg_config.h"

namespace tg {

namespace {
uint16_t clampUs(long v, long lo, long hi) { return static_cast<uint16_t>(v < lo ? lo : (v > hi ? hi : v)); }
constexpr float kRadToDeg = 180.0f / 3.14159265358979323846f;
float clamp1(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float deadband(float v) { return std::fabs(v) < kPhysDeadband ? 0.0f : v; }
}  // namespace

void rcDisarmedChannels(uint16_t ch[16]) {
    for (int i = 0; i < 16; ++i) ch[i] = 1500;
    ch[2] = 988;
    ch[4] = 1000;
    ch[5] = 1800;
    ch[6] = 1000;
    ch[7] = 1000;
}

void rcArmedIdleChannels(uint16_t ch[16]) {
    rcDisarmedChannels(ch);
    ch[4] = 1800;
}

void rcGyroCalChannels(uint16_t ch[16]) {
    rcDisarmedChannels(ch);
    ch[1] = 988;     // pitch back
    ch[3] = 988;     // yaw left, with throttle low: the Betaflight gyro calibration stick command
}

void rcFlightChannels(const AttitudeSetpoint& sp, uint16_t ch[16]) {
    rcArmedIdleChannels(ch);
    const float roll_deg = sp.roll_rad * kRadToDeg;
    const float pitch_deg = sp.pitch_rad * kRadToDeg;
    const float yaw_dps = sp.yaw_rate_rad_s * kRadToDeg;
    const float thr = clamp1(sp.thr, 0.0f, 1.0f);
    ch[0] = clampUs(1500 + std::lround(500.0f * roll_deg / 35.0f), 1000, 2000);
    ch[1] = clampUs(1500 - std::lround(500.0f * pitch_deg / 35.0f), 1000, 2000);
    ch[2] = clampUs(std::lround(1050.0f + 950.0f * thr), 1050, 2000);
    ch[3] = clampUs(1500 + std::lround(500.0f * yaw_dps / 200.0f), 1000, 2000);
}

void rcChannelsFor(MotorGate gate, bool estop, bool gyro_cal_active, const AttitudeSetpoint& sp, uint16_t ch[16]) {
    if (estop) { rcDisarmedChannels(ch); return; }
    switch (gate) {
        case MotorGate::RUN:  rcFlightChannels(sp, ch); return;
        case MotorGate::IDLE: rcArmedIdleChannels(ch); return;
        case MotorGate::STOP:
        default:
            if (gyro_cal_active) rcGyroCalChannels(ch); else rcDisarmedChannels(ch);
            return;
    }
}

float wrapPi(float a) {
    constexpr float kTwoPi = 6.28318530717958647692f;
    while (a > 3.14159265358979323846f) a -= kTwoPi;
    while (a <= -3.14159265358979323846f) a += kTwoPi;
    return a;
}

void applyAttSigns(uint8_t signs, float& roll, float& pitch, float& yaw) {
    if (signs & 0x01) roll = -roll;
    if (signs & 0x02) pitch = -pitch;
    if (signs & 0x04) yaw = -yaw;
}

void controllerFromChannels(const uint16_t ch[16], ControllerSample& out) {
    const float r = (static_cast<float>(ch[0]) - 1500.0f) / 500.0f;
    const float p = -(static_cast<float>(ch[1]) - 1500.0f) / 500.0f;
    const float t = (static_cast<float>(ch[2]) - 1000.0f) / 1000.0f;
    const float y = (static_cast<float>(ch[3]) - 1500.0f) / 500.0f;
    out.roll = clamp1(deadband(r), -1.0f, 1.0f);
    out.pitch = clamp1(deadband(p), -1.0f, 1.0f);
    out.yaw = clamp1(deadband(y), -1.0f, 1.0f);
    out.throttle = clamp1(t, 0.0f, 1.0f);
    out.arm_switch = ch[4] > kPhysSwitchUs;
    out.override_active = ch[6] > kPhysSwitchUs;
    out.estop = ch[7] > kPhysSwitchUs;
}

VideoSettings resolveVideo(const VideoControl& vc) {
    VideoSettings s{};
    uint8_t req = vc.requested_profile > 2 ? 2 : vc.requested_profile;
    s.profile = (vc.forced_profile != 0xFF && vc.forced_profile < req) ? vc.forced_profile : req;
    const cfg::VideoProfile& p = cfg::kVideoProfiles[s.profile];
    s.fps_cap = vc.forced_fps_cap != 0 ? vc.forced_fps_cap : (vc.requested_fps_cap != 0 ? vc.requested_fps_cap : p.fps_cap);
    const int q = static_cast<int>(p.jpeg_quality) + vc.quality_offset;
    s.jpeg_quality = static_cast<uint8_t>(q > 63 ? 63 : q);
    s.zoom = vc.zoom == 2 ? 2 : 1;
    return s;
}

uint32_t frameIntervalMs(uint8_t fps_cap) { return fps_cap == 0 ? 0 : 1000u / fps_cap; }

uint8_t pickQuietChannel(const uint8_t* primary, const int8_t* rssi_dbm, size_t n) {
    static constexpr uint8_t kCandidates[3] = {1, 6, 11};
    double power[3] = {0.0, 0.0, 0.0};
    for (size_t i = 0; i < n; ++i) {
        const double mw = std::pow(10.0, static_cast<double>(rssi_dbm[i]) / 10.0);
        for (int c = 0; c < 3; ++c) {
            const int d = static_cast<int>(primary[i]) - static_cast<int>(kCandidates[c]);
            if (d >= -4 && d <= 4) power[c] += mw;
        }
    }
    int best = 0;
    for (int c = 1; c < 3; ++c)
        if (power[c] < power[best]) best = c;
    return kCandidates[best];
}

}  // namespace tg
