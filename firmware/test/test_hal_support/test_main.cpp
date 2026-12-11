// Host tests of the hardware-agnostic rules used by hal/ and app/: IMU alignment and calibration window,
// CRSF channel frames per gate, controller mapping, video settings, channel pick, console parser, .tgv format,
// event ring and rate limit, and the parameter conversions of tg_state step 4.
#include <unity.h>
#include <cmath>
#include <cstring>
#include "console_parser.h"
#include "crsf_codec.h"
#include "event_ring.h"
#include "hal_policy.h"
#include "imu_math.h"
#include "param_views.h"
#include "tg_config.h"
#include "tg_testkit.h"
#include "tgv_format.h"

using namespace tg;
using namespace tg::test;

void setUp() {}
void tearDown() {}

static constexpr float kDeg = 3.14159265358979323846f / 180.0f;

static float det(const Mat3& a) {
    const auto& m = a.m;
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

void test_align_table_is_proper_rotations() {
    for (uint8_t c = 0; c < 8; ++c) {
        const Mat3 a = imuAlignMatrix(c);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, det(a));
        // Chip up (codes 0..3) reads +1 g on sensor z at rest, chip down (4..7) reads -1 g. Both give body (0, 0, -1).
        const Vec3 rest = c < 4 ? Vec3{0, 0, 1} : Vec3{0, 0, -1};
        const Vec3 b = mat3Apply(a, rest);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, b.x);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, b.y);
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.0f, b.z);
    }
    // Code 1: sensor +X right, so body X is y_s and body Y is x_s.
    const Vec3 b = mat3Apply(imuAlignMatrix(1), Vec3{0.2f, 0.7f, 1.0f});
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.7f, b.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.2f, b.y);
    // Out-of-range code falls back to 0.
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.0f, imuAlignMatrix(9).m[1][1]);
}

void test_level_trim_round_trip() {
    // A sensor mounted 3 deg roll and -2 deg pitch off the body reads this specific force when the frame is level.
    const float r = 3.0f * kDeg, p = -2.0f * kDeg;
    const Vec3 f{std::sin(p), -std::sin(r) * std::cos(p), -std::cos(r) * std::cos(p)};
    float tr = 0, tp = 0;
    levelTrimFromForce(f, tr, tp);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, r, tr);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, p, tp);
    // With the trims in M (code 4 is the identity alignment) the level frame reads (0, 0, -1).
    const Vec3 b = mat3Apply(imuBodyMatrix(4, tr, tp), f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, b.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, b.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.0f, b.z);
}

void test_icm_burst_decode() {
    // temperature 0, accel (2048, -2048, 1024), gyro (164, -164, 0)
    const uint8_t d[14] = {0x00, 0x00, 0x08, 0x00, 0xF8, 0x00, 0x04, 0x00, 0x00, 0xA4, 0xFF, 0x5C, 0x00, 0x00};
    const ImuRaw r = decodeIcmBurst(d);
    TEST_ASSERT_EQUAL_INT16(2048, r.ax);
    TEST_ASSERT_EQUAL_INT16(-2048, r.ay);
    TEST_ASSERT_EQUAL_INT16(164, r.gx);
    TEST_ASSERT_EQUAL_INT16(-164, r.gy);
    Vec3 g{}, a{};
    float t = 0;
    icmRawToSi(r, g, a, t);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, a.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, a.z);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 10.0f * kDeg, g.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -10.0f * kDeg, g.y);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 25.0f, t);
}

static uint32_t lcg_state = 12345;
static float noise(float amp) {
    lcg_state = lcg_state * 1664525u + 1013904223u;
    return amp * (static_cast<float>(lcg_state >> 8) / 16777216.0f * 2.0f - 1.0f);
}

void test_calibration_window_pass_and_bias() {
    StillnessCalibrator cal;
    cal.start(CalKind::GYRO);
    CalWindowResult r{};
    uint32_t n = 0;
    bool done = false;
    while (!done && n < 5000) {
        ++n;
        done = cal.step(Vec3{0.01f + noise(0.01f), -0.02f + noise(0.01f), 0.005f + noise(0.01f)},
                        Vec3{noise(0.01f), noise(0.01f), -1.0f + noise(0.01f)}, r);
    }
    TEST_ASSERT_TRUE(done);
    TEST_ASSERT_EQUAL_UINT32(2000, n);
    TEST_ASSERT_FALSE(cal.running());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.01f, r.gyro_mean_rad_s.x);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -0.02f, r.gyro_mean_rad_s.y);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, -1.0f, r.accel_mean_g.z);
}

void test_calibration_motion_restarts_window() {
    StillnessCalibrator cal;
    cal.start(CalKind::BOOT);
    CalWindowResult r{};
    for (int i = 0; i < 1500; ++i) TEST_ASSERT_FALSE(cal.step(Vec3{0, 0, 0}, Vec3{0, 0, -1}, r));
    TEST_ASSERT_FALSE(cal.step(Vec3{0.05f, 0, 0}, Vec3{0, 0, -1}, r));   // 0.05 rad/s peak-to-peak: movement
    TEST_ASSERT_EQUAL_UINT8(cal_detail::MOTION, cal.failDetail());
    // The window restarted at the moving sample, so 1999 more still samples (at that rate) are needed.
    int n = 0;
    while (!cal.step(Vec3{0.05f, 0, 0}, Vec3{0, 0, -1}, r)) ++n;
    TEST_ASSERT_EQUAL_INT(1998, n);
}

void test_calibration_norm_and_trim_failures() {
    StillnessCalibrator cal;
    CalWindowResult r{};
    cal.start(CalKind::GYRO);
    for (int i = 0; i < 2000; ++i) TEST_ASSERT_FALSE(cal.step(Vec3{0, 0, 0}, Vec3{0, 0, -1.2f}, r));
    TEST_ASSERT_EQUAL_UINT8(cal_detail::ACCEL_NORM, cal.failDetail());
    TEST_ASSERT_TRUE(cal.running());

    // ACCEL_LEVEL: 3 degrees passes with the trim, 7 degrees fails with detail 4.
    const float a3 = 3.0f * kDeg, a7 = 7.0f * kDeg;
    cal.start(CalKind::ACCEL_LEVEL);
    bool done = false;
    for (int i = 0; i < 2000 && !done; ++i) done = cal.step(Vec3{0, 0, 0}, Vec3{0, -std::sin(a3), -std::cos(a3)}, r);
    TEST_ASSERT_TRUE(done);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, a3, r.trim_roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, r.trim_pitch_rad);
    cal.start(CalKind::ACCEL_LEVEL);
    for (int i = 0; i < 2000; ++i) TEST_ASSERT_FALSE(cal.step(Vec3{0, 0, 0}, Vec3{std::sin(a7), 0, -std::cos(a7)}, r));
    TEST_ASSERT_EQUAL_UINT8(cal_detail::TRIM_TOO_LARGE, cal.failDetail());
    cal.cancel();
    TEST_ASSERT_FALSE(cal.running());
    TEST_ASSERT_FALSE(cal.step(Vec3{0, 0, 0}, Vec3{0, 0, -1}, r));
}

static void frameFor(MotorGate gate, bool estop, bool gyro, const AttitudeSetpoint& sp, uint8_t out[26]) {
    uint16_t ch[16];
    rcChannelsFor(gate, estop, gyro, sp, ch);
    CrsfCodec::encodeRcFrame(ch, out);
}

void test_rc_frames_per_gate_match_golden() {
    uint8_t out[26];
    const AttitudeSetpoint zero{0, 0, 0, 0};
    frameFor(MotorGate::STOP, false, false, zero, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kRcDisarmed, out, 26);
    frameFor(MotorGate::IDLE, false, false, zero, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kRcArmedIdle, out, 26);
    frameFor(MotorGate::STOP, false, true, zero, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kRcGyroCal, out, 26);
    // roll 4.97 deg, pitch 2.52 deg, thr 0.26, yaw 30 deg/s give 1571 1464 1297 1575
    const AttitudeSetpoint sp{4.97f * kDeg, 2.52f * kDeg, 30.0f * kDeg, 0.26f};
    uint16_t ch[16];
    rcFlightChannels(sp, ch);
    TEST_ASSERT_EQUAL_UINT16(1571, ch[0]);
    TEST_ASSERT_EQUAL_UINT16(1464, ch[1]);
    TEST_ASSERT_EQUAL_UINT16(1297, ch[2]);
    TEST_ASSERT_EQUAL_UINT16(1575, ch[3]);
    frameFor(MotorGate::RUN, false, false, sp, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kRcFlight, out, 26);
    // ESTOP wins over every gate and over the gyro-cal frame.
    frameFor(MotorGate::RUN, true, false, sp, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kRcDisarmed, out, 26);
    frameFor(MotorGate::STOP, true, true, sp, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kRcDisarmed, out, 26);
    // Clamps: 50 degrees of roll and a throttle above 1.
    rcFlightChannels(AttitudeSetpoint{50.0f * kDeg, -50.0f * kDeg, 400.0f * kDeg, 1.5f}, ch);
    TEST_ASSERT_EQUAL_UINT16(2000, ch[0]);
    TEST_ASSERT_EQUAL_UINT16(2000, ch[1]);
    TEST_ASSERT_EQUAL_UINT16(2000, ch[2]);
    TEST_ASSERT_EQUAL_UINT16(2000, ch[3]);
}

void test_att_signs_and_wrap() {
    float r = 0.1f, p = 0.2f, y = 0.3f;
    applyAttSigns(2, r, p, y);   // default: negate pitch only
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.1f, r);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, -0.2f, p);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.3f, y);
    applyAttSigns(5, r, p, y);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, -0.1f, r);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, -0.3f, y);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -3.0f, wrapPi(-3.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.2831853f - 6.2831853f, wrapPi(3.2831853f));
}

void test_controller_channel_mapping() {
    uint16_t ch[16];
    for (auto& c : ch) c = 1500;
    ch[2] = 1000;
    ControllerSample s{};
    controllerFromChannels(ch, s);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, s.roll);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, s.throttle);
    TEST_ASSERT_FALSE(s.arm_switch);
    ch[0] = 1519;            // 0.038: inside the deadband
    ch[1] = 2000;            // stick forward: nose down
    ch[2] = 2100;
    ch[3] = 1000;
    ch[4] = 1800; ch[6] = 1701; ch[7] = 1700;
    controllerFromChannels(ch, s);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, s.roll);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.0f, s.pitch);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, s.throttle);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.0f, s.yaw);
    TEST_ASSERT_TRUE(s.arm_switch);
    TEST_ASSERT_TRUE(s.override_active);
    TEST_ASSERT_FALSE(s.estop);   // above 1700 us only
    ch[0] = 1750;
    controllerFromChannels(ch, s);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, s.roll);
}

void test_video_resolution() {
    VideoControl vc{1, 0, 0xFF, 0, 0, true, 1, 1};
    VideoSettings s = resolveVideo(vc);
    TEST_ASSERT_EQUAL_UINT8(1, s.profile);
    TEST_ASSERT_EQUAL_UINT8(1, s.zoom);
    TEST_ASSERT_EQUAL_UINT8(20, s.fps_cap);
    TEST_ASSERT_EQUAL_UINT8(12, s.jpeg_quality);
    vc.requested_fps_cap = 12;
    TEST_ASSERT_EQUAL_UINT8(12, resolveVideo(vc).fps_cap);
    // Degrade level 2: forced profile 0, cap 10, quality offset 8.
    vc = VideoControl{2, 15, 0, 10, 8, true, 2, 2};
    s = resolveVideo(vc);
    TEST_ASSERT_EQUAL_UINT8(0, s.profile);
    TEST_ASSERT_EQUAL_UINT8(2, s.zoom);                  // zoom stays under degrade: same output size (I-25)
    TEST_ASSERT_EQUAL_UINT8(10, s.fps_cap);
    TEST_ASSERT_EQUAL_UINT8(20, s.jpeg_quality);
    // A forced profile above the request does not raise it.
    vc = VideoControl{0, 0, 1, 0, 0, true, 3, 0};
    TEST_ASSERT_EQUAL_UINT8(0, resolveVideo(vc).profile);
    TEST_ASSERT_EQUAL_UINT8(1, resolveVideo(vc).zoom);   // 0 reads as 1
    vc.zoom = 7;
    TEST_ASSERT_EQUAL_UINT8(1, resolveVideo(vc).zoom);   // anything but 2 is 1
    TEST_ASSERT_EQUAL_UINT32(50, frameIntervalMs(20));
    TEST_ASSERT_EQUAL_UINT32(0, frameIntervalMs(0));
}

void test_channel_pick() {
    TEST_ASSERT_EQUAL_UINT8(1, pickQuietChannel(nullptr, nullptr, 0));
    const uint8_t ch[] = {1, 2, 6};
    const int8_t rssi[] = {-40, -50, -90};
    TEST_ASSERT_EQUAL_UINT8(11, pickQuietChannel(ch, rssi, 3));
    const uint8_t ch2[] = {11, 9, 6};
    const int8_t rssi2[] = {-30, -60, -70};
    TEST_ASSERT_EQUAL_UINT8(1, pickQuietChannel(ch2, rssi2, 3));
}

void test_console_parser() {
    TEST_ASSERT_EQUAL(ConsoleCmd::EMPTY, parseConsoleLine("   ").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::STATS, parseConsoleLine("stats").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::STATS_OFF, parseConsoleLine(" stats  off\r").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::STATS_ON, parseConsoleLine("stats on").cmd);
    ConsoleLine l = parseConsoleLine("param set 32 -8000");
    TEST_ASSERT_EQUAL(ConsoleCmd::PARAM_SET, l.cmd);
    TEST_ASSERT_EQUAL_INT32(32, l.a0);
    TEST_ASSERT_EQUAL_INT32(-8000, l.a1);
    l = parseConsoleLine("param get 5");
    TEST_ASSERT_EQUAL(ConsoleCmd::PARAM_GET, l.cmd);
    TEST_ASSERT_EQUAL_INT32(5, l.a0);
    TEST_ASSERT_EQUAL(ConsoleCmd::PARAM_SAVE, parseConsoleLine("param save").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::BAD_ARGS, parseConsoleLine("param set 5").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::BAD_ARGS, parseConsoleLine("param get x5").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::BAD_ARGS, parseConsoleLine("param get 99999999999").cmd);
    l = parseConsoleLine("motor_test 3");
    TEST_ASSERT_EQUAL(ConsoleCmd::MOTOR_TEST, l.cmd);
    TEST_ASSERT_EQUAL_INT32(3, l.a0);
    TEST_ASSERT_EQUAL(ConsoleCmd::BAD_ARGS, parseConsoleLine("motor_test 5").cmd);
    l = parseConsoleLine("motor_dir 4 reversed");
    TEST_ASSERT_EQUAL(ConsoleCmd::MOTOR_DIR, l.cmd);
    TEST_ASSERT_TRUE(l.reversed);
    TEST_ASSERT_FALSE(parseConsoleLine("motor_dir 1 normal").reversed);
    TEST_ASSERT_EQUAL(ConsoleCmd::BAD_ARGS, parseConsoleLine("motor_dir 1 sideways").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::EVENTS, parseConsoleLine("events").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::REBOOT, parseConsoleLine("reboot").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::BAD_ARGS, parseConsoleLine("reboot now").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::UNKNOWN, parseConsoleLine("fly").cmd);
    TEST_ASSERT_EQUAL(ConsoleCmd::BAD_ARGS, parseConsoleLine("a b c d e f").cmd);
}

void test_tgv_format() {
    uint8_t h[kTgvHeaderLen];
    tgvEncodeHeader(h, 640, 480, 0x11223344u);
    const uint8_t eh[16] = {'T', 'G', 'V', '1', 0x80, 0x02, 0xE0, 0x01, 0, 0, 0, 0, 0x44, 0x33, 0x22, 0x11};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(eh, h, 16);
    uint8_t r[kTgvRecordHeaderLen];
    tgvEncodeRecordHeader(r, 1000, 23456);
    const uint8_t er[12] = {'T', 'G', 'F', 'R', 0xE8, 0x03, 0, 0, 0xA0, 0x5B, 0, 0};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(er, r, 12);
    char name[24];
    tgvFileName(name, 0x1A2B, 3);
    TEST_ASSERT_EQUAL_STRING("/sdcard/TG/TG1A2B03.TGV", name);
}

void test_event_ring_and_rate_limit() {
    EventRing<int, 4> ring;
    for (int i = 1; i <= 6; ++i) ring.push(i);
    TEST_ASSERT_EQUAL_UINT32(2, ring.dropped());
    TEST_ASSERT_EQUAL_UINT32(4, static_cast<uint32_t>(ring.size()));
    int v = 0;
    TEST_ASSERT_TRUE(ring.pop(v));
    TEST_ASSERT_EQUAL_INT(3, v);
    ring.push(7);
    int expect[] = {4, 5, 6, 7};
    for (int e : expect) { TEST_ASSERT_TRUE(ring.pop(v)); TEST_ASSERT_EQUAL_INT(e, v); }
    TEST_ASSERT_FALSE(ring.pop(v));
    TEST_ASSERT_EQUAL_UINT32(204, static_cast<uint32_t>(EventRing<EventRecord, cfg::kEventRingBytes / sizeof(EventRecord)>::capacity()));

    EventRateLimiter lim;
    uint32_t sent = 0;
    for (uint32_t t = 0; t < 1000; t += 10) {
        if (lim.canSend(t)) { lim.onSend(t); ++sent; }
    }
    TEST_ASSERT_EQUAL_UINT32(20, sent);
    TEST_ASSERT_TRUE(lim.canSend(1000));    // the first send left the window
    lim.onSend(1000);
    TEST_ASSERT_FALSE(lim.canSend(1005));
}

void test_param_views_defaults() {
    FakeParamBackend be;
    ParamStore single(be, TargetType::SINGLE_ESP32);
    single.setDefaults();
    const ShaperLimits sl = shaperLimitsFrom(single);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 20.0f * kDeg, sl.tilt_max_manual_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 8.0f * kDeg, sl.tilt_max_assist_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 150.0f * kDeg, sl.yaw_rate_max_manual_rad_s);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.20f, sl.thr_rel_up);
    const ControlLawConfig c = controlLawConfigFrom(single);
    const ControlLawConfig d = controlLawDefaults();
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, d.roll.kp, c.roll.kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, d.pitch.ki, c.pitch.ki);
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, d.roll.kd, c.roll.kd);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, d.yaw.kp, c.yaw.kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, d.angle_kp, c.angle_kp);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, d.gyro_lpf_hz, c.gyro_lpf_hz);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, d.u_max, c.u_max);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.26f, hoverDefaultFrom(single));
    const BatteryConfig b = batteryConfigFrom(single);
    TEST_ASSERT_EQUAL_UINT16(7000, b.warn_mv);
    TEST_ASSERT_EQUAL_UINT16(60, b.r_comp_mohm);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.8f, b.thr_ceil);
    const FsmConfig f = fsmConfigFrom(single);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.92f, f.fs_descend_factor);
    TEST_ASSERT_EQUAL_UINT32(3000, f.fs_descend_hold_ms);
    const HelloAckLimits h = helloAckLimitsFrom(single, 7, 0x101);
    TEST_ASSERT_EQUAL_UINT16(2000, h.tilt_max_manual);
    TEST_ASSERT_EQUAL_UINT16(1000, h.thr_rel_down);
    TEST_ASSERT_EQUAL_UINT8(2, h.video_profile);
    TEST_ASSERT_EQUAL_UINT32(0x101, h.capabilities);
    ParamStore split(be, TargetType::SPLIT_FC);
    split.setDefaults();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.23f, hoverDefaultFrom(split));
    TEST_ASSERT_EQUAL(TargetType::SPLIT_FC, batteryConfigFrom(split).target);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_align_table_is_proper_rotations);
    RUN_TEST(test_level_trim_round_trip);
    RUN_TEST(test_icm_burst_decode);
    RUN_TEST(test_calibration_window_pass_and_bias);
    RUN_TEST(test_calibration_motion_restarts_window);
    RUN_TEST(test_calibration_norm_and_trim_failures);
    RUN_TEST(test_rc_frames_per_gate_match_golden);
    RUN_TEST(test_att_signs_and_wrap);
    RUN_TEST(test_controller_channel_mapping);
    RUN_TEST(test_video_resolution);
    RUN_TEST(test_channel_pick);
    RUN_TEST(test_console_parser);
    RUN_TEST(test_tgv_format);
    RUN_TEST(test_event_ring_and_rate_limit);
    RUN_TEST(test_param_views_defaults);
    return UNITY_END();
}
