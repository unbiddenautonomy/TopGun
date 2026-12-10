#include <unity.h>
#include <cmath>
#include "command_shaper.h"
#include "setpoint_mux.h"
#include "tg_testkit.h"

using namespace tg;
using namespace tg::test;

static constexpr float kDeg = 0.017453292f;
static ShaperInput base() {
    ShaperInput in{};
    in.state = FlightState::MANUAL_FLIGHT;
    in.sp.valid = true;
    in.sp.source = SetpointSource::TOUCH;
    in.sp.flags = sp_flag::THR_RELATIVE | sp_flag::PILOT_PRESENT;
    in.sp_age_ms = 10;
    in.hover_est = 0.26f;
    in.thr_ceiling = 0.80f;
    in.fs_descend_k = 1.0f;
    return in;
}
static ShaperOutput run(CommandShaper& s, const ShaperInput& in, int n) {
    ShaperOutput o{};
    for (int i = 0; i < n; ++i) o = s.step(in, 0.01f);
    return o;
}

void setUp() {}
void tearDown() {}

void test_reset_value() {
    CommandShaper s;
    s.reset();
    ShaperInput in = base();
    in.sp.throttle = -1.0f;
    in.hover_est = 0.0f;
    const ShaperOutput o = s.step(in, 0.01f);   // target is the relative floor 0.10
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.10f, o.thr_pre_tilt);
}

void test_substitute_level_hold_when_stale_hold_request_or_no_track() {
    CommandShaper s;
    s.reset();
    ShaperInput in = base();
    in.sp.roll_rad = 0.3f;
    in.sp.throttle = 1.0f;
    in.sp_age_ms = 151;
    ShaperOutput o = run(s, in, 100);
    TEST_ASSERT_TRUE(o.substituted_hold);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, o.sp.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.26f, o.thr_pre_tilt);   // relative throttle 0 = hover
    in.sp_age_ms = 10;
    in.sp.flags |= sp_flag::HOLD_REQUEST;
    TEST_ASSERT_TRUE(s.step(in, 0.01f).substituted_hold);
    in.sp.flags = sp_flag::THR_RELATIVE;
    in.sp.source = SetpointSource::ASSIST_PLANNER;
    in.usable_track = false;
    TEST_ASSERT_TRUE(s.step(in, 0.01f).substituted_hold);
    in.usable_track = true;
    TEST_ASSERT_FALSE(s.step(in, 0.01f).substituted_hold);
}

void test_limits_manual_and_assisted_with_joint_tilt_clamp() {
    CommandShaper s;
    s.reset();
    ShaperInput in = base();
    in.sp.roll_rad = 0.6109f;
    in.sp.pitch_rad = 0.6109f;
    in.sp.yaw_rate_rad_s = 3.49f;
    ShaperOutput o = run(s, in, 200);
    const float mag = std::sqrt(o.sp.roll_rad * o.sp.roll_rad + o.sp.pitch_rad * o.sp.pitch_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 20.0f * kDeg, mag);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, o.sp.roll_rad, o.sp.pitch_rad);   // same factor on both
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 150.0f * kDeg, o.sp.yaw_rate_rad_s);
    TEST_ASSERT_FALSE(o.assist_limits);
    in.state = FlightState::ASSISTED_TRACKING;
    o = run(s, in, 300);
    TEST_ASSERT_TRUE(o.assist_limits);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 8.0f * kDeg, std::sqrt(o.sp.roll_rad * o.sp.roll_rad + o.sp.pitch_rad * o.sp.pitch_rad));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 45.0f * kDeg, o.sp.yaw_rate_rad_s);
    in.state = FlightState::MANUAL_FLIGHT;
    in.sp.source = SetpointSource::GESTURE;
    TEST_ASSERT_TRUE(s.step(in, 0.01f).assist_limits);
}

void test_slew_rates() {
    CommandShaper s;
    s.reset();
    ShaperInput in = base();
    in.sp.roll_rad = 0.3f;
    in.sp.yaw_rate_rad_s = 2.0f;
    ShaperOutput o = s.step(in, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 200.0f * kDeg * 0.01f, o.sp.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 600.0f * kDeg * 0.01f, o.sp.yaw_rate_rad_s);
    CommandShaper a;
    a.reset();
    in.state = FlightState::ASSISTED_TRACKING;
    o = a.step(in, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 60.0f * kDeg * 0.01f, o.sp.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 180.0f * kDeg * 0.01f, o.sp.yaw_rate_rad_s);
}

void test_relative_throttle_and_throttle_slew() {
    CommandShaper s;
    s.reset();
    ShaperInput in = base();
    in.sp.throttle = 1.0f;   // hover + 0.20
    ShaperOutput o = s.step(in, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.12f, o.thr_pre_tilt);   // rises at 2.0 per second
    o = run(s, in, 100);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.46f, o.thr_pre_tilt);
    in.sp.throttle = -1.0f;   // hover - 0.10
    o = s.step(in, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.43f, o.thr_pre_tilt);   // falls at 3.0 per second
    o = run(s, in, 100);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.16f, o.thr_pre_tilt);
    in.hover_est = 0.15f;      // relative floor 0.10
    o = run(s, in, 100);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.10f, o.thr_pre_tilt);
    in.sp.throttle = 0.5f;
    in.hover_est = 0.26f;
    in.thr_ceiling = 0.30f;    // ceiling caps the relative throttle
    o = run(s, in, 100);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.30f, o.thr_pre_tilt);
}

void test_absolute_throttle() {
    CommandShaper s;
    s.reset();
    ShaperInput in = base();
    in.sp.flags = sp_flag::PILOT_PRESENT;
    in.sp.throttle = 0.95f;
    ShaperOutput o = run(s, in, 200);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.80f, o.thr_pre_tilt);   // clamped to the ceiling
    in.sp.throttle = 0.0f;
    o = run(s, in, 200);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, o.thr_pre_tilt);    // absolute may go to 0
}

void test_falling_ceiling_acts_at_once() {
    CommandShaper s;
    s.reset();
    ShaperInput in = base();
    in.sp.throttle = 1.0f;
    run(s, in, 200);
    in.thr_ceiling = 0.30f;
    const ShaperOutput o = s.step(in, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.30f, o.thr_pre_tilt);
}

void test_tilt_compensation() {
    CommandShaper s;
    s.reset();
    ShaperInput in = base();
    in.sp.roll_rad = 0.3f;
    ShaperOutput o = run(s, in, 200);
    const float c = std::cos(o.sp.roll_rad) * std::cos(o.sp.pitch_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, o.thr_pre_tilt / c, o.sp.thr);
    // The divisor never drops below 0.8, and the result never exceeds the ceiling.
    ShaperLimits wide{0.9f, 0.1396f, 2.618f, 0.785f, 0.20f, 0.10f};
    s.setLimits(wide);
    in.sp.roll_rad = 0.6109f;
    in.sp.pitch_rad = 0.6109f;
    in.sp.throttle = 0.0f;
    o = run(s, in, 300);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, o.thr_pre_tilt / 0.8f, o.sp.thr);
    in.sp.throttle = 1.0f;
    in.thr_ceiling = 0.5f;
    o = run(s, in, 300);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, o.sp.thr);
}

void test_failsafe_hold_and_descend() {
    CommandShaper s;
    s.reset();
    ShaperInput in = base();
    in.state = FlightState::FAILSAFE_HOLD_OR_DESCEND;
    in.fs_phase = FsPhase::HOLD;
    in.sp.roll_rad = 0.3f;
    in.sp.throttle = 1.0f;
    ShaperOutput o = run(s, in, 100);
    TEST_ASSERT_TRUE(o.substituted_hold);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, o.sp.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.26f, o.thr_pre_tilt);
    TEST_ASSERT_FALSE(o.assist_limits);
    in.fs_phase = FsPhase::DESCEND;
    in.fs_descend_k = 0.92f;
    in.fs_pilot_lateral = true;
    o = run(s, in, 100);
    TEST_ASSERT_TRUE(o.assist_limits);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.26f * 0.92f, o.thr_pre_tilt);   // the throttle command is ignored
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 8.0f * kDeg, o.sp.roll_rad);     // pilot steers under the assisted limits
    in.fs_pilot_lateral = false;
    o = run(s, in, 100);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, o.sp.roll_rad);
}

void test_setpoint_mux_selects_physical_controller() {
    FakeController phys;
    SetpointMux mux(phys);
    mux.setLimits(MuxLimits{0.3491f, 2.618f});
    RxSetpoint app{};
    app.valid = true;
    app.seq = 77;
    app.source = SetpointSource::TOUCH;
    RxSetpoint out{};
    TEST_ASSERT_FALSE(mux.select(app, 1000, out));
    TEST_ASSERT_EQUAL(SetpointSource::TOUCH, out.source);
    phys.has = true;
    phys.sample = ControllerSample{true, true, false, false, 0.5f, -1.0f, 0.25f, 0.6f, 40, 950};
    TEST_ASSERT_TRUE(mux.select(app, 1000, out));
    TEST_ASSERT_TRUE(out.valid);
    TEST_ASSERT_EQUAL(SetpointSource::PHYS_RECEIVER, out.source);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.17455f, out.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.3491f, out.pitch_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.6545f, out.yaw_rate_rad_s);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.6f, out.throttle);
    TEST_ASSERT_EQUAL_HEX8(sp_flag::PILOT_PRESENT, out.flags);
    TEST_ASSERT_EQUAL_UINT16(0xFFFF, out.track_age_ms);
    TEST_ASSERT_EQUAL_UINT16(77, out.seq);
    TEST_ASSERT_EQUAL_UINT32(950, out.rx_ms);
    TEST_ASSERT_EQUAL_UINT8(40, out.fresh_pilot_200ms);
    phys.sample.estop = true;
    mux.select(app, 1000, out);
    TEST_ASSERT_EQUAL_HEX8(sp_flag::PILOT_PRESENT | sp_flag::ESTOP, out.flags);
    TEST_ASSERT_FALSE(mux.select(app, 1051, out));   // sample older than 100 ms
    phys.sample.rx_ms = 1000;
    phys.sample.override_active = false;
    TEST_ASSERT_FALSE(mux.select(app, 1000, out));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_reset_value);
    RUN_TEST(test_substitute_level_hold_when_stale_hold_request_or_no_track);
    RUN_TEST(test_limits_manual_and_assisted_with_joint_tilt_clamp);
    RUN_TEST(test_slew_rates);
    RUN_TEST(test_relative_throttle_and_throttle_slew);
    RUN_TEST(test_absolute_throttle);
    RUN_TEST(test_falling_ceiling_acts_at_once);
    RUN_TEST(test_tilt_compensation);
    RUN_TEST(test_failsafe_hold_and_descend);
    RUN_TEST(test_setpoint_mux_selects_physical_controller);
    return UNITY_END();
}
