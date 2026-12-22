// I-9: the forward stand-off levels (core/forward_standoff) and how the shaper applies them.
#include <unity.h>
#include <cmath>
#include "command_shaper.h"
#include "forward_standoff.h"
#include "tg_unity_float.h"

using namespace tg;

static constexpr float kDeg = 0.017453292f;

void setUp() {}
void tearDown() {}

static StandoffLevel at(ForwardStandoff& f, uint16_t mm, uint32_t t) {
    f.feed(RangeStatus::OK, mm, t);
    return f.level(t);
}

void test_no_reading_is_a_fault_until_the_first_one() {
    ForwardStandoff f;
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(StandoffLevel::FAULT), static_cast<uint8_t>(f.level(0)));
    TEST_ASSERT_EQUAL_INT32(-1, f.lastRangeMm());
    f.feed(RangeStatus::NO_TARGET, 0, 10);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(StandoffLevel::CLEAR), static_cast<uint8_t>(f.level(10)));
    TEST_ASSERT_EQUAL_INT32(-1, f.lastRangeMm());
}

void test_thresholds_going_closer() {
    ForwardStandoff f;
    TEST_ASSERT_EQUAL_UINT8(0, static_cast<uint8_t>(at(f, 2400, 0)));
    TEST_ASSERT_EQUAL_UINT8(0, static_cast<uint8_t>(at(f, 1500, 33)));
    TEST_ASSERT_EQUAL_UINT8(1, static_cast<uint8_t>(at(f, 1499, 66)));
    TEST_ASSERT_EQUAL_UINT8(1, static_cast<uint8_t>(at(f, 1000, 99)));
    TEST_ASSERT_EQUAL_UINT8(2, static_cast<uint8_t>(at(f, 999, 132)));
    TEST_ASSERT_EQUAL_INT32(999, f.lastRangeMm());
    TEST_ASSERT_EQUAL_UINT8(2, static_cast<uint8_t>(at(f, 300, 165)));
}

void test_hysteresis_going_away() {
    ForwardStandoff f;
    at(f, 800, 0);
    TEST_ASSERT_EQUAL_UINT8(2, static_cast<uint8_t>(at(f, 1099, 33)));   // within 100 mm of 1.0 m: still backing off
    TEST_ASSERT_EQUAL_UINT8(1, static_cast<uint8_t>(at(f, 1100, 66)));
    TEST_ASSERT_EQUAL_UINT8(1, static_cast<uint8_t>(at(f, 1599, 99)));   // within 100 mm of 1.5 m: still holding
    TEST_ASSERT_EQUAL_UINT8(0, static_cast<uint8_t>(at(f, 1600, 132)));
    TEST_ASSERT_EQUAL_UINT8(0, static_cast<uint8_t>(at(f, 1550, 165)));  // coming closer again needs the full 1.5 m
    TEST_ASSERT_EQUAL_UINT8(1, static_cast<uint8_t>(at(f, 1050, 198)));  // 1.05 m from CLEAR: HOLD, not BACK_OFF
}

void test_stale_or_erroneous_readings_end_in_fault() {
    ForwardStandoff f;
    at(f, 2000, 0);
    f.feed(RangeStatus::ERROR, 0, 100);                                  // an error does not refresh the sensor
    TEST_ASSERT_EQUAL_UINT8(0, static_cast<uint8_t>(f.level(250)));
    TEST_ASSERT_EQUAL_UINT8(3, static_cast<uint8_t>(f.level(251)));
    TEST_ASSERT_EQUAL_UINT8(1, static_cast<uint8_t>(at(f, 1550, 300)));  // out of FAULT as if from HOLD
    TEST_ASSERT_EQUAL_UINT8(3, static_cast<uint8_t>(f.level(300 + 251)));
    TEST_ASSERT_EQUAL_UINT8(0, static_cast<uint8_t>(at(f, 1600, 600)));
    f.feed(RangeStatus::OK, 2000, 700);
    TEST_ASSERT_EQUAL_UINT8(0, static_cast<uint8_t>(f.level(699)));     // stamped just after the caller's clock read
}

void test_pitch_limits() {
    TEST_ASSERT_EQUAL_FLOAT(-0.1f, ForwardStandoff::limitPitch(StandoffLevel::CLEAR, -0.1f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ForwardStandoff::limitPitch(StandoffLevel::HOLD, -0.1f));
    TEST_ASSERT_EQUAL_FLOAT(0.05f, ForwardStandoff::limitPitch(StandoffLevel::HOLD, 0.05f));   // backwards is fine
    TEST_ASSERT_EQUAL_FLOAT(0.0f, ForwardStandoff::limitPitch(StandoffLevel::FAULT, -0.1f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f * kDeg, ForwardStandoff::limitPitch(StandoffLevel::BACK_OFF, -0.1f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f * kDeg, ForwardStandoff::limitPitch(StandoffLevel::BACK_OFF, 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.1f, ForwardStandoff::limitPitch(StandoffLevel::BACK_OFF, 0.1f));
}

static ShaperInput assisted(float pitch_rad, StandoffLevel level) {
    ShaperInput in{};
    in.state = FlightState::ASSISTED_TRACKING;
    in.sp.valid = true;
    in.sp.source = SetpointSource::ASSIST_PLANNER;
    in.sp.flags = sp_flag::THR_RELATIVE;
    in.sp.pitch_rad = pitch_rad;
    in.sp_age_ms = 10;
    in.usable_track = true;
    in.hover_est = 0.26f;
    in.thr_ceiling = 0.80f;
    in.fs_descend_k = 1.0f;
    in.standoff = level;
    return in;
}

static ShaperOutput settle(const ShaperInput& in) {
    CommandShaper s;
    s.reset();
    ShaperOutput o{};
    for (int i = 0; i < 300; ++i) o = s.step(in, 0.01f);
    return o;
}

void test_shaper_applies_the_limit_in_assisted_flight_only() {
    ShaperOutput o = settle(assisted(-5.0f * kDeg, StandoffLevel::CLEAR));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -5.0f * kDeg, o.sp.pitch_rad);
    TEST_ASSERT_FALSE(o.standoff_limited);
    o = settle(assisted(-5.0f * kDeg, StandoffLevel::HOLD));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, o.sp.pitch_rad);
    TEST_ASSERT_TRUE(o.standoff_limited);
    o = settle(assisted(-5.0f * kDeg, StandoffLevel::BACK_OFF));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.0f * kDeg, o.sp.pitch_rad);
    o = settle(assisted(-5.0f * kDeg, StandoffLevel::FAULT));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, o.sp.pitch_rad);
    // Lost track: the planner setpoint becomes a level hold, and below 1.0 m the drone still backs off.
    ShaperInput lost = assisted(-5.0f * kDeg, StandoffLevel::BACK_OFF);
    lost.usable_track = false;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.0f * kDeg, settle(lost).sp.pitch_rad);
    // Gestures count as assisted; the pilot's own sticks do not.
    ShaperInput gesture = assisted(-5.0f * kDeg, StandoffLevel::HOLD);
    gesture.state = FlightState::MANUAL_FLIGHT;
    gesture.sp.source = SetpointSource::GESTURE;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, settle(gesture).sp.pitch_rad);
    ShaperInput manual = gesture;
    manual.sp.source = SetpointSource::TOUCH;
    manual.sp.flags |= sp_flag::PILOT_PRESENT;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -5.0f * kDeg, settle(manual).sp.pitch_rad);
    // Failsafe keeps its own rules.
    ShaperInput fs = assisted(-5.0f * kDeg, StandoffLevel::BACK_OFF);
    fs.state = FlightState::FAILSAFE_HOLD_OR_DESCEND;
    fs.fs_phase = FsPhase::HOLD;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, settle(fs).sp.pitch_rad);
}

void test_back_off_stays_inside_the_assist_tilt_limit() {
    ShaperInput in = assisted(0.0f, StandoffLevel::BACK_OFF);
    in.sp.roll_rad = 20.0f * kDeg;
    const ShaperOutput o = settle(in);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 8.0f * kDeg, std::sqrt(o.sp.roll_rad * o.sp.roll_rad + o.sp.pitch_rad * o.sp.pitch_rad));
    TEST_ASSERT_TRUE(o.sp.pitch_rad > 0.0f);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_no_reading_is_a_fault_until_the_first_one);
    RUN_TEST(test_thresholds_going_closer);
    RUN_TEST(test_hysteresis_going_away);
    RUN_TEST(test_stale_or_erroneous_readings_end_in_fault);
    RUN_TEST(test_pitch_limits);
    RUN_TEST(test_shaper_applies_the_limit_in_assisted_flight_only);
    RUN_TEST(test_back_off_stays_inside_the_assist_tilt_limit);
    return UNITY_END();
}
