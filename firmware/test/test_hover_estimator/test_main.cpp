#include <unity.h>
#include "tg_unity_float.h"
#include <cmath>
#include "hover_estimator.h"

using namespace tg;

static HoverInput flying(uint32_t now, float thr) {
    HoverInput in{};
    in.state = FlightState::MANUAL_FLIGHT;
    in.now_ms = now;
    in.flight_time_ms = 2000;
    in.thr_relative = true;
    in.c = 0.0f;
    in.thr_pre_tilt = thr;
    in.inertial_valid = true;
    in.a_up_g = 1.0f;
    return in;
}

void setUp() {}
void tearDown() {}

void test_converges_within_5_percent_in_3_s() {
    HoverEstimator h;
    h.configure(0.26f);
    h.onTakeoff();
    const float truth = 0.30f;
    for (int i = 0; i < 300; ++i) h.step(flying(i * 10, truth), 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f * truth, truth, h.value());
}

void test_each_gate_term_blocks_learning() {
    struct Mod { void (*f)(HoverInput&); };
    const Mod mods[] = {
        {[](HoverInput& i) { i.state = FlightState::FAILSAFE_HOLD_OR_DESCEND; }},
        {[](HoverInput& i) { i.state = FlightState::ARMED_IDLE; }},
        {[](HoverInput& i) { i.flight_time_ms = 1499; }},
        {[](HoverInput& i) { i.tilt_rad = 0.18f; }},
        {[](HoverInput& i) { i.c = 0.41f; }},
        {[](HoverInput& i) { i.thr_pre_tilt = 0.20f; }},     // below 0.80 * H0
        {[](HoverInput& i) { i.thr_pre_tilt = 0.40f; }},     // above 1.50 * H0
        {[](HoverInput& i) { i.a_up_g = 1.06f; }},
    };
    for (const Mod& m : mods) {
        HoverEstimator h;
        h.configure(0.26f);
        h.onTakeoff();
        for (int i = 0; i < 300; ++i) {
            HoverInput in = flying(i * 10, 0.30f);
            m.f(in);
            h.step(in, 0.01f);
        }
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.26f, h.value());
        TEST_ASSERT_FALSE(h.valid());
    }
    // An absolute-throttle setpoint is not limited by |c|.
    HoverEstimator h;
    h.configure(0.26f);
    HoverInput in = flying(0, 0.30f);
    in.thr_relative = false;
    in.c = 0.9f;
    h.step(in, 0.01f);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.26f, h.value());
}

void test_clamp_and_valid_timing_and_reset() {
    HoverEstimator h;
    h.configure(0.26f);
    h.onTakeoff();
    for (int i = 0; i < 199; ++i) h.step(flying(i * 10, 0.39f), 0.01f);
    TEST_ASSERT_FALSE(h.valid());
    h.step(flying(1990, 0.39f), 0.01f);
    TEST_ASSERT_TRUE(h.valid());
    for (int i = 0; i < 2000; ++i) h.step(flying(i * 10, 0.39f), 0.01f);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(1.5f * 0.26f + 1e-6f, h.value());
    h.onTakeoff();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.26f, h.value());
    TEST_ASSERT_FALSE(h.valid());
}

void test_split_without_baro_uses_tau_4() {
    HoverEstimator h;
    h.configure(0.23f);
    h.onTakeoff();
    HoverInput in = flying(0, 0.30f);
    in.inertial_valid = false;
    h.step(in, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.23f + (0.01f / 4.0f) * 0.07f, h.value());
}

void test_split_with_baro_vario_gate() {
    HoverEstimator h;
    h.configure(0.23f);
    h.onTakeoff();
    // Climbing at 1 m/s: frames every 100 ms, +10 cm each.
    for (uint32_t k = 0; k < 10; ++k) {
        HoverInput in = flying(k * 100, 0.30f);
        in.inertial_valid = false;
        in.alt_valid = true;
        in.alt_cm = static_cast<int16_t>(k * 10);
        in.alt_sample_count = k + 1;
        h.step(in, 0.01f);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.23f, h.value());
    // Steady: same altitude for 4 frames.
    for (uint32_t k = 10; k < 15; ++k) {
        HoverInput in = flying(k * 100, 0.30f);
        in.inertial_valid = false;
        in.alt_valid = true;
        in.alt_cm = 100;
        in.alt_sample_count = k + 1;
        h.step(in, 0.01f);
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(0.23f, h.value());
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_converges_within_5_percent_in_3_s);
    RUN_TEST(test_each_gate_term_blocks_learning);
    RUN_TEST(test_clamp_and_valid_timing_and_reset);
    RUN_TEST(test_split_without_baro_uses_tau_4);
    RUN_TEST(test_split_with_baro_vario_gate);
    return UNITY_END();
}
