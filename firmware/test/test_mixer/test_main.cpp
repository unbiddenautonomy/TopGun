#include <unity.h>
#include "tg_unity_float.h"
#include <cmath>
#include "quad_x_mixer.h"

using namespace tg;

void setUp() {}
void tearDown() {}

static MixOutput mix(float thr, float r, float p, float y, float k_v = 1.0f, float u_max = 0.8f) {
    return QuadXMixer::mix(MixInput{thr, r, p, y, k_v, u_max});
}

void test_signs_pure_roll_pitch_yaw() {
    // Positive roll (right side down): more thrust on the left (M3, M4).
    MixOutput o = mix(0.4f, 0.1f, 0.0f, 0.0f);
    TEST_ASSERT_LESS_THAN_FLOAT(0.4f, o.u[0]);
    TEST_ASSERT_LESS_THAN_FLOAT(0.4f, o.u[1]);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.4f, o.u[2]);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.4f, o.u[3]);
    // Positive pitch (nose up): more thrust at the front (M2, M4).
    o = mix(0.4f, 0.0f, 0.1f, 0.0f);
    TEST_ASSERT_LESS_THAN_FLOAT(0.4f, o.u[0]);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.4f, o.u[1]);
    TEST_ASSERT_LESS_THAN_FLOAT(0.4f, o.u[2]);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.4f, o.u[3]);
    // Positive yaw (clockwise): counter-clockwise props (M2, M3) speed up.
    o = mix(0.4f, 0.0f, 0.0f, 0.1f);
    TEST_ASSERT_LESS_THAN_FLOAT(0.4f, o.u[0]);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.4f, o.u[1]);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.4f, o.u[2]);
    TEST_ASSERT_LESS_THAN_FLOAT(0.4f, o.u[3]);
    TEST_ASSERT_FALSE(o.saturated);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, o.u[1]);
}

void test_k_v_scales_everything() {
    const MixOutput o = mix(0.3f, 0.05f, 0.0f, 0.0f, 1.2f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.36f + 0.06f, o.u[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.36f - 0.06f, o.u[0]);
}

void test_outputs_stay_in_range_for_random_inputs() {
    uint32_t seed = 12345;
    auto rnd = [&seed](float lo, float hi) {
        seed = seed * 1664525u + 1013904223u;
        return lo + (hi - lo) * static_cast<float>(seed >> 8) / 16777216.0f;
    };
    for (int i = 0; i < 10000; ++i) {
        const float u_max = rnd(0.4f, 1.0f);
        const MixOutput o = mix(rnd(0.0f, 1.0f), rnd(-0.35f, 0.35f), rnd(-0.35f, 0.35f), rnd(-0.25f, 0.25f),
                                rnd(0.85f, 1.25f), u_max);
        for (int m = 0; m < 4; ++m) {
            TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(QuadXMixer::kUMin - 1e-6f, o.u[m]);
            TEST_ASSERT_LESS_OR_EQUAL_FLOAT(u_max + 1e-6f, o.u[m]);
        }
    }
}

void test_yaw_given_up_first() {
    // span = 0.745. Roll and pitch need 0.6, yaw would add 0.4: yaw is scaled, roll and pitch are kept.
    const MixOutput o = mix(0.4f, 0.15f, 0.15f, 0.2f);
    TEST_ASSERT_TRUE(o.saturated);
    const float roll_diff = (o.u[2] + o.u[3]) - (o.u[0] + o.u[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.0f * 0.15f, roll_diff);
    const float yaw_diff = (o.u[1] + o.u[2]) - (o.u[0] + o.u[3]);
    TEST_ASSERT_LESS_THAN_FLOAT(4.0f * 0.2f, yaw_diff);
    TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(0.0f, yaw_diff);
}

void test_roll_and_pitch_scaled_together_when_still_too_wide() {
    const MixOutput o = mix(0.4f, 0.3f, 0.2f, 0.1f);
    TEST_ASSERT_TRUE(o.saturated);
    const float roll_diff = (o.u[2] + o.u[3]) - (o.u[0] + o.u[1]);
    const float pitch_diff = (o.u[1] + o.u[3]) - (o.u[0] + o.u[2]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.5f, roll_diff / pitch_diff);   // ratio kept
    const float yaw_diff = (o.u[1] + o.u[2]) - (o.u[0] + o.u[3]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, yaw_diff);                 // yaw dropped
    float lo = o.u[0], hi = o.u[0];
    for (int i = 1; i < 4; ++i) { lo = std::fmin(lo, o.u[i]); hi = std::fmax(hi, o.u[i]); }
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.8f - QuadXMixer::kUMin, hi - lo);
}

void test_collective_moves_to_make_room() {
    MixOutput o = mix(0.06f, 0.05f, 0.0f, 0.0f);
    TEST_ASSERT_TRUE(o.saturated);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, QuadXMixer::kUMin, o.u[0]);
    o = mix(0.79f, 0.05f, 0.0f, 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.8f, o.u[2]);
    o = mix(0.4f, 0.0f, 0.0f, 0.0f);
    TEST_ASSERT_FALSE(o.saturated);
    o = mix(0.0f, 0.0f, 0.0f, 0.0f);   // idle floor
    for (int i = 0; i < 4; ++i) TEST_ASSERT_FLOAT_WITHIN(1e-6f, QuadXMixer::kUMin, o.u[i]);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_signs_pure_roll_pitch_yaw);
    RUN_TEST(test_k_v_scales_everything);
    RUN_TEST(test_outputs_stay_in_range_for_random_inputs);
    RUN_TEST(test_yaw_given_up_first);
    RUN_TEST(test_roll_and_pitch_scaled_together_when_still_too_wide);
    RUN_TEST(test_collective_moves_to_make_room);
    return UNITY_END();
}
