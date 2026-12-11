#include <unity.h>
#include "tg_unity_float.h"
#include "rate_pid.h"

using namespace tg;

void setUp() {}
void tearDown() {}

void test_p_term() {
    RatePid p;
    p.configure(PidGains{0.03f, 0.0f, 0.0f}, 0.15f, 0.35f, 60.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.03f, p.step(1.0f, 0.0f, 0.001f, true, false));
}

void test_i_term_and_clamp() {
    RatePid p;
    p.configure(PidGains{0.0f, 0.15f, 0.0f}, 0.15f, 0.35f, 60.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.00015f, p.step(1.0f, 0.0f, 0.001f, true, false));
    for (int i = 0; i < 2000; ++i) p.step(1.0f, 0.0f, 0.001f, true, false);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.15f, p.integrator());
}

void test_i_freeze_when_not_allowed_or_saturated_same_sign() {
    RatePid p;
    p.configure(PidGains{0.0f, 0.15f, 0.0f}, 0.15f, 0.35f, 60.0f);
    p.step(1.0f, 0.0f, 0.001f, false, false);
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, 0.0f, p.integrator());
    p.step(1.0f, 0.0f, 0.001f, true, false);
    const float i1 = p.integrator();
    p.step(1.0f, 0.0f, 0.001f, true, true);     // saturated and e * I > 0: frozen
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, i1, p.integrator());
    p.step(-1.0f, 0.0f, 0.001f, true, true);    // opposite sign may unwind
    TEST_ASSERT_LESS_THAN_FLOAT(i1, p.integrator());
}

void test_d_term_on_measurement_no_kick() {
    RatePid p;
    p.configure(PidGains{0.0f, 0.0f, 0.0003f}, 0.15f, 0.35f, 60.0f);
    p.step(0.0f, 0.0f, 0.001f, true, false);
    // A setpoint step does nothing to D.
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, 0.0f, p.step(5.0f, 0.0f, 0.001f, true, false));
    // A measurement step does: D = -Kd * alpha * dw / dt.
    const float out = p.step(5.0f, 1.0f, 0.001f, true, false);
    Pt1 f;
    f.setCutoff(60.0f, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.0003f * f.alpha() * 1.0f / 0.001f, out);
}

void test_output_clamp_and_reset() {
    RatePid p;
    p.configure(PidGains{1.0f, 0.15f, 0.0f}, 0.15f, 0.25f, 60.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, p.step(10.0f, 0.0f, 0.001f, true, false));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.25f, p.step(-10.0f, 0.0f, 0.001f, true, false));
    p.step(10.0f, 0.0f, 0.001f, true, false);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, p.integrator());
    p.reset();
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, 0.0f, p.integrator());
    // After a reset the derivative history restarts: no D spike on the first sample.
    RatePid d;
    d.configure(PidGains{0.0f, 0.0f, 0.0003f}, 0.15f, 0.35f, 60.0f);
    d.step(0.0f, 0.0f, 0.001f, true, false);
    d.reset();
    TEST_ASSERT_FLOAT_WITHIN(1e-9f, 0.0f, d.step(0.0f, 3.0f, 0.001f, true, false));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_p_term);
    RUN_TEST(test_i_term_and_clamp);
    RUN_TEST(test_i_freeze_when_not_allowed_or_saturated_same_sign);
    RUN_TEST(test_d_term_on_measurement_no_kick);
    RUN_TEST(test_output_clamp_and_reset);
    return UNITY_END();
}
