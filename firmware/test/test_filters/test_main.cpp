#include <unity.h>
#include "filters.h"

using namespace tg;

void setUp() {}
void tearDown() {}

void test_pt1_alpha_values() {
    Pt1 a;
    a.setCutoff(100.0f, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, 0.386f, a.alpha());
    Pt1 b;
    b.setCutoff(60.0f, 0.001f);
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, 0.274f, b.alpha());
}

void test_pt1_step_response() {
    Pt1 f;
    f.setCutoff(10.0f, 0.01f);
    f.reset(0.0f);
    const float a = f.alpha();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, a, f.apply(1.0f));
    for (int i = 0; i < 200; ++i) f.apply(1.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, f.value());
}

void test_slew_limiter() {
    SlewLimiter s;
    s.reset(0.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.02f, s.apply(1.0f, 2.0f, 3.0f, 0.01f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.01f, s.apply(-1.0f, 2.0f, 3.0f, 0.01f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, s.apply(0.0f, 2.0f, 3.0f, 0.01f));
}

void test_boxcar_mean() {
    Boxcar<16> b;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, b.mean());
    for (int i = 1; i <= 4; ++i) b.push(static_cast<float>(i));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.5f, b.mean());
    TEST_ASSERT_FALSE(b.full());
    for (int i = 0; i < 16; ++i) b.push(10.0f);
    TEST_ASSERT_TRUE(b.full());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 10.0f, b.mean());
    b.push(26.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 11.0f, b.mean());
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_pt1_alpha_values);
    RUN_TEST(test_pt1_step_response);
    RUN_TEST(test_slew_limiter);
    RUN_TEST(test_boxcar_mean);
    return UNITY_END();
}
