#include <unity.h>
#include "tg_unity_float.h"
#include <initializer_list>
#include <cmath>
#include "attitude_controller.h"
#include "mahony_filter.h"

using namespace tg;

static constexpr float kDeg = 0.017453292f;

static Vec3 restingForce(float roll, float pitch) {
    // f_body = R^T * (0, 0, -1) for the ZYX attitude (yaw 0).
    return Vec3{std::sin(pitch), -std::sin(roll) * std::cos(pitch), -std::cos(roll) * std::cos(pitch)};
}

void setUp() {}
void tearDown() {}

void test_static_level() {
    MahonyFilter m;
    m.reset(Vec3{0, 0, -1});
    for (int i = 0; i < 2000; ++i) m.update(Vec3{0, 0, 0}, Vec3{0, 0, -1}, 0.001f);
    float r, p, y;
    m.euler(r, p, y);
    TEST_ASSERT_FLOAT_WITHIN(0.1f * kDeg, 0.0f, r);
    TEST_ASSERT_FLOAT_WITHIN(0.1f * kDeg, 0.0f, p);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, m.aUp(Vec3{0, 0, -1}));
}

void test_reset_from_tilted_accel_and_convergence() {
    const Vec3 f = restingForce(20.0f * kDeg, -20.0f * kDeg);
    MahonyFilter m;
    m.reset(f);
    float r, p, y;
    m.euler(r, p, y);
    TEST_ASSERT_FLOAT_WITHIN(1.0f * kDeg, 20.0f * kDeg, r);
    TEST_ASSERT_FLOAT_WITHIN(1.0f * kDeg, -20.0f * kDeg, p);
    // From level, the fast gain pulls the estimate to 20 degrees within 1 s.
    MahonyFilter n;
    n.reset(Vec3{0, 0, -1});
    n.setGain(10.0f);
    for (int i = 0; i < 1000; ++i) n.update(Vec3{0, 0, 0}, f, 0.001f);
    n.euler(r, p, y);
    TEST_ASSERT_FLOAT_WITHIN(1.0f * kDeg, 20.0f * kDeg, r);
    TEST_ASSERT_FLOAT_WITHIN(1.0f * kDeg, -20.0f * kDeg, p);
}

void test_yaw_turn_90_deg_per_s() {
    MahonyFilter m;
    m.reset(Vec3{0, 0, -1});
    for (int i = 0; i < 1000; ++i) m.update(Vec3{0, 0, 90.0f * kDeg}, Vec3{0, 0, -1}, 0.001f);
    float r, p, y;
    m.euler(r, p, y);
    TEST_ASSERT_FLOAT_WITHIN(1.0f * kDeg, 90.0f * kDeg, y);   // clockwise from above is positive
    TEST_ASSERT_FLOAT_WITHIN(0.5f * kDeg, 0.0f, r);
}

void test_gyro_roll_integration_sign() {
    MahonyFilter m;
    m.reset(Vec3{0, 0, -1});
    m.setGain(0.0f);
    for (int i = 0; i < 200; ++i) m.update(Vec3{0.5f, 0, 0}, Vec3{0, 0, -1}, 0.001f);
    float r, p, y;
    m.euler(r, p, y);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.1f, r);   // positive x rate: right side down
}

void test_accel_rejected_outside_gate() {
    for (float norm : {0.84f, 1.16f}) {
        MahonyFilter m;
        m.reset(Vec3{0, 0, -1});
        m.setGain(10.0f);
        const Vec3 f = restingForce(20.0f * kDeg, 0.0f);
        const Vec3 scaled{f.x * norm, f.y * norm, f.z * norm};
        for (int i = 0; i < 1000; ++i) m.update(Vec3{0, 0, 0}, scaled, 0.001f);
        float r, p, y;
        m.euler(r, p, y);
        TEST_ASSERT_FLOAT_WITHIN(0.01f * kDeg, 0.0f, r);
    }
    MahonyFilter in_gate;
    in_gate.reset(Vec3{0, 0, -1});
    in_gate.setGain(10.0f);
    const Vec3 f = restingForce(20.0f * kDeg, 0.0f);
    for (int i = 0; i < 1000; ++i) in_gate.update(Vec3{0, 0, 0}, Vec3{f.x * 1.14f, f.y * 1.14f, f.z * 1.14f}, 0.001f);
    float r, p, y;
    in_gate.euler(r, p, y);
    TEST_ASSERT_FLOAT_WITHIN(1.0f * kDeg, 20.0f * kDeg, r);
}

void test_quaternion_norm_kept() {
    MahonyFilter m;
    m.reset(Vec3{0.1f, 0.2f, -0.97f});
    for (int i = 0; i < 20000; ++i) m.update(Vec3{1.0f, -2.0f, 3.0f}, Vec3{0.3f, -0.1f, -0.95f}, 0.001f);
    const Quat q = m.q();
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z));
}

void test_angle_loop_signs_and_clamp() {
    AttitudeController c;
    c.setGain(6.0f);
    AngleLoopInput in{};
    in.q = Quat{1, 0, 0, 0};
    in.roll_sp_rad = 10.0f * kDeg;
    Vec3 w = c.rateSetpoint(in);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 2.0f * 6.0f * std::sin(5.0f * kDeg), w.x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, w.y);
    in.roll_sp_rad = 0.0f;
    in.pitch_sp_rad = -10.0f * kDeg;
    w = c.rateSetpoint(in);
    TEST_ASSERT_LESS_THAN_FLOAT(0.0f, w.y);
    in.pitch_sp_rad = 0.0f;
    in.yaw_rate_sp_rad_s = 1.0f;
    w = c.rateSetpoint(in);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, w.z);
    c.setGain(12.0f);
    in.yaw_rate_sp_rad_s = 0.0f;
    in.roll_sp_rad = 1.5f;
    w = c.rateSetpoint(in);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.49f, w.x);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_static_level);
    RUN_TEST(test_reset_from_tilted_accel_and_convergence);
    RUN_TEST(test_yaw_turn_90_deg_per_s);
    RUN_TEST(test_gyro_roll_integration_sign);
    RUN_TEST(test_accel_rejected_outside_gate);
    RUN_TEST(test_quaternion_norm_kept);
    RUN_TEST(test_angle_loop_signs_and_clamp);
    return UNITY_END();
}
