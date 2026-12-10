#include <unity.h>
#include "battery_monitor.h"

using namespace tg;

static BatteryConfig cfg(TargetType t) { return BatteryConfig{t, 7000, 6600, 6000, 7400, 60, 0.80f}; }

struct Feed {
    BatteryMonitor m;
    BatteryInput in{};
    BatteryState st{};
    uint32_t now = 0;
    explicit Feed(TargetType t) {
        m.configure(cfg(t));
        in.vbat_valid = true;
        in.vbat_mv = 8000;
        in.vbat_fast_mv = 8000;
        in.u_mean = 0.0f;
    }
    // One tick; a new sample when sample is true.
    BatteryState tick(bool sample) {
        if (sample) ++in.vbat_sample_count;
        in.now_ms = now;
        st = m.step(in, 0.01f);
        now += 10;
        return st;
    }
};

void setUp() {}
void tearDown() {}

void test_e17_e18_numbers() {
    // u_mean 0.26 at 7.6 V: 0.20 + 49.6 * 0.26^1.7 * 7.6 / 8.3 = 4.79 A.
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 4.79f, batteryCurrentModelA(0.26f, 7600));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.20f, batteryCurrentModelA(0.0f, 7600));
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.20f + 49.6f * 8.0f / 8.3f, batteryCurrentModelA(1.0f, 8000));
    Feed f(TargetType::SINGLE_ESP32);
    f.in.vbat_mv = 7600;
    f.in.u_mean = 0.26f;
    f.tick(true);
    TEST_ASSERT_UINT_WITHIN(2, 479, f.st.i_est_ca);
    TEST_ASSERT_UINT_WITHIN(2, 7600 + 287, f.st.vbat_comp_mv);   // 60 mOhm * 4.79 A
}

void test_split_uses_current_sensor_when_present() {
    Feed f(TargetType::SPLIT_FC);
    f.in.vbat_mv = 7400;
    f.in.current_valid = true;
    f.in.current_ca = 510;
    f.tick(true);
    TEST_ASSERT_EQUAL_UINT16(510, f.st.i_est_ca);
    TEST_ASSERT_UINT_WITHIN(1, 7400 + 306, f.st.vbat_comp_mv);
}

void test_arm_minimum_and_invalid() {
    BatteryMonitor m;
    m.configure(cfg(TargetType::SINGLE_ESP32));
    BatteryInput in{};
    BatteryState s = m.step(in, 0.01f);
    TEST_ASSERT_FALSE(s.valid);
    TEST_ASSERT_TRUE(s.below_arm_min);
    in.vbat_valid = true;
    in.vbat_mv = 7390;
    in.vbat_fast_mv = 7390;
    in.vbat_sample_count = 1;
    s = m.step(in, 0.01f);
    TEST_ASSERT_TRUE(s.valid);
    TEST_ASSERT_FALSE(s.below_arm_min);   // 7390 + 12 mV of compensation at idle current
    in.vbat_mv = 7380;
    in.vbat_sample_count = 2;
    s = m.step(in, 0.01f);
    TEST_ASSERT_TRUE(s.below_arm_min);
}

void test_warn_qualifies_after_2000_ms_and_cancels() {
    Feed f(TargetType::SINGLE_ESP32);
    f.in.vbat_mv = 6950;
    for (int i = 0; i < 200; ++i) f.tick(i % 2 == 0);
    TEST_ASSERT_FALSE(f.st.warn);
    f.tick(true);
    TEST_ASSERT_TRUE(f.st.warn);
    TEST_ASSERT_EQUAL_UINT8(1, f.st.new_event);
    f.tick(true);
    TEST_ASSERT_EQUAL_UINT8(0, f.st.new_event);   // once
    // A sample at or above the threshold cancels a running timer.
    Feed g(TargetType::SINGLE_ESP32);
    g.in.vbat_mv = 6950;
    for (int i = 0; i < 150; ++i) g.tick(true);
    g.in.vbat_mv = 7000;
    g.tick(true);
    g.in.vbat_mv = 6950;
    for (int i = 0; i < 150; ++i) g.tick(true);
    TEST_ASSERT_FALSE(g.st.warn);
}

void test_land_1500_crit_500_rail_300() {
    Feed f(TargetType::SINGLE_ESP32);
    f.in.vbat_mv = 6500;
    for (int i = 0; i < 150; ++i) f.tick(true);
    TEST_ASSERT_FALSE(f.st.land);
    f.tick(true);
    TEST_ASSERT_TRUE(f.st.land);
    TEST_ASSERT_EQUAL_UINT8(2, f.st.new_event);
    TEST_ASSERT_FALSE(f.st.warn);   // warn needs 2000 ms
    Feed c(TargetType::SINGLE_ESP32);
    c.in.vbat_mv = 5950;
    c.in.vbat_fast_mv = 5950;
    for (int i = 0; i < 50; ++i) c.tick(true);
    TEST_ASSERT_FALSE(c.st.crit);
    c.tick(true);
    TEST_ASSERT_TRUE(c.st.crit);
    TEST_ASSERT_EQUAL_UINT8(3, c.st.new_event);
    Feed r(TargetType::SINGLE_ESP32);
    r.in.vbat_mv = 4900;
    r.in.u_mean = 1.0f;   // huge compensation: only the rail row can fire
    r.in.vbat_fast_mv = 4900;
    for (int i = 0; i < 30; ++i) r.tick(true);
    TEST_ASSERT_FALSE(r.st.crit);
    r.tick(true);
    TEST_ASSERT_TRUE(r.st.crit);
}

void test_warn_and_land_pause_above_12_a() {
    Feed f(TargetType::SINGLE_ESP32);
    f.in.vbat_mv = 6450;   // V_comp below land with idle current
    for (int i = 0; i < 100; ++i) f.tick(true);
    f.in.u_mean = 0.55f;   // about 14 A: timers pause, samples ignored
    f.in.vbat_mv = 5900;   // even though V_comp is now high, the land timer is not cancelled
    for (int i = 0; i < 300; ++i) f.tick(true);
    TEST_ASSERT_FALSE(f.st.land);
    TEST_ASSERT_GREATER_THAN(1200, f.st.i_est_ca);
    f.in.u_mean = 0.0f;
    f.in.vbat_mv = 6450;
    for (int i = 0; i < 49; ++i) f.tick(true);
    TEST_ASSERT_FALSE(f.st.land);
    f.tick(true);
    f.tick(true);
    TEST_ASSERT_TRUE(f.st.land);
}

void test_split_two_frame_rule() {
    Feed f(TargetType::SPLIT_FC);
    f.in.vbat_mv = 5900;
    f.in.vbat_fast_mv = 5900;
    f.tick(true);   // one frame only
    for (int i = 0; i < 100; ++i) f.tick(false);
    TEST_ASSERT_FALSE(f.st.crit);
    f.tick(true);   // the second frame
    TEST_ASSERT_TRUE(f.st.crit);
}

void test_sag_ceiling_falls_and_recovers() {
    Feed f(TargetType::SINGLE_ESP32);
    f.in.vbat_mv = 6000;
    f.in.vbat_fast_mv = 5600;   // halfway between 5800 and 5400
    f.tick(true);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.65f, f.st.thr_ceiling);
    TEST_ASSERT_TRUE(f.st.ceiling_active);
    TEST_ASSERT_TRUE(f.st.ceiling_event);
    f.in.vbat_fast_mv = 5300;
    f.tick(true);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.50f, f.st.thr_ceiling);
    TEST_ASSERT_FALSE(f.st.ceiling_event);   // at most one per 1000 ms
    for (int i = 0; i < 98; ++i) f.tick(true);
    f.tick(true);
    TEST_ASSERT_TRUE(f.st.ceiling_event);    // fell since the last event, 1000 ms later
    f.in.vbat_fast_mv = 7000;
    f.tick(true);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.502f, f.st.thr_ceiling);   // recovers at 0.2 per second
    for (int i = 0; i < 149; ++i) f.tick(true);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.80f, f.st.thr_ceiling);
    TEST_ASSERT_FALSE(f.st.ceiling_active);
}

void test_latches_clear_on_disarm() {
    Feed f(TargetType::SINGLE_ESP32);
    f.in.vbat_mv = 6500;
    for (int i = 0; i < 300; ++i) f.tick(true);
    TEST_ASSERT_TRUE(f.st.warn);
    TEST_ASSERT_TRUE(f.st.land);
    f.m.clearLatches();
    f.in.vbat_mv = 8000;
    f.tick(true);
    TEST_ASSERT_FALSE(f.st.warn);
    TEST_ASSERT_FALSE(f.st.land);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_e17_e18_numbers);
    RUN_TEST(test_split_uses_current_sensor_when_present);
    RUN_TEST(test_arm_minimum_and_invalid);
    RUN_TEST(test_warn_qualifies_after_2000_ms_and_cancels);
    RUN_TEST(test_land_1500_crit_500_rail_300);
    RUN_TEST(test_warn_and_land_pause_above_12_a);
    RUN_TEST(test_split_two_frame_rule);
    RUN_TEST(test_sag_ceiling_falls_and_recovers);
    RUN_TEST(test_latches_clear_on_disarm);
    return UNITY_END();
}
