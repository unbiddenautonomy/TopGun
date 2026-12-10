#include <unity.h>
#include "link_monitor.h"

using namespace tg;

void setUp() {}
void tearDown() {}

void test_delay_estimator_min_tracking() {
    DelayEstimator d;
    d.reset();
    TEST_ASSERT_EQUAL_UINT16(0, d.update(1000, 500));     // d = 500 is the first minimum
    TEST_ASSERT_EQUAL_UINT16(20, d.update(1100, 580));    // d = 520
    TEST_ASSERT_EQUAL_UINT16(0, d.update(1200, 710));     // d = 490, new minimum
    TEST_ASSERT_EQUAL_UINT16(160, d.update(1300, 650));   // d = 650
}

void test_delay_estimator_window_forgets_old_minimum() {
    DelayEstimator d;
    d.reset();
    d.update(0, 0);              // d = 0
    d.update(100, 0);            // d = 100
    // Two bucket rotations later the old minimum is gone, so a clock offset change is absorbed.
    d.update(5000, 4800);        // rotation 1, d = 200
    const uint16_t e = d.update(10001, 9801);   // rotation 2, d = 200
    TEST_ASSERT_EQUAL_UINT16(0, e);
}

void test_delay_estimator_negative_delay_and_saturation() {
    DelayEstimator d;
    d.reset();
    TEST_ASSERT_EQUAL_UINT16(0, d.update(1000, 2000));        // d = -1000 is a valid minimum (clock offset)
    TEST_ASSERT_EQUAL_UINT16(500, d.update(1500, 2000));      // d = -500
    TEST_ASSERT_EQUAL_UINT16(65535, d.update(2000, 0u - 100000u));   // d - d_min above 65535 saturates
}

void test_loss_from_sequence_gaps() {
    LinkMonitor m;
    m.reset();
    uint32_t t = 10000;
    uint16_t seq = 0;
    for (int i = 0; i < 50; ++i) {   // 1000 ms at 50 Hz, every 5th missing
        seq = static_cast<uint16_t>(seq + 1);
        if (i % 5 == 4) { t += 20; continue; }
        m.onSetpoint(seq, t, true, true);
        t += 20;
    }
    const uint16_t loss = m.lossPermille(t);
    TEST_ASSERT_UINT_WITHIN(40, 200, loss);
}

void test_no_loss_when_all_arrive_and_old_buckets_expire() {
    LinkMonitor m;
    m.reset();
    uint32_t t = 0;
    for (uint16_t s = 1; s <= 50; ++s) { m.onSetpoint(s, t, true, true); t += 20; }
    TEST_ASSERT_EQUAL_UINT16(0, m.lossPermille(t));
    // A burst of loss followed by 1100 ms without anything: the window holds nothing, loss is 0.
    m.onSetpoint(100, t, true, true);
    TEST_ASSERT_GREATER_THAN(0, m.lossPermille(t));
    TEST_ASSERT_EQUAL_UINT16(0, m.lossPermille(t + 1100));
}

void test_fresh_pilot_count_200ms() {
    LinkMonitor m;
    m.reset();
    for (uint16_t s = 1; s <= 10; ++s) m.onSetpoint(s, 1000 + s * 20, true, true);
    TEST_ASSERT_EQUAL_UINT8(10, m.freshPilotCount200(1200));
    TEST_ASSERT_EQUAL_UINT8(6, m.freshPilotCount200(1300));   // 1100 to 1200: 200 ms old counts
    TEST_ASSERT_EQUAL_UINT8(5, m.freshPilotCount200(1310));
    m.onSetpoint(11, 1300, true, false);    // planner: not counted
    m.onSetpoint(12, 1310, false, true);    // stale: not counted
    TEST_ASSERT_EQUAL_UINT8(5, m.freshPilotCount200(1310));
    TEST_ASSERT_EQUAL_UINT8(0, m.freshPilotCount200(5000));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_delay_estimator_min_tracking);
    RUN_TEST(test_delay_estimator_window_forgets_old_minimum);
    RUN_TEST(test_delay_estimator_negative_delay_and_saturation);
    RUN_TEST(test_loss_from_sequence_gaps);
    RUN_TEST(test_no_loss_when_all_arrive_and_old_buckets_expire);
    RUN_TEST(test_fresh_pilot_count_200ms);
    return UNITY_END();
}
