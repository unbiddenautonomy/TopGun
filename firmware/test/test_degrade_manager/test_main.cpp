#include <unity.h>
#include "degrade_manager.h"

using namespace tg;

static DegradeInputs good(uint32_t now) {
    DegradeInputs in{};
    in.now_ms = now;
    in.state = FlightState::MANUAL_FLIGHT;
    in.heap_free_bytes = 120 * 1024;
    in.heap_largest_block_bytes = 60 * 1024;
    in.temp_c = 50;
    return in;
}

struct Run {
    DegradeManager dm;
    uint32_t now = 0;
    DegradeOutputs out{};
    explicit Run(TargetType t) : dm(t) {}
    DegradeOutputs step(DegradeInputs in) { in.now_ms = now; out = dm.step(in); now += 200; return out; }
    void steps(const DegradeInputs& in, int n) { for (int i = 0; i < n; ++i) step(in); }
};

void setUp() {}
void tearDown() {}

void test_send_fail_raises_one_level_per_second_to_two() {
    Run r(TargetType::SPLIT_FC);
    DegradeInputs in = good(0);
    in.chunk_fail_permille = 51;
    r.steps(in, 5);   // 0 .. 800 ms
    TEST_ASSERT_EQUAL_UINT8(0, r.dm.level());
    r.step(in);       // 1000 ms
    TEST_ASSERT_EQUAL_UINT8(1, r.out.level);
    TEST_ASSERT_TRUE(r.out.changed);
    TEST_ASSERT_EQUAL_UINT8(degrade_trigger::SEND_FAIL, r.out.trigger);
    r.steps(in, 5);
    TEST_ASSERT_EQUAL_UINT8(2, r.dm.level());
    r.steps(in, 20);
    TEST_ASSERT_EQUAL_UINT8(2, r.dm.level());   // at most 2
}

void test_send_time_trigger() {
    Run r(TargetType::SPLIT_FC);
    DegradeInputs in = good(0);
    in.frame_send_ms_mean = 36;
    r.steps(in, 6);
    TEST_ASSERT_EQUAL_UINT8(1, r.dm.level());
    TEST_ASSERT_EQUAL_UINT8(degrade_trigger::SEND_TIME, r.out.trigger);
}

void test_rssi_levels_after_2000_ms() {
    Run r(TargetType::SPLIT_FC);
    DegradeInputs in = good(0);
    in.station_connected = true;
    in.rssi_dbm = -80;
    r.steps(in, 10);
    TEST_ASSERT_EQUAL_UINT8(0, r.dm.level());
    r.step(in);
    TEST_ASSERT_EQUAL_UINT8(1, r.dm.level());
    TEST_ASSERT_EQUAL_UINT8(degrade_trigger::RSSI, r.out.trigger);
    in.rssi_dbm = -86;
    r.steps(in, 11);
    TEST_ASSERT_EQUAL_UINT8(2, r.dm.level());
    Run u(TargetType::SPLIT_FC);
    in.station_connected = false;   // SoftAP: no station RSSI
    u.steps(in, 30);
    TEST_ASSERT_EQUAL_UINT8(0, u.dm.level());
}

void test_setpoint_loss_level_1() {
    Run r(TargetType::SINGLE_ESP32);
    DegradeInputs in = good(0);
    in.sp_loss_permille = 201;
    r.steps(in, 6);
    TEST_ASSERT_EQUAL_UINT8(1, r.dm.level());
    TEST_ASSERT_EQUAL_UINT8(degrade_trigger::SP_LOSS, r.out.trigger);
}

void test_heap_rows_are_immediate() {
    struct Row { uint32_t heap, block; uint8_t level; uint8_t trig; };
    const Row rows[] = {
        {63 * 1024, 60 * 1024, 2, degrade_trigger::HEAP},
        {39 * 1024, 30 * 1024, 3, degrade_trigger::HEAP},
        {23 * 1024, 20 * 1024, 4, degrade_trigger::HEAP},
        {100 * 1024, 15 * 1024, 3, degrade_trigger::HEAP_BLOCK},
    };
    for (const Row& row : rows) {
        Run r(TargetType::SPLIT_FC);
        DegradeInputs in = good(0);
        in.heap_free_bytes = row.heap;
        in.heap_largest_block_bytes = row.block;
        r.step(in);
        TEST_ASSERT_EQUAL_UINT8(row.level, r.out.level);
        TEST_ASSERT_EQUAL_UINT8(row.trig, r.out.trigger);
    }
}

void test_control_loop_rows_single_and_crsf_split() {
    Run r(TargetType::SINGLE_ESP32);
    DegradeInputs in = good(0);
    in.ctrl_overruns_1s = 5;
    r.step(in);
    TEST_ASSERT_EQUAL_UINT8(2, r.out.level);
    TEST_ASSERT_EQUAL_UINT8(degrade_trigger::CTRL_OVERRUN, r.out.trigger);
    Run g(TargetType::SINGLE_ESP32);
    in = good(0);
    in.ctrl_max_gap_us = 5000;
    g.step(in);
    TEST_ASSERT_EQUAL_UINT8(3, g.out.level);
    TEST_ASSERT_EQUAL_UINT8(degrade_trigger::CTRL_GAP, g.out.trigger);
    in.ctrl_max_gap_us = 0;
    g.steps(in, 24);   // held for 5000 ms
    TEST_ASSERT_EQUAL_UINT8(3, g.dm.level());
    Run s(TargetType::SPLIT_FC);
    in = good(0);
    in.ctrl_overruns_1s = 5;
    s.step(in);
    TEST_ASSERT_EQUAL_UINT8(degrade_trigger::CRSF_LATE, s.out.trigger);
}

void test_temperature_rows() {
    Run r(TargetType::SPLIT_FC);
    DegradeInputs in = good(0);
    in.temp_c = 85;
    r.step(in);
    TEST_ASSERT_EQUAL_UINT8(2, r.out.level);
    in.temp_c = 95;
    r.step(in);
    TEST_ASSERT_EQUAL_UINT8(3, r.out.level);
    TEST_ASSERT_EQUAL_UINT8(degrade_trigger::TEMP, r.out.trigger);
}

void test_recovery_one_level_per_5000_ms() {
    Run r(TargetType::SPLIT_FC);
    DegradeInputs in = good(0);
    in.heap_free_bytes = 39 * 1024;
    r.step(in);
    TEST_ASSERT_EQUAL_UINT8(3, r.dm.level());
    in = good(0);
    r.steps(in, 25);   // clear timer starts at the first clear step: 25 steps = 4800 ms
    TEST_ASSERT_EQUAL_UINT8(3, r.dm.level());
    r.step(in);
    TEST_ASSERT_EQUAL_UINT8(2, r.out.level);
    TEST_ASSERT_EQUAL_UINT8(degrade_trigger::RECOVERY, r.out.trigger);
    r.steps(in, 25);
    TEST_ASSERT_EQUAL_UINT8(1, r.dm.level());
    r.steps(in, 25);
    TEST_ASSERT_EQUAL_UINT8(0, r.dm.level());
}

void test_level_4_clears_only_in_disarmed_safe() {
    Run r(TargetType::SPLIT_FC);
    DegradeInputs in = good(0);
    in.heap_free_bytes = 20 * 1024;
    r.step(in);
    TEST_ASSERT_TRUE(r.out.resource_critical);
    in = good(0);
    r.steps(in, 100);
    TEST_ASSERT_EQUAL_UINT8(4, r.dm.level());
    in.state = FlightState::DISARMED_SAFE;
    r.steps(in, 26);
    TEST_ASSERT_EQUAL_UINT8(3, r.dm.level());
}

void test_effects_per_level() {
    Run r(TargetType::SPLIT_FC);
    DegradeInputs in = good(0);
    DegradeOutputs o = r.step(in);
    TEST_ASSERT_EQUAL_UINT8(0xFF, o.forced_profile);
    TEST_ASSERT_TRUE(o.video_enabled);
    TEST_ASSERT_TRUE(o.sd_allowed);
    in.sp_loss_permille = 300;
    r.steps(in, 6);
    o = r.out;
    TEST_ASSERT_EQUAL_UINT8(1, o.level);
    TEST_ASSERT_EQUAL_UINT8(0, o.forced_profile);
    TEST_ASSERT_EQUAL_UINT8(4, o.quality_offset);
    TEST_ASSERT_TRUE(o.sd_allowed);
    in.heap_free_bytes = 60 * 1024;
    o = r.step(in);
    TEST_ASSERT_EQUAL_UINT8(2, o.level);
    TEST_ASSERT_EQUAL_UINT8(10, o.fps_cap);
    TEST_ASSERT_EQUAL_UINT8(8, o.quality_offset);
    TEST_ASSERT_FALSE(o.sd_allowed);
    in.heap_free_bytes = 30 * 1024;
    o = r.step(in);
    TEST_ASSERT_FALSE(o.video_enabled);
    TEST_ASSERT_FALSE(o.resource_critical);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_send_fail_raises_one_level_per_second_to_two);
    RUN_TEST(test_send_time_trigger);
    RUN_TEST(test_rssi_levels_after_2000_ms);
    RUN_TEST(test_setpoint_loss_level_1);
    RUN_TEST(test_heap_rows_are_immediate);
    RUN_TEST(test_control_loop_rows_single_and_crsf_split);
    RUN_TEST(test_temperature_rows);
    RUN_TEST(test_recovery_one_level_per_5000_ms);
    RUN_TEST(test_level_4_clears_only_in_disarmed_safe);
    RUN_TEST(test_effects_per_level);
    return UNITY_END();
}
