#include <unity.h>
#include "param_store.h"
#include "tg_testkit.h"

using namespace tg;
using namespace tg::test;

void setUp() {}
void tearDown() {}

void test_table_shape() {
    for (uint8_t i = 0; i < kParamCount; ++i) {
        const ParamDef& d = kParamTable[i];
        TEST_ASSERT_EQUAL_UINT8(i + 1, d.id);
        TEST_ASSERT_TRUE(d.min <= d.max);
        TEST_ASSERT_TRUE(paramValueAllowed(d, d.def_split) || !paramForTarget(d, TargetType::SPLIT_FC));
        TEST_ASSERT_TRUE(paramValueAllowed(d, d.def_single) || !paramForTarget(d, TargetType::SINGLE_ESP32));
    }
}

void test_defaults_per_target() {
    FakeParamBackend b;
    ParamStore split(b, TargetType::SPLIT_FC);
    ParamStore single(b, TargetType::SINGLE_ESP32);
    TEST_ASSERT_EQUAL_INT32(2300, split.value(ParamId::HOVER_THR_DEFAULT));
    TEST_ASSERT_EQUAL_INT32(2600, single.value(ParamId::HOVER_THR_DEFAULT));
    TEST_ASSERT_EQUAL_INT32(8000, split.value(ParamId::THR_CEIL));
    TEST_ASSERT_EQUAL_INT32(2, split.value(ParamId::FC_ATT_SIGNS));
    TEST_ASSERT_EQUAL_INT32(6000, single.value(ParamId::ANGLE_KP));
    TEST_ASSERT_EQUAL_INT32(3000, single.value(ParamId::FS_DESCEND_HOLD_MS));
    TEST_ASSERT_EQUAL_INT32(20000, single.value(ParamId::CAM_XCLK_KHZ));
    TEST_ASSERT_EQUAL_INT32(1, split.value(ParamId::CAM_ZOOM));
    TEST_ASSERT_EQUAL_INT32(1, single.value(ParamId::CAM_ZOOM));
}

void test_cam_zoom_is_live_and_one_or_two() {
    FakeParamBackend b;
    ParamStore p(b, TargetType::SPLIT_FC);
    int32_t cur = 0;
    TEST_ASSERT_EQUAL(CommandResult::OK, p.set(41, 2, FlightState::ASSISTED_TRACKING, cur));   // LIVE: in flight
    TEST_ASSERT_EQUAL_INT32(2, cur);
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, p.set(41, 3, FlightState::MANUAL_FLIGHT, cur));
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, p.set(41, 0, FlightState::MANUAL_FLIGHT, cur));
    TEST_ASSERT_EQUAL_INT32(2, p.value(ParamId::CAM_ZOOM));
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, p.set(44, 1, FlightState::DISARMED_SAFE, cur));  // past the table
}

void test_fc_msp_status_and_tof_standoff_are_live_split_switches() {
    FakeParamBackend b;
    ParamStore split(b, TargetType::SPLIT_FC);
    ParamStore single(b, TargetType::SINGLE_ESP32);
    int32_t cur = 0;
    TEST_ASSERT_EQUAL_INT32(1, split.value(ParamId::FC_MSP_STATUS));        // I-22 on by default
    TEST_ASSERT_EQUAL_INT32(1, split.value(ParamId::TOF_STANDOFF));         // I-9 on whenever the sensor is fitted
    TEST_ASSERT_EQUAL(CommandResult::OK, split.set(42, 0, FlightState::MANUAL_FLIGHT, cur));
    TEST_ASSERT_EQUAL(CommandResult::OK, split.set(43, 0, FlightState::ASSISTED_TRACKING, cur));
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, split.set(42, 2, FlightState::DISARMED_SAFE, cur));
    TEST_ASSERT_EQUAL(CommandResult::ERR_UNSUPPORTED, single.set(42, 0, FlightState::DISARMED_SAFE, cur));
    TEST_ASSERT_EQUAL(CommandResult::ERR_UNSUPPORTED, single.set(43, 0, FlightState::DISARMED_SAFE, cur));
}

void test_range_and_allowed_values() {
    FakeParamBackend b;
    ParamStore p(b, TargetType::SPLIT_FC);
    int32_t cur = 0;
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, p.set(5, 3999, FlightState::DISARMED_SAFE, cur));
    TEST_ASSERT_EQUAL_INT32(8000, cur);   // value is the current value
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, p.set(5, 10001, FlightState::DISARMED_SAFE, cur));
    TEST_ASSERT_EQUAL(CommandResult::OK, p.set(5, 4000, FlightState::DISARMED_SAFE, cur));
    TEST_ASSERT_EQUAL_INT32(4000, cur);
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, p.set(17, 15000, FlightState::DISARMED_SAFE, cur));
    TEST_ASSERT_EQUAL(CommandResult::OK, p.set(17, 16000, FlightState::DISARMED_SAFE, cur));
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, p.set(0, 1, FlightState::DISARMED_SAFE, cur));
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, p.set(44, 1, FlightState::DISARMED_SAFE, cur));
    int32_t v = 0;
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, p.get(44, v));
    TEST_ASSERT_EQUAL(CommandResult::OK, p.get(17, v));
    TEST_ASSERT_EQUAL_INT32(16000, v);
}

void test_live_against_non_live_by_state() {
    FakeParamBackend b;
    ParamStore p(b, TargetType::SINGLE_ESP32);
    int32_t cur = 0;
    const uint32_t g0 = p.generation();
    TEST_ASSERT_EQUAL(CommandResult::OK, p.set(1, 2500, FlightState::MANUAL_FLIGHT, cur));        // live
    TEST_ASSERT_EQUAL_UINT32(g0 + 1, p.generation());
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, p.set(9, 7100, FlightState::MANUAL_FLIGHT, cur));  // not live
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, p.set(14, 6, FlightState::ARMED_IDLE, cur));       // boot
    TEST_ASSERT_EQUAL(CommandResult::OK, p.set(9, 7100, FlightState::CALIBRATING, cur));
    TEST_ASSERT_EQUAL(CommandResult::OK, p.set(14, 6, FlightState::EMERGENCY_DISARMED, cur));
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, p.set(1, 2500, FlightState::BOOT, cur));
    TEST_ASSERT_EQUAL_UINT32(g0 + 3, p.generation());
}

void test_other_target_ids() {
    FakeParamBackend b;
    ParamStore split(b, TargetType::SPLIT_FC);
    ParamStore single(b, TargetType::SINGLE_ESP32);
    int32_t cur = 0;
    TEST_ASSERT_EQUAL(CommandResult::ERR_UNSUPPORTED, split.set(23, 1000, FlightState::DISARMED_SAFE, cur));
    TEST_ASSERT_EQUAL(CommandResult::ERR_UNSUPPORTED, single.set(38, 1, FlightState::DISARMED_SAFE, cur));
    TEST_ASSERT_EQUAL(CommandResult::OK, single.set(23, 1000, FlightState::DISARMED_SAFE, cur));
}

void test_load_missing_corrupt_and_out_of_range() {
    FakeParamBackend b;
    b.preset(1, 3000);
    b.preset(5, 99999);   // out of range: default
    b.preset(17, 12345);  // not an allowed value: default
    b.corrupt_id = 6;     // read error: default, ERR_IO
    ParamStore p(b, TargetType::SPLIT_FC);
    TEST_ASSERT_EQUAL(Status::ERR_IO, p.loadAll());
    TEST_ASSERT_EQUAL_INT32(3000, p.value(ParamId::TILT_MAX_MANUAL));
    TEST_ASSERT_EQUAL_INT32(8000, p.value(ParamId::THR_CEIL));
    TEST_ASSERT_EQUAL_INT32(20000, p.value(ParamId::CAM_XCLK_KHZ));
    TEST_ASSERT_EQUAL_INT32(2000, p.value(ParamId::THR_REL_UP));
    TEST_ASSERT_EQUAL_INT32(1000, p.value(ParamId::THR_REL_DOWN));   // missing: default
    FakeParamBackend ok;
    ok.preset(2, 900);
    ParamStore q(ok, TargetType::SPLIT_FC);
    TEST_ASSERT_EQUAL(Status::OK, q.loadAll());
    TEST_ASSERT_EQUAL_INT32(900, q.value(ParamId::TILT_MAX_ASSIST));
    FakeParamBackend bad;
    bad.fail_open = true;
    bad.preset(2, 900);
    ParamStore r(bad, TargetType::SPLIT_FC);
    TEST_ASSERT_EQUAL(Status::ERR_IO, r.loadAll());
    TEST_ASSERT_EQUAL_INT32(800, r.value(ParamId::TILT_MAX_ASSIST));
}

void test_save_and_save_failure() {
    FakeParamBackend b;
    ParamStore p(b, TargetType::SINGLE_ESP32);
    int32_t cur = 0;
    p.set(39, -120, FlightState::DISARMED_SAFE, cur);
    TEST_ASSERT_EQUAL(Status::OK, p.saveAll());
    int32_t v = 0;
    TEST_ASSERT_TRUE(b.stored(39, v));
    TEST_ASSERT_EQUAL_INT32(-120, v);
    TEST_ASSERT_FALSE(b.stored(38, v));   // split-only id not written on single
    b.fail_commit = true;
    TEST_ASSERT_EQUAL(Status::ERR_IO, p.saveAll());
    b.fail_commit = false;
    b.fail_store = true;
    TEST_ASSERT_EQUAL(Status::ERR_IO, p.saveAll());
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_table_shape);
    RUN_TEST(test_defaults_per_target);
    RUN_TEST(test_cam_zoom_is_live_and_one_or_two);
    RUN_TEST(test_range_and_allowed_values);
    RUN_TEST(test_live_against_non_live_by_state);
    RUN_TEST(test_other_target_ids);
    RUN_TEST(test_fc_msp_status_and_tof_standoff_are_live_split_switches);
    RUN_TEST(test_load_missing_corrupt_and_out_of_range);
    RUN_TEST(test_save_and_save_failure);
    return UNITY_END();
}
