#include <unity.h>
#include "command_router.h"
#include "tg_testkit.h"

using namespace tg;
using namespace tg::test;

struct FakeServices final : IServiceCommands {
    CommandResult video_result = CommandResult::OK, sd_result = CommandResult::OK, save_result = CommandResult::OK;
    uint8_t last_profile = 0xFF, last_fps = 0xFF; bool last_start = false; int saves = 0;
    CommandResult setVideoProfile(uint8_t profile, uint8_t fps_cap, int32_t& v) override {
        last_profile = profile; last_fps = fps_cap; v = profile; return video_result;
    }
    CommandResult sdRecord(bool start, int32_t& v) override {
        last_start = start; v = start ? 3 : 2; return sd_result;
    }
    CommandResult requestSaveParams() override { ++saves; return save_result; }
    bool zoom_supported = true;
    bool paramSupported(uint8_t id, int32_t value) const override {
        return !(id == static_cast<uint8_t>(ParamId::CAM_ZOOM) && value == 2 && !zoom_supported);
    }
};

static RxCommand cmd(CommandId id, int32_t a0 = 0, int32_t a1 = 0, uint16_t seq = 1) {
    return RxCommand{id, seq, a0, a1, 0, 0};
}

static FakeParamBackend backend;
void setUp() {}
void tearDown() {}

void test_is_service_command() {
    TEST_ASSERT_TRUE(CommandRouter::isServiceCommand(CommandId::SET_VIDEO_PROFILE));
    TEST_ASSERT_TRUE(CommandRouter::isServiceCommand(CommandId::SAVE_PARAMS));
    TEST_ASSERT_FALSE(CommandRouter::isServiceCommand(CommandId::CALIBRATE));
    TEST_ASSERT_FALSE(CommandRouter::isServiceCommand(CommandId::CLEAR_EMERGENCY));
}

void test_set_video_profile_paths() {
    ParamStore p(backend, TargetType::SPLIT_FC);
    FakeServices s;
    CommandRouter r(p, s, TargetType::SPLIT_FC);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, r.handle(cmd(CommandId::SET_VIDEO_PROFILE, 1), FlightState::BOOT, 0).ack.result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, r.handle(cmd(CommandId::SET_VIDEO_PROFILE, 3), FlightState::DISARMED_SAFE, 0).ack.result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, r.handle(cmd(CommandId::SET_VIDEO_PROFILE, 1, 4), FlightState::DISARMED_SAFE, 0).ack.result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, r.handle(cmd(CommandId::SET_VIDEO_PROFILE, 1, 31), FlightState::DISARMED_SAFE, 0).ack.result);
    const RouterResult ok = r.handle(cmd(CommandId::SET_VIDEO_PROFILE, 2, 15), FlightState::MANUAL_FLIGHT, 0);
    TEST_ASSERT_EQUAL(CommandResult::OK, ok.ack.result);
    TEST_ASSERT_EQUAL_INT32(2, ok.ack.value);
    TEST_ASSERT_EQUAL_UINT8(15, s.last_fps);
}

void test_sd_record_paths() {
    ParamStore p(backend, TargetType::SPLIT_FC);
    FakeServices s;
    CommandRouter r(p, s, TargetType::SPLIT_FC);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, r.handle(cmd(CommandId::SD_RECORD, 1), FlightState::BOOT, 0).ack.result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, r.handle(cmd(CommandId::SD_RECORD, 2), FlightState::DISARMED_SAFE, 0).ack.result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, r.handle(cmd(CommandId::SD_RECORD, 1, 1), FlightState::DISARMED_SAFE, 0).ack.result);
    s.sd_result = CommandResult::ERR_STORAGE;
    TEST_ASSERT_EQUAL(CommandResult::ERR_STORAGE, r.handle(cmd(CommandId::SD_RECORD, 1), FlightState::DISARMED_SAFE, 0).ack.result);
    s.sd_result = CommandResult::OK;
    const RouterResult ok = r.handle(cmd(CommandId::SD_RECORD, 1), FlightState::DISARMED_SAFE, 0);
    TEST_ASSERT_EQUAL_INT32(3, ok.ack.value);
    TEST_ASSERT_TRUE(s.last_start);
}

void test_set_and_get_param_paths() {
    ParamStore p(backend, TargetType::SINGLE_ESP32);
    FakeServices s;
    CommandRouter r(p, s, TargetType::SINGLE_ESP32);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, r.handle(cmd(CommandId::SET_PARAM, 1, 2500), FlightState::BOOT, 0).ack.result);
    RouterResult res = r.handle(cmd(CommandId::SET_PARAM, 1, 2500), FlightState::MANUAL_FLIGHT, 77);
    TEST_ASSERT_EQUAL(CommandResult::OK, res.ack.result);
    TEST_ASSERT_EQUAL_INT32(2500, res.ack.value);
    TEST_ASSERT_TRUE(res.has_event);
    TEST_ASSERT_EQUAL_HEX16(event_code::PARAM_CHANGED, res.event.code);
    TEST_ASSERT_EQUAL_INT32(1, res.event.arg[0]);
    TEST_ASSERT_EQUAL_INT32(2500, res.event.arg[1]);
    TEST_ASSERT_EQUAL_INT32(0, res.event.arg[2]);
    res = r.handle(cmd(CommandId::SET_PARAM, 1, 99999), FlightState::MANUAL_FLIGHT, 0);
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, res.ack.result);
    TEST_ASSERT_EQUAL_INT32(2500, res.ack.value);
    TEST_ASSERT_FALSE(res.has_event);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, r.handle(cmd(CommandId::SET_PARAM, 9, 7100), FlightState::MANUAL_FLIGHT, 0).ack.result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_UNSUPPORTED, r.handle(cmd(CommandId::SET_PARAM, 38, 1), FlightState::DISARMED_SAFE, 0).ack.result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, r.handle(cmd(CommandId::SET_PARAM, 300, 1), FlightState::DISARMED_SAFE, 0).ack.result);
    res = r.handle(cmd(CommandId::GET_PARAM, 1), FlightState::MANUAL_FLIGHT, 0);
    TEST_ASSERT_EQUAL_INT32(2500, res.ack.value);
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, r.handle(cmd(CommandId::GET_PARAM, 99), FlightState::DISARMED_SAFE, 0).ack.result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, r.handle(cmd(CommandId::GET_PARAM, 1), FlightState::BOOT, 0).ack.result);
}

void test_cam_zoom_needs_a_camera_window() {
    ParamStore p(backend, TargetType::SPLIT_FC);
    FakeServices s;
    CommandRouter r(p, s, TargetType::SPLIT_FC);
    RouterResult res = r.handle(cmd(CommandId::SET_PARAM, 41, 2), FlightState::ASSISTED_TRACKING, 5);
    TEST_ASSERT_EQUAL(CommandResult::OK, res.ack.result);
    TEST_ASSERT_EQUAL_INT32(2, res.ack.value);
    TEST_ASSERT_TRUE(res.has_event);
    s.zoom_supported = false;
    TEST_ASSERT_EQUAL(CommandResult::OK, r.handle(cmd(CommandId::SET_PARAM, 41, 1), FlightState::MANUAL_FLIGHT, 6).ack.result);
    res = r.handle(cmd(CommandId::SET_PARAM, 41, 2), FlightState::MANUAL_FLIGHT, 7);
    TEST_ASSERT_EQUAL(CommandResult::ERR_UNSUPPORTED, res.ack.result);
    TEST_ASSERT_EQUAL_INT32(1, res.ack.value);           // the current value
    TEST_ASSERT_FALSE(res.has_event);
    TEST_ASSERT_EQUAL_INT32(1, p.value(ParamId::CAM_ZOOM));
}

void test_save_params_paths() {
    ParamStore p(backend, TargetType::SPLIT_FC);
    FakeServices s;
    CommandRouter r(p, s, TargetType::SPLIT_FC);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, r.handle(cmd(CommandId::SAVE_PARAMS), FlightState::ARMED_IDLE, 0).ack.result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, r.handle(cmd(CommandId::SAVE_PARAMS), FlightState::CALIBRATING, 0).ack.result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, r.handle(cmd(CommandId::SAVE_PARAMS, 1), FlightState::DISARMED_SAFE, 0).ack.result);
    RouterResult res = r.handle(cmd(CommandId::SAVE_PARAMS), FlightState::EMERGENCY_DISARMED, 0);
    TEST_ASSERT_TRUE(res.deferred);
    s.save_result = CommandResult::ERR_BUSY;
    res = r.handle(cmd(CommandId::SAVE_PARAMS), FlightState::DISARMED_SAFE, 0);
    TEST_ASSERT_FALSE(res.deferred);
    TEST_ASSERT_EQUAL(CommandResult::ERR_BUSY, res.ack.result);
    TEST_ASSERT_EQUAL_INT(2, s.saves);
}

void test_non_service_id_unsupported() {
    ParamStore p(backend, TargetType::SPLIT_FC);
    FakeServices s;
    CommandRouter r(p, s, TargetType::SPLIT_FC);
    TEST_ASSERT_EQUAL(CommandResult::ERR_UNSUPPORTED, r.handle(cmd(CommandId::ARM), FlightState::DISARMED_SAFE, 0).ack.result);
}

void test_deduper_replay_pending_and_reset() {
    CommandDeduper d;
    CommandAck a{};
    TEST_ASSERT_EQUAL(CommandDeduper::Hit::MISS, d.lookup(5, a));
    CommandAck ack{CommandId::ARM, CommandResult::OK, 5, 0, FlightState::ARMED_IDLE, 0};
    d.store(ack);
    TEST_ASSERT_EQUAL(CommandDeduper::Hit::DONE, d.lookup(5, a));
    TEST_ASSERT_EQUAL(FlightState::ARMED_IDLE, a.state_after);
    d.storePending(6, CommandId::SAVE_PARAMS);
    TEST_ASSERT_EQUAL(CommandDeduper::Hit::PENDING, d.lookup(6, a));
    CommandAck done{CommandId::SAVE_PARAMS, CommandResult::OK, 6, 0, FlightState::DISARMED_SAFE, 0};
    d.store(done);
    TEST_ASSERT_EQUAL(CommandDeduper::Hit::DONE, d.lookup(6, a));
    TEST_ASSERT_EQUAL(CommandId::SAVE_PARAMS, a.id);
    // Only the last 4 are kept.
    for (uint16_t s = 7; s <= 10; ++s) {
        CommandAck x{CommandId::GET_PARAM, CommandResult::OK, s, 0, FlightState::DISARMED_SAFE, 0};
        d.store(x);
    }
    TEST_ASSERT_EQUAL(CommandDeduper::Hit::MISS, d.lookup(5, a));
    TEST_ASSERT_EQUAL(CommandDeduper::Hit::MISS, d.lookup(6, a));
    TEST_ASSERT_EQUAL(CommandDeduper::Hit::DONE, d.lookup(7, a));
    d.reset();
    TEST_ASSERT_EQUAL(CommandDeduper::Hit::MISS, d.lookup(10, a));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_is_service_command);
    RUN_TEST(test_set_video_profile_paths);
    RUN_TEST(test_sd_record_paths);
    RUN_TEST(test_set_and_get_param_paths);
    RUN_TEST(test_cam_zoom_needs_a_camera_window);
    RUN_TEST(test_save_params_paths);
    RUN_TEST(test_non_service_id_unsupported);
    RUN_TEST(test_deduper_replay_pending_and_reset);
    return UNITY_END();
}
