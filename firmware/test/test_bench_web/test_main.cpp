// I-26: when the bench page may run, what it accepts, and the JSON it sends. tools/tests/test_bench_page.py reads the
// two expected documents below and holds the mock drone to the same fields.
#include <unity.h>
#include <cstring>
#include "bench_web.h"
#include "tg_testkit.h"

using namespace tg;
using namespace tg::test;

void setUp() {}
void tearDown() {}

namespace {
const char kStatusJson[] =
    R"({"target":"split","fw":"0.1.0","state":2,"reason":2,"prearm":515,"faults":4,"vbat_mv":8123,"current_ca":31,)"
    R"("mah_used":7,"roll_cdeg":-150,"pitch_cdeg":300,"yaw_cdeg":9000,"alt_cm":-12,"fc_mode":2,"fc_arm_flags":33554688,)"
    R"("fc_arm_count":26,"rssi_dbm":-48,"wifi_channel":6,"uptime_s":65,"heap_free_kb":142,"heap_min_kb":120,"cpu0_pct":38,)"
    R"("cpu1_pct":22,"temp_c":-3,"degrade":1,"cam_fps_x10":198,"sd_state":0,"can_edit":true,"unsaved":true,)"
    R"("save_busy":false,"save_count":3,"save_ok":true})";
const char kParamJson[] =
    R"({"id":17,"name":"CAM_XCLK_KHZ","value":16000,"def":20000,"min":10000,"max":20000,"boot":true,)"
    R"("allowed":[10000,16000,20000]})";

web::StatusView sampleStatus() {
    web::StatusView v{};
    v.target = TargetType::SPLIT_FC;
    v.fw_minor = 1;
    v.snap.state = FlightState::DISARMED_SAFE;
    v.snap.last_reason = Reason::CAL_DONE;
    v.snap.prearm_fail_mask = prearm::LINK_NOT_FRESH | prearm::THROTTLE_NOT_LOW | prearm::APP_NOT_FOREGROUND;
    v.snap.fault_flags = fault::CAM_FAULT;
    v.snap.degrade_level = 1;
    VehicleFeedback& fb = v.snap.fb;
    fb.vbat_valid = fb.current_valid = fb.attitude_valid = fb.alt_valid = true;
    fb.vbat_mv = 8123;
    fb.current_ca = 31;
    fb.mah_used = 7;
    fb.roll_rad = -0.0261799f;
    fb.pitch_rad = 0.0523599f;
    fb.yaw_rad = 1.5707963f;
    fb.alt_cm = -12;
    fb.fc_mode_code = 2;
    fb.fc_arming_flags = 0x02000100;
    fb.fc_arming_flag_count = 26;
    v.sys.rssi_dbm = -48;
    v.sys.wifi_channel = 6;
    v.sys.uptime_s = 65;
    v.sys.heap_free_kb = 142;
    v.sys.heap_min_kb = 120;
    v.sys.cpu0_pct = 38;
    v.sys.cpu1_pct = 22;
    v.sys.temp_c = -3;
    v.sys.cam_fps_x10 = 198;
    v.can_edit = v.unsaved = v.save_ok = true;
    v.save_count = 3;
    return v;
}

web::GateInput ground() { return web::GateInput{FlightState::DISARMED_SAFE, false, 0, 0, 0}; }

bool parse(const char* s, uint8_t& id, int32_t& v) { return web::parseParamForm(s, std::strlen(s), id, v); }
}  // namespace

void test_routes_offer_no_way_to_fly() {
    // Adding a route is a decision: this list is the page's whole reach.
    const char* expected[] = {"GET /", "GET /api/status", "GET /api/params", "GET /api/frame.jpg", "POST /api/param", "POST /api/save"};
    TEST_ASSERT_EQUAL_UINT32(6, web::kRouteCount);
    for (size_t i = 0; i < web::kRouteCount; ++i) {
        char line[48];
        std::strcpy(line, web::kRoutes[i].method);
        std::strcat(line, " ");
        std::strcat(line, web::kRoutes[i].path);
        TEST_ASSERT_EQUAL_STRING(expected[i], line);
    }
}

void test_gate_opens_only_on_the_ground() {
    for (int s = 0; s <= 7; ++s) {
        web::BenchGate g;
        web::GateInput in = ground();
        in.state = static_cast<FlightState>(s);
        TEST_ASSERT_FALSE(g.step(in, 5000));
        const bool open = g.step(in, 5000 + web::kReopenMs);
        TEST_ASSERT_EQUAL(s == 1 || s == 2 || s == 7, open);
    }
}

void test_gate_closes_at_once_and_waits_before_reopening() {
    web::BenchGate g;
    web::GateInput in = ground();
    g.step(in, 0);
    TEST_ASSERT_TRUE(g.step(in, 1000));
    in.state = FlightState::ARMED_IDLE;                  // a physical controller can arm without the app
    TEST_ASSERT_FALSE(g.step(in, 1050));
    in.state = FlightState::DISARMED_SAFE;
    TEST_ASSERT_FALSE(g.step(in, 1100));
    TEST_ASSERT_FALSE(g.step(in, 2099));
    TEST_ASSERT_TRUE(g.step(in, 2100));
}

void test_gate_gives_way_to_the_app() {
    web::BenchGate g;
    web::GateInput in = ground();
    g.step(in, 0);
    TEST_ASSERT_TRUE(g.step(in, 1000));
    in.session_generation = 1;                           // HELLO accepted, no heartbeat yet
    TEST_ASSERT_FALSE(g.step(in, 1050));
    in.hb_valid = true;
    in.hb_rx_ms = 1150;
    TEST_ASSERT_FALSE(g.step(in, 1149));                 // a heartbeat newer than now
    in.hb_rx_ms = 9000;
    TEST_ASSERT_FALSE(g.step(in, 9000));
    TEST_ASSERT_FALSE(g.step(in, 10999));                // the app's last heartbeat is under 2000 ms old
    TEST_ASSERT_FALSE(g.step(in, 11000));
    TEST_ASSERT_TRUE(g.step(in, 12000));                 // 2000 ms quiet, then 1000 ms clear
    in.session_generation = 2;                           // the app comes back
    TEST_ASSERT_FALSE(g.step(in, 12050));
}

void test_gate_closes_under_load_and_survives_the_clock_wrap() {
    web::BenchGate g;
    web::GateInput in = ground();
    g.step(in, 0xFFFFFE00u);
    TEST_ASSERT_TRUE(g.step(in, 0xFFFFFE00u + 1000u));
    in.degrade_level = 2;
    TEST_ASSERT_TRUE(g.step(in, 1000));
    in.degrade_level = 3;
    TEST_ASSERT_FALSE(g.step(in, 1050));
}

void test_edits_only_while_disarmed() {
    for (int s = 0; s <= 7; ++s)
        TEST_ASSERT_EQUAL(s == 2 || s == 7, web::editAllowed(static_cast<FlightState>(s)));
}

void test_host_must_be_an_address() {
    const char* good[] = {"192.168.4.1", "192.168.4.1:80", "127.0.0.1:8080", "0.0.0.0"};
    const char* bad[] = {"", "drone.local", "evil.example", "192.168.4", "192.168.4.1.", "192.168.4.256", "192.168.4.1:",
                         "192.168.4.1:0", "192.168.4.1:70000", "192.168.4.1:80x", "192.168.4.1.evil.example", "-1.2.3.4",
                         "1.2.3.-4", "[::1]", " 192.168.4.1", "192.168.4.1:-1"};
    for (const char* h : good) TEST_ASSERT_TRUE_MESSAGE(web::hostAllowed(h), h);
    for (const char* h : bad) TEST_ASSERT_FALSE_MESSAGE(web::hostAllowed(h), h);
    TEST_ASSERT_FALSE(web::hostAllowed(nullptr));
}

void test_param_form() {
    uint8_t id = 0;
    int32_t v = 0;
    TEST_ASSERT_TRUE(parse("id=5&value=8000", id, v));
    TEST_ASSERT_EQUAL_UINT8(5, id);
    TEST_ASSERT_EQUAL_INT32(8000, v);
    TEST_ASSERT_TRUE(parse("id=22&value=-300", id, v));
    TEST_ASSERT_EQUAL_INT32(-300, v);
    TEST_ASSERT_TRUE(parse("id=1&value=-2147483648", id, v));
    TEST_ASSERT_EQUAL_INT32(INT32_MIN, v);
    const char* bad[] = {"", "id=5", "id=5&value=", "id=&value=1", "id=256&value=1", "id=-1&value=1", "value=1&id=5",
                         "id=5&value=1&x=2", "id=5&value=1.5", "id=5&value=2147483648", "id=5&value=99999999999", "id=5&value=--1",
                         "id=5&value=0x10", " id=5&value=1"};
    for (const char* b : bad) TEST_ASSERT_FALSE_MESSAGE(parse(b, id, v), b);
    TEST_ASSERT_FALSE(web::parseParamForm("id=5&value=8000", 9, id, v));   // the length counts, not a terminator
}

void test_status_json() {
    char buf[web::kStatusJsonMax];
    web::StatusView v = sampleStatus();
    TEST_ASSERT_EQUAL_UINT32(sizeof kStatusJson - 1, web::writeStatusJson(buf, sizeof buf, v));
    TEST_ASSERT_TRUE(std::strcmp(kStatusJson, buf) == 0);
    v.snap.fb = VehicleFeedback{};                       // nothing measured yet: null, never a made-up zero
    v.sys.rssi_dbm = 0;
    TEST_ASSERT_TRUE(web::writeStatusJson(buf, sizeof buf, v) > 0);
    const char* nulls[] = {"vbat_mv", "current_ca", "mah_used", "roll_cdeg", "pitch_cdeg", "yaw_cdeg", "alt_cm", "rssi_dbm"};
    for (const char* k : nulls) {
        char want[32];
        std::strcpy(want, k);
        std::strcat(want, "\":null");
        TEST_ASSERT_TRUE_MESSAGE(std::strstr(buf, want) != nullptr, k);
    }
}

void test_status_json_fits_at_its_widest() {
    char buf[web::kStatusJsonMax];
    web::StatusView v = sampleStatus();
    v.fw_major = v.fw_minor = v.fw_patch = 255;
    v.snap.prearm_fail_mask = v.snap.fault_flags = 0xFFFF;
    v.snap.fb.vbat_mv = v.snap.fb.current_ca = v.snap.fb.mah_used = 0xFFFF;
    v.snap.fb.roll_rad = v.snap.fb.yaw_rad = -3.1f;
    v.snap.fb.pitch_rad = -1.5f;
    v.snap.fb.alt_cm = INT16_MIN;
    v.snap.fb.fc_mode_code = v.snap.fb.fc_arming_flag_count = 255;
    v.snap.fb.fc_arming_flags = 0x80000000u;
    v.sys.rssi_dbm = v.sys.temp_c = -128;
    v.sys.uptime_s = v.save_count = 0x80000000u;
    v.sys.heap_free_kb = v.sys.heap_min_kb = v.sys.cam_fps_x10 = 0xFFFF;
    v.can_edit = v.unsaved = v.save_ok = v.save_busy = false;
    TEST_ASSERT_TRUE(web::writeStatusJson(buf, sizeof buf, v) > 0);
    TEST_ASSERT_EQUAL_UINT32(0, web::writeStatusJson(buf, 200, v));   // cut off: nothing, not half a document
}

void test_param_json_fits_for_every_row() {
    char buf[web::kParamJsonMax];
    TEST_ASSERT_EQUAL_UINT32(sizeof kParamJson - 1,
                             web::writeParamJson(buf, sizeof buf, kParamTable[16], 16000, TargetType::SPLIT_FC));
    TEST_ASSERT_TRUE(std::strcmp(kParamJson, buf) == 0);
    for (const ParamDef& d : kParamTable) TEST_ASSERT_TRUE(web::writeParamJson(buf, sizeof buf, d, INT32_MIN, TargetType::SINGLE_ESP32) > 0);
    TEST_ASSERT_TRUE(web::writeResultJson(buf, sizeof buf, CommandResult::ERR_STATE, 80) > 0);
    TEST_ASSERT_TRUE(std::strcmp(R"({"result":"ERR_STATE","value":80})", buf) == 0);
}

void test_frame_slot_order_age_and_size() {
    uint8_t store[8] = {};
    const uint8_t a[4] = {1, 2, 3, 4}, b[4] = {5, 6, 7, 8}, big[9] = {};
    web::FrameSlot s;
    web::FrameSlot::Frame f{};
    s.attach(store, sizeof store);
    s.offer(a, 4, 1000, 640, 480, 1000);                 // nobody asked
    TEST_ASSERT_FALSE(s.take(1000, f));
    s.want(1000);
    s.offer(big, 9, 1000, 640, 480, 1000);               // too large for the buffer
    TEST_ASSERT_FALSE(s.take(1000, f));
    s.offer(a, 4, 1010, 640, 480, 1010);
    s.offer(b, 4, 1050, 320, 240, 1050);                 // the slot is full: the first frame stays intact
    TEST_ASSERT_TRUE(s.take(1060, f));
    TEST_ASSERT_EQUAL_UINT32(4, f.len);
    TEST_ASSERT_EQUAL_UINT8(1, f.data[0]);
    TEST_ASSERT_EQUAL_UINT16(640, f.width);
    s.offer(b, 4, 1070, 320, 240, 1070);                 // still being sent
    TEST_ASSERT_EQUAL_UINT8(1, store[0]);
    s.release();
    s.offer(b, 4, 1100, 320, 240, 1100);
    TEST_ASSERT_FALSE(s.take(1700, f));                  // 600 ms old: dropped, and the slot is free again
    s.want(1700);
    s.offer(b, 4, 1710, 320, 240, 1710);
    TEST_ASSERT_TRUE(s.take(1710, f));
    TEST_ASSERT_EQUAL_UINT8(5, f.data[0]);
    s.release();
    s.offer(a, 4, 2800, 640, 480, 2800);                 // the browser went away over 1000 ms ago
    TEST_ASSERT_FALSE(s.take(2800, f));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_routes_offer_no_way_to_fly);
    RUN_TEST(test_gate_opens_only_on_the_ground);
    RUN_TEST(test_gate_closes_at_once_and_waits_before_reopening);
    RUN_TEST(test_gate_gives_way_to_the_app);
    RUN_TEST(test_gate_closes_under_load_and_survives_the_clock_wrap);
    RUN_TEST(test_edits_only_while_disarmed);
    RUN_TEST(test_host_must_be_an_address);
    RUN_TEST(test_param_form);
    RUN_TEST(test_status_json);
    RUN_TEST(test_status_json_fits_at_its_widest);
    RUN_TEST(test_param_json_fits_for_every_row);
    RUN_TEST(test_frame_slot_order_age_and_size);
    return UNITY_END();
}
