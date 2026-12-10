#include <unity.h>
#include <cstring>
#include "packet_codec.h"
#include "session_manager.h"
#include "tg_testkit.h"

using namespace tg;
using namespace tg::test;

static FakeClock clk;
static HelloAckLimits limits{2000, 800, 1500, 450, 2000, 1000, 1, 0x1};

static PeerAddr peer(uint8_t last, uint16_t port) {
    PeerAddr a{};
    uint8_t b[4] = {192, 168, 4, last};
    std::memcpy(&a.ipv4_be, b, 4);
    a.port = port;
    return a;
}

static size_t hello(uint8_t* buf, uint32_t nonce, uint32_t ts, uint8_t pmin = 1, uint8_t pmax = 1) {
    HelloMsg m{pmin, pmax, 0x000B, nonce, 50123, 1, 100};
    return codec::encodeHello(buf, 64, 0, ts, m);
}

static size_t setpoint(uint8_t* buf, uint16_t sid, uint16_t seq, uint32_t ts, uint8_t flags = 0x05, int16_t thr = 0,
                       uint8_t source = 1) {
    SetpointMsg m{0, 0, 0, thr, source, flags, 0xFFFF, 0, 0};
    return codec::encodeSetpoint(buf, 64, sid, seq, ts, m);
}

static size_t command(uint8_t* buf, uint16_t sid, uint16_t seq, uint32_t ts, uint8_t id, int32_t arg0 = 0) {
    CommandMsg m{id, seq, arg0, 0};
    return codec::encodeCommand(buf, 64, sid, seq, ts, m);
}

static uint16_t bind(SessionManager& sm, PeerAddr from, uint32_t nonce = 0x1234) {
    uint8_t b[64];
    RxResult r{};
    sm.onDatagram(b, hello(b, nonce, clk.nowMs()), from, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL(RxKind::HELLO, r.kind);
    TEST_ASSERT_EQUAL_UINT8(hello_result::OK, r.hello_ack.result);
    return r.hello_ack.session_id;
}

void setUp() { clk.setUs(10'000'000); }
void tearDown() {}

void test_first_hello_opens_session() {
    SessionManager sm(clk, TargetType::SPLIT_FC, 0x1A2B, 77);
    uint8_t b[64];
    RxResult r{};
    sm.onDatagram(b, hello(b, 0xC0FFEE01u, 1000), peer(2, 5000), FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL(RxKind::HELLO, r.kind);
    TEST_ASSERT_TRUE(r.send_hello_ack);
    TEST_ASSERT_EQUAL_UINT8(hello_result::OK, r.hello_ack.result);
    TEST_ASSERT_EQUAL_UINT16(0x1A2B, r.hello_ack.session_id);
    TEST_ASSERT_EQUAL_UINT16(0x1A2B, r.hello_ack_session_id);
    TEST_ASSERT_EQUAL_HEX32(0xC0FFEE01u, r.hello_ack.session_nonce_echo);
    TEST_ASSERT_EQUAL_UINT32(77, r.hello_ack.boot_id);
    TEST_ASSERT_EQUAL_UINT8(1, r.session_event_kind);
    TEST_ASSERT_TRUE(sm.info().bound);
    TEST_ASSERT_EQUAL_UINT16(50123, sm.info().video_port);
}

void test_session_id_skips_zero() {
    SessionManager sm(clk, TargetType::SPLIT_FC, 0xFFFF, 1);
    TEST_ASSERT_EQUAL_UINT16(0xFFFF, bind(sm, peer(2, 5000), 1));
    TEST_ASSERT_EQUAL_UINT16(0x0001, bind(sm, peer(2, 5000), 2));   // replaced in state 2
}

void test_hello_version_mismatch() {
    SessionManager sm(clk, TargetType::SPLIT_FC, 10, 1);
    uint8_t b[64];
    RxResult r{};
    sm.onDatagram(b, hello(b, 1, 0, 2, 3), peer(2, 5000), FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL_UINT8(hello_result::VERSION, r.hello_ack.result);
    TEST_ASSERT_EQUAL_UINT16(0, r.hello_ack_session_id);
    TEST_ASSERT_FALSE(sm.info().bound);
}

void test_hello_same_nonce_rebinds_and_different_nonce_busy_in_flight() {
    SessionManager sm(clk, TargetType::SPLIT_FC, 10, 1);
    const uint16_t sid = bind(sm, peer(2, 5000), 0xAA);
    uint8_t b[64];
    RxResult r{};
    sm.onDatagram(b, hello(b, 0xAA, clk.nowMs()), peer(2, 6000), FlightState::MANUAL_FLIGHT, false, limits, r);
    TEST_ASSERT_EQUAL_UINT8(hello_result::OK, r.hello_ack.result);
    TEST_ASSERT_EQUAL_UINT16(sid, r.hello_ack.session_id);
    TEST_ASSERT_EQUAL_UINT8(3, r.session_event_kind);
    TEST_ASSERT_EQUAL_UINT16(6000, sm.info().control_peer.port);
    // A different phone while flying and the bound peer is active: BUSY, no change.
    sm.onDatagram(b, hello(b, 0xBB, clk.nowMs()), peer(3, 7000), FlightState::MANUAL_FLIGHT, false, limits, r);
    TEST_ASSERT_EQUAL_UINT8(hello_result::BUSY, r.hello_ack.result);
    TEST_ASSERT_EQUAL_UINT16(0, r.hello_ack_session_id);
    TEST_ASSERT_EQUAL_UINT16(sid, sm.info().session_id);
    // After 2000 ms of silence from the bound peer it is replaced.
    clk.advanceMs(2000);
    sm.onDatagram(b, hello(b, 0xBB, clk.nowMs()), peer(3, 7000), FlightState::MANUAL_FLIGHT, false, limits, r);
    TEST_ASSERT_EQUAL_UINT8(hello_result::OK, r.hello_ack.result);
    TEST_ASSERT_EQUAL_UINT8(2, r.session_event_kind);
    TEST_ASSERT_TRUE(r.hello_ack.session_id != sid);
}

void test_hello_from_outside_subnet_dropped_unless_bench() {
    SessionManager sm(clk, TargetType::SPLIT_FC, 10, 1);
    PeerAddr outside{};
    uint8_t ip[4] = {10, 0, 0, 5};
    std::memcpy(&outside.ipv4_be, ip, 4);
    outside.port = 5000;
    uint8_t b[64];
    RxResult r{};
    sm.onDatagram(b, hello(b, 1, 0), outside, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL(RxKind::DROPPED, r.kind);
    TEST_ASSERT_EQUAL_UINT32(1, sm.counters().drop_peer);
    sm.onDatagram(b, hello(b, 1, 0), outside, FlightState::DISARMED_SAFE, true, limits, r);
    TEST_ASSERT_EQUAL(RxKind::HELLO, r.kind);
}

void test_validation_counters_in_order() {
    SessionManager sm(clk, TargetType::SPLIT_FC, 10, 1);
    const PeerAddr p = peer(2, 5000);
    const uint16_t sid = bind(sm, p);
    uint8_t b[64];
    RxResult r{};
    size_t n = setpoint(b, sid, 1, clk.nowMs());
    sm.onDatagram(b, 10, p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL_UINT32(1, sm.counters().drop_short);
    b[0] = 0;
    sm.onDatagram(b, n, p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL_UINT32(1, sm.counters().drop_magic);
    n = setpoint(b, sid, 1, clk.nowMs());
    b[2] = 9;
    sm.onDatagram(b, n, p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL_UINT32(1, sm.counters().drop_version);
    // A downlink type sent to the drone, even with a bad CRC, is a type error (step 4 before step 6).
    n = setpoint(b, sid, 1, clk.nowMs());
    b[3] = 0x82;
    sm.onDatagram(b, n, p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL_UINT32(1, sm.counters().drop_type);
    n = setpoint(b, sid, 1, clk.nowMs());
    sm.onDatagram(b, n - 1, p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL_UINT32(1, sm.counters().drop_len);
    b[n - 1] ^= 0xFF;
    sm.onDatagram(b, n, p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL_UINT32(1, sm.counters().drop_crc);
    n = setpoint(b, sid, 1, clk.nowMs());
    sm.onDatagram(b, n, peer(9, 5000), FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL_UINT32(1, sm.counters().drop_peer);
    n = setpoint(b, static_cast<uint16_t>(sid + 1), 1, clk.nowMs());
    sm.onDatagram(b, n, p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL_UINT32(1, sm.counters().drop_session);
    n = setpoint(b, sid, 1, clk.nowMs(), 0x20);
    sm.onDatagram(b, n, p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL_UINT32(1, sm.counters().drop_reserved);
    n = setpoint(b, sid, 5, clk.nowMs());
    sm.onDatagram(b, n, p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL(RxKind::SETPOINT, r.kind);
    n = setpoint(b, sid, 5, clk.nowMs());
    sm.onDatagram(b, n, p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL_UINT32(1, sm.counters().drop_seq);
    n = setpoint(b, sid, 4, clk.nowMs());
    sm.onDatagram(b, n, p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL_UINT32(2, sm.counters().drop_seq);
}

void test_seq_wraps_and_types_are_independent() {
    SessionManager sm(clk, TargetType::SPLIT_FC, 10, 1);
    const PeerAddr p = peer(2, 5000);
    const uint16_t sid = bind(sm, p);
    uint8_t b[64];
    RxResult r{};
    sm.onDatagram(b, setpoint(b, sid, 0xFFFF, clk.nowMs()), p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL(RxKind::SETPOINT, r.kind);
    sm.onDatagram(b, setpoint(b, sid, 0x0000, clk.nowMs()), p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL(RxKind::SETPOINT, r.kind);
    sm.onDatagram(b, command(b, sid, 1, clk.nowMs(), 0x0B, 1), p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL(RxKind::COMMAND, r.kind);
}

void test_delay_rule_stale_setpoint_and_busy_command() {
    SessionManager sm(clk, TargetType::SPLIT_FC, 10, 1);
    const PeerAddr p = peer(2, 5000);
    const uint16_t sid = bind(sm, p);   // HELLO with timestamp == now gives d_min 0 offset
    uint8_t b[64];
    RxResult r{};
    const uint32_t now = clk.nowMs();
    sm.onDatagram(b, setpoint(b, sid, 1, now - 100), p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL(RxKind::SETPOINT, r.kind);
    sm.onDatagram(b, setpoint(b, sid, 2, now - 151, 0x85), p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL(RxKind::STALE_SETPOINT, r.kind);
    TEST_ASSERT_TRUE(r.estop);   // the ESTOP flag is honoured even when stale
    TEST_ASSERT_EQUAL_UINT32(1, sm.counters().stale_setpoint);
    sm.onDatagram(b, command(b, sid, 1, now - 301, 0x01, static_cast<int32_t>(kArmToken)), p,
                  FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL(RxKind::COMMAND, r.kind);
    TEST_ASSERT_TRUE(r.reject_command_busy);
    TEST_ASSERT_EQUAL_UINT16(301, r.command.delay_est_ms);
    sm.onDatagram(b, command(b, sid, 2, now - 301, 0x02), p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_FALSE(r.reject_command_busy);   // DISARM is never rejected for delay
    sm.onDatagram(b, command(b, sid, 3, now - 301, 0x04, 0), p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_FALSE(r.reject_command_busy);   // SET_MODE(MANUAL)
    sm.onDatagram(b, command(b, sid, 4, now - 301, 0x04, 1), p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_TRUE(r.reject_command_busy);    // SET_MODE(ASSISTED)
}

void test_setpoint_clamping_and_source_mapping() {
    SetpointMsg m{5000, -5000, 3000, 12000, 6, sp_flag::THR_RELATIVE, 100, 9, 7};
    RxSetpoint o{};
    setpointFromWire(m, 3, 99, o);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.6109f, o.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.6109f, o.pitch_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3.4907f, o.yaw_rate_rad_s);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, o.throttle);
    TEST_ASSERT_EQUAL(SetpointSource::NONE, o.source);   // 6 is internal only
    TEST_ASSERT_EQUAL_UINT8(0, o.assist_submode);
    SetpointMsg a{0, 0, 0, -500, 1, 0, 0xFFFF, 0, 0};
    setpointFromWire(a, 3, 99, o);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, o.throttle);   // absolute throttle clamps at 0
}

void test_estop_command_flag() {
    SessionManager sm(clk, TargetType::SPLIT_FC, 10, 1);
    const PeerAddr p = peer(2, 5000);
    const uint16_t sid = bind(sm, p);
    uint8_t b[64];
    RxResult r{};
    sm.onDatagram(b, command(b, sid, 1, clk.nowMs(), 0x03), p, FlightState::MANUAL_FLIGHT, false, limits, r);
    TEST_ASSERT_TRUE(r.estop);
}

void test_hello_resets_seq_trackers() {
    SessionManager sm(clk, TargetType::SPLIT_FC, 10, 1);
    const PeerAddr p = peer(2, 5000);
    const uint16_t sid = bind(sm, p, 0x55);
    uint8_t b[64];
    RxResult r{};
    sm.onDatagram(b, setpoint(b, sid, 100, clk.nowMs()), p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL(RxKind::SETPOINT, r.kind);
    bind(sm, p, 0x55);   // re-bind, same nonce
    sm.onDatagram(b, setpoint(b, sid, 1, clk.nowMs()), p, FlightState::DISARMED_SAFE, false, limits, r);
    TEST_ASSERT_EQUAL(RxKind::SETPOINT, r.kind);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_first_hello_opens_session);
    RUN_TEST(test_session_id_skips_zero);
    RUN_TEST(test_hello_version_mismatch);
    RUN_TEST(test_hello_same_nonce_rebinds_and_different_nonce_busy_in_flight);
    RUN_TEST(test_hello_from_outside_subnet_dropped_unless_bench);
    RUN_TEST(test_validation_counters_in_order);
    RUN_TEST(test_seq_wraps_and_types_are_independent);
    RUN_TEST(test_delay_rule_stale_setpoint_and_busy_command);
    RUN_TEST(test_setpoint_clamping_and_source_mapping);
    RUN_TEST(test_estop_command_flag);
    RUN_TEST(test_hello_resets_seq_trackers);
    return UNITY_END();
}
