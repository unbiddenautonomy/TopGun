#include <unity.h>
#include <cstring>
#include "crc16.h"
#include "packet_codec.h"
#include "tg_testkit.h"

using namespace tg;
using namespace tg::test;

void setUp() {}
void tearDown() {}

void test_hello_encode_matches_golden() {
    HelloMsg m{1, 1, 0x000B, 0xC0FFEE01u, 50123, 1, 100};
    uint8_t buf[64];
    const size_t n = codec::encodeHello(buf, sizeof buf, 0, 1000, m);
    TEST_ASSERT_EQUAL_UINT(32, n);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kHello, buf, 32);
}

void test_hello_decode_golden() {
    Header h{};
    const uint8_t* p = nullptr;
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHeader(golden::kHello, 32, h, p));
    TEST_ASSERT_EQUAL(MsgType::HELLO, h.type);
    TEST_ASSERT_EQUAL_UINT16(0, h.session_id);
    TEST_ASSERT_EQUAL_UINT32(1000, h.timestamp_ms);
    HelloMsg m{};
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHello(p, h.payload_len, m));
    TEST_ASSERT_EQUAL_UINT8(1, m.proto_min);
    TEST_ASSERT_EQUAL_UINT8(1, m.proto_max);
    TEST_ASSERT_EQUAL_HEX16(0x000B, m.app_caps);
    TEST_ASSERT_EQUAL_HEX32(0xC0FFEE01u, m.session_nonce);
    TEST_ASSERT_EQUAL_UINT16(50123, m.video_rx_port);
    TEST_ASSERT_EQUAL_UINT8(1, m.video_profile_req);
    TEST_ASSERT_EQUAL_UINT32(100, m.app_build);
}

void test_heartbeat_roundtrip_golden() {
    HeartbeatMsg m{18, 0, 198, 12, 0x0081, 87};
    uint8_t buf[64];
    TEST_ASSERT_EQUAL_UINT(28, codec::encodeHeartbeat(buf, sizeof buf, 0x1A2B, 7, 123400, m));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kHeartbeat, buf, 28);
    Header h{};
    const uint8_t* p = nullptr;
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHeader(golden::kHeartbeat, 28, h, p));
    HeartbeatMsg d{};
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHeartbeat(p, h.payload_len, d));
    TEST_ASSERT_EQUAL_UINT16(198, d.video_fps_x10);
    TEST_ASSERT_EQUAL_HEX16(0x0081, d.app_flags);
    TEST_ASSERT_EQUAL_UINT8(87, d.phone_batt_pct);
}

void test_setpoint_roundtrip_golden() {
    SetpointMsg m{500, -250, 300, 1500, 1, 0x05, 0xFFFF, 0, 0};
    uint8_t buf[64];
    TEST_ASSERT_EQUAL_UINT(32, codec::encodeSetpoint(buf, sizeof buf, 0x1A2B, 258, 123456, m));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kSetpoint, buf, 32);
    Header h{};
    const uint8_t* p = nullptr;
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHeader(golden::kSetpoint, 32, h, p));
    TEST_ASSERT_EQUAL_UINT16(258, h.seq);
    SetpointMsg d{};
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeSetpoint(p, h.payload_len, d));
    TEST_ASSERT_EQUAL_INT16(500, d.roll_cmd);
    TEST_ASSERT_EQUAL_INT16(-250, d.pitch_cmd);
    TEST_ASSERT_EQUAL_INT16(300, d.yaw_rate_cmd);
    TEST_ASSERT_EQUAL_INT16(1500, d.throttle_cmd);
    TEST_ASSERT_EQUAL_UINT8(0x05, d.flags);
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, d.track_age_ms);
}

void test_command_roundtrip_golden() {
    CommandMsg m{0x01, 42, static_cast<int32_t>(kArmToken), 0};
    uint8_t buf[64];
    TEST_ASSERT_EQUAL_UINT(28, codec::encodeCommand(buf, sizeof buf, 0x1A2B, 3, 123000, m));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kCommand, buf, 28);
    Header h{};
    const uint8_t* p = nullptr;
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHeader(golden::kCommand, 28, h, p));
    CommandMsg d{};
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeCommand(p, h.payload_len, d));
    TEST_ASSERT_EQUAL_UINT8(1, d.cmd_id);
    TEST_ASSERT_EQUAL_UINT16(42, d.cmd_seq);
    TEST_ASSERT_EQUAL_HEX32(kArmToken, static_cast<uint32_t>(d.arg0));
}

void test_command_ack_and_event_golden() {
    CommandAckMsg a{0x01, 0, 42, 0, 3, 0};
    uint8_t buf[64];
    TEST_ASSERT_EQUAL_UINT(28, codec::encodeCommandAck(buf, sizeof buf, 0x1A2B, 5, 5000, a));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kCommandAck, buf, 28);
    EventMsg e{0x0001, 1, 3, 2, 3, 4};
    TEST_ASSERT_EQUAL_UINT(32, codec::encodeEvent(buf, sizeof buf, 0x1A2B, 9, 5001, e));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kEvent, buf, 32);
    Header h{};
    const uint8_t* p = nullptr;
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHeader(golden::kEvent, 32, h, p));
    EventMsg d{};
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeEvent(p, h.payload_len, d));
    TEST_ASSERT_EQUAL_INT32(4, d.arg2);
}

void test_video_header_golden() {
    uint8_t out[26];
    VideoChunkHeader v{0x0042, 0, 15, 20480, 987654};
    const uint16_t crc = codec::encodeVideoHeader(out, 0x1A2B, 900, 987700, 1400, v);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kVideoHeader, out, 26);
    TEST_ASSERT_EQUAL_HEX16(0x767F, crc);
}

void test_video_datagram_decode_and_checks() {
    static uint8_t dg[26 + 1400 + 2];
    VideoChunkHeader v{0x0042, 0, 15, 20480, 987654};
    const uint16_t crc = codec::encodeVideoHeader(dg, 0x1A2B, 900, 987700, 1400, v);
    std::memset(dg + 26, 0xAB, 1400);
    dg[26 + 1400] = static_cast<uint8_t>(crc);
    dg[26 + 1401] = static_cast<uint8_t>(crc >> 8);
    Header h{};
    VideoChunkHeader d{};
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeVideoHeader(dg, sizeof dg, h, d));
    TEST_ASSERT_EQUAL_UINT16(0x0042, d.frame_id);
    TEST_ASSERT_EQUAL_UINT8(15, d.chunk_count);
    // The CRC covers bytes 0 to 25 only: changing data does not matter, changing the header does.
    dg[100] ^= 0xFF;
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeVideoHeader(dg, sizeof dg, h, d));
    dg[20] ^= 0x01;
    TEST_ASSERT_EQUAL(Status::ERR_CRC, codec::decodeVideoHeader(dg, sizeof dg, h, d));
}

void test_header_rejections() {
    uint8_t b[32];
    std::memcpy(b, golden::kSetpoint, 32);
    Header h{};
    const uint8_t* p = nullptr;
    TEST_ASSERT_EQUAL(Status::ERR_SHORT, codec::decodeHeader(b, 15, h, p));
    TEST_ASSERT_EQUAL(Status::ERR_SHORT, codec::decodeHeader(b, 257, h, p));
    b[0] = 0x55;
    TEST_ASSERT_EQUAL(Status::ERR_FORMAT, codec::decodeHeader(b, 32, h, p));
    std::memcpy(b, golden::kSetpoint, 32);
    b[2] = 2;
    TEST_ASSERT_EQUAL(Status::ERR_UNSUPPORTED, codec::decodeHeader(b, 32, h, p));
    std::memcpy(b, golden::kSetpoint, 32);
    b[3] = 0x10;
    TEST_ASSERT_EQUAL(Status::ERR_UNSUPPORTED, codec::decodeHeader(b, 32, h, p));
    std::memcpy(b, golden::kSetpoint, 32);
    TEST_ASSERT_EQUAL(Status::ERR_ARG, codec::decodeHeader(b, 31, h, p));
    b[31] ^= 0x01;
    TEST_ASSERT_EQUAL(Status::ERR_CRC, codec::decodeHeader(b, 32, h, p));
}

void test_reserved_fields_rejected() {
    // SETPOINT flags bit 4 is reserved.
    SetpointMsg m{0, 0, 0, 0, 1, 0x10, 0xFFFF, 0, 0};
    uint8_t buf[64];
    codec::encodeSetpoint(buf, sizeof buf, 1, 1, 1, m);
    Header h{};
    const uint8_t* p = nullptr;
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHeader(buf, 32, h, p));
    SetpointMsg d{};
    TEST_ASSERT_EQUAL(Status::ERR_FORMAT, codec::decodeSetpoint(p, h.payload_len, d));
    // HELLO with a reserved app_caps bit.
    HelloMsg hm{1, 1, 0x0040, 1, 5000, 1, 1};
    codec::encodeHello(buf, sizeof buf, 0, 0, hm);
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHeader(buf, 32, h, p));
    HelloMsg hd{};
    TEST_ASSERT_EQUAL(Status::ERR_FORMAT, codec::decodeHello(p, h.payload_len, hd));
    // HEARTBEAT with a reserved app_flags bit.
    HeartbeatMsg hb{0, 0, 0, 0, 0x0100, 0};
    codec::encodeHeartbeat(buf, sizeof buf, 1, 1, 1, hb);
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHeader(buf, 28, h, p));
    HeartbeatMsg hbd{};
    TEST_ASSERT_EQUAL(Status::ERR_FORMAT, codec::decodeHeartbeat(p, h.payload_len, hbd));
}

void test_telemetry_status_hello_ack_roundtrip() {
    uint8_t buf[128];
    TelemetryMsg t{};
    t.state = 4; t.last_reason = 7; t.status_flags = 0x1234; t.roll = -1234; t.pitch = 900; t.yaw = 17999; t.yaw_rate = 0x7FFF;
    t.vbat_mv = 7600; t.vbat_comp_mv = 7900; t.current_ca = 0xFFFF; t.mah_used = 0xFFFF; t.throttle_out = 2600;
    t.hover_thr = 2550; t.echo_hb_seq = 77; t.echo_hb_hold_ms = 12; t.last_sp_seq = 900; t.sp_age_ms = 15;
    t.sp_loss_permille = 3; t.rssi_dbm = -61; t.thr_ceiling_pct = 80; t.prearm_fail_mask = 0x0201; t.alt_cm = 0x7FFF;
    TEST_ASSERT_EQUAL_UINT(56, codec::encodeTelemetry(buf, sizeof buf, 9, 10, 11, t));
    Header h{};
    const uint8_t* p = nullptr;
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHeader(buf, 56, h, p));
    TelemetryMsg d{};
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeTelemetry(p, h.payload_len, d));
    TEST_ASSERT_EQUAL_INT16(-1234, d.roll);
    TEST_ASSERT_EQUAL_INT8(-61, d.rssi_dbm);
    TEST_ASSERT_EQUAL_HEX16(0x0201, d.prearm_fail_mask);
    TEST_ASSERT_EQUAL_INT16(0x7FFF, d.alt_cm);

    StatusMsg s{};
    s.uptime_s = 123456; s.heap_free_kb = 100; s.temp_c = -5; s.fault_flags = 0x0204; s.wifi_channel = 6; s.fc_mode_code = 2;
    TEST_ASSERT_EQUAL_UINT(48, codec::encodeStatus(buf, sizeof buf, 9, 10, 11, s));
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHeader(buf, 48, h, p));
    StatusMsg sd{};
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeStatus(p, h.payload_len, sd));
    TEST_ASSERT_EQUAL_UINT32(123456, sd.uptime_s);
    TEST_ASSERT_EQUAL_INT8(-5, sd.temp_c);
    TEST_ASSERT_EQUAL_HEX16(0x0204, sd.fault_flags);

    HelloAckMsg a{};
    a.result = 0; a.proto_version = 1; a.target_type = 2; a.video_profile = 1; a.session_id = 0x1A2B; a.fw_major = 0;
    a.fw_minor = 1; a.fw_patch = 0; a.tilt_max_manual = 2000; a.session_nonce_echo = 0xC0FFEE01u; a.capabilities = 0x101;
    a.boot_id = 0xDEADBEEF;
    TEST_ASSERT_EQUAL_UINT(52, codec::encodeHelloAck(buf, sizeof buf, 0x1A2B, 1, 2, a));
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHeader(buf, 52, h, p));
    HelloAckMsg ad{};
    TEST_ASSERT_EQUAL(Status::OK, codec::decodeHelloAck(p, h.payload_len, ad));
    TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, ad.boot_id);
    TEST_ASSERT_EQUAL_UINT16(2000, ad.tilt_max_manual);
}

void test_encoder_capacity() {
    uint8_t buf[20];
    HelloMsg m{1, 1, 0, 0, 0, 0, 0};
    TEST_ASSERT_EQUAL_UINT(0, codec::encodeHello(buf, sizeof buf, 0, 0, m));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_hello_encode_matches_golden);
    RUN_TEST(test_hello_decode_golden);
    RUN_TEST(test_heartbeat_roundtrip_golden);
    RUN_TEST(test_setpoint_roundtrip_golden);
    RUN_TEST(test_command_roundtrip_golden);
    RUN_TEST(test_command_ack_and_event_golden);
    RUN_TEST(test_video_header_golden);
    RUN_TEST(test_video_datagram_decode_and_checks);
    RUN_TEST(test_header_rejections);
    RUN_TEST(test_reserved_fields_rejected);
    RUN_TEST(test_telemetry_status_hello_ack_roundtrip);
    RUN_TEST(test_encoder_capacity);
    return UNITY_END();
}
