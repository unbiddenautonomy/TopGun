// I-22: MSP over CRSF, read-only (core/msp_codec). The vectors are Betaflight's formats (msp_shared.c and the
// MSP_STATUS_EX case of msp.c in 4.5, 2025.12 and 2026.6); tools/tests/test_msp.py checks the same bytes.
#include <unity.h>
#include <cstring>
#include "crc8_dvb_s2.h"
#include "crsf_codec.h"
#include "msp_codec.h"

using namespace tg;

void setUp() {}
void tearDown() {}

namespace {
// Betaflight 4.5: ANGLE (bit 8) and ARM_SWITCH (bit 25) set, 26 flags, load 12.0 %, one extra flight-mode byte.
const uint8_t kStatusEx45[25] = {0x7D, 0x00, 0x00, 0x00, 0x23, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x78, 0x00,
                                 0x04, 0x00, 0x01, 0x00, 0x1A, 0x00, 0x01, 0x00, 0x02, 0x00, 0x29, 0x00};
// That reply as the flight controller sends it: one CRSF 0x7B frame to the radio address, sequence 0.
const uint8_t kReplyFrame[34] = {0xC8, 0x20, 0x7B, 0xEA, 0xC8, 0x30, 0x19, 0x96, 0x7D, 0x00, 0x00, 0x00,
                                 0x23, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x78, 0x00, 0x04, 0x00, 0x01,
                                 0x00, 0x1A, 0x00, 0x01, 0x00, 0x02, 0x00, 0x29, 0x00, 0x43};

// Feeds whole CRSF frames through the parser and the assembler, as tg_fc_rx does.
struct Rx {
    CrsfCodec parser;
    MspResponseAssembler msp;
    const MspResponseAssembler::Response* last = nullptr;
    int completed = 0;
    void bytes(const uint8_t* b, size_t n) {
        for (size_t i = 0; i < n; ++i) {
            uint8_t type = 0, len = 0;
            const uint8_t* p = nullptr;
            if (!parser.feed(b[i], type, p, len) || type != msp::kCrsfTypeResponse) continue;
            const MspResponseAssembler::Response* r = nullptr;
            if (msp.feed(p, len, r)) { last = r; ++completed; }
        }
    }
};

// Betaflight's chunking of sendMspReply: 58 bytes per frame, status byte included.
size_t replyFrame(uint8_t status, const uint8_t* head, size_t head_len, const uint8_t* data, size_t n, uint8_t* out) {
    uint8_t body[64];
    size_t k = 0;
    body[k++] = msp::kCrsfTypeResponse;
    body[k++] = msp::kAddrRadio;
    body[k++] = msp::kAddrFlightController;
    body[k++] = status;
    for (size_t i = 0; i < head_len; ++i) body[k++] = head[i];
    for (size_t i = 0; i < n; ++i) body[k++] = data[i];
    out[0] = 0xC8;
    out[1] = static_cast<uint8_t>(k + 1);
    std::memcpy(out + 2, body, k);
    out[2 + k] = crc8DvbS2(body, k);
    return k + 3;
}
}  // namespace

void test_request_frame_vector() {
    uint8_t f[msp::kRequestFrameLen];
    encodeMspRequest(msp::kCmdStatusEx, 3, f);
    const uint8_t want[9] = {0xC8, 0x07, 0x7A, 0xC8, 0xEA, 0x33, 0x00, 0x96, 0x04};
    TEST_ASSERT_EQUAL_HEX8_ARRAY(want, f, 9);
    encodeMspRequest(msp::kCmdStatusEx, 17, f);                 // sequence wraps at 16
    TEST_ASSERT_EQUAL_HEX8(0x31, f[5]);
    TEST_ASSERT_EQUAL_HEX8(crc8DvbS2(f + 2, 6), f[8]);
}

void test_one_frame_reply_decodes_the_arming_flags() {
    Rx rx;
    rx.bytes(kReplyFrame, sizeof kReplyFrame);
    TEST_ASSERT_EQUAL_INT(1, rx.completed);
    TEST_ASSERT_EQUAL_UINT8(msp::kCmdStatusEx, rx.last->cmd);
    TEST_ASSERT_FALSE(rx.last->error);
    TEST_ASSERT_EQUAL_UINT8(25, rx.last->len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(kStatusEx45, rx.last->data, 25);
    FcArmingStatus s{};
    TEST_ASSERT_EQUAL(static_cast<int>(Status::OK), static_cast<int>(decodeStatusEx(rx.last->data, rx.last->len, s)));
    TEST_ASSERT_EQUAL_HEX32(0x02000100u, s.disable_flags);
    TEST_ASSERT_EQUAL_UINT8(26, s.flag_count);
    TEST_ASSERT_EQUAL_UINT16(120, s.cpu_load_pct10);
    TEST_ASSERT_FALSE(s.reboot_required);
}

void test_reply_in_two_chunks_and_padding_ignored() {
    uint8_t data[60];
    for (int i = 0; i < 60; ++i) data[i] = static_cast<uint8_t>(i + 1);
    uint8_t f1[64], f2[64];
    const uint8_t head[2] = {60, msp::kCmdStatusEx};
    const size_t n1 = replyFrame(0x30 | 5, head, 2, data, 55, f1);
    TEST_ASSERT_EQUAL_UINT32(64, n1);                              // the largest CRSF frame
    const uint8_t tail_and_pad[8] = {data[55], data[56], data[57], data[58], data[59], 0xAA, 0xBB, 0xCC};
    const size_t n2 = replyFrame(0x20 | 6, nullptr, 0, tail_and_pad, 8, f2);
    Rx rx;
    rx.bytes(f1, n1);
    TEST_ASSERT_EQUAL_INT(0, rx.completed);
    rx.bytes(f2, n2);
    TEST_ASSERT_EQUAL_INT(1, rx.completed);
    TEST_ASSERT_EQUAL_UINT8(60, rx.last->len);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(data, rx.last->data, 60);
}

void test_out_of_sequence_chunk_drops_the_reply() {
    uint8_t data[60] = {};
    uint8_t f1[64], f2[64];
    const uint8_t head[2] = {60, msp::kCmdStatusEx};
    const size_t n1 = replyFrame(0x30 | 5, head, 2, data, 55, f1);
    const size_t n2 = replyFrame(0x20 | 7, nullptr, 0, data, 5, f2);   // 6 expected
    Rx rx;
    rx.bytes(f1, n1);
    rx.bytes(f2, n2);
    TEST_ASSERT_EQUAL_INT(0, rx.completed);
    rx.bytes(kReplyFrame, sizeof kReplyFrame);                     // a new reply starts cleanly
    TEST_ASSERT_EQUAL_INT(1, rx.completed);
}

void test_error_bit_long_reply_and_short_chunks() {
    MspResponseAssembler a;
    const MspResponseAssembler::Response* r = nullptr;
    const uint8_t err[6] = {0xEA, 0xC8, 0xB0, 0x01, 0x96, 0x02};   // error bit, one byte: the error code
    TEST_ASSERT_TRUE(a.feed(err, 6, r));
    TEST_ASSERT_TRUE(r->error);
    const uint8_t too_long[6] = {0xEA, 0xC8, 0x30, 0x41, 0x96, 0x00};   // 65 bytes announced
    TEST_ASSERT_FALSE(a.feed(too_long, 6, r));
    const uint8_t jumbo[6] = {0xEA, 0xC8, 0x30, 0xFF, 0x96, 0x00};
    TEST_ASSERT_FALSE(a.feed(jumbo, 6, r));
    const uint8_t tiny[3] = {0xEA, 0xC8, 0x30};
    TEST_ASSERT_FALSE(a.feed(tiny, 3, r));
    const uint8_t later_without_start[5] = {0xEA, 0xC8, 0x21, 0x00, 0x00};
    TEST_ASSERT_FALSE(a.feed(later_without_start, 5, r));
}

void test_status_ex_of_2025_12_and_2026_6() {
    // Same head as 4.5, no extra flight-mode byte, then count, flags, config state and the newer trailing fields.
    uint8_t d[32] = {0x7D, 0x00, 0x00, 0x00, 0x23, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x78, 0x00, 0x04, 0x00, 0x00};
    size_t k = 16;
    d[k++] = 29;                                                    // 2025.12
    d[k++] = 0x80; d[k++] = 0x00; d[k++] = 0x00; d[k++] = 0x10;    // THROTTLE (7), ARM_SWITCH (28)
    d[k++] = 0x01;                                                  // reboot required
    d[k++] = 41; d[k++] = 0; d[k++] = 0; d[k++] = 0; d[k++] = 4;
    FcArmingStatus s{};
    TEST_ASSERT_EQUAL(static_cast<int>(Status::OK), static_cast<int>(decodeStatusEx(d, static_cast<uint8_t>(k), s)));
    TEST_ASSERT_EQUAL_HEX32(0x10000080u, s.disable_flags);
    TEST_ASSERT_EQUAL_UINT8(29, s.flag_count);
    TEST_ASSERT_TRUE(s.reboot_required);
    d[16] = 30;                                                     // 2026.6
    TEST_ASSERT_EQUAL(static_cast<int>(Status::OK), static_cast<int>(decodeStatusEx(d, static_cast<uint8_t>(k), s)));
    TEST_ASSERT_EQUAL_UINT8(30, s.flag_count);
}

void test_status_ex_rejects_short_and_malformed() {
    FcArmingStatus s{};
    TEST_ASSERT_EQUAL(static_cast<int>(Status::ERR_SHORT), static_cast<int>(decodeStatusEx(kStatusEx45, 15, s)));
    TEST_ASSERT_EQUAL(static_cast<int>(Status::ERR_SHORT), static_cast<int>(decodeStatusEx(kStatusEx45, 22, s)));
    uint8_t d[25];
    std::memcpy(d, kStatusEx45, 25);
    d[15] = 16;                                                     // more extra bytes than Betaflight sends
    TEST_ASSERT_EQUAL(static_cast<int>(Status::ERR_FORMAT), static_cast<int>(decodeStatusEx(d, 25, s)));
    std::memcpy(d, kStatusEx45, 25);
    d[17] = 0;                                                      // no flags
    TEST_ASSERT_EQUAL(static_cast<int>(Status::ERR_FORMAT), static_cast<int>(decodeStatusEx(d, 25, s)));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_request_frame_vector);
    RUN_TEST(test_one_frame_reply_decodes_the_arming_flags);
    RUN_TEST(test_reply_in_two_chunks_and_padding_ignored);
    RUN_TEST(test_out_of_sequence_chunk_drops_the_reply);
    RUN_TEST(test_error_bit_long_reply_and_short_chunks);
    RUN_TEST(test_status_ex_of_2025_12_and_2026_6);
    RUN_TEST(test_status_ex_rejects_short_and_malformed);
    return UNITY_END();
}
