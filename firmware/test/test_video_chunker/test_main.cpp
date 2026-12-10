#include <unity.h>
#include "packet_codec.h"
#include "tg_testkit.h"
#include "video_chunker.h"

using namespace tg;
using namespace tg::test;

void setUp() {}
void tearDown() {}

static void checkSizes(uint32_t len, uint8_t expect_count, size_t last_len) {
    VideoChunker c;
    c.setSession(5);
    c.startFrame(len, 100);
    uint8_t h[26];
    uint16_t crc;
    size_t off, n, total = 0;
    int count = 0;
    while (c.next(200, h, crc, off, n)) {
        TEST_ASSERT_EQUAL_UINT(total, off);
        total += n;
        ++count;
        if (count < expect_count) TEST_ASSERT_EQUAL_UINT(1400, n);
        else TEST_ASSERT_EQUAL_UINT(last_len, n);
        TEST_ASSERT_EQUAL_UINT8(expect_count, h[17]);
    }
    TEST_ASSERT_EQUAL_INT(expect_count, count);
    TEST_ASSERT_EQUAL_UINT(len, total);
}

void test_chunk_counts_and_sizes() {
    checkSizes(1, 1, 1);
    checkSizes(1400, 1, 1400);
    checkSizes(1401, 2, 1);
    checkSizes(357000, 255, 357000 - 254 * 1400);
}

void test_header_vector() {
    VideoChunker c;
    c.setSession(0x1A2B);
    c.setFrameIdForTest(0x0041);
    c.setSeqForTest(900);
    c.startFrame(20480, 987654);
    TEST_ASSERT_EQUAL_UINT16(0x0042, c.frameId());
    uint8_t h[26];
    uint16_t crc;
    size_t off, n;
    TEST_ASSERT_TRUE(c.next(987700, h, crc, off, n));
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kVideoHeader, h, 26);
    TEST_ASSERT_EQUAL_HEX16(0x767F, crc);
    TEST_ASSERT_EQUAL_UINT(1400, n);
    TEST_ASSERT_TRUE(c.next(987701, h, crc, off, n));
    TEST_ASSERT_EQUAL_UINT8(1, h[16]);                 // chunk_idx
    TEST_ASSERT_EQUAL_UINT16(901, h[6] | (h[7] << 8));  // seq + 1
}

void test_frame_id_wrap() {
    VideoChunker c;
    c.setSession(1);
    c.setFrameIdForTest(0xFFFF);
    c.startFrame(10, 0);
    TEST_ASSERT_EQUAL_UINT16(0, c.frameId());
    c.startFrame(10, 0);
    TEST_ASSERT_EQUAL_UINT16(1, c.frameId());
}

void test_oversize_frame_sends_nothing() {
    VideoChunker c;
    c.startFrame(357001, 0);
    uint8_t h[26];
    uint16_t crc;
    size_t off, n;
    TEST_ASSERT_FALSE(c.next(0, h, crc, off, n));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_chunk_counts_and_sizes);
    RUN_TEST(test_header_vector);
    RUN_TEST(test_frame_id_wrap);
    RUN_TEST(test_oversize_frame_sends_nothing);
    return UNITY_END();
}
