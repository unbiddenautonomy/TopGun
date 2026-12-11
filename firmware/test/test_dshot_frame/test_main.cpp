#include <unity.h>
#include "dshot_frame.h"

using namespace tg;

void setUp() {}
void tearDown() {}

void test_frame_vectors() {
    TEST_ASSERT_EQUAL_HEX16(0x0000, dshotFrame(0, false));
    TEST_ASSERT_EQUAL_HEX16(0x0606, dshotFrame(48, false));
    TEST_ASSERT_EQUAL_HEX16(0x13CE, dshotFrame(158, false));
    TEST_ASSERT_EQUAL_HEX16(0x82C6, dshotFrame(1046, false));
    TEST_ASSERT_EQUAL_HEX16(0xFFEE, dshotFrame(2047, false));
}

void test_telemetry_bit_changes_crc() {
    const uint16_t f = dshotFrame(dshot_cmd::SPIN_DIRECTION_REVERSED, true);
    TEST_ASSERT_EQUAL_HEX16(21u << 5 | 1u << 4, f & 0xFFF0);
    const uint16_t x = (21u << 1) | 1u;
    TEST_ASSERT_EQUAL_HEX16((x ^ (x >> 4) ^ (x >> 8)) & 0xF, f & 0xF);
}

void test_throttle_values() {
    TEST_ASSERT_EQUAL_UINT16(158, throttleToDshot(0.055f));
    TEST_ASSERT_EQUAL_UINT16(1048, throttleToDshot(0.5f));
    TEST_ASSERT_EQUAL_UINT16(1647, throttleToDshot(0.8f));
    TEST_ASSERT_EQUAL_UINT16(2047, throttleToDshot(1.0f));
    TEST_ASSERT_EQUAL_UINT16(48, throttleToDshot(-0.2f));
    TEST_ASSERT_EQUAL_UINT16(2047, throttleToDshot(1.5f));
    TEST_ASSERT_EQUAL_UINT16(158, kDshotIdle);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_frame_vectors);
    RUN_TEST(test_telemetry_bit_changes_crc);
    RUN_TEST(test_throttle_values);
    return UNITY_END();
}
