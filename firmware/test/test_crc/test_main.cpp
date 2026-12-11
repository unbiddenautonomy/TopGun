#include <unity.h>
#include "crc16.h"
#include "crc8_dvb_s2.h"

void setUp() {}
void tearDown() {}

static const uint8_t kCheck[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};

void test_crc16_check_value() { TEST_ASSERT_EQUAL_HEX16(0x29B1, tg::crc16CcittFalse(kCheck, sizeof kCheck)); }

void test_crc16_empty_is_init() { TEST_ASSERT_EQUAL_HEX16(0xFFFF, tg::crc16CcittFalse(kCheck, 0)); }

void test_crc16_incremental_matches_whole() {
    const uint16_t a = tg::crc16CcittFalse(kCheck, 4);
    TEST_ASSERT_EQUAL_HEX16(0x29B1, tg::crc16CcittFalse(kCheck + 4, 5, a));
}

void test_crc8_check_value() { TEST_ASSERT_EQUAL_HEX8(0xBC, tg::crc8DvbS2(kCheck, sizeof kCheck)); }

void test_crc8_incremental_matches_whole() {
    const uint8_t a = tg::crc8DvbS2(kCheck, 3);
    TEST_ASSERT_EQUAL_HEX8(0xBC, tg::crc8DvbS2(kCheck + 3, 6, a));
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_crc16_check_value);
    RUN_TEST(test_crc16_empty_is_init);
    RUN_TEST(test_crc16_incremental_matches_whole);
    RUN_TEST(test_crc8_check_value);
    RUN_TEST(test_crc8_incremental_matches_whole);
    return UNITY_END();
}
