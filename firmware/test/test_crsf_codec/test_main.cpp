#include <unity.h>
#include <cstring>
#include "crc8_dvb_s2.h"
#include "crsf_codec.h"
#include "tg_testkit.h"

using namespace tg;
using namespace tg::test;

void setUp() {}
void tearDown() {}

void test_microsecond_table() {
    const uint16_t us[] = {988, 1000, 1050, 1250, 1297, 1500, 1800, 1810, 2000, 2012};
    const uint16_t ticks[] = {172, 191, 271, 591, 667, 992, 1472, 1488, 1792, 1811};
    for (size_t i = 0; i < sizeof us / sizeof us[0]; ++i) TEST_ASSERT_EQUAL_UINT16(ticks[i], CrsfCodec::usToTicks(us[i]));
    TEST_ASSERT_EQUAL_UINT16(172, CrsfCodec::usToTicks(900));
    TEST_ASSERT_EQUAL_UINT16(1811, CrsfCodec::usToTicks(2100));
    // Round trip within 1 us across the range.
    for (uint16_t u = 988; u <= 2011; ++u) TEST_ASSERT_UINT_WITHIN(1, u, CrsfCodec::ticksToUs(CrsfCodec::usToTicks(u)));
}

static void frame(const uint16_t first8[8], uint8_t out[26]) {
    uint16_t ch[16];
    for (int i = 0; i < 8; ++i) ch[i] = first8[i];
    for (int i = 8; i < 16; ++i) ch[i] = 1500;
    CrsfCodec::encodeRcFrame(ch, out);
}

void test_rc_frame_vectors() {
    uint8_t out[26];
    const uint16_t disarmed[8] = {1500, 1500, 988, 1500, 1000, 1800, 1000, 1000};
    frame(disarmed, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kRcDisarmed, out, 26);
    const uint16_t idle[8] = {1500, 1500, 988, 1500, 1800, 1800, 1000, 1000};
    frame(idle, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kRcArmedIdle, out, 26);
    const uint16_t flight[8] = {1571, 1464, 1297, 1575, 1800, 1800, 1000, 1000};
    frame(flight, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kRcFlight, out, 26);
    const uint16_t gyro[8] = {1500, 988, 988, 988, 1000, 1800, 1000, 1000};
    frame(gyro, out);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(golden::kRcGyroCal, out, 26);
}

void test_rc_channels_decode() {
    CrsfCodec::RcChannels rc{};
    TEST_ASSERT_EQUAL(Status::OK, CrsfCodec::decodeRcChannels(golden::kRcFlight + 3, 22, rc));
    TEST_ASSERT_UINT_WITHIN(1, 1571, rc.us[0]);
    TEST_ASSERT_UINT_WITHIN(1, 1297, rc.us[2]);
    TEST_ASSERT_UINT_WITHIN(1, 1500, rc.us[15]);
    TEST_ASSERT_EQUAL(Status::ERR_SHORT, CrsfCodec::decodeRcChannels(golden::kRcFlight + 3, 21, rc));
}

struct Parsed { uint8_t type; uint8_t len; uint8_t payload[64]; };

static int feedAll(CrsfCodec& c, const uint8_t* b, size_t n, Parsed* out, int max) {
    int k = 0;
    for (size_t i = 0; i < n; ++i) {
        uint8_t t, l;
        const uint8_t* p;
        if (c.feed(b[i], t, p, l) && k < max) {
            out[k].type = t;
            out[k].len = l;
            std::memcpy(out[k].payload, p, l);
            ++k;
        }
    }
    return k;
}

void test_telemetry_vectors() {
    CrsfCodec c;
    Parsed f[4];
    TEST_ASSERT_EQUAL_INT(1, feedAll(c, golden::kTlmBattery, 12, f, 4));
    TEST_ASSERT_EQUAL_HEX8(0x08, f[0].type);
    CrsfCodec::Battery b{};
    TEST_ASSERT_EQUAL(Status::OK, CrsfCodec::decodeBattery(f[0].payload, f[0].len, b));
    TEST_ASSERT_EQUAL_UINT16(7400, b.vbat_mv);
    TEST_ASSERT_EQUAL_UINT16(510, b.current_ca);
    TEST_ASSERT_EQUAL_UINT32(123, b.mah_used);
    TEST_ASSERT_EQUAL_UINT8(60, b.remaining_pct);

    TEST_ASSERT_EQUAL_INT(1, feedAll(c, golden::kTlmAttitude, 10, f, 4));
    CrsfCodec::Attitude a{};
    TEST_ASSERT_EQUAL(Status::OK, CrsfCodec::decodeAttitude(f[0].payload, f[0].len, a));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.1f, a.pitch_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.05f, a.roll_rad);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, a.yaw_rad);

    TEST_ASSERT_EQUAL_INT(1, feedAll(c, golden::kTlmModeDisarmed, 10, f, 4));
    CrsfCodec::FlightMode m{};
    TEST_ASSERT_EQUAL(Status::OK, CrsfCodec::decodeFlightMode(f[0].payload, f[0].len, m));
    TEST_ASSERT_EQUAL_STRING("STAB*", m.text);
    TEST_ASSERT_TRUE(m.disarmed_star);
    TEST_ASSERT_EQUAL_UINT8(2, m.mode_code);
    TEST_ASSERT_EQUAL_INT(1, feedAll(c, golden::kTlmModeArmed, 9, f, 4));
    TEST_ASSERT_EQUAL(Status::OK, CrsfCodec::decodeFlightMode(f[0].payload, f[0].len, m));
    TEST_ASSERT_FALSE(m.disarmed_star);
    TEST_ASSERT_EQUAL_UINT8(2, m.mode_code);

    TEST_ASSERT_EQUAL_INT(1, feedAll(c, golden::kTlmBaro, 6, f, 4));
    int32_t alt = 0;
    TEST_ASSERT_EQUAL(Status::OK, CrsfCodec::decodeBaroAltitude(f[0].payload, f[0].len, alt));
    TEST_ASSERT_EQUAL_INT32(120, alt);
    const uint8_t metres[2] = {0x80, 0x05};
    TEST_ASSERT_EQUAL(Status::OK, CrsfCodec::decodeBaroAltitude(metres, 2, alt));
    TEST_ASSERT_EQUAL_INT32(500, alt);
    // Betaflight 2025.12 and newer append a vertical-speed byte (I-7): 3-byte payload, the byte is ignored.
    // -1.5 m below the power-on point (9985 dm), sinking at 1 m/s (packed -27).
    const uint8_t bf2025[6] = {0xC8, 0x05, 0x09, 0x27, 0x01, 0xE5};
    uint8_t framed[7];
    std::memcpy(framed, bf2025, 6);
    framed[6] = crc8DvbS2(framed + 2, 4);
    TEST_ASSERT_EQUAL_INT(1, feedAll(c, framed, 7, f, 4));
    TEST_ASSERT_EQUAL_UINT8(3, f[0].len);
    TEST_ASSERT_EQUAL(Status::OK, CrsfCodec::decodeBaroAltitude(f[0].payload, f[0].len, alt));
    TEST_ASSERT_EQUAL_INT32(-150, alt);
    TEST_ASSERT_EQUAL(Status::ERR_SHORT, CrsfCodec::decodeBaroAltitude(f[0].payload, 1, alt));
}

void test_mode_codes_and_format_errors() {
    TEST_ASSERT_EQUAL_UINT8(1, CrsfCodec::modeCode("ACRO"));
    TEST_ASSERT_EQUAL_UINT8(1, CrsfCodec::modeCode("AIR"));
    TEST_ASSERT_EQUAL_UINT8(3, CrsfCodec::modeCode("HOR"));
    TEST_ASSERT_EQUAL_UINT8(4, CrsfCodec::modeCode("!FS!"));
    TEST_ASSERT_EQUAL_UINT8(5, CrsfCodec::modeCode("!ERR"));
    TEST_ASSERT_EQUAL_UINT8(6, CrsfCodec::modeCode("WAIT"));
    CrsfCodec::FlightMode m{};
    const uint8_t no_nul[4] = {'S', 'T', 'A', 'B'};
    TEST_ASSERT_EQUAL(Status::ERR_FORMAT, CrsfCodec::decodeFlightMode(no_nul, 4, m));
    CrsfCodec::Battery b{};
    TEST_ASSERT_EQUAL(Status::ERR_SHORT, CrsfCodec::decodeBattery(no_nul, 4, b));
}

void test_parser_resync_after_noise_and_bad_crc() {
    CrsfCodec c;
    uint8_t stream[80];
    size_t n = 0;
    const uint8_t noise[] = {0x00, 0xFF, 0xC8, 0x00, 0x13};   // includes a fake sync with an invalid length
    std::memcpy(stream + n, noise, sizeof noise); n += sizeof noise;
    uint8_t bad[12];
    std::memcpy(bad, golden::kTlmBattery, 12);
    bad[11] ^= 0x55;   // bad CRC
    std::memcpy(stream + n, bad, 12); n += 12;
    std::memcpy(stream + n, golden::kTlmAttitude, 10); n += 10;
    std::memcpy(stream + n, golden::kTlmModeArmed, 9); n += 9;
    Parsed f[4];
    const int k = feedAll(c, stream, n, f, 4);
    TEST_ASSERT_EQUAL_INT(2, k);
    TEST_ASSERT_EQUAL_HEX8(0x1E, f[0].type);
    TEST_ASSERT_EQUAL_HEX8(0x21, f[1].type);
    TEST_ASSERT_GREATER_OR_EQUAL(1, c.crcErrors());
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_microsecond_table);
    RUN_TEST(test_rc_frame_vectors);
    RUN_TEST(test_rc_channels_decode);
    RUN_TEST(test_telemetry_vectors);
    RUN_TEST(test_mode_codes_and_format_errors);
    RUN_TEST(test_parser_resync_after_noise_and_bad_crc);
    return UNITY_END();
}
