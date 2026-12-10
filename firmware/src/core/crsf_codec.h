#pragma once
// CRSF frames between the ESP32 and the Betaflight flight controller (blueprint 4.5 and 3.1.7).
#include <cstddef>
#include <cstdint>
#include "tg_status.h"

namespace tg {

class CrsfCodec {
public:
    enum class FrameType : uint8_t { BATTERY = 0x08, BARO_ALTITUDE = 0x09, RC_CHANNELS = 0x16, ATTITUDE = 0x1E, FLIGHT_MODE = 0x21 };
    struct Battery    { uint16_t vbat_mv; uint16_t current_ca; uint32_t mah_used; uint8_t remaining_pct; };
    struct Attitude   { float pitch_rad, roll_rad, yaw_rad; };            // as sent, before FC_ATT_SIGNS
    struct FlightMode { char text[16]; bool disarmed_star; uint8_t mode_code; };
    struct RcChannels { uint16_t us[16]; };

    static constexpr size_t kRcFrameLen = 26;
    static constexpr size_t kMaxFrameLen = 64;
    static constexpr uint8_t kSyncFc = 0xC8, kSyncRadio = 0xEA, kSyncRx = 0xEE;

    static uint16_t usToTicks(uint16_t us);       // 172 + ((us - 988) * 1639 + 512) / 1024, clamped to 172..1811
    static uint16_t ticksToUs(uint16_t ticks);    // 988 + ((ticks - 172) * 1024 + 819) / 1639
    static void     encodeRcFrame(const uint16_t ch_us[16], uint8_t out[26]);

    CrsfCodec() { reset(); }
    void reset();
    // Stream parser. Feed one byte at a time. True: a whole valid frame is available until the next call.
    bool feed(uint8_t byte, uint8_t& type, const uint8_t*& payload, uint8_t& payload_len);
    uint32_t crcErrors() const;

    static Status decodeBattery(const uint8_t* payload, uint8_t len, Battery& out);        // ERR_SHORT when len is too small
    static Status decodeAttitude(const uint8_t* payload, uint8_t len, Attitude& out);
    static Status decodeFlightMode(const uint8_t* payload, uint8_t len, FlightMode& out);  // ERR_FORMAT without a terminating 0x00
    static Status decodeBaroAltitude(const uint8_t* payload, uint8_t len, int32_t& alt_cm_out);
    static Status decodeRcChannels(const uint8_t* payload, uint8_t len, RcChannels& out);  // used by CrsfControllerInput
    static uint8_t modeCode(const char* text_without_star);   // ACRO/AIR 1, STAB 2, HOR 3, !FS! 4, !ERR 5, else 6
private:
    void drop(size_t n);
    uint8_t buf_[kMaxFrameLen]; uint8_t len_; uint32_t crc_errors_; uint8_t consume_;
};

}  // namespace tg
