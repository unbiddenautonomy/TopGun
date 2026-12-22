#pragma once
// I-22: read-only MSP side channel to the Betaflight flight controller (split target).
//
// The XIAO has one UART to the flight controller, carrying RC frames out and CRSF telemetry back. Betaflight answers
// MSP requests that arrive inside CRSF frames on that same UART ("MSP over telemetry", USE_MSP_OVER_TELEMETRY):
// frame type 0x7A carries a request, 0x7B the reply. The payload after the destination and origin addresses is a
// status byte followed by the MSP body without its '$M<' header and checksum:
//   status: bits 0-3 sequence, bit 4 first chunk, bits 5-6 MSP version (1), bit 7 error
//   first chunk: status, size, command, data...   later chunks: status, data...
// Only MSP_STATUS_EX is requested, and only its arming-disable flags are used. There is no write path.
#include <cstddef>
#include <cstdint>

#include "tg_status.h"

namespace tg {

namespace msp {
constexpr uint8_t kCmdStatusEx = 150;                 // MSP_STATUS_EX
constexpr uint8_t kCrsfTypeRequest = 0x7A, kCrsfTypeResponse = 0x7B;
constexpr uint8_t kAddrFlightController = 0xC8, kAddrRadio = 0xEA;
constexpr uint8_t kStatusSeqMask = 0x0F, kStatusStart = 0x10, kStatusVersionV1 = 1u << 5, kStatusError = 0x80;
constexpr size_t  kRequestFrameLen = 9;
}  // namespace msp

// One MSPv1 request with no payload as a whole CRSF frame: C8 07 7A C8 EA <status> 00 <cmd> <crc8>.
void encodeMspRequest(uint8_t cmd, uint8_t seq, uint8_t out[msp::kRequestFrameLen]);

// Rebuilds MSP replies from the payloads of CRSF 0x7B frames, as CrsfCodec::feed returns them (destination first).
class MspResponseAssembler {
public:
    static constexpr size_t kMaxData = 64;
    struct Response { uint8_t cmd; bool error; uint8_t len; uint8_t data[kMaxData]; };

    void reset();
    // True when this chunk completes a reply. `out` stays valid until the next call. A chunk out of sequence, or a
    // reply longer than kMaxData, drops the reply in progress.
    bool feed(const uint8_t* payload, uint8_t len, const Response*& out);
private:
    Response r_{};
    uint8_t  have_ = 0, last_seq_ = 0;
    bool     started_ = false;
};

struct FcArmingStatus {
    uint32_t disable_flags;           // armingDisableFlags of Betaflight's runtime_config.h
    uint8_t  flag_count;              // ARMING_DISABLE_FLAGS_COUNT: 26 in 4.5, 29 in 2025.12, 30 in 2026.6
    uint16_t cpu_load_pct10;          // average system load, 0.1 %
    bool     reboot_required;
};

// The MSP_STATUS_EX reply of Betaflight 4.5, 2025.12 and 2026.6. Their layouts agree up to the fields read here:
// u16 cycle time, u16 I2C errors, u16 sensors, u32 flight modes, u8 PID profile, u16 load, u8 PID profile count,
// u8 rate profile, u8 n, n further flight-mode bytes, u8 flag count, u32 arming-disable flags, u8 config state.
Status decodeStatusEx(const uint8_t* data, uint8_t len, FcArmingStatus& out);

}  // namespace tg
