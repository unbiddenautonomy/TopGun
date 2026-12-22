#include "msp_codec.h"

#include <cstring>

#include "crc8_dvb_s2.h"

namespace tg {

void encodeMspRequest(uint8_t cmd, uint8_t seq, uint8_t out[msp::kRequestFrameLen]) {
    out[0] = msp::kAddrFlightController;      // sync byte, as on the RC frames
    out[1] = 7;                               // type, destination, origin, status, size, command, CRC
    out[2] = msp::kCrsfTypeRequest;
    out[3] = msp::kAddrFlightController;      // destination
    out[4] = msp::kAddrRadio;                 // origin: the reply comes back addressed to it
    out[5] = static_cast<uint8_t>(msp::kStatusStart | msp::kStatusVersionV1 | (seq & msp::kStatusSeqMask));
    out[6] = 0;                               // MSPv1 payload size
    out[7] = cmd;
    out[8] = crc8DvbS2(out + 2, 6);
}

void MspResponseAssembler::reset() {
    r_ = Response{};
    have_ = 0;
    last_seq_ = 0;
    started_ = false;
}

bool MspResponseAssembler::feed(const uint8_t* p, uint8_t len, const Response*& out) {
    // destination, origin, status, then the chunk
    if (len < 4) return false;
    const uint8_t status = p[2];
    const uint8_t seq = status & msp::kStatusSeqMask;
    const uint8_t* body = p + 3;
    uint8_t n = static_cast<uint8_t>(len - 3);
    if (status & msp::kStatusStart) {
        if (n < 2) { started_ = false; return false; }
        const uint8_t size = body[0];
        if (size == 0xFF || size > kMaxData) { started_ = false; return false; }   // jumbo or too long: not ours
        r_ = Response{};
        r_.cmd = body[1];
        r_.error = (status & msp::kStatusError) != 0;
        r_.len = size;
        have_ = 0;
        started_ = true;
        body += 2;
        n = static_cast<uint8_t>(n - 2);
    } else {
        if (!started_ || seq != ((last_seq_ + 1) & msp::kStatusSeqMask)) { started_ = false; return false; }
    }
    last_seq_ = seq;
    const uint8_t want = static_cast<uint8_t>(r_.len - have_);
    const uint8_t take = n < want ? n : want;      // a last chunk may carry padding: it is ignored
    std::memcpy(r_.data + have_, body, take);
    have_ = static_cast<uint8_t>(have_ + take);
    if (have_ < r_.len) return false;
    started_ = false;
    out = &r_;
    return true;
}

Status decodeStatusEx(const uint8_t* d, uint8_t len, FcArmingStatus& out) {
    constexpr uint8_t kExtraCountAt = 15;          // 2 + 2 + 2 + 4 + 1 + 2 + 1 + 1
    if (len < kExtraCountAt + 1) return Status::ERR_SHORT;
    const uint8_t extra = d[kExtraCountAt];
    if (extra > 15) return Status::ERR_FORMAT;     // Betaflight sends at most 15
    const uint8_t at = static_cast<uint8_t>(kExtraCountAt + 1 + extra);
    if (len < at + 6) return Status::ERR_SHORT;    // count, 4 flag bytes, config state
    out.cpu_load_pct10 = static_cast<uint16_t>(d[11] | (d[12] << 8));
    out.flag_count = d[at];
    if (out.flag_count == 0 || out.flag_count > 32) return Status::ERR_FORMAT;
    out.disable_flags = static_cast<uint32_t>(d[at + 1]) | (static_cast<uint32_t>(d[at + 2]) << 8) |
                        (static_cast<uint32_t>(d[at + 3]) << 16) | (static_cast<uint32_t>(d[at + 4]) << 24);
    out.reboot_required = (d[at + 5] & 0x01) != 0;
    return Status::OK;
}

}  // namespace tg
