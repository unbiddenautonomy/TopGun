#include "crsf_codec.h"
#include <cstring>
#include "byte_io.h"
#include "crc8_dvb_s2.h"

namespace tg {

uint16_t CrsfCodec::usToTicks(uint16_t us) {
    if (us <= 988) return 172;
    const uint32_t t = 172u + ((static_cast<uint32_t>(us) - 988u) * 1639u + 512u) / 1024u;
    return static_cast<uint16_t>(t > 1811u ? 1811u : t);
}

uint16_t CrsfCodec::ticksToUs(uint16_t ticks) {
    if (ticks <= 172) return 988;
    return static_cast<uint16_t>(988u + ((static_cast<uint32_t>(ticks) - 172u) * 1024u + 819u) / 1639u);
}

void CrsfCodec::encodeRcFrame(const uint16_t ch_us[16], uint8_t out[26]) {
    out[0] = kSyncFc;
    out[1] = 24;   // type + 22 payload bytes + CRC
    out[2] = static_cast<uint8_t>(FrameType::RC_CHANNELS);
    uint8_t* p = out + 3;
    std::memset(p, 0, 22);
    uint32_t bitpos = 0;
    for (int i = 0; i < 16; ++i) {
        const uint32_t v = usToTicks(ch_us[i]) & 0x7FFu;
        for (int b = 0; b < 11; ++b, ++bitpos) {
            if (v & (1u << b)) p[bitpos >> 3] |= static_cast<uint8_t>(1u << (bitpos & 7));
        }
    }
    out[25] = crc8DvbS2(out + 2, 23);
}

void CrsfCodec::reset() {
    len_ = 0;
    crc_errors_ = 0;
    consume_ = 0;
}

uint32_t CrsfCodec::crcErrors() const { return crc_errors_; }

void CrsfCodec::drop(size_t n) {
    if (n >= len_) { len_ = 0; return; }
    std::memmove(buf_, buf_ + n, len_ - n);
    len_ = static_cast<uint8_t>(len_ - n);
}

bool CrsfCodec::feed(uint8_t byte, uint8_t& type, const uint8_t*& payload, uint8_t& payload_len) {
    if (consume_) {   // the frame returned by the previous call
        drop(consume_);
        consume_ = 0;
    }
    if (len_ >= kMaxFrameLen) drop(1);
    buf_[len_++] = byte;
    for (;;) {
        if (len_ == 0) return false;
        if (buf_[0] != kSyncFc && buf_[0] != kSyncRadio && buf_[0] != kSyncRx) { drop(1); continue; }
        if (len_ < 2) return false;
        const uint8_t flen = buf_[1];
        if (flen < 2 || flen > 62) { drop(1); continue; }
        const size_t total = static_cast<size_t>(flen) + 2;
        if (len_ < total) return false;
        const uint8_t crc = crc8DvbS2(buf_ + 2, flen - 1);
        if (crc != buf_[total - 1]) {
            ++crc_errors_;
            drop(1);
            continue;
        }
        type = buf_[2];
        payload = buf_ + 3;
        payload_len = static_cast<uint8_t>(flen - 2);
        consume_ = static_cast<uint8_t>(total);
        return true;
    }
}

Status CrsfCodec::decodeBattery(const uint8_t* p, uint8_t len, Battery& out) {
    if (len < 8) return Status::ERR_SHORT;
    out.vbat_mv = static_cast<uint16_t>(getU16BE(p) * 100u);
    out.current_ca = static_cast<uint16_t>(getU16BE(p + 2) * 10u);
    out.mah_used = getU24BE(p + 4);
    out.remaining_pct = p[7];
    return Status::OK;
}

Status CrsfCodec::decodeAttitude(const uint8_t* p, uint8_t len, Attitude& out) {
    if (len < 6) return Status::ERR_SHORT;
    out.pitch_rad = static_cast<float>(getI16BE(p)) / 10000.0f;
    out.roll_rad = static_cast<float>(getI16BE(p + 2)) / 10000.0f;
    out.yaw_rad = static_cast<float>(getI16BE(p + 4)) / 10000.0f;
    return Status::OK;
}

uint8_t CrsfCodec::modeCode(const char* t) {
    if (std::strcmp(t, "ACRO") == 0 || std::strcmp(t, "AIR") == 0) return 1;
    if (std::strcmp(t, "STAB") == 0) return 2;
    if (std::strcmp(t, "HOR") == 0) return 3;
    if (std::strcmp(t, "!FS!") == 0) return 4;
    if (std::strcmp(t, "!ERR") == 0) return 5;
    return 6;
}

Status CrsfCodec::decodeFlightMode(const uint8_t* p, uint8_t len, FlightMode& out) {
    if (len < 1) return Status::ERR_SHORT;
    size_t n = 0;
    while (n < len && p[n] != 0) ++n;
    if (n == len) return Status::ERR_FORMAT;
    if (n > 15) n = 15;
    std::memcpy(out.text, p, n);
    out.text[n] = 0;
    out.disarmed_star = n > 0 && out.text[n - 1] == '*';
    char base[16];
    std::memcpy(base, out.text, n + 1);
    if (out.disarmed_star) base[n - 1] = 0;
    out.mode_code = modeCode(base);
    return Status::OK;
}

Status CrsfCodec::decodeBaroAltitude(const uint8_t* p, uint8_t len, int32_t& alt_cm_out) {
    if (len < 2) return Status::ERR_SHORT;
    const uint16_t v = getU16BE(p);
    if (v & 0x8000u) alt_cm_out = static_cast<int32_t>(v & 0x7FFFu) * 100;
    else alt_cm_out = (static_cast<int32_t>(v) - 10000) * 10;
    return Status::OK;
}

Status CrsfCodec::decodeRcChannels(const uint8_t* p, uint8_t len, RcChannels& out) {
    if (len < 22) return Status::ERR_SHORT;
    uint32_t bitpos = 0;
    for (int i = 0; i < 16; ++i) {
        uint16_t v = 0;
        for (int b = 0; b < 11; ++b, ++bitpos) {
            if (p[bitpos >> 3] & (1u << (bitpos & 7))) v = static_cast<uint16_t>(v | (1u << b));
        }
        out.us[i] = ticksToUs(v);
    }
    return Status::OK;
}

}  // namespace tg
