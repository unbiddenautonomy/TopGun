#include "tgv_format.h"
#include "byte_io.h"

namespace tg {

void tgvEncodeHeader(uint8_t out[kTgvHeaderLen], uint16_t width, uint16_t height, uint32_t boot_id) {
    out[0] = 'T'; out[1] = 'G'; out[2] = 'V'; out[3] = '1';
    putU16LE(out + 4, width);
    putU16LE(out + 6, height);
    putU32LE(out + 8, 0);
    putU32LE(out + 12, boot_id);
}

void tgvEncodeRecordHeader(uint8_t out[kTgvRecordHeaderLen], uint32_t capture_ts_ms, uint32_t len) {
    out[0] = 'T'; out[1] = 'G'; out[2] = 'F'; out[3] = 'R';
    putU32LE(out + 4, capture_ts_ms);
    putU32LE(out + 8, len);
}

void tgvFileName(char out[24], uint16_t id16, uint8_t part) {
    static const char kHex[] = "0123456789ABCDEF";
    const char prefix[] = "/sdcard/TG/TG";
    size_t i = 0;
    for (; prefix[i]; ++i) out[i] = prefix[i];
    out[i++] = kHex[(id16 >> 12) & 0xF];
    out[i++] = kHex[(id16 >> 8) & 0xF];
    out[i++] = kHex[(id16 >> 4) & 0xF];
    out[i++] = kHex[id16 & 0xF];
    out[i++] = kHex[(part >> 4) & 0xF];
    out[i++] = kHex[part & 0xF];
    out[i++] = '.'; out[i++] = 'T'; out[i++] = 'G'; out[i++] = 'V';
    out[i] = '\0';
}

}  // namespace tg
