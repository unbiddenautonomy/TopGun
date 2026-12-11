#include "crc8_dvb_s2.h"

namespace tg {
namespace {
struct Crc8Table {
    uint8_t v[256];
    constexpr Crc8Table() : v{} {
        for (unsigned i = 0; i < 256; ++i) {
            uint8_t c = static_cast<uint8_t>(i);
            for (int b = 0; b < 8; ++b) {
                c = (c & 0x80u) ? static_cast<uint8_t>((c << 1) ^ 0xD5u) : static_cast<uint8_t>(c << 1);
            }
            v[i] = c;
        }
    }
};
constexpr Crc8Table kTable{};
}  // namespace

uint8_t crc8DvbS2(const uint8_t* data, size_t len, uint8_t crc) {
    for (size_t i = 0; i < len; ++i) crc = kTable.v[static_cast<uint8_t>(crc ^ data[i])];
    return crc;
}
}  // namespace tg
