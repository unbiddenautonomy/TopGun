#include "crc16.h"

namespace tg {
namespace {
struct Crc16Table {
    uint16_t v[256];
    constexpr Crc16Table() : v{} {
        for (unsigned i = 0; i < 256; ++i) {
            uint16_t c = static_cast<uint16_t>(i << 8);
            for (int b = 0; b < 8; ++b) {
                c = (c & 0x8000u) ? static_cast<uint16_t>((c << 1) ^ 0x1021u) : static_cast<uint16_t>(c << 1);
            }
            v[i] = c;
        }
    }
};
constexpr Crc16Table kTable{};   // constant data, placed in flash
}  // namespace

uint16_t crc16CcittFalse(const uint8_t* data, size_t len, uint16_t crc) {
    for (size_t i = 0; i < len; ++i) {
        crc = static_cast<uint16_t>((crc << 8) ^ kTable.v[static_cast<uint8_t>((crc >> 8) ^ data[i])]);
    }
    return crc;
}
}  // namespace tg
