#include "dshot_frame.h"
#include <cmath>

namespace tg {

uint16_t dshotFrame(uint16_t value, bool telemetry) {
    const uint16_t x = static_cast<uint16_t>(((value & 0x7FFu) << 1) | (telemetry ? 1u : 0u));
    const uint16_t crc = static_cast<uint16_t>((x ^ (x >> 4) ^ (x >> 8)) & 0x0Fu);
    return static_cast<uint16_t>((x << 4) | crc);
}

uint16_t throttleToDshot(float u) {
    if (!(u > 0.0f)) u = 0.0f;
    if (u > 1.0f) u = 1.0f;
    return static_cast<uint16_t>(48 + std::lround(u * 1999.0f));
}

}  // namespace tg
