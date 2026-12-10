#pragma once
#include <cstddef>
#include <cstdint>

namespace tg {
// CRC-8 DVB-S2: polynomial 0xD5, initial 0x00, no reflection. Check value 0xBC. Used by CRSF.
uint8_t crc8DvbS2(const uint8_t* data, size_t len, uint8_t crc = 0x00);
}  // namespace tg
