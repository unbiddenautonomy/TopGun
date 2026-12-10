#pragma once
#include <cstddef>
#include <cstdint>

namespace tg {
// CRC-16/CCITT-FALSE: polynomial 0x1021, initial 0xFFFF, no reflection, no final XOR. Check value 0x29B1.
uint16_t crc16CcittFalse(const uint8_t* data, size_t len, uint16_t crc = 0xFFFF);
}  // namespace tg
