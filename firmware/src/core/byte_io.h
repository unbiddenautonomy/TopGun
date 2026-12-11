#pragma once
// Byte-wise little- and big-endian field access (blueprint 0.5 and 5.4). No alignment assumptions, no struct copies.
#include <cstddef>
#include <cstdint>

namespace tg {

inline void putU16LE(uint8_t* p, uint16_t v) { p[0] = static_cast<uint8_t>(v); p[1] = static_cast<uint8_t>(v >> 8); }
inline void putI16LE(uint8_t* p, int16_t v) { putU16LE(p, static_cast<uint16_t>(v)); }
inline void putU32LE(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v); p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16); p[3] = static_cast<uint8_t>(v >> 24);
}
inline void putI32LE(uint8_t* p, int32_t v) { putU32LE(p, static_cast<uint32_t>(v)); }

inline uint16_t getU16LE(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8)); }
inline int16_t  getI16LE(const uint8_t* p) { return static_cast<int16_t>(getU16LE(p)); }
inline uint32_t getU32LE(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
}
inline int32_t  getI32LE(const uint8_t* p) { return static_cast<int32_t>(getU32LE(p)); }

inline uint16_t getU16BE(const uint8_t* p) { return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]); }
inline int16_t  getI16BE(const uint8_t* p) { return static_cast<int16_t>(getU16BE(p)); }
inline uint32_t getU24BE(const uint8_t* p) {
    return (static_cast<uint32_t>(p[0]) << 16) | (static_cast<uint32_t>(p[1]) << 8) | static_cast<uint32_t>(p[2]);
}

}  // namespace tg
