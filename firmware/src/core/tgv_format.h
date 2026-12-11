#pragma once
// The .tgv microSD container of 5.7: append-only, little-endian, byte-packed.
// File header: "TGV1", width u16, height u16, reserved u32 (0), boot_id u32. Record: "TGFR", capture_ts_ms u32, len u32, JPEG.
#include <cstddef>
#include <cstdint>

namespace tg {

constexpr size_t   kTgvHeaderLen = 16;
constexpr size_t   kTgvRecordHeaderLen = 12;
constexpr uint32_t kTgvPartBytes = 512u * 1024u * 1024u;   // a new part at 512 MB
constexpr uint32_t kTgvMinFreeStartMb = 64;
constexpr uint32_t kTgvMinFreeRunMb = 16;
constexpr uint8_t  kTgvMaxNameBumps = 16;

void tgvEncodeHeader(uint8_t out[kTgvHeaderLen], uint16_t width, uint16_t height, uint32_t boot_id);
void tgvEncodeRecordHeader(uint8_t out[kTgvRecordHeaderLen], uint32_t capture_ts_ms, uint32_t len);
// "/sdcard/TG/TGhhhhpp.TGV": hhhh is the low 16 bits of the id in upper-case hex, pp the part number. out needs 24 bytes.
void tgvFileName(char out[24], uint16_t id16, uint8_t part);

}  // namespace tg
