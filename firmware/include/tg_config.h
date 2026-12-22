#pragma once
#include <cstddef>
#include <cstdint>

namespace tg::cfg {

constexpr uint16_t kControlPort = 47800;
constexpr uint16_t kVideoPort   = 47801;
constexpr size_t   kMaxControlDatagram = 256;     // bytes
constexpr size_t   kVideoChunkData     = 1400;    // bytes of JPEG per chunk
constexpr size_t   kEventRingBytes     = 4096;    // internal RAM
constexpr size_t   kLogRingBytes       = 65536;   // PSRAM
constexpr size_t   kSdRingBytes        = 524288;  // PSRAM, TG_FEATURE_SD only

struct TaskDef { const char* name; uint32_t stack_bytes; uint8_t priority; int8_t core; };
constexpr TaskDef kNetRx   {"tg_net_rx",  4096, 20, 0};
constexpr TaskDef kTelem   {"tg_telem",   4096, 17, 0};
constexpr TaskDef kVideo   {"tg_video",   6144, 10, 0};
constexpr TaskDef kMonitor {"tg_monitor", 3072,  8, 0};
constexpr TaskDef kWdt     {"tg_wdt",     2048, 24, 0};   // single only
constexpr TaskDef kCtrl    {"tg_ctrl",    4096, 24, 1};   // single only
constexpr TaskDef kState   {"tg_state",   4096, 22, 1};
constexpr TaskDef kFcRx    {"tg_fc_rx",   3072, 21, 1};   // split only
constexpr TaskDef kPhys    {"tg_phys",    3072, 19, 1};   // TG_FEATURE_PHYS_CTRL only
constexpr TaskDef kSd      {"tg_sd",      4096,  5, 1};   // TG_FEATURE_SD only
constexpr TaskDef kTof     {"tg_tof",     3072,  6, 1};   // TG_FEATURE_TOF only (I-9)
constexpr TaskDef kWeb     {"tg_web",     4096,  4, 0};   // TG_FEATURE_WEB only (I-27). Starts and stops the HTTP server.
constexpr uint32_t kWebServerStack = 5120;                // the server's own task, which exists only while it runs

// Camera pins of the XIAO ESP32S3 Sense, GPIO numbers. PWDN and RESET are not connected (-1).
constexpr int kCamXclk = 10, kCamPclk = 13, kCamVsync = 38, kCamHref = 47, kCamSda = 40, kCamScl = 39;
constexpr int kCamD0 = 15, kCamD1 = 17, kCamD2 = 18, kCamD3 = 16, kCamD4 = 14, kCamD5 = 12, kCamD6 = 11, kCamD7 = 48;

struct VideoProfile { uint16_t width; uint16_t height; uint8_t jpeg_quality; uint8_t fps_cap; };
constexpr VideoProfile kVideoProfiles[3] = {
    {320, 240, 12, 25},    // VP0
    {640, 480, 12, 20},    // VP1, default
    {800, 600, 10, 15},    // VP2
};

}  // namespace tg::cfg
