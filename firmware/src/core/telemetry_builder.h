#pragma once
#include "messages.h"
#include "tg_types.h"

namespace tg {

struct SystemStats {                         // filled by SystemMonitor and CameraStreamer in tg_monitor
    uint32_t uptime_s; uint16_t heap_free_kb, heap_min_kb, psram_free_kb, heap_largest_kb; uint8_t cpu0_pct, cpu1_pct;
    uint16_t cam_fps_x10, tx_fps_x10, frames_dropped; uint8_t video_profile, jpeg_quality; SdState sd_state;
    int8_t temp_c; uint8_t reset_reason; uint8_t wifi_channel; int8_t rssi_dbm;   // rssi_dbm 0: unknown
};

namespace telemetry {
// Unit conversions: rad to 0.01 deg, rad/s to 0.1 deg/s, 0..1 to 0..10000. Unavailable fields get the sentinel of 3.1.4.
void buildTelemetry(const StateSnapshot& s, uint32_t now_ms, int8_t rssi_dbm, TelemetryMsg& out);
void buildStatus(const SystemStats& sys, const StateSnapshot& s, StatusMsg& out);

int16_t radToCdegWrapped(float rad);      // -18000..17999
int16_t radToCdegPitch(float rad);        // -9000..9000
int16_t radPerSToDdps(float rad_s);       // 0.1 deg/s, saturates at +-32766
uint16_t unitTo10000(float v);            // 0..1 to 0..10000
}

}  // namespace tg
