#include "telemetry_builder.h"
#include <cmath>

namespace tg::telemetry {

namespace {
constexpr float kRadToCdeg = 18000.0f / 3.14159265358979f;
constexpr float kRadToDdeg = 1800.0f / 3.14159265358979f;
}

int16_t radToCdegWrapped(float rad) {
    long v = std::lround(rad * kRadToCdeg);
    v %= 36000;
    if (v < -18000) v += 36000;
    if (v >= 18000) v -= 36000;
    return static_cast<int16_t>(v);
}

int16_t radToCdegPitch(float rad) {
    long v = std::lround(rad * kRadToCdeg);
    if (v > 9000) v = 9000;
    if (v < -9000) v = -9000;
    return static_cast<int16_t>(v);
}

int16_t radPerSToDdps(float rad_s) {
    long v = std::lround(rad_s * kRadToDdeg);
    if (v > 32766) v = 32766;
    if (v < -32766) v = -32766;
    return static_cast<int16_t>(v);
}

uint16_t unitTo10000(float v) {
    if (!(v > 0.0f)) return 0;
    if (v >= 1.0f) return 10000;
    return static_cast<uint16_t>(std::lround(v * 10000.0f));
}

void buildTelemetry(const StateSnapshot& s, uint32_t now_ms, int8_t rssi_dbm, TelemetryMsg& out) {
    const VehicleFeedback& fb = s.fb;
    out = TelemetryMsg{};
    out.state = static_cast<uint8_t>(s.state);
    out.last_reason = static_cast<uint8_t>(s.last_reason);
    out.status_flags = s.status_flags;
    if (fb.attitude_valid) {
        out.roll = radToCdegWrapped(fb.roll_rad);
        out.pitch = radToCdegPitch(fb.pitch_rad);
        out.yaw = radToCdegWrapped(fb.yaw_rad);
    }
    out.yaw_rate = fb.yaw_rate_valid ? radPerSToDdps(fb.yaw_rate_rad_s) : static_cast<int16_t>(0x7FFF);
    out.vbat_mv = fb.vbat_valid ? fb.vbat_mv : 0;
    out.vbat_comp_mv = s.vbat_comp_mv;
    out.current_ca = fb.current_valid ? fb.current_ca : 0xFFFF;
    out.mah_used = fb.current_valid ? fb.mah_used : 0xFFFF;
    out.throttle_out = unitTo10000(s.thr_out);
    out.hover_thr = unitTo10000(s.hover_est);
    out.echo_hb_seq = s.echo_hb_valid ? s.echo_hb_seq : 0;
    if (s.echo_hb_valid) {
        const uint32_t hold = now_ms - s.echo_hb_rx_ms;
        out.echo_hb_hold_ms = hold > 65535u ? 65535u : static_cast<uint16_t>(hold);
    }
    out.last_sp_seq = s.last_sp_seq;
    out.sp_age_ms = s.sp_age_ms;
    out.sp_loss_permille = s.sp_loss_permille > 1000 ? 1000 : s.sp_loss_permille;
    out.rssi_dbm = rssi_dbm;
    long pct = std::lround(s.thr_ceiling * 100.0f);
    out.thr_ceiling_pct = static_cast<uint8_t>(pct < 0 ? 0 : (pct > 100 ? 100 : pct));
    out.prearm_fail_mask = s.prearm_fail_mask;
    if (fb.alt_valid) {
        out.alt_cm = fb.alt_cm == 0x7FFF ? static_cast<int16_t>(0x7FFE) : fb.alt_cm;
    } else {
        out.alt_cm = static_cast<int16_t>(0x7FFF);
    }
}

void buildStatus(const SystemStats& sys, const StateSnapshot& s, StatusMsg& out) {
    out = StatusMsg{};
    out.uptime_s = sys.uptime_s;
    out.heap_free_kb = sys.heap_free_kb;
    out.heap_min_kb = sys.heap_min_kb;
    out.psram_free_kb = sys.psram_free_kb;
    out.heap_largest_kb = sys.heap_largest_kb;
    out.cpu0_pct = sys.cpu0_pct > 100 ? 100 : sys.cpu0_pct;
    out.cpu1_pct = sys.cpu1_pct > 100 ? 100 : sys.cpu1_pct;
    out.loop_max_us = s.fb.loop_max_us;
    out.cam_fps_x10 = sys.cam_fps_x10;
    out.tx_fps_x10 = sys.tx_fps_x10;
    out.frames_dropped = sys.frames_dropped;
    out.video_profile = sys.video_profile;
    out.jpeg_quality = sys.jpeg_quality;
    out.sd_state = static_cast<uint8_t>(sys.sd_state);
    out.degrade_level = s.degrade_level;
    out.temp_c = sys.temp_c;
    out.reset_reason = sys.reset_reason;
    out.fault_flags = s.fault_flags;
    out.fc_mode_code = s.fb.fc_mode_code;
    out.wifi_channel = sys.wifi_channel;
}

}  // namespace tg::telemetry
