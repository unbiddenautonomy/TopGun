#include "battery_monitor.h"
#include <cmath>

namespace tg {

namespace {

uint16_t satAdd(uint16_t a, uint32_t b) {
    uint32_t s = static_cast<uint32_t>(a) + b;
    return s > 60000u ? 60000u : static_cast<uint16_t>(s);
}

// A qualification timer: starts at the first sample below the threshold, cancelled by any sample at or above it.
void onSample(bool below, uint16_t& acc_ms, uint8_t& frames) {
    if (below) {
        if (frames == 0) acc_ms = 0;
        if (frames < 255) ++frames;
    } else {
        frames = 0;
        acc_ms = 0;
    }
}

bool qualified(TargetType t, uint16_t acc_ms, uint8_t frames, uint16_t need_ms) {
    if (frames == 0) return false;
    if (t == TargetType::SPLIT_FC && frames < kBattSplitMinFrames) return false;
    return acc_ms >= need_ms;
}

}  // namespace

float batteryCurrentModelA(float u_mean, uint16_t vbat_mv) {
    if (u_mean < 0.0f) u_mean = 0.0f;
    if (u_mean > 1.0f) u_mean = 1.0f;
    const float v = static_cast<float>(vbat_mv) / 1000.0f;
    return 0.20f + 49.6f * std::pow(u_mean, 1.70f) * (v / 8.3f);
}

BatteryMonitor::BatteryMonitor()
    : cfg_{}, st_{}, warn_acc_ms_(0), land_acc_ms_(0), crit_acc_ms_(0), rail_acc_ms_(0),
      warn_frames_(0), land_frames_(0), crit_frames_(0), rail_frames_(0),
      last_sample_count_(0), last_ceiling_event_ms_(0), sag_ceiling_(0.80f),
      have_sample_count_(false), ceiling_event_sent_(false), last_event_ceiling_(0.80f) {
    cfg_.target = TargetType::SPLIT_FC;
    cfg_.warn_mv = 7000; cfg_.land_mv = 6600; cfg_.crit_mv = 6000; cfg_.arm_min_mv = 7400; cfg_.r_comp_mohm = 60;
    cfg_.thr_ceil = 0.80f;
    st_.below_arm_min = true;
    st_.thr_ceiling = cfg_.thr_ceil;
}

void BatteryMonitor::configure(const BatteryConfig& cfg) {
    const float old_ceil = cfg_.thr_ceil;
    cfg_ = cfg;
    // An unrestricted sag ceiling follows THR_CEIL. A restricted one never rises above it.
    if (sag_ceiling_ >= old_ceil - 1e-4f || sag_ceiling_ > cfg_.thr_ceil) sag_ceiling_ = cfg_.thr_ceil;
    if (!st_.ceiling_active) last_event_ceiling_ = cfg_.thr_ceil;
    st_.thr_ceiling = sag_ceiling_ < cfg_.thr_ceil ? sag_ceiling_ : cfg_.thr_ceil;
}

void BatteryMonitor::clearLatches() {
    st_.warn = false;
    st_.land = false;
    warn_acc_ms_ = land_acc_ms_ = 0;
    warn_frames_ = land_frames_ = 0;
}

BatteryState BatteryMonitor::step(const BatteryInput& in, float dt_s) {
    const uint32_t dt_ms = static_cast<uint32_t>(dt_s * 1000.0f + 0.5f);
    const bool prev_crit = st_.crit;
    st_.new_event = 0;
    st_.ceiling_event = false;

    if (in.vbat_valid) st_.valid = true;

    // I_est and V_comp from the newest V_meas.
    float i_a;
    if (in.current_valid) {
        i_a = static_cast<float>(in.current_ca) / 100.0f;
    } else {
        i_a = batteryCurrentModelA(in.u_mean, in.vbat_mv);
    }
    if (st_.valid && in.vbat_valid) {
        float ica = i_a * 100.0f + 0.5f;
        st_.i_est_ca = ica > 65535.0f ? 65535u : static_cast<uint16_t>(ica);
        float comp = static_cast<float>(in.vbat_mv) + static_cast<float>(cfg_.r_comp_mohm) * i_a + 0.5f;
        st_.vbat_comp_mv = comp > 65535.0f ? 65535u : static_cast<uint16_t>(comp);
    }
    const bool high_current = st_.i_est_ca > kBattPauseCurrentCa;

    // Time passes for the timers that are running. Warn and land pause above 12 A.
    if (!high_current) {
        if (warn_frames_) warn_acc_ms_ = satAdd(warn_acc_ms_, dt_ms);
        if (land_frames_) land_acc_ms_ = satAdd(land_acc_ms_, dt_ms);
    }
    if (crit_frames_) crit_acc_ms_ = satAdd(crit_acc_ms_, dt_ms);
    if (rail_frames_) rail_acc_ms_ = satAdd(rail_acc_ms_, dt_ms);

    // A new sample starts or cancels each timer.
    const bool new_sample = in.vbat_valid && (!have_sample_count_ || in.vbat_sample_count != last_sample_count_);
    if (new_sample) {
        have_sample_count_ = true;
        last_sample_count_ = in.vbat_sample_count;
        const uint16_t vc = st_.vbat_comp_mv;
        if (!high_current) {
            onSample(vc < cfg_.warn_mv, warn_acc_ms_, warn_frames_);
            onSample(vc < cfg_.land_mv, land_acc_ms_, land_frames_);
        }
        onSample(vc < cfg_.crit_mv, crit_acc_ms_, crit_frames_);
        onSample(in.vbat_mv < kBattRailMv, rail_acc_ms_, rail_frames_);
    }

    st_.below_arm_min = !st_.valid || st_.vbat_comp_mv < cfg_.arm_min_mv;

    if (!st_.warn && qualified(cfg_.target, warn_acc_ms_, warn_frames_, kBattWarnQualMs)) {
        st_.warn = true;
        st_.new_event = 1;
    }
    if (!st_.land && qualified(cfg_.target, land_acc_ms_, land_frames_, kBattLandQualMs)) {
        st_.land = true;
        st_.new_event = 2;
    }
    st_.crit = qualified(cfg_.target, crit_acc_ms_, crit_frames_, kBattCritQualMs) ||
               qualified(cfg_.target, rail_acc_ms_, rail_frames_, kBattRailQualMs);
    if (st_.crit && !prev_crit) st_.new_event = 3;

    // Sag-aware ceiling: falls at once, recovers at 0.2 per second.
    float target = cfg_.thr_ceil;
    if (st_.valid && in.vbat_valid && in.vbat_fast_mv < kBattSagStartMv) {
        const float span = static_cast<float>(kBattSagStartMv - kBattSagEndMv);
        const float frac = static_cast<float>(kBattSagStartMv - in.vbat_fast_mv) / span;
        target = cfg_.thr_ceil - (cfg_.thr_ceil - kBattSagMinCeiling) * frac;
        if (target < kBattSagMinCeiling) target = kBattSagMinCeiling;
        if (target > cfg_.thr_ceil) target = cfg_.thr_ceil;
    }
    if (target <= sag_ceiling_) {
        sag_ceiling_ = target;
    } else {
        sag_ceiling_ += kBattSagRecoverPerS * dt_s;
        if (sag_ceiling_ > target) sag_ceiling_ = target;
    }
    st_.thr_ceiling = sag_ceiling_ < cfg_.thr_ceil ? sag_ceiling_ : cfg_.thr_ceil;
    const bool was_active = st_.ceiling_active;
    st_.ceiling_active = sag_ceiling_ < cfg_.thr_ceil - 1e-4f;
    if (!st_.ceiling_active) {
        ceiling_event_sent_ = false;
        last_event_ceiling_ = cfg_.thr_ceil;
    } else {
        // Due on activation and whenever the ceiling has fallen further since the last event.
        const bool fell = st_.thr_ceiling < last_event_ceiling_ - 0.005f;
        const bool rate_ok = !ceiling_event_sent_ ||
                             static_cast<uint32_t>(in.now_ms - last_ceiling_event_ms_) >= kBattCeilingEventMinMs;
        if ((fell || !was_active) && rate_ok) {
            st_.ceiling_event = true;
            ceiling_event_sent_ = true;
            last_ceiling_event_ms_ = in.now_ms;
            last_event_ceiling_ = st_.thr_ceiling;
        }
    }
    return st_;
}

}  // namespace tg
