#include "forward_standoff.h"

namespace tg {

void ForwardStandoff::reset() { *this = ForwardStandoff{}; }

void ForwardStandoff::feed(RangeStatus status, uint16_t range_mm, uint32_t t_ms) {
    if (status == RangeStatus::ERROR) return;
    have_good_ = true;
    good_ms_ = t_ms;
    have_range_ = status == RangeStatus::OK;
    range_mm_ = have_range_ ? range_mm : 0;
    level_ = fromRange(level_);
}

StandoffLevel ForwardStandoff::fromRange(StandoffLevel prev) const {
    if (!have_range_) return StandoffLevel::CLEAR;
    const uint16_t r = range_mm_;
    // Entering a stricter level is immediate; leaving it needs kHysteresisMm more range. Out of FAULT the drone
    // starts as if it were in HOLD.
    if (prev == StandoffLevel::FAULT) prev = StandoffLevel::HOLD;
    if (r < kBackOffMm) return StandoffLevel::BACK_OFF;
    if (prev == StandoffLevel::BACK_OFF && r < kBackOffMm + kHysteresisMm) return StandoffLevel::BACK_OFF;
    if (r < kHoldMm) return StandoffLevel::HOLD;
    if (prev != StandoffLevel::CLEAR && r < kHoldMm + kHysteresisMm) return StandoffLevel::HOLD;
    return StandoffLevel::CLEAR;
}

StandoffLevel ForwardStandoff::level(uint32_t now_ms) {
    // Signed age: a reading stamped by tg_tof just after tg_state read the clock is fresh, not 49 days old.
    if (!have_good_ || static_cast<int32_t>(now_ms - good_ms_) > static_cast<int32_t>(kStaleMs)) level_ = StandoffLevel::FAULT;
    return level_;
}

float ForwardStandoff::limitPitch(StandoffLevel level, float pitch_rad) {
    switch (level) {
        case StandoffLevel::CLEAR: return pitch_rad;
        case StandoffLevel::HOLD:
        case StandoffLevel::FAULT: return pitch_rad < 0.0f ? 0.0f : pitch_rad;
        case StandoffLevel::BACK_OFF: return pitch_rad < kBackOffPitchRad ? kBackOffPitchRad : pitch_rad;
    }
    return pitch_rad;
}

}  // namespace tg
