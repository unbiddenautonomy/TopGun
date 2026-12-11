#include "degrade_manager.h"

namespace tg {

namespace {
constexpr uint32_t kOff = UINT32_MAX;

inline void runTimer(uint32_t& since, bool cond, uint32_t now) {
    if (cond) { if (since == kOff) since = now; } else { since = kOff; }
}
inline bool held(uint32_t since, uint32_t now, uint32_t ms) {
    return since != kOff && static_cast<uint32_t>(now - since) >= ms;
}
}  // namespace

DegradeManager::DegradeManager(TargetType target) : target_(target) { reset(); }

void DegradeManager::reset() {
    level_ = 0;
    for (auto& t : trigger_since_ms_) t = kOff;
    rssi_l2_since_ms_ = kOff;
    clear_since_ms_ = kOff;
    gap_hold_until_ms_ = 0;
    gap_hold_active_ = false;
}

uint8_t DegradeManager::level() const { return level_; }

DegradeOutputs DegradeManager::step(const DegradeInputs& in) {
    const uint32_t now = in.now_ms;
    const uint8_t before = level_;
    uint8_t trigger = degrade_trigger::NONE;

    // Raise-one triggers (to at most 2).
    const bool send_fail = in.chunk_fail_permille > kDegSendFailPermille;
    const bool send_time = in.frame_send_ms_mean > kDegSendTimeMs;
    runTimer(trigger_since_ms_[degrade_trigger::SEND_FAIL - 1], send_fail, now);
    runTimer(trigger_since_ms_[degrade_trigger::SEND_TIME - 1], send_time, now);

    // Absolute triggers: each demands a minimum level while it holds.
    uint8_t demand = 0, demand_trigger = degrade_trigger::NONE;
    auto want = [&](uint8_t lvl, uint8_t code) {
        if (lvl > demand) { demand = lvl; demand_trigger = code; }
    };
    const bool rssi_known = in.station_connected && in.rssi_dbm != 0;
    runTimer(trigger_since_ms_[degrade_trigger::RSSI - 1], rssi_known && in.rssi_dbm < kDegRssiL1, now);
    runTimer(rssi_l2_since_ms_, rssi_known && in.rssi_dbm < kDegRssiL2, now);
    if (held(rssi_l2_since_ms_, now, kDegRssiWindowMs)) want(2, degrade_trigger::RSSI);
    else if (held(trigger_since_ms_[degrade_trigger::RSSI - 1], now, kDegRssiWindowMs)) want(1, degrade_trigger::RSSI);

    runTimer(trigger_since_ms_[degrade_trigger::SP_LOSS - 1], in.sp_loss_permille > kDegSpLossPermille, now);
    if (held(trigger_since_ms_[degrade_trigger::SP_LOSS - 1], now, kDegRaiseWindowMs)) want(1, degrade_trigger::SP_LOSS);

    if (in.heap_free_bytes < kDegHeapL4) want(4, degrade_trigger::HEAP);
    else if (in.heap_free_bytes < kDegHeapL3) want(3, degrade_trigger::HEAP);
    else if (in.heap_free_bytes < kDegHeapL2) want(2, degrade_trigger::HEAP);
    if (in.heap_largest_block_bytes < kDegBlockL3) want(3, degrade_trigger::HEAP_BLOCK);

    if (target_ == TargetType::SINGLE_ESP32) {
        if (in.ctrl_overruns_1s >= kDegOverrunCount) want(2, degrade_trigger::CTRL_OVERRUN);
        if (in.ctrl_max_gap_us >= kDegGapUs) {
            gap_hold_active_ = true;
            gap_hold_until_ms_ = now + kDegGapHoldMs;
        }
        if (gap_hold_active_) {
            if (static_cast<int32_t>(gap_hold_until_ms_ - now) > 0) want(3, degrade_trigger::CTRL_GAP);
            else gap_hold_active_ = false;
        }
    } else {
        if (in.ctrl_overruns_1s >= kDegOverrunCount) want(2, degrade_trigger::CRSF_LATE);
    }
    if (in.temp_c >= kDegTempL3) want(3, degrade_trigger::TEMP);
    else if (in.temp_c >= kDegTempL2) want(2, degrade_trigger::TEMP);

    // Raise.
    if (demand > level_) {
        level_ = demand;
        trigger = demand_trigger;
    } else {
        const uint8_t codes[2] = {degrade_trigger::SEND_FAIL, degrade_trigger::SEND_TIME};
        for (uint8_t code : codes) {
            uint32_t& since = trigger_since_ms_[code - 1];
            if (held(since, now, kDegRaiseWindowMs) && level_ < 2) {
                ++level_;
                trigger = code;
                since = now;   // another full window before the next raise
                break;
            }
        }
    }

    // Recovery: one level down after every trigger for the current level has been clear for 5000 ms.
    if (level_ != before) {
        clear_since_ms_ = kOff;
    } else if (level_ > 0) {
        uint8_t active = demand;
        if ((send_fail || send_time) && level_ <= 2) active = level_;
        const bool may_clear = level_ < 4 || in.state == FlightState::DISARMED_SAFE;
        runTimer(clear_since_ms_, active < level_ && may_clear, now);
        if (held(clear_since_ms_, now, kDegRecoveryMs)) {
            --level_;
            trigger = degrade_trigger::RECOVERY;
            clear_since_ms_ = (demand < level_) ? now : kOff;
        }
    }

    DegradeOutputs o{};
    o.level = level_;
    o.resource_critical = level_ >= 4;
    o.forced_profile = (level_ == 1 || level_ == 2) ? 0 : 0xFF;
    o.fps_cap = level_ == 2 ? 10 : 0;
    o.quality_offset = level_ == 1 ? 4 : (level_ == 2 ? 8 : 0);
    o.video_enabled = level_ < 3;
    o.sd_allowed = level_ < 2;
    o.changed = level_ != before;
    o.level_before = before;
    o.trigger = o.changed ? trigger : degrade_trigger::NONE;
    return o;
}

}  // namespace tg
