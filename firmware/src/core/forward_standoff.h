#pragma once
// Option I-9: a hard minimum stand-off from what the forward rangefinder sees, in assisted flight only.
// Below 1.5 m of range no forward pitch is allowed; below 1.0 m the drone pitches 3 degrees back. A sensor that
// has no fresh reading counts as FAULT and is treated as HOLD, so a failed sensor never lets assist fly forward.
// Pure logic: the VL53L1X task feeds readings, tg_state asks for the level every tick and hands it to the shaper.
#include <cstdint>

namespace tg {

enum class StandoffLevel : uint8_t { CLEAR = 0, HOLD = 1, BACK_OFF = 2, FAULT = 3 };   // arg0 of EVENT STANDOFF

// One reading. NO_TARGET means nothing within range, which is clear; ERROR is a measurement the sensor flagged.
enum class RangeStatus : uint8_t { OK = 0, NO_TARGET = 1, ERROR = 2 };

class ForwardStandoff {
public:
    static constexpr uint16_t kHoldMm = 1500;         // no forward pitch below this
    static constexpr uint16_t kBackOffMm = 1000;      // 3 degrees back below this
    static constexpr uint16_t kHysteresisMm = 100;    // a level is left only this far past its threshold
    static constexpr uint32_t kStaleMs = 250;         // about 7 readings at 33 ms
    static constexpr float kBackOffPitchRad = 0.05235988f;   // 3 degrees, nose up (backwards)

    void reset();
    // A reading taken at t_ms. ERROR readings do not refresh the sensor: enough of them in a row end in FAULT.
    void feed(RangeStatus status, uint16_t range_mm, uint32_t t_ms);
    // The level at now_ms: FAULT when the last good reading is older than kStaleMs, or there never was one.
    StandoffLevel level(uint32_t now_ms);
    int32_t lastRangeMm() const { return have_range_ ? static_cast<int32_t>(range_mm_) : -1; }   // -1: none

    // The pitch limit for a level, applied only in assisted flight. Positive pitch is nose up.
    static float limitPitch(StandoffLevel level, float pitch_rad);

private:
    StandoffLevel fromRange(StandoffLevel prev) const;
    bool have_good_ = false, have_range_ = false;
    uint32_t good_ms_ = 0;
    uint16_t range_mm_ = 0;
    StandoffLevel level_ = StandoffLevel::FAULT;
};

}  // namespace tg
