#include "command_shaper.h"

#include <cmath>

#include "filters.h"

namespace tg {

namespace {
float slewToward(float current, float target, float max_step) {
    if (target > current + max_step) return current + max_step;
    if (target < current - max_step) return current - max_step;
    return target;
}
}  // namespace

void CommandShaper::setLimits(const ShaperLimits& limits) { limits_ = limits; }

void CommandShaper::reset() {
    roll_rad_ = 0.0f;
    pitch_rad_ = 0.0f;
    yaw_rate_rad_s_ = 0.0f;
    thr_ = kShaperResetThr;
}

ShaperOutput CommandShaper::step(const ShaperInput& in, float dt_s) {
    ShaperOutput out{};
    const bool in_failsafe = in.state == FlightState::FAILSAFE_HOLD_OR_DESCEND;
    const bool descend = in_failsafe && in.fs_phase == FsPhase::DESCEND;

    // Step 1: substitute.
    float roll = 0.0f, pitch = 0.0f, yaw = 0.0f, thr_target = 0.0f;
    const float ceiling = clampf(in.thr_ceiling, 0.0f, 1.0f);
    if (in_failsafe) {
        if (descend && in.fs_pilot_lateral) {
            roll = in.sp.roll_rad;
            pitch = in.sp.pitch_rad;
            yaw = in.sp.yaw_rate_rad_s;
        } else {
            out.substituted_hold = true;
        }
        thr_target = clampf(in.hover_est * in.fs_descend_k, 0.0f, ceiling);
    } else {
        const bool stale = !in.sp.valid || in.sp_age_ms > T_SP_HOLD_MS;
        const bool hold_req = (in.sp.flags & sp_flag::HOLD_REQUEST) != 0;
        const bool planner_without_track = in.sp.source == SetpointSource::ASSIST_PLANNER && !in.usable_track;
        float c = 0.0f;
        bool relative = true;
        if (stale || hold_req || planner_without_track) {
            out.substituted_hold = true;
        } else {
            roll = in.sp.roll_rad;
            pitch = in.sp.pitch_rad;
            yaw = in.sp.yaw_rate_rad_s;
            c = in.sp.throttle;
            relative = (in.sp.flags & sp_flag::THR_RELATIVE) != 0;
        }
        // Step 5 target, computed here because it depends on the substitution.
        if (relative) {
            c = clampf(c, -1.0f, 1.0f);
            const float t = (c >= 0.0f) ? in.hover_est + c * limits_.thr_rel_up : in.hover_est + c * limits_.thr_rel_down;
            thr_target = clampf(t, kRelThrFloor, ceiling);
            if (ceiling < kRelThrFloor) thr_target = ceiling;
        } else {
            thr_target = clampf(c, 0.0f, ceiling);
        }
    }

    // Step 2: pick limits.
    const bool assist = in.state == FlightState::ASSISTED_TRACKING || in.sp.source == SetpointSource::ASSIST_PLANNER ||
                        in.sp.source == SetpointSource::GESTURE || descend;
    out.assist_limits = assist;
    const float tilt_max = assist ? limits_.tilt_max_assist_rad : limits_.tilt_max_manual_rad;
    const float yaw_max = assist ? limits_.yaw_rate_max_assist_rad_s : limits_.yaw_rate_max_manual_rad_s;
    const ShaperRates& rates = assist ? kAssistRates : kManualRates;

    // I-9: the forward stand-off, in assisted flight only (Assist, its planner, and gestures). Failsafe keeps the
    // rules of 3.3.5. It acts before the joint clamp, so the 3 degrees back stay within TILT_MAX_ASSIST.
    const bool assisted_flight = !in_failsafe && (in.state == FlightState::ASSISTED_TRACKING ||
                                                  in.sp.source == SetpointSource::ASSIST_PLANNER ||
                                                  in.sp.source == SetpointSource::GESTURE);
    if (assisted_flight && in.standoff != StandoffLevel::CLEAR) {
        const float limited = ForwardStandoff::limitPitch(in.standoff, pitch);
        out.standoff_limited = limited != pitch;
        pitch = limited;
    }

    // Step 3: joint tilt clamp and yaw-rate clamp.
    const float mag = std::sqrt(roll * roll + pitch * pitch);
    if (mag > tilt_max && mag > 0.0f) {
        const float k = tilt_max / mag;
        roll *= k;
        pitch *= k;
    }
    yaw = clampf(yaw, -yaw_max, yaw_max);

    // Step 4: slew.
    roll_rad_ = slewToward(roll_rad_, roll, rates.tilt_slew_rad_s * dt_s);
    pitch_rad_ = slewToward(pitch_rad_, pitch, rates.tilt_slew_rad_s * dt_s);
    yaw_rate_rad_s_ = slewToward(yaw_rate_rad_s_, yaw, rates.yaw_accel_rad_s2 * dt_s);

    // Step 5: throttle slew.
    if (thr_target > thr_) thr_ = slewToward(thr_, thr_target, rates.thr_up_per_s * dt_s);
    else thr_ = slewToward(thr_, thr_target, rates.thr_down_per_s * dt_s);
    if (thr_ > ceiling) thr_ = ceiling;   // a falling ceiling acts at once

    // Step 6: tilt compensation.
    const float cc = std::cos(roll_rad_) * std::cos(pitch_rad_);
    const float denom = cc > kTiltCompMinCos ? cc : kTiltCompMinCos;
    float thr_out = thr_ / denom;
    if (thr_out > ceiling) thr_out = ceiling;

    out.sp.roll_rad = roll_rad_;
    out.sp.pitch_rad = pitch_rad_;
    out.sp.yaw_rate_rad_s = yaw_rate_rad_s_;
    out.sp.thr = thr_out;
    out.thr_pre_tilt = thr_;
    return out;
}

}  // namespace tg
