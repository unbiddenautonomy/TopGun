#pragma once
// Command shaping and hover estimate (blueprint 4.3 and 5.5).
#include <cstdint>
#include "forward_standoff.h"
#include "tg_types.h"

namespace tg {

struct ShaperLimits {                 // from ParamStore, converted to SI
    float tilt_max_manual_rad, tilt_max_assist_rad;
    float yaw_rate_max_manual_rad_s, yaw_rate_max_assist_rad_s;
    float thr_rel_up, thr_rel_down;   // THR_REL_UP / 10000, THR_REL_DOWN / 10000
};

struct ShaperInput {
    FlightState state; FsPhase fs_phase;
    RxSetpoint  sp;                   // output of SetpointMux
    uint16_t    sp_age_ms;            // 0xFFFF: none since the bind
    bool        usable_track;         // 3.3.2
    float       hover_est;            // 0..1
    float       thr_ceiling;          // min(THR_CEIL, sag-aware ceiling), 0..1
    float       fs_descend_k;         // k(t) of 3.3.5. 1.0 outside the descend phase.
    bool        fs_pilot_lateral;     // descend phase: a fresh pilot-source setpoint may steer
    StandoffLevel standoff;           // I-9 forward range limit, CLEAR without the sensor or with param 43 at 0
};

struct ShaperOutput {
    AttitudeSetpoint sp;              // thr after tilt compensation
    float thr_pre_tilt;               // thr before step 6, input of HoverEstimator
    bool  assist_limits;              // status flag ASSIST_LIMITS_ACTIVE
    bool  substituted_hold;           // step 1 replaced the setpoint
    bool  standoff_limited;           // I-9 changed the pitch of an assisted setpoint
};

// Fixed rate limits of the table in 4.3, SI units.
struct ShaperRates { float tilt_slew_rad_s; float yaw_accel_rad_s2; float thr_up_per_s; float thr_down_per_s; };
constexpr ShaperRates kManualRates{3.4906585f, 10.471976f, 2.0f, 3.0f};    // 200 deg/s, 600 deg/s2
constexpr ShaperRates kAssistRates{1.0471976f, 3.1415927f, 0.5f, 0.5f};    // 60 deg/s, 180 deg/s2
constexpr float kShaperResetThr = 0.10f;
constexpr float kRelThrFloor = 0.10f;
constexpr float kTiltCompMinCos = 0.8f;

class CommandShaper {
public:
    void setLimits(const ShaperLimits& limits);
    void reset();                                           // roll 0, pitch 0, yaw rate 0, thr 0.10
    ShaperOutput step(const ShaperInput& in, float dt_s);   // steps 1 to 6 of 4.3. dt_s is 0.01.
private:
    ShaperLimits limits_{0.3490659f, 0.1396263f, 2.6179939f, 0.7853982f, 0.20f, 0.10f};
    float roll_rad_ = 0.0f, pitch_rad_ = 0.0f, yaw_rate_rad_s_ = 0.0f, thr_ = kShaperResetThr;   // slew states
};


}  // namespace tg
