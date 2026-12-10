#pragma once
#include "filters.h"

namespace tg {

struct PidGains { float kp, ki, kd; };        // per rad/s, per rad, s/rad

constexpr float kRatePidILimit = 0.15f;
constexpr float kRatePidOutLimitRp = 0.35f, kRatePidOutLimitYaw = 0.25f;
constexpr float kRatePidMinThr = 0.08f;       // integrate only at thr 0.08 or more

class RatePid {                               // rate loop of 4.4, one instance per axis
public:
    void  configure(const PidGains& g, float i_limit, float out_limit, float dterm_hz);   // i_limit 0.15. out_limit 0.35, or 0.25 for yaw.
    void  reset();                            // I = 0, derivative history cleared. Called whenever the gate is not RUN.
    // allow_integrate: gate is RUN and thr >= 0.08.  saturated_prev: mixer_saturated of the previous iteration.
    float step(float w_sp, float gyro_f, float dt_s, bool allow_integrate, bool saturated_prev);
    float integrator() const;
    float lastP() const { return p_; }
    float lastD() const { return d_; }
private:
    PidGains g_{}; float i_limit_ = 0.15f, out_limit_ = 0.35f, dterm_hz_ = 60.0f;
    float i_ = 0.0f, w_d_prev_ = 0.0f; bool has_prev_ = false; Pt1 dterm_lpf_;
    float p_ = 0.0f, d_ = 0.0f;
};

}  // namespace tg
