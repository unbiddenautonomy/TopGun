#include "rate_pid.h"

namespace tg {

void RatePid::configure(const PidGains& g, float i_limit, float out_limit, float dterm_hz) {
    g_ = g;
    i_limit_ = i_limit;
    out_limit_ = out_limit;
    dterm_hz_ = dterm_hz;
    if (i_ > i_limit_) i_ = i_limit_;
    if (i_ < -i_limit_) i_ = -i_limit_;
}

void RatePid::reset() {
    i_ = 0.0f;
    has_prev_ = false;
    w_d_prev_ = 0.0f;
    p_ = d_ = 0.0f;
}

float RatePid::integrator() const { return i_; }

float RatePid::step(float w_sp, float gyro_f, float dt_s, bool allow_integrate, bool saturated_prev) {
    const float e = w_sp - gyro_f;
    p_ = g_.kp * e;
    dterm_lpf_.setCutoff(dterm_hz_, dt_s);
    float w_d;
    if (!has_prev_) {
        dterm_lpf_.reset(gyro_f);
        w_d = gyro_f;
        d_ = 0.0f;
        has_prev_ = true;
    } else {
        w_d = dterm_lpf_.apply(gyro_f);
        d_ = dt_s > 0.0f ? -g_.kd * (w_d - w_d_prev_) / dt_s : 0.0f;
    }
    w_d_prev_ = w_d;
    const bool integrate = allow_integrate && !(saturated_prev && e * i_ > 0.0f);
    if (integrate) i_ = clampf(i_ + g_.ki * e * dt_s, -i_limit_, i_limit_);
    return clampf(p_ + i_ + d_, -out_limit_, out_limit_);
}

}  // namespace tg
