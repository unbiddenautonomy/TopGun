#pragma once
#include <cstdint>
#include "tg_types.h"

namespace tg {

struct HoverInput {
    FlightState state;
    uint32_t now_ms;
    uint32_t flight_time_ms;          // since T7
    float    tilt_rad;
    bool     thr_relative;            // THR_RELATIVE of the setpoint in use
    float    c;                       // relative throttle command of the setpoint in use, -1..+1
    float    thr_pre_tilt;            // ShaperOutput::thr_pre_tilt of the previous tick
    bool     inertial_valid; float a_up_g;                          // single
    bool     alt_valid; int16_t alt_cm; uint32_t alt_sample_count;  // split with baro frames
};

class HoverEstimator {
public:
    void  configure(float h0);                       // h0 = HOVER_THR_DEFAULT / 10000
    void  onTakeoff();                               // T7: value h0, gated time 0, valid false
    void  step(const HoverInput& in, float dt_s);    // block in 4.3. tau is 4.0 s when neither inertial nor baro data is valid, else 1.0 s.
    float value() const;                             // 0.80 * h0 .. 1.50 * h0
    bool  valid() const;                             // gated time since T7 is 2000 ms or more
private:
    float h0_ = 0.26f, est_ = 0.26f; uint32_t gated_ms_ = 0;
    int16_t alt_hist_cm_[4] = {0, 0, 0, 0}; uint32_t alt_hist_ms_[4] = {0, 0, 0, 0};
    uint32_t last_alt_count_ = 0; uint8_t alt_n_ = 0;   // vario history
    float gated_acc_ms_ = 0.0f;
};

}  // namespace tg
