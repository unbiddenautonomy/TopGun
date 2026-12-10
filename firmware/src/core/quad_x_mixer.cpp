#include "quad_x_mixer.h"

namespace tg {

constexpr int8_t QuadXMixer::kRoll[4];
constexpr int8_t QuadXMixer::kPitch[4];
constexpr int8_t QuadXMixer::kYaw[4];

namespace {
struct Range { float lo, hi; };
Range rangeOf(const float v[4]) {
    Range r{v[0], v[0]};
    for (int i = 1; i < 4; ++i) {
        if (v[i] < r.lo) r.lo = v[i];
        if (v[i] > r.hi) r.hi = v[i];
    }
    return r;
}
}  // namespace

MixOutput QuadXMixer::mix(const MixInput& in) {
    MixOutput o{};
    float t = in.thr * in.k_v;
    float r = in.out_roll * in.k_v;
    float p = in.out_pitch * in.k_v;
    float y = in.out_yaw * in.k_v;
    float u_max = in.u_max;
    if (u_max < kUMin) u_max = kUMin;
    if (u_max > 1.0f) u_max = 1.0f;
    const float span = u_max - kUMin;

    float rp[4], m[4];
    auto compute = [&]() {
        for (int i = 0; i < 4; ++i) {
            rp[i] = kRoll[i] * r + kPitch[i] * p;
            m[i] = rp[i] + kYaw[i] * y;
        }
    };
    compute();
    Range rr = rangeOf(rp);
    Range rf = rangeOf(m);
    float range_rp = rr.hi - rr.lo;
    float range_full = rf.hi - rf.lo;
    bool saturated = false;

    // Step 1: give up yaw first.
    if (range_full > span) {
        float k_y;
        if (range_full - range_rp < 1e-6f) {
            k_y = 0.0f;
        } else {
            k_y = (span - range_rp) / (range_full - range_rp);
            if (k_y < 0.0f) k_y = 0.0f;
            if (k_y > 1.0f) k_y = 1.0f;
        }
        if (k_y < 1.0f) saturated = true;
        y *= k_y;
        compute();
    }
    // Step 2: scale roll and pitch together.
    if (range_rp > span) {
        const float s = span / range_rp;
        r *= s;
        p *= s;
        y = 0.0f;
        saturated = true;
        compute();
    }
    // Step 3: move collective thrust to make room.
    Range fin = rangeOf(m);
    float lo = kUMin - fin.lo;
    float hi = u_max - fin.hi;
    float t_c = t;
    if (t_c < lo) t_c = lo;
    if (t_c > hi) t_c = hi;
    if (t_c - t > 0.001f || t - t_c > 0.001f) saturated = true;
    for (int i = 0; i < 4; ++i) {
        float u = t_c + m[i];
        if (u < kUMin) u = kUMin;   // rounding guard only
        if (u > u_max) u = u_max;
        o.u[i] = u;
    }
    o.saturated = saturated;
    return o;
}

}  // namespace tg
