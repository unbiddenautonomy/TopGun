#pragma once
#include <cstdint>

namespace tg {

struct MixInput  { float thr; float out_roll, out_pitch, out_yaw; float k_v; float u_max; };   // u_max is the ceiling
struct MixOutput { float u[4]; bool saturated; };                                            // u[i] is motor M(i+1), 0.055..u_max

class QuadXMixer {                            // steps 1 to 3 of 4.4
public:
    static constexpr float  kUMin     = 0.055f;
    static constexpr int8_t kRoll[4]  = {-1, -1, +1, +1};     // M1 rear right, M2 front right, M3 rear left, M4 front left
    static constexpr int8_t kPitch[4] = {-1, +1, -1, +1};
    static constexpr int8_t kYaw[4]   = {-1, +1, +1, -1};
    static MixOutput mix(const MixInput& in);
};

}  // namespace tg
