#pragma once
#include "tg_types.h"

namespace tg {

struct AngleLoopInput {
    Quat  q;                                  // estimate
    float roll_rad, pitch_rad, yaw_rad;       // Euler angles of q
    float roll_sp_rad, pitch_sp_rad, yaw_rate_sp_rad_s;
};

constexpr float kAngleRateLimit = 3.49f;      // rad/s, x and y of w_sp

class AttitudeController {                    // angle loop of 4.4
public:
    void setGain(float k_ang);                // ANGLE_KP / 1000, 1/s
    Vec3 rateSetpoint(const AngleLoopInput& in) const;   // w_sp in rad/s. x and y are clamped to +-3.49.
private:
    float k_ang_ = 6.0f;
};

}  // namespace tg
