#include "attitude_controller.h"
#include <cmath>
#include "filters.h"
#include "mahony_filter.h"

namespace tg {

void AttitudeController::setGain(float k_ang) { k_ang_ = k_ang; }

Vec3 AttitudeController::rateSetpoint(const AngleLoopInput& in) const {
    const Quat q_sp = quatFromEuler(in.roll_sp_rad, in.pitch_sp_rad, in.yaw_rad);
    Quat qe = quatMul(quatConj(in.q), q_sp);
    if (qe.w < 0.0f) qe = Quat{-qe.w, -qe.x, -qe.y, -qe.z};
    const float sr = std::sin(in.roll_rad), cr = std::cos(in.roll_rad);
    const float sp = std::sin(in.pitch_rad), cp = std::cos(in.pitch_rad);
    Vec3 w;
    w.x = clampf(2.0f * k_ang_ * qe.x - in.yaw_rate_sp_rad_s * sp, -kAngleRateLimit, kAngleRateLimit);
    w.y = clampf(2.0f * k_ang_ * qe.y + in.yaw_rate_sp_rad_s * sr * cp, -kAngleRateLimit, kAngleRateLimit);
    w.z = in.yaw_rate_sp_rad_s * cr * cp;
    return w;
}

}  // namespace tg
