#pragma once
#include "tg_types.h"

namespace tg {

constexpr float kMahonyGain = 0.25f;          // 1/s
constexpr float kMahonyGainFast = 10.0f;      // 1/s, first 2000 ms after boot or calibration
constexpr float kMahonyAccelGate = 0.15f;     // g: correction only while | |a| - 1 | < 0.15

class MahonyFilter {                          // block in 4.2
public:
    void  reset(const Vec3& accel_mean_g);    // roll and pitch from the mean specific force, yaw 0
    void  setGain(float k_m);                 // 0.25 1/s, or 10 1/s for the first 2000 ms after boot or calibration
    void  update(const Vec3& gyro_b_rad_s, const Vec3& accel_b_g, float dt_s);
    Quat  q() const;
    void  euler(float& roll_rad, float& pitch_rad, float& yaw_rad) const;
    float aUp(const Vec3& accel_b_g) const;   // -(R(q) * accel_b).z in g, before the 2 Hz low-pass
private:
    Quat q_{1.0f, 0.0f, 0.0f, 0.0f}; float k_m_ = 0.25f;
};

// Quaternion helpers (Hamilton product, [w, x, y, z]).
Quat quatMul(const Quat& a, const Quat& b);
Quat quatConj(const Quat& a);
Quat quatNormalize(const Quat& a);
Quat quatFromEuler(float roll_rad, float pitch_rad, float yaw_rad);   // qz(yaw) * qy(pitch) * qx(roll)
void quatToEuler(const Quat& q, float& roll_rad, float& pitch_rad, float& yaw_rad);

}  // namespace tg
