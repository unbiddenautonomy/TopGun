#include "mahony_filter.h"
#include <cmath>

namespace tg {

Quat quatMul(const Quat& a, const Quat& b) {
    return Quat{a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Quat quatConj(const Quat& a) { return Quat{a.w, -a.x, -a.y, -a.z}; }

Quat quatNormalize(const Quat& a) {
    const float n = std::sqrt(a.w * a.w + a.x * a.x + a.y * a.y + a.z * a.z);
    if (n < 1e-9f) return Quat{1.0f, 0.0f, 0.0f, 0.0f};
    return Quat{a.w / n, a.x / n, a.y / n, a.z / n};
}

Quat quatFromEuler(float roll, float pitch, float yaw) {
    const Quat qx{std::cos(roll * 0.5f), std::sin(roll * 0.5f), 0.0f, 0.0f};
    const Quat qy{std::cos(pitch * 0.5f), 0.0f, std::sin(pitch * 0.5f), 0.0f};
    const Quat qz{std::cos(yaw * 0.5f), 0.0f, 0.0f, std::sin(yaw * 0.5f)};
    return quatMul(quatMul(qz, qy), qx);
}

void quatToEuler(const Quat& q, float& roll, float& pitch, float& yaw) {
    roll = std::atan2(2.0f * (q.w * q.x + q.y * q.z), 1.0f - 2.0f * (q.x * q.x + q.y * q.y));
    float s = 2.0f * (q.w * q.y - q.z * q.x);
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    pitch = std::asin(s);
    yaw = std::atan2(2.0f * (q.w * q.z + q.x * q.y), 1.0f - 2.0f * (q.y * q.y + q.z * q.z));
}

void MahonyFilter::reset(const Vec3& f) {
    const float roll = std::atan2(-f.y, -f.z);
    const float pitch = std::atan2(f.x, std::sqrt(f.y * f.y + f.z * f.z));
    q_ = quatFromEuler(roll, pitch, 0.0f);
}

void MahonyFilter::setGain(float k_m) { k_m_ = k_m; }

void MahonyFilter::update(const Vec3& g, const Vec3& a, float dt) {
    const Quat& q = q_;
    Vec3 e{0.0f, 0.0f, 0.0f};
    const float n = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
    if (std::fabs(n - 1.0f) < kMahonyAccelGate) {
        const Vec3 ah{a.x / n, a.y / n, a.z / n};
        const Vec3 vh{-(2.0f * (q.x * q.z - q.w * q.y)), -(2.0f * (q.y * q.z + q.w * q.x)),
                      -(1.0f - 2.0f * (q.x * q.x + q.y * q.y))};
        e = Vec3{ah.y * vh.z - ah.z * vh.y, ah.z * vh.x - ah.x * vh.z, ah.x * vh.y - ah.y * vh.x};
    }
    const Vec3 w{g.x + k_m_ * e.x, g.y + k_m_ * e.y, g.z + k_m_ * e.z};
    const Quat dq = quatMul(q, Quat{0.0f, w.x, w.y, w.z});
    q_ = quatNormalize(Quat{q.w + 0.5f * dq.w * dt, q.x + 0.5f * dq.x * dt, q.y + 0.5f * dq.y * dt, q.z + 0.5f * dq.z * dt});
}

Quat MahonyFilter::q() const { return q_; }

void MahonyFilter::euler(float& roll, float& pitch, float& yaw) const { quatToEuler(q_, roll, pitch, yaw); }

float MahonyFilter::aUp(const Vec3& a) const {
    const Quat& q = q_;
    const float z = 2.0f * (q.x * q.z - q.w * q.y) * a.x + 2.0f * (q.y * q.z + q.w * q.x) * a.y +
                    (1.0f - 2.0f * (q.x * q.x + q.y * q.y)) * a.z;
    return -z;
}

}  // namespace tg
