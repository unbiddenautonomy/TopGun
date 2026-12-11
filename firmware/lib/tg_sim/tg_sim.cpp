#include "tg_sim.h"
#include <cmath>

namespace tg::sim {

namespace {

Quat mul(const Quat& a, const Quat& b) {
    return Quat{a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

Vec3 rotate(const Quat& q, const Vec3& v) {   // body to world
    const Quat p{0.0f, v.x, v.y, v.z};
    const Quat r = mul(mul(q, p), Quat{q.w, -q.x, -q.y, -q.z});
    return Vec3{r.x, r.y, r.z};
}

Vec3 rotateInv(const Quat& q, const Vec3& v) {   // world to body
    return rotate(Quat{q.w, -q.x, -q.y, -q.z}, v);
}

// Motor positions in the body frame (x forward, y right): M1 rear right, M2 front right, M3 rear left, M4 front left.
constexpr float kPosX[4] = {-1.0f, +1.0f, -1.0f, +1.0f};
constexpr float kPosY[4] = {+1.0f, +1.0f, -1.0f, -1.0f};
constexpr float kYawSign[4] = {-1.0f, +1.0f, +1.0f, -1.0f};   // CCW props (M2, M3) turn the body clockwise

float gaussian(uint32_t& seed) {
    auto uni = [&seed]() {
        seed = seed * 1664525u + 1013904223u;
        return (static_cast<float>(seed >> 8) + 0.5f) / 16777216.0f;
    };
    const float u1 = uni(), u2 = uni();
    return std::sqrt(-2.0f * std::log(u1)) * std::cos(6.2831853f * u2);
}

}  // namespace

QuadSim::QuadSim(const QuadParams& p) : p_(p), st_{}, k_thrust_(0.0f), f_b_g_{0, 0, -1}, impact_speed_(0), touchdowns_(0) {
    // k such that four motors at hover_u and 7.6 V balance the weight.
    k_thrust_ = p_.mass_kg * kGravity / (4.0f * std::pow(p_.hover_u, p_.thrust_exp));
    reset(0.0f);
}

void QuadSim::reset(float height_m) {
    st_ = QuadState{};
    st_.pos_m = Vec3{0.0f, 0.0f, -height_m};
    st_.q = Quat{1.0f, 0.0f, 0.0f, 0.0f};
    st_.vbat_v = p_.v_open_circuit;
    st_.on_ground = height_m <= 0.0f;
    f_b_g_ = Vec3{0.0f, 0.0f, -1.0f};
    impact_speed_ = 0.0f;
    touchdowns_ = 0;
}

const QuadState& QuadSim::state() const { return st_; }

void QuadSim::step(const float u_cmd[4], float dt) {
    // Motor lag.
    const float a = 1.0f - std::exp(-dt / p_.motor_tau_s);
    float u_mean = 0.0f;
    for (int i = 0; i < 4; ++i) {
        float c = u_cmd[i];
        if (c < 0.0f) c = 0.0f;
        if (c > 1.0f) c = 1.0f;
        st_.motor_u[i] += a * (c - st_.motor_u[i]);
        u_mean += 0.25f * st_.motor_u[i];
    }
    // Battery: E17 current model against a series resistance, one fixed-point pass.
    float v = st_.vbat_v;
    for (int k = 0; k < 2; ++k) {
        const float i_a = 0.20f + 49.6f * std::pow(u_mean, 1.70f) * (v / 8.3f);
        v = p_.v_open_circuit - p_.r_series_ohm * i_a;
    }
    st_.vbat_v = v;

    // Thrust and torques in the body frame.
    float t_sum = 0.0f;
    Vec3 tau{0.0f, 0.0f, 0.0f};
    for (int i = 0; i < 4; ++i) {
        const float eff = st_.motor_u[i] * v / 7.6f;
        const float t = eff > 0.0f ? k_thrust_ * std::pow(eff, p_.thrust_exp) : 0.0f;
        t_sum += t;
        tau.x += -kPosY[i] * p_.arm_m * t;     // r x F with F = (0, 0, -T)
        tau.y += kPosX[i] * p_.arm_m * t;
        tau.z += kYawSign[i] * p_.yaw_torque_m * t;
    }

    // Translational dynamics in the world frame.
    const Vec3 thrust_w = rotate(st_.q, Vec3{0.0f, 0.0f, -t_sum});
    const Vec3& vel = st_.vel_m_s;
    const float speed = std::sqrt(vel.x * vel.x + vel.y * vel.y + vel.z * vel.z);
    const float kd = 0.5f * kAirDensity * p_.drag_area_m2;
    const Vec3 drag_w{-kd * speed * vel.x, -kd * speed * vel.y, -kd * speed * vel.z};
    Vec3 f_ng{thrust_w.x + drag_w.x, thrust_w.y + drag_w.y, thrust_w.z + drag_w.z};   // non-gravity force
    Vec3 acc{f_ng.x / p_.mass_kg, f_ng.y / p_.mass_kg, f_ng.z / p_.mass_kg + kGravity};

    if (st_.on_ground && acc.z >= 0.0f) {
        // Resting on the ground: the ground carries the rest of the weight.
        st_.vel_m_s = Vec3{0.0f, 0.0f, 0.0f};
        st_.omega_rad_s = Vec3{0.0f, 0.0f, 0.0f};
        st_.pos_m.z = 0.0f;
        const Vec3 f_w{0.0f, 0.0f, -1.0f};   // specific force of a resting body, g
        f_b_g_ = rotateInv(st_.q, f_w);
        return;
    }
    st_.on_ground = false;
    st_.vel_m_s = Vec3{vel.x + acc.x * dt, vel.y + acc.y * dt, vel.z + acc.z * dt};
    st_.pos_m = Vec3{st_.pos_m.x + st_.vel_m_s.x * dt, st_.pos_m.y + st_.vel_m_s.y * dt, st_.pos_m.z + st_.vel_m_s.z * dt};
    f_b_g_ = rotateInv(st_.q, Vec3{f_ng.x / (p_.mass_kg * kGravity), f_ng.y / (p_.mass_kg * kGravity),
                                   f_ng.z / (p_.mass_kg * kGravity)});

    // Rotational dynamics in the body frame: I w' = tau - w x (I w).
    const Vec3& w = st_.omega_rad_s;
    const Vec3 iw{p_.ixx * w.x, p_.iyy * w.y, p_.izz * w.z};
    const Vec3 gyro{w.y * iw.z - w.z * iw.y, w.z * iw.x - w.x * iw.z, w.x * iw.y - w.y * iw.x};
    st_.omega_rad_s = Vec3{w.x + (tau.x - gyro.x) / p_.ixx * dt, w.y + (tau.y - gyro.y) / p_.iyy * dt,
                           w.z + (tau.z - gyro.z) / p_.izz * dt};
    const Vec3& wn = st_.omega_rad_s;
    const Quat dq = mul(st_.q, Quat{0.0f, wn.x, wn.y, wn.z});
    Quat q{st_.q.w + 0.5f * dq.w * dt, st_.q.x + 0.5f * dq.x * dt, st_.q.y + 0.5f * dq.y * dt, st_.q.z + 0.5f * dq.z * dt};
    const float n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    st_.q = Quat{q.w / n, q.x / n, q.y / n, q.z / n};

    // Ground contact.
    if (st_.pos_m.z >= 0.0f) {
        impact_speed_ = st_.vel_m_s.z > 0.0f ? st_.vel_m_s.z : 0.0f;
        ++touchdowns_;
        st_.pos_m.z = 0.0f;
        st_.vel_m_s = Vec3{0.0f, 0.0f, 0.0f};
        st_.omega_rad_s = Vec3{0.0f, 0.0f, 0.0f};
        st_.on_ground = true;
        // The impact shows as a short spike of specific force, which the touchdown detector of 3.3.3 looks for.
        f_b_g_ = rotateInv(st_.q, Vec3{0.0f, 0.0f, -(1.0f + impact_speed_ / (kGravity * 0.02f))});
    }
}

void QuadSim::imu(float gyro_noise, float accel_noise, uint32_t& seed, Vec3& g_out, Vec3& a_out) const {
    const Vec3& w = st_.omega_rad_s;
    g_out = Vec3{w.x + gyro_noise * gaussian(seed), w.y + gyro_noise * gaussian(seed), w.z + gyro_noise * gaussian(seed)};
    a_out = Vec3{f_b_g_.x + accel_noise * gaussian(seed), f_b_g_.y + accel_noise * gaussian(seed),
                 f_b_g_.z + accel_noise * gaussian(seed)};
}

}  // namespace tg::sim
