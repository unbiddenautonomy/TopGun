#pragma once
// Host-only rigid-body quadcopter with first-order motor lag, quadratic drag, a series-resistance battery, and a ground plane.
// FRD body frame, world frame with Z down (blueprint 4.1). Motor layout of 4.1.
#include <cstdint>
#include "tg_types.h"

namespace tg::sim {

struct QuadParams {
    float mass_kg = 0.0813f;                     // single-target all-up mass
    float arm_m = 0.031f;                        // lever arm of one motor about the roll and pitch axes
    float ixx = 4.9e-5f, iyy = 4.9e-5f, izz = 9.0e-5f;   // kg m2, estimates
    float motor_tau_s = 0.030f;
    float thrust_exp = 1.318f;                   // thrust = k * u^1.318
    float hover_u = 0.26f;                       // command that balances weight at 7.6 V
    float yaw_torque_m = 0.008f;                 // reaction torque per newton of thrust, estimate
    float drag_area_m2 = 0.013f;
    float v_open_circuit = 7.6f, r_series_ohm = 0.070f;
};

struct QuadState { Vec3 pos_m; Vec3 vel_m_s; Quat q; Vec3 omega_rad_s; float motor_u[4]; float vbat_v; bool on_ground; };

class QuadSim {
public:
    explicit QuadSim(const QuadParams& p);
    void reset(float height_m);
    void step(const float u_cmd[4], float dt_s);  // rigid body in the FRD frame, first-order motor lag, quadratic drag, ground at height 0
    void imu(float gyro_noise_rad_s, float accel_noise_g, uint32_t& seed_io, Vec3& gyro_b_out, Vec3& accel_b_out) const;
    const QuadState& state() const;
    float height() const { return -st_.pos_m.z; }
    float impactSpeed() const { return impact_speed_; }   // downward speed at the last touchdown, m/s
    uint32_t touchdowns() const { return touchdowns_; }
    void  setAttitude(const Quat& q) { st_.q = q; }
    void  primeMotors(float u) { for (float& m : st_.motor_u) m = u; }   // start in the air with spinning motors
private:
    QuadParams p_; QuadState st_; float k_thrust_; Vec3 f_b_g_; float impact_speed_; uint32_t touchdowns_;
};

constexpr float kGravity = 9.80665f;
constexpr float kAirDensity = 1.225f;

}  // namespace tg::sim
