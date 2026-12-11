// Closed-loop software-in-the-loop tests of the single-target stack (blueprint 5.9 and Gate -1 in 7.2):
// tg_sim rigid body at 1 kHz, the production ControlLaw (Mahony, angle loop, rate PIDs, mixer), and, where the test
// needs it, CommandShaper and FlightStateMachine at 100 Hz.
#include <unity.h>
#include "tg_unity_float.h"
#include <cmath>
#include <cstdio>
#include "command_shaper.h"
#include "control_law.h"
#include "flight_state_machine.h"
#include "tg_sim.h"
#include "tg_testkit.h"

using namespace tg;
using namespace tg::test;

static constexpr float kDeg = 0.017453292f;

struct Loop {
    sim::QuadSim sim;
    ControlLaw law;
    uint32_t seed = 7;
    float u[4] = {0.26f, 0.26f, 0.26f, 0.26f};
    float gyro_noise = 0.01f, accel_noise = 0.01f;
    ControlLawOutput last{};

    explicit Loop(float angle_kp = 6.0f, float height = 2.0f) : sim(sim::QuadParams{}) {
        sim.reset(height);
        sim.primeMotors(0.26f);
        ControlLawConfig c = controlLawDefaults();
        c.angle_kp = angle_kp;
        law.configure(c);
        law.resetAttitude(Vec3{0.0f, 0.0f, -1.0f});
        law.setMahonyGain(kMahonyGain);
    }
    // One 1 ms control iteration.
    void iterate(const AttitudeSetpoint& sp, MotorGate gate) {
        Vec3 g, a;
        sim.imu(gyro_noise, accel_noise, seed, g, a);
        ControlLawInput in{};
        in.gyro_b_rad_s = g;
        in.accel_b_g = a;
        in.dt_s = 0.001f;
        in.gate = gate;
        in.sp = sp;
        in.vbat_fast_v = sim.state().vbat_v;
        last = law.step(in);
        for (int i = 0; i < 4; ++i) u[i] = last.u[i];
        sim.step(u, 0.001f);
    }
    void trueEuler(float& r, float& p, float& y) const { quatToEuler(sim.state().q, r, p, y); }
};

struct StepResult { float t90_ms; float peak_deg; };

static StepResult rollStep(float angle_kp) {
    Loop L(angle_kp);
    const AttitudeSetpoint level{0.0f, 0.0f, 0.0f, 0.26f};
    for (int k = 0; k < 1000; ++k) L.iterate(level, MotorGate::RUN);
    const AttitudeSetpoint step{10.0f * kDeg, 0.0f, 0.0f, 0.26f};
    StepResult r{-1.0f, 0.0f};
    for (int k = 0; k < 600; ++k) {
        L.iterate(step, MotorGate::RUN);
        float roll, pitch, yaw;
        L.trueEuler(roll, pitch, yaw);
        const float deg = roll / kDeg;
        if (deg > r.peak_deg) r.peak_deg = deg;
        if (r.t90_ms < 0.0f && deg >= 9.0f) r.t90_ms = static_cast<float>(k + 1);
    }
    return r;
}

void setUp() {}
void tearDown() {}

void test_hover_within_2_deg_rms_under_gyro_noise() {
    Loop L;
    CommandShaper shaper;
    shaper.reset();
    ShaperInput si{};
    si.state = FlightState::MANUAL_FLIGHT;
    si.sp.valid = true;
    si.sp.source = SetpointSource::TOUCH;
    si.sp.flags = sp_flag::THR_RELATIVE | sp_flag::PILOT_PRESENT;
    si.sp_age_ms = 5;
    si.hover_est = 0.26f;
    si.thr_ceiling = 0.80f;
    si.fs_descend_k = 1.0f;
    for (int i = 0; i < 50; ++i) shaper.step(si, 0.01f);   // in flight the shaper already sits at hover throttle
    AttitudeSetpoint sp{0, 0, 0, 0.26f};
    double sq = 0.0;
    int n = 0;
    for (int k = 0; k < 5000; ++k) {
        if (k % 10 == 0) sp = shaper.step(si, 0.01f).sp;
        L.iterate(sp, MotorGate::RUN);
        if (k >= 1000) {
            float r, p, y;
            L.trueEuler(r, p, y);
            sq += static_cast<double>(r * r + p * p);
            ++n;
        }
    }
    const float rms_deg = static_cast<float>(std::sqrt(sq / n)) / kDeg;
    char msg[96];
    std::snprintf(msg, sizeof msg, "hover tilt RMS %.3f deg, height %.2f m", rms_deg, L.sim.height());
    TEST_MESSAGE(msg);
    TEST_ASSERT_LESS_THAN_FLOAT(2.0f, rms_deg);
    TEST_ASSERT_FALSE(L.sim.state().on_ground);
}

// Blueprint criterion: a 10 degree roll step reaches 9 degrees within 250 ms with under 20 % overshoot.
// With the starting gains of 4.4 (ANGLE_KP 6000, a 1/6 s angle-loop time constant) the step cannot reach 90 % in
// 250 ms: 1 - exp(-6 * 0.25) is 0.78 even with a perfect inner loop. This test records the default-gain result and
// checks it against a looser bound. The next test shows the same stack meets the criterion at ANGLE_KP 8000, inside
// the parameter range. Gate 2 test 15 tunes the real value; see docs/hardware_gated_values.md.
void test_roll_step_with_default_gains_reported() {
    const StepResult r = rollStep(6.0f);
    char msg[128];
    std::snprintf(msg, sizeof msg, "ANGLE_KP 6000: 9 deg reached at %.0f ms, peak %.2f deg", r.t90_ms, r.peak_deg);
    TEST_MESSAGE(msg);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, r.t90_ms);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(400.0f, r.t90_ms);
    TEST_ASSERT_LESS_THAN_FLOAT(12.0f, r.peak_deg);
}

void test_roll_step_meets_250ms_at_angle_kp_8000() {
    const StepResult r = rollStep(8.0f);
    char msg[128];
    std::snprintf(msg, sizeof msg, "ANGLE_KP 8000: 9 deg reached at %.0f ms, peak %.2f deg", r.t90_ms, r.peak_deg);
    TEST_MESSAGE(msg);
    TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, r.t90_ms);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(250.0f, r.t90_ms);
    TEST_ASSERT_LESS_THAN_FLOAT(12.0f, r.peak_deg);
}

void test_failsafe_descent_from_2m_lands_between_1_5_and_2_5_m_s() {
    Loop L(6.0f, 2.0f);
    FlightStateMachine fsm(FsmConfig{TargetType::SINGLE_ESP32, 0.92f, 3000});
    CommandShaper shaper;
    shaper.reset();
    {   // in flight the shaper already sits at hover throttle
        ShaperInput si{};
        si.state = FlightState::MANUAL_FLIGHT;
        si.sp.valid = true;
        si.sp.source = SetpointSource::TOUCH;
        si.sp.flags = sp_flag::THR_RELATIVE;
        si.sp_age_ms = 5;
        si.hover_est = 0.26f;
        si.thr_ceiling = 0.80f;
        si.fs_descend_k = 1.0f;
        for (int i = 0; i < 50; ++i) shaper.step(si, 0.01f);
    }
    // Drive the state machine to the descend phase with a LAND command from manual flight.
    FsmInputs in{};
    in.init_ok = true;
    in.session_bound = true;
    in.hb_age_ms = 10;
    in.app_flags = app_flag::APP_FOREGROUND;
    in.sp.valid = true;
    in.sp.source = SetpointSource::TOUCH;
    in.sp.flags = sp_flag::THR_RELATIVE | sp_flag::PILOT_PRESENT;
    in.sp.throttle = -1.0f;
    in.sp.track_age_ms = 0xFFFF;
    in.sp_age_ms = 5;
    in.fb = healthyFeedback(TargetType::SINGLE_ESP32, 0);
    in.fb.cal_kind = CalKind::BOOT;
    in.fb.cal_status = CalStatus::PASS;
    in.batt.thr_ceiling = 0.8f;
    uint32_t now = 0;
    auto tick = [&]() { in.now_ms = now; fsm.beginTick(in); FsmOutputs o = fsm.endTick(); now += 10; return o; };
    tick();
    tick();
    in.fb.cal_status = CalStatus::IDLE;
    fsm.beginTick(in);
    fsm.onCommand(RxCommand{CommandId::ARM, 1, static_cast<int32_t>(kArmToken), 0, 0, now});
    fsm.endTick();
    now += 10;
    in.sp.throttle = 0.5f;
    for (int i = 0; i < 25; ++i) tick();
    TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, fsm.state());
    in.sp.throttle = 0.0f;
    in.now_ms = now;
    fsm.beginTick(in);
    fsm.onCommand(RxCommand{CommandId::LAND, 2, 0, 0, 0, now});
    FsmOutputs out = fsm.endTick();
    now += 10;
    TEST_ASSERT_EQUAL(FsPhase::DESCEND, out.fs_phase);
    in.sp_age_ms = 0xFFFF;   // the pilot is gone: no lateral input
    in.sp.valid = false;

    AttitudeSetpoint sp{0, 0, 0, 0.26f};
    int k = 0;
    for (; k < 12000 && !L.sim.state().on_ground; ++k) {
        if (k % 10 == 0) {
            in.fb.accel_peak_g = 1.0f;
            out = tick();
            ShaperInput si{};
            si.state = out.state;
            si.fs_phase = out.fs_phase;
            si.sp = in.sp;
            si.sp_age_ms = in.sp_age_ms;
            si.hover_est = 0.26f;
            si.thr_ceiling = 0.80f;
            si.fs_descend_k = out.fs_descend_k;
            si.fs_pilot_lateral = out.fs_pilot_lateral;
            sp = shaper.step(si, 0.01f).sp;
        }
        L.iterate(sp, out.gate);
    }
    char msg[128];
    std::snprintf(msg, sizeof msg, "failsafe descent from 2 m: touchdown after %.2f s at %.2f m/s", k / 1000.0f,
                  L.sim.impactSpeed());
    TEST_MESSAGE(msg);
    TEST_ASSERT_TRUE(L.sim.state().on_ground);
    TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(1.5f, L.sim.impactSpeed());
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(2.5f, L.sim.impactSpeed());
}

void test_estop_zero_output_within_one_tick() {
    Loop L;
    const AttitudeSetpoint hover{0, 0, 0, 0.26f};
    for (int k = 0; k < 500; ++k) L.iterate(hover, MotorGate::RUN);
    TEST_ASSERT_GREATER_THAN(158, L.last.dshot[0]);
    // tg_net_rx sets estop_latch. The next tg_ctrl iteration sees it before anything else and uses gate STOP.
    bool estop_latch = true;
    const MotorGate effective = estop_latch ? MotorGate::STOP : MotorGate::RUN;
    L.iterate(hover, effective);
    for (int i = 0; i < 4; ++i) TEST_ASSERT_EQUAL_UINT16(0, L.last.dshot[i]);
    // The state machine records T18 on its next tick, and its gate is STOP in that same tick.
    FlightStateMachine fsm(FsmConfig{TargetType::SINGLE_ESP32, 0.92f, 3000});
    FsmInputs in{};
    in.init_ok = true;
    in.fb = healthyFeedback(TargetType::SINGLE_ESP32, 0);
    in.estop_latched = true;
    in.now_ms = 0;
    fsm.beginTick(in);
    fsm.endTick();
    in.now_ms = 10;
    fsm.beginTick(in);
    const FsmOutputs o = fsm.endTick();
    TEST_ASSERT_EQUAL(MotorGate::STOP, o.gate);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_hover_within_2_deg_rms_under_gyro_noise);
    RUN_TEST(test_roll_step_with_default_gains_reported);
    RUN_TEST(test_roll_step_meets_250ms_at_angle_kp_8000);
    RUN_TEST(test_failsafe_descent_from_2m_lands_between_1_5_and_2_5_m_s);
    RUN_TEST(test_estop_zero_output_within_one_tick);
    return UNITY_END();
}
