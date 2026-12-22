#include <unity.h>
#include "tg_unity_float.h"
#include <cmath>
#include "flight_state_machine.h"
#include "tg_testkit.h"

using namespace tg;
using namespace tg::test;

// A test harness: a fresh, ready-to-arm world for one target, advanced in 10 ms ticks.
struct World {
    TargetType target;
    FlightStateMachine fsm;
    FsmInputs in{};
    FsmOutputs out{};
    uint32_t now = 1000;

    explicit World(TargetType t) : target(t), fsm(FsmConfig{t, 0.92f, 3000}) {
        in.init_ok = true;
        in.session_bound = true;
        in.hb_age_ms = 20;
        in.app_flags = app_flag::APP_FOREGROUND;
        in.sp = floorSp();
        in.sp_age_ms = 10;
        in.fb = healthyFeedback(t, now);
        in.batt.valid = true;
        in.batt.vbat_comp_mv = 8000;
        in.batt.thr_ceiling = 0.8f;
        in.hover_valid = false;
    }
    static RxSetpoint floorSp() {
        RxSetpoint s{};
        s.valid = true;
        s.source = SetpointSource::TOUCH;
        s.flags = sp_flag::THR_RELATIVE | sp_flag::PILOT_PRESENT;
        s.throttle = -1.0f;
        s.track_age_ms = 0xFFFF;
        s.fresh_pilot_200ms = 10;
        return s;
    }
    void begin() { in.now_ms = now; in.fb.t_ms = now; fsm.beginTick(in); }
    FsmOutputs end() { out = fsm.endTick(); return out; }
    FsmOutputs tick() { begin(); end(); now += 10; return out; }
    void ticks(int n) { for (int i = 0; i < n; ++i) tick(); }
    CommandAck cmd(CommandId id, int32_t a0 = 0, uint16_t seq = 1) {
        begin();
        RxCommand c{id, seq, a0, 0, 0, now};
        CommandAck a = fsm.onCommand(c);
        end();
        now += 10;
        return a;
    }
    // Boot to DISARMED_SAFE with a passed boot calibration.
    void toDisarmed() {
        tick();   // T1
        TEST_ASSERT_EQUAL(FlightState::CALIBRATING, fsm.state());
        in.fb.cal_kind = CalKind::BOOT;
        in.fb.cal_status = CalStatus::PASS;
        tick();   // T3
        in.fb.cal_status = CalStatus::IDLE;
        in.fb.cal_kind = CalKind::NONE;
        TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, fsm.state());
    }
    void toArmed() {
        toDisarmed();
        const CommandAck a = cmd(CommandId::ARM, static_cast<int32_t>(kArmToken));
        TEST_ASSERT_EQUAL(CommandResult::OK, a.result);
        TEST_ASSERT_EQUAL(FlightState::ARMED_IDLE, fsm.state());
        if (target == TargetType::SPLIT_FC) in.fb.fc_armed = true;
    }
    void toManual() {
        toArmed();
        in.sp.throttle = 0.5f;   // relative +5000, above the gate
        ticks(25);
        TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, fsm.state());
        in.sp.throttle = 0.0f;
    }
    bool hasEvent(uint16_t code) const { return event(code) != nullptr; }
    const EventRecord* event(uint16_t code) const {
        for (uint8_t i = 0; i < out.event_count; ++i) if (out.events[i].code == code) return &out.events[i];
        return nullptr;
    }
};

void setUp() {}
void tearDown() {}

// ---- Boot and calibration ----

void test_t1_boot_ok_starts_boot_calibration() {
    World w(TargetType::SPLIT_FC);
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::CALIBRATING, w.out.state);
    TEST_ASSERT_EQUAL(Reason::BOOT_OK, w.out.last_reason);
    TEST_ASSERT_TRUE(w.out.cal_start);
    TEST_ASSERT_EQUAL(CalKind::BOOT, w.out.cal_kind);
    TEST_ASSERT_TRUE(w.hasEvent(event_code::STATE_CHANGE));
    TEST_ASSERT_EQUAL_INT32(0, w.out.events[0].arg[0]);
    TEST_ASSERT_EQUAL_INT32(1, w.out.events[0].arg[1]);
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(Reason::BOOT_OK), w.out.events[0].arg[2]);
}

void test_t2_init_failed_and_boot_timeout() {
    World w(TargetType::SPLIT_FC);
    w.in.init_ok = false;
    w.in.init_failed = true;
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::EMERGENCY_DISARMED, w.out.state);
    TEST_ASSERT_EQUAL(Reason::INIT_FAULT, w.out.last_reason);
    TEST_ASSERT_TRUE(w.out.entered_emergency);

    World v(TargetType::SINGLE_ESP32);
    v.in.init_ok = false;
    v.ticks(500);
    TEST_ASSERT_EQUAL(FlightState::BOOT, v.fsm.state());
    v.tick();
    TEST_ASSERT_EQUAL(FlightState::EMERGENCY_DISARMED, v.fsm.state());
    TEST_ASSERT_EQUAL(Reason::INIT_FAULT, v.out.last_reason);
}

void test_t2_wins_over_t1_in_the_same_tick() {
    World w(TargetType::SPLIT_FC);
    w.in.init_ok = false;
    w.ticks(500);
    w.in.init_ok = true;
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::EMERGENCY_DISARMED, w.fsm.state());
}

void test_t3_calibration_pass_and_boot_wait_events() {
    World w(TargetType::SINGLE_ESP32);
    w.tick();
    w.in.fb.cal_kind = CalKind::BOOT;
    w.in.fb.cal_status = CalStatus::RUNNING;
    w.in.fb.cal_fail_detail = 1;
    int fails = 0;
    for (int i = 0; i < 450; ++i) {   // 4.5 s of waiting: no timeout at boot
        w.tick();
        if (w.hasEvent(event_code::CAL_RESULT)) {
            ++fails;
            TEST_ASSERT_EQUAL_INT32(0, w.out.events[0].arg[0]);
            TEST_ASSERT_EQUAL_INT32(1, w.out.events[0].arg[2]);
        }
    }
    TEST_ASSERT_EQUAL(FlightState::CALIBRATING, w.fsm.state());
    TEST_ASSERT_EQUAL_INT(2, fails);
    TEST_ASSERT_TRUE(w.out.prearm_fail_mask & prearm::NOT_CALIBRATED);
    w.in.fb.cal_status = CalStatus::PASS;
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, w.out.state);
    TEST_ASSERT_EQUAL(Reason::CAL_DONE, w.out.last_reason);
    TEST_ASSERT_TRUE(w.hasEvent(event_code::CAL_RESULT));
    TEST_ASSERT_TRUE(w.out.status_flags & status_flag::CALIBRATED);
    TEST_ASSERT_FALSE(w.out.prearm_fail_mask & prearm::NOT_CALIBRATED);
}

void test_t3_ignores_pass_of_another_kind() {
    World w(TargetType::SINGLE_ESP32);
    w.toDisarmed();
    TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::CALIBRATE, 1).result);
    TEST_ASSERT_TRUE(w.out.cal_start);
    TEST_ASSERT_EQUAL(CalKind::GYRO, w.out.cal_kind);
    w.in.fb.cal_kind = CalKind::BOOT;   // a stale pass of the boot calibration
    w.in.fb.cal_status = CalStatus::PASS;
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::CALIBRATING, w.fsm.state());
    w.in.fb.cal_kind = CalKind::GYRO;
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, w.fsm.state());
}

void test_t3b_commanded_calibration_timeout() {
    World w(TargetType::SINGLE_ESP32);
    w.toDisarmed();
    TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::CALIBRATE, 2).result);
    TEST_ASSERT_EQUAL(CalKind::ACCEL_LEVEL, w.out.cal_kind);
    w.in.fb.cal_kind = CalKind::ACCEL_LEVEL;
    w.in.fb.cal_status = CalStatus::RUNNING;
    w.in.fb.cal_fail_detail = 4;
    w.ticks(998);
    TEST_ASSERT_EQUAL(FlightState::CALIBRATING, w.fsm.state());
    w.ticks(2);
    TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, w.fsm.state());
    TEST_ASSERT_EQUAL(Reason::CAL_TIMEOUT, w.out.last_reason);
    TEST_ASSERT_TRUE(w.out.cal_cancel);
    TEST_ASSERT_TRUE(w.hasEvent(event_code::CAL_RESULT));
    // The previous calibration is kept.
    TEST_ASSERT_TRUE(w.out.status_flags & status_flag::CALIBRATED);
}

void test_t4_calibrate_command_rules() {
    World w(TargetType::SPLIT_FC);
    w.toDisarmed();
    TEST_ASSERT_EQUAL(CommandResult::ERR_UNSUPPORTED, w.cmd(CommandId::CALIBRATE, 2).result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, w.cmd(CommandId::CALIBRATE, 3).result);
    const CommandAck a = w.cmd(CommandId::CALIBRATE, 1);
    TEST_ASSERT_EQUAL(CommandResult::OK, a.result);
    TEST_ASSERT_EQUAL(FlightState::CALIBRATING, a.state_after);
    TEST_ASSERT_EQUAL(Reason::CMD_CALIBRATE, w.out.last_reason);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, w.cmd(CommandId::CALIBRATE, 1).result);
}

// ---- Arming ----

void test_t5_arm_with_token_and_prearm() {
    World w(TargetType::SPLIT_FC);
    w.toDisarmed();
    TEST_ASSERT_EQUAL(CommandResult::ERR_TOKEN, w.cmd(CommandId::ARM, 1234).result);
    w.in.sp.throttle = 0.0f;   // above the floor
    const CommandAck a = w.cmd(CommandId::ARM, static_cast<int32_t>(kArmToken));
    TEST_ASSERT_EQUAL(CommandResult::ERR_PREARM, a.result);
    TEST_ASSERT_EQUAL_HEX16(prearm::THROTTLE_NOT_LOW, static_cast<uint16_t>(a.value));
    TEST_ASSERT_EQUAL_HEX16(prearm::THROTTLE_NOT_LOW, a.prearm_fail_mask);
    TEST_ASSERT_TRUE(w.hasEvent(event_code::PREARM_FAIL));
    w.in.sp.throttle = -1.0f;
    const CommandAck b = w.cmd(CommandId::ARM, static_cast<int32_t>(kArmToken));
    TEST_ASSERT_EQUAL(CommandResult::OK, b.result);
    TEST_ASSERT_EQUAL(FlightState::ARMED_IDLE, b.state_after);
    TEST_ASSERT_EQUAL(MotorGate::IDLE, w.out.gate);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, w.cmd(CommandId::ARM, static_cast<int32_t>(kArmToken)).result);
}

void test_prearm_mask_bit_by_bit_split() {
    World w(TargetType::SPLIT_FC);
    w.toDisarmed();
    w.tick();
    TEST_ASSERT_EQUAL_HEX16(0, w.out.prearm_fail_mask);
    struct Case { uint16_t bit; void (*apply)(World&); void (*undo)(World&); };
    const Case cases[] = {
        {prearm::LINK_NOT_FRESH, [](World& x) { x.in.hb_age_ms = 301; }, [](World& x) { x.in.hb_age_ms = 20; }},
        {prearm::LINK_NOT_FRESH, [](World& x) { x.in.session_bound = false; }, [](World& x) { x.in.session_bound = true; }},
        {prearm::THROTTLE_NOT_LOW, [](World& x) { x.in.sp.throttle = -0.8999f; }, [](World& x) { x.in.sp.throttle = -1.0f; }},
        {prearm::THROTTLE_NOT_LOW, [](World& x) { x.in.sp_age_ms = 151; }, [](World& x) { x.in.sp_age_ms = 10; }},
        {prearm::TILT_TOO_HIGH, [](World& x) { x.in.fb.roll_rad = 0.45f; }, [](World& x) { x.in.fb.roll_rad = 0.0f; }},
        {prearm::VBAT_TOO_LOW, [](World& x) { x.in.batt.below_arm_min = true; }, [](World& x) { x.in.batt.below_arm_min = false; }},
        {prearm::FAULT_ACTIVE, [](World& x) { x.in.fb.fault_bits = fault::FC_LINK_FAULT; }, [](World& x) { x.in.fb.fault_bits = 0; }},
        {prearm::BENCH_MODE, [](World& x) { x.in.bench_mode = true; }, [](World& x) { x.in.bench_mode = false; }},
        {prearm::FC_NOT_READY, [](World& x) { x.in.fb.fc_mode_code = 1; }, [](World& x) { x.in.fb.fc_mode_code = 2; }},
        {prearm::FC_NOT_READY, [](World& x) { x.in.fb.fc_armed = true; }, [](World& x) { x.in.fb.fc_armed = false; }},
        {prearm::FC_NOT_READY, [](World& x) { x.in.fb.healthy = false; }, [](World& x) { x.in.fb.healthy = true; }},
        {prearm::APP_NOT_FOREGROUND, [](World& x) { x.in.app_flags = 0; }, [](World& x) { x.in.app_flags = app_flag::APP_FOREGROUND; }},
        {prearm::DEGRADED, [](World& x) { x.in.degrade_level = 3; }, [](World& x) { x.in.degrade_level = 0; }},
        {prearm::FLASH_BUSY, [](World& x) { x.in.flash_busy = true; }, [](World& x) { x.in.flash_busy = false; }},
    };
    for (const Case& c : cases) {
        c.apply(w);
        w.tick();
        TEST_ASSERT_EQUAL_HEX16(c.bit, w.out.prearm_fail_mask);
        c.undo(w);
        w.tick();
        TEST_ASSERT_EQUAL_HEX16(0, w.out.prearm_fail_mask);
    }
    // System faults outside bits 0, 1, 9 do not block arming.
    w.in.system_fault_bits = fault::CAM_FAULT;
    w.tick();
    TEST_ASSERT_EQUAL_HEX16(0, w.out.prearm_fail_mask);
    TEST_ASSERT_TRUE(w.out.status_flags & status_flag::FAULT_LATCHED);
}

void test_prearm_single_gyro_and_emergency_bits() {
    World w(TargetType::SINGLE_ESP32);
    w.toDisarmed();
    w.in.fb.gyro_peak_rad_s = 0.09f;
    w.tick();
    TEST_ASSERT_EQUAL_HEX16(prearm::GYRO_MOVING, w.out.prearm_fail_mask);
    w.in.fb.gyro_peak_rad_s = 0.0f;
    w.in.fb.fc_mode_code = 0;   // never FC_NOT_READY on single
    w.tick();
    TEST_ASSERT_EQUAL_HEX16(0, w.out.prearm_fail_mask);
    w.cmd(CommandId::ESTOP);
    TEST_ASSERT_TRUE(w.out.prearm_fail_mask & prearm::EMERGENCY_LATCHED);
}

// ---- ARMED_IDLE exits ----

void test_t6_each_reason() {
    {
        World w(TargetType::SPLIT_FC);
        w.toArmed();
        TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::DISARM).result);
        TEST_ASSERT_EQUAL(Reason::CMD_DISARM, w.out.last_reason);
        TEST_ASSERT_TRUE(w.out.entered_disarmed);
    }
    {
        World w(TargetType::SPLIT_FC);
        w.toArmed();
        TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::LAND).result);
        TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, w.fsm.state());
        TEST_ASSERT_EQUAL(Reason::CMD_DISARM, w.out.last_reason);
    }
    {
        World w(TargetType::SPLIT_FC);
        w.toArmed();
        w.in.sp_age_ms = 501;
        w.tick();
        TEST_ASSERT_EQUAL(Reason::LINK_LOSS, w.out.last_reason);
    }
    {
        World w(TargetType::SPLIT_FC);
        w.toArmed();
        w.in.batt.land = true;
        w.tick();
        TEST_ASSERT_EQUAL(Reason::LOW_BATT_LAND, w.out.last_reason);
    }
    {
        World w(TargetType::SPLIT_FC);
        w.toArmed();
        w.in.degrade_level = 4;
        w.tick();
        TEST_ASSERT_EQUAL(Reason::RESOURCE_CRITICAL, w.out.last_reason);
    }
    {
        World w(TargetType::SPLIT_FC);
        w.toArmed();
        w.in.fb.fc_armed = false;
        w.in.fb.fc_mode_code = 1;
        w.in.fb.fc_arming_flags = (1u << 8) | (1u << 25);   // I-22: ANGLE and ARM_SWITCH, Betaflight 4.5
        w.in.fb.fc_arming_flag_count = 26;
        w.ticks(149);
        TEST_ASSERT_EQUAL(FlightState::ARMED_IDLE, w.fsm.state());
        w.tick();
        TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, w.fsm.state());
        TEST_ASSERT_EQUAL(Reason::FC_ARM_REFUSED, w.out.last_reason);
        const EventRecord* e = w.event(event_code::FC_ARM_REFUSED);
        TEST_ASSERT_NOT_NULL(e);
        TEST_ASSERT_EQUAL_UINT8(3, e->arg_count);
        TEST_ASSERT_EQUAL_INT32(1, e->arg[0]);
        TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>((1u << 8) | (1u << 25)), e->arg[1]);
        TEST_ASSERT_EQUAL_INT32(26, e->arg[2]);
    }
    {
        World w(TargetType::SPLIT_FC);                        // no MSP reply: the flags read as unknown
        w.toArmed();
        w.in.fb.fc_armed = false;
        w.ticks(150);
        const EventRecord* e = w.event(event_code::FC_ARM_REFUSED);
        TEST_ASSERT_NOT_NULL(e);
        TEST_ASSERT_EQUAL_INT32(0, e->arg[1]);
        TEST_ASSERT_EQUAL_INT32(0, e->arg[2]);
    }
    {
        World w(TargetType::SPLIT_FC);
        w.toArmed();
        w.in.fb.healthy = false;   // telemetry older than 300 ms
        w.ticks(70);
        TEST_ASSERT_EQUAL(FlightState::ARMED_IDLE, w.fsm.state());
        w.tick();
        TEST_ASSERT_EQUAL(Reason::FC_LINK_FAULT, w.out.last_reason);
    }
    {
        World w(TargetType::SINGLE_ESP32);
        w.toArmed();
        w.ticks(499);
        TEST_ASSERT_EQUAL(FlightState::ARMED_IDLE, w.fsm.state());
        w.tick();
        TEST_ASSERT_EQUAL(Reason::IDLE_TIMEOUT, w.out.last_reason);
    }
}

void test_t7_takeoff_gate_200ms_and_split_needs_armed_report() {
    World w(TargetType::SINGLE_ESP32);
    w.toArmed();
    w.in.sp.throttle = 0.30f;   // exactly the gate
    w.ticks(20);
    TEST_ASSERT_EQUAL(FlightState::ARMED_IDLE, w.fsm.state());
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, w.fsm.state());
    TEST_ASSERT_EQUAL(Reason::TAKEOFF_THROTTLE, w.out.last_reason);
    TEST_ASSERT_TRUE(w.out.took_off);
    TEST_ASSERT_EQUAL(MotorGate::RUN, w.out.gate);

    World s(TargetType::SPLIT_FC);
    s.toArmed();
    s.in.fb.fc_armed = false;
    s.in.sp.throttle = 0.5f;
    s.ticks(30);
    TEST_ASSERT_EQUAL(FlightState::ARMED_IDLE, s.fsm.state());
    s.in.fb.fc_armed = true;
    s.tick();
    TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, s.fsm.state());
}

void test_t7_gate_must_be_continuous_and_from_pilot() {
    World w(TargetType::SINGLE_ESP32);
    w.toArmed();
    w.in.sp.throttle = 0.5f;
    w.ticks(15);
    w.in.sp.throttle = 0.1f;   // dips below the gate
    w.tick();
    w.in.sp.throttle = 0.5f;
    w.ticks(15);
    TEST_ASSERT_EQUAL(FlightState::ARMED_IDLE, w.fsm.state());
    w.in.sp.source = SetpointSource::ASSIST_PLANNER;
    w.ticks(30);
    TEST_ASSERT_EQUAL(FlightState::ARMED_IDLE, w.fsm.state());
    // Absolute throttle gate is 1000.
    w.in.sp.source = SetpointSource::GAMEPAD;
    w.in.sp.flags = sp_flag::PILOT_PRESENT;
    w.in.sp.throttle = 0.10f;
    w.ticks(21);
    TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, w.fsm.state());
}

// ---- In flight ----

void test_t8_landed_stick() {
    World w(TargetType::SINGLE_ESP32);
    w.toManual();
    w.in.sp.throttle = -0.9f;
    w.ticks(200);
    TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, w.fsm.state());
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::ARMED_IDLE, w.fsm.state());
    TEST_ASSERT_EQUAL(Reason::LANDED_STICK, w.out.last_reason);
}

void test_t9_disarm_only_at_floor() {
    World w(TargetType::SINGLE_ESP32);
    w.toManual();
    const CommandAck a = w.cmd(CommandId::DISARM);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, a.result);
    TEST_ASSERT_EQUAL_INT32(1, a.value);
    w.in.sp.throttle = -1.0f;
    TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::DISARM).result);
    TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, w.fsm.state());
    TEST_ASSERT_EQUAL(Reason::CMD_DISARM, w.out.last_reason);
}

static RxSetpoint plannerSp() {
    RxSetpoint s{};
    s.valid = true;
    s.source = SetpointSource::ASSIST_PLANNER;
    s.flags = sp_flag::THR_RELATIVE | sp_flag::TRACK_VALID;
    s.track_age_ms = 100;
    s.throttle = 0.0f;
    return s;
}

void test_t10_engage_conditions_bit_by_bit() {
    World w(TargetType::SINGLE_ESP32);
    w.toManual();
    w.in.sp = plannerSp();
    w.in.hover_valid = false;
    CommandAck a = w.cmd(CommandId::SET_MODE, 1);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, a.result);
    TEST_ASSERT_EQUAL_INT32(set_mode_fail::HOVER_NOT_VALID | set_mode_fail::AIRBORNE_TOO_SHORT, a.value);
    w.in.hover_valid = true;
    w.ticks(300);
    w.in.sp.flags = sp_flag::THR_RELATIVE;
    TEST_ASSERT_EQUAL_INT32(set_mode_fail::TRACK_INVALID, w.cmd(CommandId::SET_MODE, 1).value);
    w.in.sp = plannerSp();
    w.in.sp.flags = sp_flag::TRACK_VALID;
    TEST_ASSERT_EQUAL_INT32(set_mode_fail::TRACK_INVALID, w.cmd(CommandId::SET_MODE, 1).value);
    w.in.sp = plannerSp();
    w.in.sp.track_age_ms = 251;
    TEST_ASSERT_EQUAL_INT32(set_mode_fail::TRACK_INVALID, w.cmd(CommandId::SET_MODE, 1).value);
    w.in.sp = World::floorSp();
    TEST_ASSERT_EQUAL_INT32(set_mode_fail::NO_ASSIST_SETPOINT, w.cmd(CommandId::SET_MODE, 1).value);
    w.in.sp = plannerSp();
    w.in.sp.loss_permille = 101;
    TEST_ASSERT_EQUAL_INT32(set_mode_fail::LINK_LOSSY, w.cmd(CommandId::SET_MODE, 1).value);
    w.in.sp.loss_permille = 100;
    w.in.degrade_level = 2;
    TEST_ASSERT_EQUAL_INT32(set_mode_fail::DEGRADED, w.cmd(CommandId::SET_MODE, 1).value);
    w.in.degrade_level = 1;
    w.in.batt.land = true;
    a = w.cmd(CommandId::SET_MODE, 1);   // commands run before the automatic transitions of the tick
    TEST_ASSERT_EQUAL_INT32(set_mode_fail::BATTERY, a.value);
    TEST_ASSERT_EQUAL(FlightState::FAILSAFE_HOLD_OR_DESCEND, w.fsm.state());   // then BATT_LAND started T13
}

void test_t10_engage_and_set_mode_rules() {
    World w(TargetType::SINGLE_ESP32);
    w.toManual();
    TEST_ASSERT_EQUAL(CommandResult::ERR_ARG, w.cmd(CommandId::SET_MODE, 2).result);
    TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::SET_MODE, 0).result);   // manual in manual: no effect
    w.in.sp = plannerSp();
    w.in.hover_valid = true;
    w.ticks(300);
    const CommandAck a = w.cmd(CommandId::SET_MODE, 1);
    TEST_ASSERT_EQUAL(CommandResult::OK, a.result);
    TEST_ASSERT_EQUAL(FlightState::ASSISTED_TRACKING, a.state_after);
    TEST_ASSERT_EQUAL(Reason::CMD_MODE_ASSIST, w.out.last_reason);
    TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::SET_MODE, 1).result);   // no effect
    TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::SET_MODE, 0).result);
    TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, w.fsm.state());
    TEST_ASSERT_EQUAL(Reason::CMD_MODE_MANUAL, w.out.last_reason);
    World d(TargetType::SINGLE_ESP32);
    d.toDisarmed();
    const CommandAck b = d.cmd(CommandId::SET_MODE, 0);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, b.result);
    TEST_ASSERT_EQUAL_INT32(set_mode_fail::WRONG_STATE, b.value);
}

static void toAssisted(World& w) {
    w.toManual();
    w.in.sp = plannerSp();
    w.in.hover_valid = true;
    w.ticks(300);
    TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::SET_MODE, 1).result);
}

void test_t11_each_reason() {
    {
        World w(TargetType::SINGLE_ESP32);
        toAssisted(w);
        w.in.sp = World::floorSp();
        w.in.sp.throttle = 0.0f;
        w.tick();
        TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, w.fsm.state());
        TEST_ASSERT_EQUAL(Reason::PILOT_OVERRIDE, w.out.last_reason);
    }
    {
        World w(TargetType::SINGLE_ESP32);
        toAssisted(w);
        w.in.sp.track_age_ms = 300;
        w.ticks(40);
        TEST_ASSERT_EQUAL(FlightState::ASSISTED_TRACKING, w.fsm.state());
        w.tick();
        TEST_ASSERT_EQUAL(Reason::TRACK_LOST, w.out.last_reason);
    }
    {
        World w(TargetType::SINGLE_ESP32);
        toAssisted(w);
        w.in.sp.loss_permille = 201;
        w.tick();
        TEST_ASSERT_EQUAL(Reason::LINK_DEGRADED, w.out.last_reason);
    }
    {
        World w(TargetType::SINGLE_ESP32);
        toAssisted(w);
        w.in.degrade_level = 2;
        w.tick();
        TEST_ASSERT_EQUAL(Reason::LINK_DEGRADED, w.out.last_reason);
    }
}

void test_t12_link_loss_to_hold_then_t15_descend() {
    World w(TargetType::SINGLE_ESP32);
    w.toManual();
    w.in.sp_age_ms = 500;
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, w.fsm.state());
    w.in.sp_age_ms = 501;
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::FAILSAFE_HOLD_OR_DESCEND, w.out.state);
    TEST_ASSERT_EQUAL(FsPhase::HOLD, w.out.fs_phase);
    TEST_ASSERT_EQUAL(Reason::LINK_LOSS, w.out.last_reason);
    TEST_ASSERT_TRUE(w.out.status_flags & status_flag::FS_PHASE_HOLD);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, w.out.fs_descend_k);
    w.in.sp_age_ms = 0xFFFF;
    w.ticks(99);
    TEST_ASSERT_EQUAL(FsPhase::HOLD, w.out.fs_phase);
    w.tick();
    TEST_ASSERT_EQUAL(FsPhase::DESCEND, w.out.fs_phase);
    TEST_ASSERT_EQUAL(Reason::LINK_LOSS, w.out.last_reason);   // T15 keeps the reason
    TEST_ASSERT_TRUE(w.out.status_flags & status_flag::FS_PHASE_DESCEND);
    TEST_ASSERT_TRUE(w.hasEvent(event_code::STATE_CHANGE));
}

void test_t13_each_reason_from_flight_and_hold() {
    {
        World w(TargetType::SPLIT_FC);
        w.toManual();
        w.in.batt.land = true;
        w.tick();
        TEST_ASSERT_EQUAL(FsPhase::DESCEND, w.out.fs_phase);
        TEST_ASSERT_EQUAL(Reason::LOW_BATT_LAND, w.out.last_reason);
    }
    {
        World w(TargetType::SPLIT_FC);
        w.toManual();
        TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::LAND).result);
        TEST_ASSERT_EQUAL(FsPhase::DESCEND, w.out.fs_phase);
        TEST_ASSERT_EQUAL(Reason::CMD_LAND, w.out.last_reason);
    }
    {
        World w(TargetType::SPLIT_FC);
        w.toManual();
        w.in.degrade_level = 4;
        w.tick();
        TEST_ASSERT_EQUAL(Reason::RESOURCE_CRITICAL, w.out.last_reason);
    }
    {
        World w(TargetType::SPLIT_FC);
        w.toManual();
        w.in.fb.healthy = false;
        w.ticks(71);
        TEST_ASSERT_EQUAL(FsPhase::DESCEND, w.out.fs_phase);
        TEST_ASSERT_EQUAL(Reason::FC_LINK_FAULT, w.out.last_reason);
    }
    {
        World w(TargetType::SPLIT_FC);   // from the hold phase, LAND changes the phase only
        w.toManual();
        w.in.sp_age_ms = 600;
        w.tick();
        TEST_ASSERT_EQUAL(FsPhase::HOLD, w.out.fs_phase);
        const CommandAck a = w.cmd(CommandId::LAND);
        TEST_ASSERT_EQUAL(CommandResult::OK, a.result);
        TEST_ASSERT_EQUAL(FsPhase::DESCEND, w.out.fs_phase);
        TEST_ASSERT_EQUAL(Reason::CMD_LAND, w.out.last_reason);
        TEST_ASSERT_EQUAL_INT32(6, w.out.events[0].arg[0]);
        TEST_ASSERT_EQUAL_INT32(6, w.out.events[0].arg[1]);
        TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::LAND).result);   // descend: no effect
    }
}

void test_t14_link_recovered_in_hold_only_for_link_loss() {
    World w(TargetType::SINGLE_ESP32);
    w.toManual();
    w.in.sp_age_ms = 600;
    w.tick();
    TEST_ASSERT_EQUAL(FsPhase::HOLD, w.out.fs_phase);
    w.in.sp_age_ms = 5;
    w.in.sp.fresh_pilot_200ms = 4;
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::FAILSAFE_HOLD_OR_DESCEND, w.fsm.state());
    w.in.sp.fresh_pilot_200ms = 5;
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, w.fsm.state());
    TEST_ASSERT_EQUAL(Reason::LINK_RECOVERED, w.out.last_reason);
    TEST_ASSERT_EQUAL(FsPhase::NONE, w.out.fs_phase);
}

void test_t15_and_descend_profile_k() {
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, fsDescendK(0, 0.92f, 3000));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.96f, fsDescendK(500, 0.92f, 3000));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.92f, fsDescendK(1000, 0.92f, 3000));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.92f, fsDescendK(3999, 0.92f, 3000));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.76f, fsDescendK(6000, 0.92f, 3000));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.60f, fsDescendK(7999, 0.92f, 3000));
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.896f, std::pow(0.92f, 1.318f));
    TEST_ASSERT_FLOAT_WITHIN(0.002f, 0.510f, std::pow(0.60f, 1.318f));
}

void test_t16_resume_rules() {
    World w(TargetType::SINGLE_ESP32);
    w.toManual();
    w.in.sp_age_ms = 600;
    w.tick();
    // Hold phase: RESUME is refused (3.3.3: T16 leaves from the descend phase).
    CommandAck a = w.cmd(CommandId::RESUME);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, a.result);
    TEST_ASSERT_EQUAL_INT32(resume_fail::WRONG_STATE, a.value);
    w.ticks(100);
    TEST_ASSERT_EQUAL(FsPhase::DESCEND, w.fsm.fsPhase());
    a = w.cmd(CommandId::RESUME);
    TEST_ASSERT_EQUAL_INT32(resume_fail::NO_FRESH_SETPOINT, a.value);
    w.in.sp_age_ms = 10;
    w.in.sp.fresh_pilot_200ms = 1;
    w.in.degrade_level = 4;
    w.tick();
    a = w.cmd(CommandId::RESUME);
    // Degrade level 4 also replaced the entry reason.
    TEST_ASSERT_EQUAL_INT32(resume_fail::RESOURCE | resume_fail::REASON_NOT_RESUMABLE, a.value);

    World v(TargetType::SINGLE_ESP32);
    v.toManual();
    TEST_ASSERT_EQUAL(CommandResult::OK, v.cmd(CommandId::LAND).result);
    a = v.cmd(CommandId::RESUME);
    TEST_ASSERT_EQUAL(CommandResult::OK, a.result);
    TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, a.state_after);
    TEST_ASSERT_EQUAL(Reason::CMD_RESUME, v.out.last_reason);

    World b(TargetType::SINGLE_ESP32);
    b.toManual();
    b.in.batt.land = true;
    b.tick();
    a = b.cmd(CommandId::RESUME);
    TEST_ASSERT_EQUAL_INT32(resume_fail::REASON_NOT_RESUMABLE | resume_fail::BATTERY, a.value);
    World m(TargetType::SINGLE_ESP32);
    m.toManual();
    TEST_ASSERT_EQUAL_INT32(resume_fail::WRONG_STATE, m.cmd(CommandId::RESUME).value);
}

void test_t17_disarm_descend_complete_and_touchdown() {
    {
        World w(TargetType::SPLIT_FC);
        w.toManual();
        w.in.sp_age_ms = 600;
        w.tick();
        w.in.sp.throttle = 0.5f;   // DISARM in state 6 is always accepted
        TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::DISARM).result);
        TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, w.fsm.state());
        TEST_ASSERT_EQUAL(Reason::CMD_DISARM, w.out.last_reason);
    }
    {
        World w(TargetType::SPLIT_FC);   // no touchdown detection on split
        w.toManual();
        TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::LAND).result);
        w.in.fb.accel_peak_g = 3.0f;
        w.ticks(799);   // 1000 + 3000 + 4000 ms
        TEST_ASSERT_EQUAL(FlightState::FAILSAFE_HOLD_OR_DESCEND, w.fsm.state());
        w.tick();
        TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, w.fsm.state());
        TEST_ASSERT_EQUAL(Reason::DESCEND_COMPLETE, w.out.last_reason);
    }
    {
        World w(TargetType::SINGLE_ESP32);
        w.toManual();
        TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::LAND).result);
        w.in.fb.accel_peak_g = 2.5f;   // an impact before 1000 ms is ignored
        w.ticks(50);
        w.in.fb.accel_peak_g = 1.0f;
        w.ticks(60);
        TEST_ASSERT_EQUAL(FlightState::FAILSAFE_HOLD_OR_DESCEND, w.fsm.state());
        w.in.fb.accel_peak_g = 2.0f;
        w.in.fb.gyro_peak_rad_s = 1.0f;
        w.tick();
        w.in.fb.accel_peak_g = 1.0f;
        w.in.fb.gyro_peak_rad_s = 0.1f;
        w.ticks(30);
        TEST_ASSERT_EQUAL(FlightState::FAILSAFE_HOLD_OR_DESCEND, w.fsm.state());
        w.tick();
        TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, w.fsm.state());
        TEST_ASSERT_EQUAL(Reason::TOUCHDOWN, w.out.last_reason);
    }
}

// ---- Emergency ----

void test_t18_each_reason() {
    struct Case { Reason why; void (*apply)(World&); };
    const Case cases[] = {
        {Reason::CMD_ESTOP, [](World& x) { x.in.estop_latched = true; }},
        {Reason::CMD_ESTOP, [](World& x) { x.in.sp.flags |= sp_flag::ESTOP; }},
        {Reason::IMU_FAULT, [](World& x) { x.in.fb.fault_bits = fault::IMU_FAULT; }},
        {Reason::CTRL_WDT, [](World& x) { x.in.fb.ctrl_wdt_tripped = true; }},
        {Reason::MOTOR_OUT_FAULT, [](World& x) { x.in.fb.fault_bits = fault::MOTOR_OUT_FAULT; }},
        {Reason::VBAT_CRITICAL, [](World& x) { x.in.batt.crit = true; }},
    };
    for (const Case& c : cases) {
        World w(TargetType::SINGLE_ESP32);
        w.toManual();
        c.apply(w);
        w.begin();
        TEST_ASSERT_FALSE(w.fsm.acceptsCommand());   // T18 happens before commands
        w.end();
        TEST_ASSERT_EQUAL(FlightState::EMERGENCY_DISARMED, w.out.state);
        TEST_ASSERT_EQUAL(c.why, w.out.last_reason);
        TEST_ASSERT_TRUE(w.out.entered_emergency);
        TEST_ASSERT_EQUAL(MotorGate::STOP, w.out.gate);
    }
}

void test_t18_estop_flag_of_stale_setpoint_is_ignored() {
    World w(TargetType::SINGLE_ESP32);
    w.toDisarmed();
    w.in.sp.flags |= sp_flag::ESTOP;
    w.in.sp_age_ms = 400;   // the latch handles it when it arrived; a stale copy does not re-trigger
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, w.fsm.state());
}

void test_t18_tilt_limit_single_150ms() {
    World w(TargetType::SINGLE_ESP32);
    w.toManual();
    w.in.fb.roll_rad = 1.40f;
    w.ticks(15);
    TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, w.fsm.state());
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::EMERGENCY_DISARMED, w.fsm.state());
    TEST_ASSERT_EQUAL(Reason::TILT_LIMIT, w.out.last_reason);
}

void test_t18_tilt_limit_split_two_frames() {
    World w(TargetType::SPLIT_FC);
    w.toManual();
    w.in.fb.pitch_rad = -1.45f;
    w.in.fb.attitude_sample_count = 100;
    w.ticks(10);   // one frame, repeated ticks
    TEST_ASSERT_EQUAL(FlightState::MANUAL_FLIGHT, w.fsm.state());
    w.in.fb.attitude_sample_count = 101;
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::EMERGENCY_DISARMED, w.fsm.state());
    TEST_ASSERT_EQUAL(Reason::TILT_LIMIT, w.out.last_reason);
}

void test_t19_from_calibrating_and_disarmed() {
    World w(TargetType::SINGLE_ESP32);
    w.tick();
    w.in.fb.fault_bits = fault::IMU_FAULT;
    w.tick();
    TEST_ASSERT_EQUAL(FlightState::EMERGENCY_DISARMED, w.fsm.state());
    TEST_ASSERT_EQUAL(Reason::IMU_FAULT, w.out.last_reason);
    TEST_ASSERT_TRUE(w.out.cal_cancel);

    World d(TargetType::SINGLE_ESP32);
    d.toDisarmed();
    d.in.estop_latched = true;
    d.tick();
    TEST_ASSERT_EQUAL(Reason::CMD_ESTOP, d.out.last_reason);
    // Battery critical alone does not move a disarmed drone.
    World b(TargetType::SINGLE_ESP32);
    b.toDisarmed();
    b.in.batt.crit = true;
    b.tick();
    TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, b.fsm.state());
}

void test_estop_command_in_each_state() {
    World w(TargetType::SPLIT_FC);
    {
        const CommandAck a = w.cmd(CommandId::ESTOP);   // tick 1 is T1, so the command runs in a later tick
        (void)a;
    }
    World b(TargetType::SPLIT_FC);
    b.in.init_ok = false;
    b.begin();
    RxCommand c{CommandId::ESTOP, 1, 0, 0, 0, b.now};
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, b.fsm.onCommand(c).result);   // state 0
    b.end();
    World d(TargetType::SPLIT_FC);
    d.toArmed();
    const CommandAck a = d.cmd(CommandId::ESTOP);
    TEST_ASSERT_EQUAL(CommandResult::OK, a.result);
    TEST_ASSERT_EQUAL(FlightState::EMERGENCY_DISARMED, a.state_after);
    TEST_ASSERT_EQUAL(CommandResult::OK, d.cmd(CommandId::ESTOP).result);   // state 7: OK, no change
}

void test_t20_clear_emergency() {
    World w(TargetType::SINGLE_ESP32);
    w.toDisarmed();
    w.cmd(CommandId::ESTOP);
    CommandAck a = w.cmd(CommandId::CLEAR_EMERGENCY);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, a.result);
    TEST_ASSERT_EQUAL_INT32(clear_emergency_fail::TOO_SOON, a.value);
    w.ticks(200);
    w.in.fb.fault_bits = fault::MOTOR_OUT_FAULT;
    a = w.cmd(CommandId::CLEAR_EMERGENCY);
    TEST_ASSERT_EQUAL_INT32(clear_emergency_fail::FAULT_ACTIVE, a.value);
    w.in.fb.fault_bits = 0;
    a = w.cmd(CommandId::CLEAR_EMERGENCY);
    TEST_ASSERT_EQUAL(CommandResult::OK, a.result);
    TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, a.state_after);
    TEST_ASSERT_TRUE(w.out.clear_estop_latch);
    TEST_ASSERT_EQUAL(Reason::CMD_CLEAR_EMERGENCY, w.out.last_reason);
    TEST_ASSERT_EQUAL_INT32(clear_emergency_fail::WRONG_STATE, w.cmd(CommandId::CLEAR_EMERGENCY).value);

    World u(TargetType::SINGLE_ESP32);   // not calibrated: to CALIBRATING
    u.tick();
    u.in.estop_latched = true;
    u.tick();
    TEST_ASSERT_EQUAL(FlightState::EMERGENCY_DISARMED, u.fsm.state());
    u.in.estop_latched = false;
    u.ticks(200);
    a = u.cmd(CommandId::CLEAR_EMERGENCY);
    TEST_ASSERT_EQUAL(FlightState::CALIBRATING, a.state_after);
    TEST_ASSERT_TRUE(u.out.cal_start);
    TEST_ASSERT_EQUAL(CalKind::BOOT, u.out.cal_kind);
}

void test_t21_reboot() {
    World w(TargetType::SPLIT_FC);
    w.toDisarmed();
    TEST_ASSERT_EQUAL(CommandResult::ERR_TOKEN, w.cmd(CommandId::REBOOT, 1).result);
    const CommandAck a = w.cmd(CommandId::REBOOT, static_cast<int32_t>(kRebootToken));
    TEST_ASSERT_EQUAL(CommandResult::OK, a.result);
    TEST_ASSERT_TRUE(w.out.request_reboot);
    World f(TargetType::SPLIT_FC);
    f.toArmed();
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, f.cmd(CommandId::REBOOT, static_cast<int32_t>(kRebootToken)).result);
}

// ---- Tick order and contracts ----

void test_one_change_per_tick_and_commands_wait() {
    World w(TargetType::SPLIT_FC);
    w.toArmed();
    w.begin();
    RxCommand dis{CommandId::DISARM, 5, 0, 0, 0, w.now};
    TEST_ASSERT_TRUE(w.fsm.acceptsCommand());
    w.fsm.onCommand(dis);
    TEST_ASSERT_FALSE(w.fsm.acceptsCommand());
    w.in.sp_age_ms = 600;   // would be T6 LINK_LOSS, but the state already changed
    w.end();
    TEST_ASSERT_EQUAL(Reason::CMD_DISARM, w.out.last_reason);
    TEST_ASSERT_EQUAL_UINT8(1, w.out.event_count);
}

void test_automatic_order_t13_before_t12() {
    World w(TargetType::SINGLE_ESP32);
    w.toManual();
    w.in.sp_age_ms = 600;
    w.in.batt.land = true;
    w.tick();
    TEST_ASSERT_EQUAL(FsPhase::DESCEND, w.out.fs_phase);
    TEST_ASSERT_EQUAL(Reason::LOW_BATT_LAND, w.out.last_reason);
}

void test_motor_gate_and_status_per_state() {
    World w(TargetType::SINGLE_ESP32);
    w.in.init_ok = false;
    w.tick();
    TEST_ASSERT_EQUAL(MotorGate::STOP, w.out.gate);
    w.in.init_ok = true;
    w.tick();
    TEST_ASSERT_EQUAL(MotorGate::STOP, w.out.gate);   // 1
    w.in.fb.cal_kind = CalKind::BOOT;
    w.in.fb.cal_status = CalStatus::PASS;
    w.tick();
    TEST_ASSERT_EQUAL(MotorGate::STOP, w.out.gate);   // 2
    TEST_ASSERT_FALSE(w.out.status_flags & status_flag::MOTORS_LIVE);
    w.cmd(CommandId::ARM, static_cast<int32_t>(kArmToken));
    TEST_ASSERT_EQUAL(MotorGate::IDLE, w.out.gate);   // 3
    TEST_ASSERT_TRUE(w.out.status_flags & status_flag::MOTORS_LIVE);
    TEST_ASSERT_FALSE(w.out.status_flags & status_flag::AIRBORNE);
    w.in.sp.throttle = 0.5f;
    w.ticks(22);
    TEST_ASSERT_EQUAL(MotorGate::RUN, w.out.gate);    // 4
    TEST_ASSERT_TRUE(w.out.status_flags & status_flag::AIRBORNE);
    TEST_ASSERT_GREATER_THAN(0, w.out.flight_time_ms);
    w.cmd(CommandId::LAND);
    TEST_ASSERT_EQUAL(MotorGate::RUN, w.out.gate);    // 6
    w.cmd(CommandId::ESTOP);
    TEST_ASSERT_EQUAL(MotorGate::STOP, w.out.gate);   // 7
    TEST_ASSERT_EQUAL_UINT32(0, w.out.flight_time_ms);
}

void test_status_flags_link_setpoint_and_phys() {
    World w(TargetType::SPLIT_FC);
    w.toDisarmed();
    w.in.hb_age_ms = 500;
    w.in.sp_age_ms = 151;
    w.in.phys_active = true;
    w.in.bench_mode = true;
    w.in.batt.warn = true;
    w.in.batt.ceiling_active = true;
    w.tick();
    const uint16_t f = w.out.status_flags;
    TEST_ASSERT_TRUE(f & status_flag::LINK_OK);
    TEST_ASSERT_TRUE(f & status_flag::SETPOINT_STALE);
    TEST_ASSERT_TRUE(f & status_flag::PHYS_CTRL_ACTIVE);
    TEST_ASSERT_TRUE(f & status_flag::BENCH_MODE);
    TEST_ASSERT_TRUE(f & status_flag::BATT_WARN);
    TEST_ASSERT_TRUE(f & status_flag::THR_CEILING_ACTIVE);
    TEST_ASSERT_FALSE(f & status_flag::ASSIST_LIMITS_ACTIVE);
    w.in.hb_age_ms = 501;
    w.tick();
    TEST_ASSERT_FALSE(w.out.status_flags & status_flag::LINK_OK);
}

void test_usable_track_and_pilot_lateral_outputs() {
    World w(TargetType::SINGLE_ESP32);
    w.toManual();
    w.in.sp = plannerSp();
    w.tick();
    TEST_ASSERT_TRUE(w.out.usable_track);
    w.in.sp = World::floorSp();
    w.in.sp.throttle = 0.0f;
    w.cmd(CommandId::LAND);
    w.tick();
    TEST_ASSERT_TRUE(w.out.fs_pilot_lateral);
    TEST_ASSERT_LESS_THAN_FLOAT(1.0f, w.out.fs_descend_k);
    w.in.sp = plannerSp();
    w.tick();
    TEST_ASSERT_FALSE(w.out.fs_pilot_lateral);
}

void test_tilt_output() {
    World w(TargetType::SINGLE_ESP32);
    w.in.fb.roll_rad = 0.3f;
    w.in.fb.pitch_rad = 0.4f;
    w.tick();
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, std::acos(std::cos(0.3f) * std::cos(0.4f)), w.out.tilt_rad);
    w.in.fb.attitude_valid = false;
    w.tick();
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, w.out.tilt_rad);
}

void test_unknown_and_service_ids_unsupported_here() {
    World w(TargetType::SPLIT_FC);
    w.toDisarmed();
    TEST_ASSERT_EQUAL(CommandResult::ERR_UNSUPPORTED, w.cmd(CommandId::SET_PARAM, 1).result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_UNSUPPORTED, w.cmd(static_cast<CommandId>(0x3F)).result);
}

void test_disarm_and_land_no_effect_states() {
    World w(TargetType::SPLIT_FC);
    w.toDisarmed();
    TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::DISARM).result);
    TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::LAND).result);
    TEST_ASSERT_EQUAL(FlightState::DISARMED_SAFE, w.fsm.state());
    w.cmd(CommandId::ESTOP);
    TEST_ASSERT_EQUAL(CommandResult::OK, w.cmd(CommandId::DISARM).result);
    TEST_ASSERT_EQUAL(CommandResult::ERR_STATE, w.cmd(CommandId::LAND).result);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_t1_boot_ok_starts_boot_calibration);
    RUN_TEST(test_t2_init_failed_and_boot_timeout);
    RUN_TEST(test_t2_wins_over_t1_in_the_same_tick);
    RUN_TEST(test_t3_calibration_pass_and_boot_wait_events);
    RUN_TEST(test_t3_ignores_pass_of_another_kind);
    RUN_TEST(test_t3b_commanded_calibration_timeout);
    RUN_TEST(test_t4_calibrate_command_rules);
    RUN_TEST(test_t5_arm_with_token_and_prearm);
    RUN_TEST(test_prearm_mask_bit_by_bit_split);
    RUN_TEST(test_prearm_single_gyro_and_emergency_bits);
    RUN_TEST(test_t6_each_reason);
    RUN_TEST(test_t7_takeoff_gate_200ms_and_split_needs_armed_report);
    RUN_TEST(test_t7_gate_must_be_continuous_and_from_pilot);
    RUN_TEST(test_t8_landed_stick);
    RUN_TEST(test_t9_disarm_only_at_floor);
    RUN_TEST(test_t10_engage_conditions_bit_by_bit);
    RUN_TEST(test_t10_engage_and_set_mode_rules);
    RUN_TEST(test_t11_each_reason);
    RUN_TEST(test_t12_link_loss_to_hold_then_t15_descend);
    RUN_TEST(test_t13_each_reason_from_flight_and_hold);
    RUN_TEST(test_t14_link_recovered_in_hold_only_for_link_loss);
    RUN_TEST(test_t15_and_descend_profile_k);
    RUN_TEST(test_t16_resume_rules);
    RUN_TEST(test_t17_disarm_descend_complete_and_touchdown);
    RUN_TEST(test_t18_each_reason);
    RUN_TEST(test_t18_estop_flag_of_stale_setpoint_is_ignored);
    RUN_TEST(test_t18_tilt_limit_single_150ms);
    RUN_TEST(test_t18_tilt_limit_split_two_frames);
    RUN_TEST(test_t19_from_calibrating_and_disarmed);
    RUN_TEST(test_estop_command_in_each_state);
    RUN_TEST(test_t20_clear_emergency);
    RUN_TEST(test_t21_reboot);
    RUN_TEST(test_one_change_per_tick_and_commands_wait);
    RUN_TEST(test_automatic_order_t13_before_t12);
    RUN_TEST(test_motor_gate_and_status_per_state);
    RUN_TEST(test_status_flags_link_setpoint_and_phys);
    RUN_TEST(test_usable_track_and_pilot_lateral_outputs);
    RUN_TEST(test_tilt_output);
    RUN_TEST(test_unknown_and_service_ids_unsupported_here);
    RUN_TEST(test_disarm_and_land_no_effect_states);
    return UNITY_END();
}
