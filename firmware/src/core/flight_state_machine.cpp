#include "flight_state_machine.h"
#include <cmath>

namespace tg {

namespace {

constexpr uint32_t kOff = UINT32_MAX;
constexpr float kThrEps = 0.00005f;   // half of one wire step (0.0001)

inline void runTimer(uint32_t& since, bool cond, uint32_t now) {
    if (cond) {
        if (since == kOff) since = now;
    } else {
        since = kOff;
    }
}

inline bool held(uint32_t since, uint32_t now, uint32_t ms) {
    return since != kOff && static_cast<uint32_t>(now - since) >= ms;
}

inline uint8_t u8(FlightState s) { return static_cast<uint8_t>(s); }

inline bool isFlying(FlightState s) {
    return s == FlightState::MANUAL_FLIGHT || s == FlightState::ASSISTED_TRACKING ||
           s == FlightState::FAILSAFE_HOLD_OR_DESCEND;
}

constexpr uint8_t kSevInfo = 1, kSevWarning = 2, kSevError = 3;

}  // namespace

bool spIsPilotSource(const RxSetpoint& sp) {
    switch (sp.source) {
        case SetpointSource::TOUCH:
        case SetpointSource::GAMEPAD:
        case SetpointSource::SCRIPT_TEST:
        case SetpointSource::PHYS_RECEIVER:
            return true;
        default:
            return false;
    }
}

bool spThrottleAtFloor(const RxSetpoint& sp) {
    if (!sp.valid) return false;
    if (sp.flags & sp_flag::THR_RELATIVE) return sp.throttle <= -0.9f + kThrEps;
    return sp.throttle <= 0.03f + kThrEps;
}

bool spThrottleAboveGate(const RxSetpoint& sp) {
    if (!sp.valid || !spIsPilotSource(sp)) return false;
    if (sp.flags & sp_flag::THR_RELATIVE) return sp.throttle >= 0.30f - kThrEps;
    return sp.throttle >= 0.10f - kThrEps;
}

bool spUsableTrack(const RxSetpoint& sp) {
    return sp.valid && sp.source == SetpointSource::ASSIST_PLANNER && (sp.flags & sp_flag::TRACK_VALID) &&
           sp.track_age_ms <= T_TRACK_AGE_MAX_MS;
}

float fsDescendK(uint32_t t_ms, float factor, uint32_t hold_ms) {
    const float t = static_cast<float>(t_ms);
    if (t_ms < T_FS_RAMP_IN_MS) return 1.0f - (1.0f - factor) * t / static_cast<float>(T_FS_RAMP_IN_MS);
    if (t_ms < T_FS_RAMP_IN_MS + hold_ms) return factor;
    if (t_ms < T_FS_RAMP_IN_MS + hold_ms + T_FS_RAMP_OUT_MS) {
        const float tr = t - static_cast<float>(T_FS_RAMP_IN_MS + hold_ms);
        return factor - (factor - 0.60f) * tr / static_cast<float>(T_FS_RAMP_OUT_MS);
    }
    return 0.60f;   // T17 stops the motors from here on
}

MotorGate gateForState(FlightState s) {
    switch (s) {
        case FlightState::ARMED_IDLE: return MotorGate::IDLE;
        case FlightState::MANUAL_FLIGHT:
        case FlightState::ASSISTED_TRACKING:
        case FlightState::FAILSAFE_HOLD_OR_DESCEND: return MotorGate::RUN;
        default: return MotorGate::STOP;
    }
}

FlightStateMachine::FlightStateMachine(const FsmConfig& cfg)
    : cfg_(cfg), in_{}, out_{}, state_(FlightState::BOOT), last_reason_(Reason::NONE), fs_phase_(FsPhase::NONE),
      fs_entry_reason_(Reason::NONE), changed_this_tick_(false), calibrated_(false), impact_seen_(false),
      cal_kind_(CalKind::NONE), state_enter_ms_(0), phase_enter_ms_(0), takeoff_ms_(0), cal_event_ms_(0),
      gate_since_ms_(kOff), floor_since_ms_(kOff), track_bad_since_ms_(kOff), tilt_since_ms_(kOff),
      quiet_since_ms_(kOff), fc_silent_since_ms_(kOff), last_attitude_count_(0), tilt_frames_(0), started_(false),
      have_attitude_count_(false), tilt_rad_(0.0f) {}

void FlightStateMachine::setConfig(const FsmConfig& cfg) { cfg_ = cfg; }

FlightState FlightStateMachine::state() const { return state_; }

bool FlightStateMachine::acceptsCommand() const { return !changed_this_tick_; }

void FlightStateMachine::pushEvent(uint16_t code, uint8_t severity, uint8_t argc, int32_t a0, int32_t a1, int32_t a2) {
    if (out_.event_count >= 6) return;
    EventRecord& e = out_.events[out_.event_count++];
    e.code = code; e.severity = severity; e.arg_count = argc;
    e.arg[0] = a0; e.arg[1] = a1; e.arg[2] = a2;
    e.t_ms = in_.now_ms;
}

bool FlightStateMachine::spFresh() const { return in_.sp.valid && in_.sp_age_ms <= T_SP_HOLD_MS; }

uint16_t FlightStateMachine::faultFlags() const {
    return static_cast<uint16_t>(in_.fb.fault_bits | in_.system_fault_bits);
}

bool FlightStateMachine::hardFault(Reason& why) const {
    const uint16_t f = faultFlags();
    if (f & fault::IMU_FAULT) { why = Reason::IMU_FAULT; return true; }
    if (in_.fb.ctrl_wdt_tripped) { why = Reason::CTRL_WDT; return true; }
    if (f & fault::MOTOR_OUT_FAULT) { why = Reason::MOTOR_OUT_FAULT; return true; }
    return false;
}

bool FlightStateMachine::fcSilent() const {
    // fb.healthy turns false once telemetry is older than 300 ms, so 700 ms more of that is 1000 ms of silence.
    return cfg_.target == TargetType::SPLIT_FC &&
           held(fc_silent_since_ms_, in_.now_ms, T_FC_LINK_LOSS_MS - T_FC_TELEM_STALE_MS);
}

void FlightStateMachine::enter(FlightState next, Reason why) {
    const FlightState prev = state_;
    pushEvent(event_code::STATE_CHANGE, kSevInfo, 3, u8(prev), u8(next), static_cast<int32_t>(why));
    if (prev == FlightState::CALIBRATING && why != Reason::CAL_DONE) out_.cal_cancel = true;
    state_ = next;
    last_reason_ = why;
    changed_this_tick_ = true;
    state_enter_ms_ = in_.now_ms;
    gate_since_ms_ = floor_since_ms_ = track_bad_since_ms_ = quiet_since_ms_ = kOff;
    impact_seen_ = false;
    if (next != FlightState::FAILSAFE_HOLD_OR_DESCEND) {
        fs_phase_ = FsPhase::NONE;
        fs_entry_reason_ = Reason::NONE;
    }
    switch (next) {
        case FlightState::DISARMED_SAFE: out_.entered_disarmed = true; break;
        case FlightState::EMERGENCY_DISARMED: out_.entered_emergency = true; break;
        case FlightState::CALIBRATING:
            out_.cal_start = true;
            out_.cal_kind = cal_kind_;
            cal_event_ms_ = in_.now_ms;
            break;
        default: break;
    }
}

void FlightStateMachine::enterPhase(FsPhase phase, Reason why) {
    if (state_ != FlightState::FAILSAFE_HOLD_OR_DESCEND) {
        fs_entry_reason_ = why;
        fs_phase_ = phase;
        phase_enter_ms_ = in_.now_ms;
        enter(FlightState::FAILSAFE_HOLD_OR_DESCEND, why);
        return;
    }
    // Hold to descend inside state 6. Counted as a change, so the rest of the tick waits.
    pushEvent(event_code::STATE_CHANGE, kSevInfo, 3, u8(state_), u8(state_), static_cast<int32_t>(why));
    fs_phase_ = phase;
    phase_enter_ms_ = in_.now_ms;
    last_reason_ = why;
    changed_this_tick_ = true;
    impact_seen_ = false;
    quiet_since_ms_ = kOff;
}

void FlightStateMachine::beginTick(const FsmInputs& in) {
    in_ = in;
    out_ = FsmOutputs{};
    out_.cal_kind = CalKind::NONE;
    changed_this_tick_ = false;
    const uint32_t now = in_.now_ms;
    if (!started_) {
        started_ = true;
        state_enter_ms_ = now;
    }

    // Tilt of 3.3.2 and the T18 tilt timers.
    const VehicleFeedback& fb = in_.fb;
    tilt_rad_ = 0.0f;
    if (fb.attitude_valid) {
        float c = std::cos(fb.roll_rad) * std::cos(fb.pitch_rad);
        if (c > 1.0f) c = 1.0f;
        if (c < -1.0f) c = -1.0f;
        tilt_rad_ = std::acos(c);
    }
    const bool over = fb.attitude_valid && tilt_rad_ > kTiltLimitRad;
    if (cfg_.target == TargetType::SINGLE_ESP32) {
        runTimer(tilt_since_ms_, over, now);
    } else {
        const bool new_frame = !have_attitude_count_ || fb.attitude_sample_count != last_attitude_count_;
        if (new_frame && fb.attitude_valid) {
            have_attitude_count_ = true;
            last_attitude_count_ = fb.attitude_sample_count;
            if (over) {
                if (tilt_frames_ < 255) ++tilt_frames_;
            } else {
                tilt_frames_ = 0;
            }
        }
        if (!fb.attitude_valid) tilt_frames_ = 0;
    }
    const bool tilt_limit = cfg_.target == TargetType::SINGLE_ESP32 ? held(tilt_since_ms_, now, T_TILT_LIMIT_MS)
                                                                    : tilt_frames_ >= 2;

    // Continuous-condition timers for the automatic transitions.
    runTimer(gate_since_ms_, spThrottleAboveGate(in_.sp), now);
    runTimer(floor_since_ms_, spThrottleAtFloor(in_.sp), now);
    runTimer(track_bad_since_ms_, !spUsableTrack(in_.sp), now);
    runTimer(fc_silent_since_ms_, cfg_.target == TargetType::SPLIT_FC && !fb.healthy, now);

    // T18 and T19.
    const bool estop = in_.estop_latched || (spFresh() && (in_.sp.flags & sp_flag::ESTOP));
    Reason hf = Reason::NONE;
    const bool hard = hardFault(hf);
    switch (state_) {
        case FlightState::ARMED_IDLE:
        case FlightState::MANUAL_FLIGHT:
        case FlightState::ASSISTED_TRACKING:
        case FlightState::FAILSAFE_HOLD_OR_DESCEND:
            if (estop) enter(FlightState::EMERGENCY_DISARMED, Reason::CMD_ESTOP);
            else if (hard) enter(FlightState::EMERGENCY_DISARMED, hf);
            else if (in_.batt.crit) enter(FlightState::EMERGENCY_DISARMED, Reason::VBAT_CRITICAL);
            else if (tilt_limit) enter(FlightState::EMERGENCY_DISARMED, Reason::TILT_LIMIT);
            break;
        case FlightState::CALIBRATING:
        case FlightState::DISARMED_SAFE:
            if (estop) enter(FlightState::EMERGENCY_DISARMED, Reason::CMD_ESTOP);
            else if (hard) enter(FlightState::EMERGENCY_DISARMED, hf);
            break;
        default: break;
    }
}

CommandAck FlightStateMachine::ack(const RxCommand& cmd, CommandResult r, int32_t value) {
    CommandAck a{};
    a.id = cmd.id;
    a.result = r;
    a.cmd_seq = cmd.cmd_seq;
    a.value = value;
    a.state_after = state_;
    a.prearm_fail_mask = evalPrearm();
    return a;
}

CommandAck FlightStateMachine::onCommand(const RxCommand& cmd) {
    const FlightState s = state_;
    switch (cmd.id) {
        case CommandId::ARM: {
            if (s != FlightState::DISARMED_SAFE) return ack(cmd, CommandResult::ERR_STATE, 0);
            if (static_cast<uint32_t>(cmd.arg0) != kArmToken) return ack(cmd, CommandResult::ERR_TOKEN, 0);
            const uint16_t mask = evalPrearm();
            if (mask != 0) {
                pushEvent(event_code::PREARM_FAIL, kSevWarning, 1, mask, 0, 0);
                return ack(cmd, CommandResult::ERR_PREARM, mask);
            }
            enter(FlightState::ARMED_IDLE, Reason::CMD_ARM);
            return ack(cmd, CommandResult::OK, 0);
        }
        case CommandId::DISARM:
            switch (s) {
                case FlightState::ARMED_IDLE:
                case FlightState::FAILSAFE_HOLD_OR_DESCEND:
                    enter(FlightState::DISARMED_SAFE, Reason::CMD_DISARM);
                    return ack(cmd, CommandResult::OK, 0);
                case FlightState::MANUAL_FLIGHT:
                case FlightState::ASSISTED_TRACKING:
                    if (!spThrottleAtFloor(in_.sp)) return ack(cmd, CommandResult::ERR_STATE, 1);
                    enter(FlightState::DISARMED_SAFE, Reason::CMD_DISARM);
                    return ack(cmd, CommandResult::OK, 0);
                default:
                    return ack(cmd, CommandResult::OK, 0);   // states 0, 1, 2, 7: no effect
            }
        case CommandId::ESTOP:
            // Accepted in every state except 0. Already latched in state 7.
            if (s == FlightState::BOOT) return ack(cmd, CommandResult::ERR_STATE, 0);
            if (s != FlightState::EMERGENCY_DISARMED) enter(FlightState::EMERGENCY_DISARMED, Reason::CMD_ESTOP);
            return ack(cmd, CommandResult::OK, 0);
        case CommandId::SET_MODE: {
            if (cmd.arg0 < 0 || cmd.arg0 > 1) return ack(cmd, CommandResult::ERR_ARG, 0);
            if (cmd.arg0 == 0) {
                if (s == FlightState::MANUAL_FLIGHT) return ack(cmd, CommandResult::OK, 0);
                if (s == FlightState::ASSISTED_TRACKING) {
                    enter(FlightState::MANUAL_FLIGHT, Reason::CMD_MODE_MANUAL);
                    return ack(cmd, CommandResult::OK, 0);
                }
                return ack(cmd, CommandResult::ERR_STATE, set_mode_fail::WRONG_STATE);
            }
            if (s == FlightState::ASSISTED_TRACKING) return ack(cmd, CommandResult::OK, 0);
            if (s != FlightState::MANUAL_FLIGHT) return ack(cmd, CommandResult::ERR_STATE, set_mode_fail::WRONG_STATE);
            int32_t v = 0;
            const uint32_t ft = in_.now_ms - takeoff_ms_;
            if (!in_.hover_valid) v |= set_mode_fail::HOVER_NOT_VALID;
            if (ft < T_ASSIST_MIN_AIRBORNE_MS) v |= set_mode_fail::AIRBORNE_TOO_SHORT;
            if (!in_.sp.valid || in_.sp.source != SetpointSource::ASSIST_PLANNER) {
                v |= set_mode_fail::NO_ASSIST_SETPOINT;
            } else if (!spUsableTrack(in_.sp) || !(in_.sp.flags & sp_flag::THR_RELATIVE)) {
                v |= set_mode_fail::TRACK_INVALID;
            }
            if (in_.sp.loss_permille > kAssistMaxLossPermille) v |= set_mode_fail::LINK_LOSSY;
            if (in_.degrade_level > 1) v |= set_mode_fail::DEGRADED;
            if (in_.batt.land) v |= set_mode_fail::BATTERY;
            if (v != 0) return ack(cmd, CommandResult::ERR_STATE, v);
            enter(FlightState::ASSISTED_TRACKING, Reason::CMD_MODE_ASSIST);
            return ack(cmd, CommandResult::OK, 0);
        }
        case CommandId::LAND:
            switch (s) {
                case FlightState::DISARMED_SAFE: return ack(cmd, CommandResult::OK, 0);
                case FlightState::ARMED_IDLE:
                    enter(FlightState::DISARMED_SAFE, Reason::CMD_DISARM);
                    return ack(cmd, CommandResult::OK, 0);
                case FlightState::MANUAL_FLIGHT:
                case FlightState::ASSISTED_TRACKING:
                    enterPhase(FsPhase::DESCEND, Reason::CMD_LAND);
                    return ack(cmd, CommandResult::OK, 0);
                case FlightState::FAILSAFE_HOLD_OR_DESCEND:
                    if (fs_phase_ == FsPhase::HOLD) enterPhase(FsPhase::DESCEND, Reason::CMD_LAND);
                    return ack(cmd, CommandResult::OK, 0);
                default: return ack(cmd, CommandResult::ERR_STATE, 0);
            }
        case CommandId::RESUME: {
            // 3.3.3 is authoritative: T16 leaves from the descend phase only. The hold phase recovers by T14.
            if (s != FlightState::FAILSAFE_HOLD_OR_DESCEND || fs_phase_ != FsPhase::DESCEND) {
                return ack(cmd, CommandResult::ERR_STATE, resume_fail::WRONG_STATE);
            }
            int32_t v = 0;
            if (fs_entry_reason_ != Reason::LINK_LOSS && fs_entry_reason_ != Reason::CMD_LAND) {
                v |= resume_fail::REASON_NOT_RESUMABLE;
            }
            if (in_.batt.land) v |= resume_fail::BATTERY;
            if (in_.degrade_level >= 4) v |= resume_fail::RESOURCE;
            if (!(spFresh() && spIsPilotSource(in_.sp))) v |= resume_fail::NO_FRESH_SETPOINT;
            if (v != 0) return ack(cmd, CommandResult::ERR_STATE, v);
            enter(FlightState::MANUAL_FLIGHT, Reason::CMD_RESUME);
            return ack(cmd, CommandResult::OK, 0);
        }
        case CommandId::CALIBRATE: {
            if (cmd.arg0 != 1 && cmd.arg0 != 2) return ack(cmd, CommandResult::ERR_ARG, 0);
            if (cmd.arg0 == 2 && cfg_.target == TargetType::SPLIT_FC) return ack(cmd, CommandResult::ERR_UNSUPPORTED, 0);
            if (s != FlightState::DISARMED_SAFE) return ack(cmd, CommandResult::ERR_STATE, 0);
            cal_kind_ = cmd.arg0 == 1 ? CalKind::GYRO : CalKind::ACCEL_LEVEL;
            enter(FlightState::CALIBRATING, Reason::CMD_CALIBRATE);
            return ack(cmd, CommandResult::OK, 0);
        }
        case CommandId::CLEAR_EMERGENCY: {
            if (s != FlightState::EMERGENCY_DISARMED) {
                return ack(cmd, CommandResult::ERR_STATE, clear_emergency_fail::WRONG_STATE);
            }
            int32_t v = 0;
            if (static_cast<uint32_t>(in_.now_ms - state_enter_ms_) < T_EMERGENCY_MIN_MS) v |= clear_emergency_fail::TOO_SOON;
            Reason hf;
            if (hardFault(hf)) v |= clear_emergency_fail::FAULT_ACTIVE;
            if (v != 0) return ack(cmd, CommandResult::ERR_STATE, v);
            out_.clear_estop_latch = true;
            if (calibrated_) {
                enter(FlightState::DISARMED_SAFE, Reason::CMD_CLEAR_EMERGENCY);
            } else {
                cal_kind_ = CalKind::BOOT;
                enter(FlightState::CALIBRATING, Reason::CMD_CLEAR_EMERGENCY);
            }
            return ack(cmd, CommandResult::OK, 0);
        }
        case CommandId::REBOOT:
            if (s != FlightState::CALIBRATING && s != FlightState::DISARMED_SAFE && s != FlightState::EMERGENCY_DISARMED) {
                return ack(cmd, CommandResult::ERR_STATE, 0);
            }
            if (static_cast<uint32_t>(cmd.arg0) != kRebootToken) return ack(cmd, CommandResult::ERR_TOKEN, 0);
            out_.request_reboot = true;
            return ack(cmd, CommandResult::OK, 0);
        default:
            return ack(cmd, CommandResult::ERR_UNSUPPORTED, 0);   // service commands belong to CommandRouter
    }
}

void FlightStateMachine::runAutomatic() {
    const uint32_t now = in_.now_ms;
    const uint32_t in_state = now - state_enter_ms_;
    const VehicleFeedback& fb = in_.fb;
    const bool split = cfg_.target == TargetType::SPLIT_FC;
    const bool sp_lost = in_.sp_age_ms > T_LINK_LOSS_MS;

    switch (state_) {
        case FlightState::MANUAL_FLIGHT:
        case FlightState::ASSISTED_TRACKING: {
            // T13
            if (in_.batt.land) { enterPhase(FsPhase::DESCEND, Reason::LOW_BATT_LAND); return; }
            if (in_.degrade_level >= 4) { enterPhase(FsPhase::DESCEND, Reason::RESOURCE_CRITICAL); return; }
            if (fcSilent()) { enterPhase(FsPhase::DESCEND, Reason::FC_LINK_FAULT); return; }
            // T12
            if (sp_lost) { enterPhase(FsPhase::HOLD, Reason::LINK_LOSS); return; }
            if (state_ == FlightState::ASSISTED_TRACKING) {
                // T11
                if (spFresh() && in_.sp.source != SetpointSource::ASSIST_PLANNER) {
                    enter(FlightState::MANUAL_FLIGHT, Reason::PILOT_OVERRIDE); return;
                }
                if (held(track_bad_since_ms_, now, T_TRACK_STALE_MS)) {
                    enter(FlightState::MANUAL_FLIGHT, Reason::TRACK_LOST); return;
                }
                if (in_.sp.loss_permille > kAssistDropLossPermille || in_.degrade_level >= 2) {
                    enter(FlightState::MANUAL_FLIGHT, Reason::LINK_DEGRADED); return;
                }
            } else {
                // T8
                if (held(floor_since_ms_, now, T_LANDED_STICK_MS)) {
                    enter(FlightState::ARMED_IDLE, Reason::LANDED_STICK); return;
                }
            }
            return;
        }
        case FlightState::FAILSAFE_HOLD_OR_DESCEND: {
            const uint32_t in_phase = now - phase_enter_ms_;
            if (fs_phase_ == FsPhase::HOLD) {
                // T13
                if (in_.batt.land) { fs_entry_reason_ = Reason::LOW_BATT_LAND; enterPhase(FsPhase::DESCEND, Reason::LOW_BATT_LAND); return; }
                if (in_.degrade_level >= 4) { fs_entry_reason_ = Reason::RESOURCE_CRITICAL; enterPhase(FsPhase::DESCEND, Reason::RESOURCE_CRITICAL); return; }
                if (fcSilent()) { fs_entry_reason_ = Reason::FC_LINK_FAULT; enterPhase(FsPhase::DESCEND, Reason::FC_LINK_FAULT); return; }
            } else {
                // A new BATT_LAND, degrade level 4, or FC_LINK_FAULT replaces the entry reason, so RESUME is then refused.
                if (in_.batt.land) fs_entry_reason_ = Reason::LOW_BATT_LAND;
                else if (in_.degrade_level >= 4) fs_entry_reason_ = Reason::RESOURCE_CRITICAL;
                else if (fcSilent()) fs_entry_reason_ = Reason::FC_LINK_FAULT;
            }
            // T17
            if (fs_phase_ == FsPhase::DESCEND) {
                if (!split && in_phase >= T_FS_RAMP_IN_MS) {
                    if (fb.inertial_valid && fb.accel_peak_g >= kTouchdownAccelG) {
                        impact_seen_ = true;
                        quiet_since_ms_ = kOff;
                    } else if (impact_seen_) {
                        runTimer(quiet_since_ms_, fb.gyro_peak_rad_s < kTouchdownGyroRadS, now);
                    }
                    if (impact_seen_ && held(quiet_since_ms_, now, T_TOUCHDOWN_QUIET_MS)) {
                        enter(FlightState::DISARMED_SAFE, Reason::TOUCHDOWN); return;
                    }
                }
                if (in_phase >= T_FS_RAMP_IN_MS + cfg_.fs_descend_hold_ms + T_FS_RAMP_OUT_MS) {
                    enter(FlightState::DISARMED_SAFE, Reason::DESCEND_COMPLETE); return;
                }
            } else {
                // T14
                if (fs_entry_reason_ == Reason::LINK_LOSS && spFresh() && spIsPilotSource(in_.sp) &&
                    in_.sp.fresh_pilot_200ms >= kFsFreshPilotCount) {
                    enter(FlightState::MANUAL_FLIGHT, Reason::LINK_RECOVERED); return;
                }
                // T15
                if (in_phase >= T_FS_HOLD_MS) { enterPhase(FsPhase::DESCEND, last_reason_); return; }
            }
            return;
        }
        case FlightState::ARMED_IDLE: {
            // T7
            if (held(gate_since_ms_, now, T_TAKEOFF_GATE_MS) && (!split || fb.fc_armed)) {
                takeoff_ms_ = now;
                out_.took_off = true;
                enter(FlightState::MANUAL_FLIGHT, Reason::TAKEOFF_THROTTLE);
                return;
            }
            // T6
            if (sp_lost) { enter(FlightState::DISARMED_SAFE, Reason::LINK_LOSS); return; }
            if (in_.batt.land) { enter(FlightState::DISARMED_SAFE, Reason::LOW_BATT_LAND); return; }
            if (in_.degrade_level >= 4) { enter(FlightState::DISARMED_SAFE, Reason::RESOURCE_CRITICAL); return; }
            if (split && !fb.fc_armed && in_state >= T_FC_ARM_CONFIRM_MS) {
                // I-22: arg1 and arg2 carry the flight controller's own reasons, when it answered MSP_STATUS_EX.
                pushEvent(event_code::FC_ARM_REFUSED, kSevError, 3, fb.fc_mode_code,
                          static_cast<int32_t>(fb.fc_arming_flags), fb.fc_arming_flag_count);
                enter(FlightState::DISARMED_SAFE, Reason::FC_ARM_REFUSED);
                return;
            }
            if (fcSilent()) { enter(FlightState::DISARMED_SAFE, Reason::FC_LINK_FAULT); return; }
            if (in_state >= T_ARMED_IDLE_TIMEOUT_MS) { enter(FlightState::DISARMED_SAFE, Reason::IDLE_TIMEOUT); return; }
            return;
        }
        case FlightState::CALIBRATING: {
            // T3
            if (fb.cal_kind == cal_kind_ && fb.cal_status == CalStatus::PASS) {
                calibrated_ = true;
                pushEvent(event_code::CAL_RESULT, kSevInfo, 3, 1, static_cast<int32_t>(cal_kind_), 0);
                enter(FlightState::DISARMED_SAFE, Reason::CAL_DONE);
                return;
            }
            if (cal_kind_ == CalKind::BOOT) {
                // No timeout at boot. A fail result every 2000 ms while it waits.
                if (static_cast<uint32_t>(now - cal_event_ms_) >= kCalEventPeriodMs) {
                    cal_event_ms_ = now;
                    pushEvent(event_code::CAL_RESULT, kSevWarning, 3, 0, static_cast<int32_t>(CalKind::BOOT),
                              fb.cal_fail_detail);
                }
            } else if (in_state >= T_CAL_CMD_TIMEOUT_MS) {
                // T3b. The previous calibration is kept.
                pushEvent(event_code::CAL_RESULT, kSevWarning, 3, 0, static_cast<int32_t>(cal_kind_), fb.cal_fail_detail);
                enter(FlightState::DISARMED_SAFE, Reason::CAL_TIMEOUT);
                return;
            }
            return;
        }
        case FlightState::BOOT: {
            // T2 before T1
            if (in_.init_failed || in_state >= T_BOOT_MAX_MS) {
                enter(FlightState::EMERGENCY_DISARMED, Reason::INIT_FAULT); return;
            }
            if (in_.init_ok) {
                cal_kind_ = CalKind::BOOT;
                enter(FlightState::CALIBRATING, Reason::BOOT_OK);
                return;
            }
            return;
        }
        default:
            return;
    }
}

FsmOutputs FlightStateMachine::endTick() {
    if (!changed_this_tick_) runAutomatic();

    const uint32_t now = in_.now_ms;
    out_.state = state_;
    out_.last_reason = last_reason_;
    out_.fs_phase = state_ == FlightState::FAILSAFE_HOLD_OR_DESCEND ? fs_phase_ : FsPhase::NONE;
    out_.gate = gateForState(state_);
    out_.fault_flags = faultFlags();
    out_.prearm_fail_mask = evalPrearm();
    out_.status_flags = evalStatusFlags();
    out_.usable_track = spUsableTrack(in_.sp);
    out_.fs_descend_k = 1.0f;
    out_.fs_pilot_lateral = false;
    if (out_.fs_phase == FsPhase::DESCEND) {
        out_.fs_descend_k = fsDescendK(now - phase_enter_ms_, cfg_.fs_descend_factor, cfg_.fs_descend_hold_ms);
        out_.fs_pilot_lateral = spFresh() && spIsPilotSource(in_.sp);
    }
    out_.flight_time_ms = isFlying(state_) ? now - takeoff_ms_ : 0;
    out_.tilt_rad = tilt_rad_;
    return out_;
}

uint16_t FlightStateMachine::evalPrearm() const {
    uint16_t m = 0;
    const VehicleFeedback& fb = in_.fb;
    if (!in_.session_bound || in_.hb_age_ms > T_HB_FRESH_MS) m |= prearm::LINK_NOT_FRESH;
    if (!(spFresh() && spThrottleAtFloor(in_.sp))) m |= prearm::THROTTLE_NOT_LOW;
    if (!calibrated_) m |= prearm::NOT_CALIBRATED;
    if (tilt_rad_ > kPrearmTiltRad) m |= prearm::TILT_TOO_HIGH;
    if (in_.batt.below_arm_min) m |= prearm::VBAT_TOO_LOW;
    if (faultFlags() & fault::PREARM_MASK) m |= prearm::FAULT_ACTIVE;
    if (in_.bench_mode) m |= prearm::BENCH_MODE;
    if (cfg_.target == TargetType::SPLIT_FC) {
        if (!(fb.healthy && fb.fc_mode_code == kFcModeAngle && !fb.fc_armed)) m |= prearm::FC_NOT_READY;
    } else {
        if (fb.gyro_peak_rad_s > kPrearmGyroRadS) m |= prearm::GYRO_MOVING;
    }
    if (!(in_.app_flags & app_flag::APP_FOREGROUND)) m |= prearm::APP_NOT_FOREGROUND;
    if (in_.degrade_level >= 3) m |= prearm::DEGRADED;
    if (state_ == FlightState::EMERGENCY_DISARMED) m |= prearm::EMERGENCY_LATCHED;
    if (in_.flash_busy) m |= prearm::FLASH_BUSY;
    return m;
}

uint16_t FlightStateMachine::evalStatusFlags() const {
    uint16_t f = 0;
    if (in_.session_bound && in_.hb_age_ms <= T_LINK_OK_MS) f |= status_flag::LINK_OK;
    if (in_.fb.healthy) f |= status_flag::VEHICLE_HEALTHY;
    if (calibrated_) f |= status_flag::CALIBRATED;
    if (gateForState(state_) != MotorGate::STOP) f |= status_flag::MOTORS_LIVE;
    if (isFlying(state_)) f |= status_flag::AIRBORNE;
    if (in_.hover_valid) f |= status_flag::HOVER_VALID;
    if (in_.batt.warn) f |= status_flag::BATT_WARN;
    if (in_.batt.land) f |= status_flag::BATT_LAND;
    if (state_ == FlightState::FAILSAFE_HOLD_OR_DESCEND) {
        if (fs_phase_ == FsPhase::HOLD) f |= status_flag::FS_PHASE_HOLD;
        if (fs_phase_ == FsPhase::DESCEND) f |= status_flag::FS_PHASE_DESCEND;
    }
    if (in_.batt.ceiling_active) f |= status_flag::THR_CEILING_ACTIVE;
    if (!in_.sp.valid || in_.sp_age_ms > T_SP_HOLD_MS) f |= status_flag::SETPOINT_STALE;
    if (in_.phys_active) f |= status_flag::PHYS_CTRL_ACTIVE;
    if (faultFlags() != 0) f |= status_flag::FAULT_LATCHED;
    if (in_.bench_mode) f |= status_flag::BENCH_MODE;
    return f;
}

}  // namespace tg
