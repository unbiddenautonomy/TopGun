#pragma once
#include "tg_types.h"
#include "battery_monitor.h"

namespace tg {

struct FsmConfig {
    TargetType target;
    float    fs_descend_factor;       // FS_DESCEND_FACTOR / 10000
    uint32_t fs_descend_hold_ms;      // FS_DESCEND_HOLD_MS
};

struct FsmInputs {
    uint32_t now_ms;
    bool     init_ok;                 // guard of T1
    bool     init_failed;             // guard of T2
    bool     session_bound;
    uint16_t hb_age_ms;               // 0xFFFF: no heartbeat since the bind
    uint16_t app_flags;               // newest heartbeat, 0 when none
    RxSetpoint sp;                    // output of SetpointMux
    uint16_t sp_age_ms;               // 0xFFFF: none since the bind
    bool     phys_active;             // result of SetpointMux::select()
    bool     estop_latched;           // estop_latch
    VehicleFeedback fb;
    BatteryState batt;
    uint8_t  degrade_level;           // 0..4
    bool     hover_valid;
    bool     bench_mode;
    bool     flash_busy;
    uint16_t system_fault_bits;       // fault bits owned outside the vehicle layer: bits 2 to 8 and 10
};

struct FsmOutputs {
    FlightState state; Reason last_reason; FsPhase fs_phase; MotorGate gate;
    uint16_t status_flags;            // every bit of 3.1.5 except ASSIST_LIMITS_ACTIVE, which the caller adds from ShaperOutput
    uint16_t prearm_fail_mask;        // evaluated on every tick in every state
    uint16_t fault_flags;             // fb.fault_bits | system_fault_bits
    bool     usable_track;            // 3.3.2
    float    fs_descend_k;            // k(t) of 3.3.5. 1.0 outside the descend phase.
    bool     fs_pilot_lateral;        // descend phase, pilot-source setpoint 150 ms old or less
    uint32_t flight_time_ms;          // since T7. 0 outside states 4, 5, and 6.
    float    tilt_rad;                // 3.3.2. 0 when no attitude is valid.
    bool     took_off;                // T7 in this tick
    bool     entered_disarmed;        // entry to DISARMED_SAFE in this tick
    bool     entered_emergency;       // entry to EMERGENCY_DISARMED in this tick: the caller calls IVehicleOutput::forceStop()
    bool     cal_start; CalKind cal_kind;   // entry to CALIBRATING in this tick
    bool     cal_cancel;              // T3b in this tick (also any other exit from CALIBRATING without a pass)
    bool     request_reboot;          // T21 accepted: the caller restarts 200 ms later
    bool     clear_estop_latch;       // T20 in this tick
    uint8_t  event_count; EventRecord events[6];
};

// Values of 3.3.2 and 3.1.5 used by the guards.
constexpr float    kTiltLimitRad      = 1.396f;    // 80 degrees, T18
constexpr float    kPrearmTiltRad     = 0.4363f;   // 25 degrees, prearm bit 3
constexpr float    kPrearmGyroRadS    = 0.0873f;   // 5 deg/s, prearm bit 8
constexpr float    kTouchdownAccelG   = 2.0f;
constexpr float    kTouchdownGyroRadS = 0.35f;
constexpr uint16_t kAssistMaxLossPermille = 100;   // T10
constexpr uint16_t kAssistDropLossPermille = 200;  // T11
constexpr uint16_t kFsFreshPilotCount = 5;         // T14
constexpr uint32_t kCalEventPeriodMs  = 2000;
constexpr uint8_t  kFcModeAngle       = 2;         // fc_mode_code of "STAB"

// Bits of the COMMAND_ACK value on refusals (3.1.5).
namespace set_mode_fail {
constexpr int32_t HOVER_NOT_VALID = 1 << 0, AIRBORNE_TOO_SHORT = 1 << 1, NO_ASSIST_SETPOINT = 1 << 2, TRACK_INVALID = 1 << 3,
    LINK_LOSSY = 1 << 4, DEGRADED = 1 << 5, BATTERY = 1 << 6, WRONG_STATE = 1 << 7;
}
namespace resume_fail {
constexpr int32_t REASON_NOT_RESUMABLE = 1 << 0, BATTERY = 1 << 1, RESOURCE = 1 << 2, NO_FRESH_SETPOINT = 1 << 3, WRONG_STATE = 1 << 7;
}
namespace clear_emergency_fail {
constexpr int32_t TOO_SOON = 1 << 0, FAULT_ACTIVE = 1 << 1, WRONG_STATE = 1 << 7;
}

// Helpers on a setpoint, shared with tests and the orchestrator.
bool spIsPilotSource(const RxSetpoint& sp);
bool spThrottleAtFloor(const RxSetpoint& sp);
bool spThrottleAboveGate(const RxSetpoint& sp);
bool spUsableTrack(const RxSetpoint& sp);
float fsDescendK(uint32_t t_ms, float factor, uint32_t hold_ms);   // k(t) of 3.3.5
MotorGate gateForState(FlightState s);

class FlightStateMachine {
public:
    explicit FlightStateMachine(const FsmConfig& cfg);
    void        setConfig(const FsmConfig& cfg);          // on a ParamStore generation change
    void        beginTick(const FsmInputs& in);           // latches the inputs, then evaluates T18 and T19
    bool        acceptsCommand() const;                   // false once the state has changed in this tick
    CommandAck  onCommand(const RxCommand& cmd);          // ids 0x01 to 0x07, 0x0D, 0x0E
    FsmOutputs  endTick();                                // automatic transitions in the order of 3.3.3, unless the state already changed
    FlightState state() const;
    FsPhase     fsPhase() const { return fs_phase_; }
    bool        calibrated() const { return calibrated_; }
private:
    FsmConfig cfg_; FsmInputs in_; FsmOutputs out_;
    FlightState state_; Reason last_reason_; FsPhase fs_phase_; Reason fs_entry_reason_;
    bool changed_this_tick_, calibrated_, impact_seen_; CalKind cal_kind_;
    uint32_t state_enter_ms_, phase_enter_ms_, takeoff_ms_, cal_event_ms_;
    uint32_t gate_since_ms_, floor_since_ms_, track_bad_since_ms_, tilt_since_ms_, quiet_since_ms_;   // UINT32_MAX: not running
    uint32_t fc_silent_since_ms_;     // split: telemetry not healthy (older than 300 ms)
    uint32_t last_attitude_count_; uint8_t tilt_frames_;
    bool     started_, have_attitude_count_;
    float    tilt_rad_;
    void     enter(FlightState next, Reason why);         // records EVENT STATE_CHANGE and restarts the timers of the new state
    void     enterPhase(FsPhase phase, Reason why);       // phase change inside state 6, counted as a change
    uint16_t evalPrearm() const;
    uint16_t evalStatusFlags() const;
    void     pushEvent(uint16_t code, uint8_t severity, uint8_t argc, int32_t a0, int32_t a1, int32_t a2);
    bool     spFresh() const;                             // newest fresh setpoint is 150 ms old or less
    bool     hardFault(Reason& why) const;
    bool     fcSilent() const;                            // split: telemetry silent for 1000 ms
    uint16_t faultFlags() const;
    void     runAutomatic();
    CommandAck ack(const RxCommand& cmd, CommandResult r, int32_t value);
};

}  // namespace tg
