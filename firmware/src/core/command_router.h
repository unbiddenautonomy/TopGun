#pragma once
#include "tg_types.h"
#include "param_store.h"

namespace tg {

class IServiceCommands {                      // implemented by Orchestrator. Called only from tg_state. No call blocks.
public:
    virtual ~IServiceCommands() = default;
    virtual CommandResult setVideoProfile(uint8_t profile, uint8_t fps_cap, int32_t& value_out) = 0;   // value_out: profile now active
    virtual CommandResult sdRecord(bool start, int32_t& value_out) = 0;                                 // value_out: SdState
    virtual CommandResult requestSaveParams() = 0;                                                      // OK: started. ERR_BUSY: one is running.
    // A value the parameter table allows but this hardware cannot honour: SET_PARAM answers ERR_UNSUPPORTED and keeps
    // the current value. CAM_ZOOM 2 on a camera without a 2x window (I-25).
    virtual bool paramSupported(uint8_t id, int32_t value) const { (void)id; (void)value; return true; }
};

struct RouterResult {
    bool       deferred;                      // SAVE_PARAMS started. The ack follows when the commit ends.
    CommandAck ack;                           // valid when deferred is false. The caller fills state_after and prearm_fail_mask.
    bool       has_event; EventRecord event;  // PARAM_CHANGED(id, value, 0) after a successful SET_PARAM
};

class CommandRouter {
public:
    CommandRouter(ParamStore& params, IServiceCommands& services, TargetType target);
    static bool  isServiceCommand(CommandId id);                     // 0x08 to 0x0C
    RouterResult handle(const RxCommand& cmd, FlightState state, uint32_t now_ms);
private:
    ParamStore& params_; IServiceCommands& services_; TargetType target_;
};

class CommandDeduper {                        // the last 4 (cmd_seq, ack) pairs of 3.1.5
public:
    enum class Hit : uint8_t { MISS = 0, DONE = 1, PENDING = 2 };
    CommandDeduper() { reset(); }
    void reset();                                                     // on every new session_id
    Hit  lookup(uint16_t cmd_seq, CommandAck& ack_out) const;
    void storePending(uint16_t cmd_seq, CommandId id);                // a deferred ack
    void store(const CommandAck& ack);                                // completes the pending entry with the same cmd_seq, else replaces the oldest
private:
    struct Slot { bool used; bool pending; CommandAck ack; };
    Slot slots_[4]; uint8_t next_;
};

}  // namespace tg
