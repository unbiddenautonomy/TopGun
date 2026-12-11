#include "command_router.h"

namespace tg {

CommandRouter::CommandRouter(ParamStore& params, IServiceCommands& services, TargetType target)
    : params_(params), services_(services), target_(target) {}

bool CommandRouter::isServiceCommand(CommandId id) {
    const uint8_t v = static_cast<uint8_t>(id);
    return v >= 0x08 && v <= 0x0C;
}

RouterResult CommandRouter::handle(const RxCommand& cmd, FlightState state, uint32_t now_ms) {
    RouterResult r{};
    r.ack.id = cmd.id;
    r.ack.cmd_seq = cmd.cmd_seq;
    r.ack.result = CommandResult::OK;
    r.ack.value = 0;
    r.ack.state_after = state;
    const bool boot = state == FlightState::BOOT;
    switch (cmd.id) {
        case CommandId::SET_VIDEO_PROFILE: {
            if (boot) { r.ack.result = CommandResult::ERR_STATE; break; }
            if (cmd.arg0 < 0 || cmd.arg0 > 2 || (cmd.arg1 != 0 && (cmd.arg1 < 5 || cmd.arg1 > 30))) {
                r.ack.result = CommandResult::ERR_ARG;
                break;
            }
            int32_t v = 0;
            r.ack.result = services_.setVideoProfile(static_cast<uint8_t>(cmd.arg0), static_cast<uint8_t>(cmd.arg1), v);
            r.ack.value = v;
            break;
        }
        case CommandId::SD_RECORD: {
            if (boot) { r.ack.result = CommandResult::ERR_STATE; break; }
            if (cmd.arg0 < 0 || cmd.arg0 > 1 || cmd.arg1 != 0) { r.ack.result = CommandResult::ERR_ARG; break; }
            int32_t v = 0;
            r.ack.result = services_.sdRecord(cmd.arg0 == 1, v);
            r.ack.value = v;
            break;
        }
        case CommandId::SET_PARAM: {
            if (boot) { r.ack.result = CommandResult::ERR_STATE; break; }
            int32_t cur = 0;
            if (cmd.arg0 < 0 || cmd.arg0 > 255) {
                r.ack.result = CommandResult::ERR_ARG;
                break;
            }
            const uint8_t id = static_cast<uint8_t>(cmd.arg0);
            if (paramDef(id) != nullptr && !services_.paramSupported(id, cmd.arg1)) {
                r.ack.result = CommandResult::ERR_UNSUPPORTED;
                params_.get(id, cur);
                r.ack.value = cur;
                break;
            }
            r.ack.result = params_.set(id, cmd.arg1, state, cur);
            r.ack.value = cur;
            if (r.ack.result == CommandResult::OK) {
                r.has_event = true;
                r.event.code = event_code::PARAM_CHANGED;
                r.event.severity = 1;
                r.event.arg_count = 3;
                r.event.arg[0] = id;
                r.event.arg[1] = cur;
                r.event.arg[2] = 0;
                r.event.t_ms = now_ms;
            }
            break;
        }
        case CommandId::GET_PARAM: {
            if (boot) { r.ack.result = CommandResult::ERR_STATE; break; }
            int32_t v = 0;
            if (cmd.arg0 < 0 || cmd.arg0 > 255) { r.ack.result = CommandResult::ERR_ARG; break; }
            r.ack.result = params_.get(static_cast<uint8_t>(cmd.arg0), v);
            r.ack.value = v;
            break;
        }
        case CommandId::SAVE_PARAMS: {
            if (state != FlightState::DISARMED_SAFE && state != FlightState::EMERGENCY_DISARMED) {
                r.ack.result = CommandResult::ERR_STATE;
                break;
            }
            if (cmd.arg0 != 0 || cmd.arg1 != 0) { r.ack.result = CommandResult::ERR_ARG; break; }
            const CommandResult s = services_.requestSaveParams();
            if (s == CommandResult::OK) {
                r.deferred = true;
            } else {
                r.ack.result = s;
            }
            break;
        }
        default:
            r.ack.result = CommandResult::ERR_UNSUPPORTED;
            break;
    }
    (void)target_;
    return r;
}

void CommandDeduper::reset() {
    for (auto& s : slots_) s = Slot{};
    next_ = 0;
}

CommandDeduper::Hit CommandDeduper::lookup(uint16_t cmd_seq, CommandAck& ack_out) const {
    for (const auto& s : slots_) {
        if (s.used && s.ack.cmd_seq == cmd_seq) {
            if (s.pending) return Hit::PENDING;
            ack_out = s.ack;
            return Hit::DONE;
        }
    }
    return Hit::MISS;
}

void CommandDeduper::storePending(uint16_t cmd_seq, CommandId id) {
    Slot& s = slots_[next_];
    s = Slot{};
    s.used = true;
    s.pending = true;
    s.ack.cmd_seq = cmd_seq;
    s.ack.id = id;
    next_ = static_cast<uint8_t>((next_ + 1) & 3);
}

void CommandDeduper::store(const CommandAck& ack) {
    for (auto& s : slots_) {
        if (s.used && s.pending && s.ack.cmd_seq == ack.cmd_seq) {
            s.ack = ack;
            s.pending = false;
            return;
        }
    }
    Slot& s = slots_[next_];
    s.used = true;
    s.pending = false;
    s.ack = ack;
    next_ = static_cast<uint8_t>((next_ + 1) & 3);
}

}  // namespace tg
