#include "session_manager.h"

#include <cstring>

#include "packet_codec.h"
#include "tg_version.h"

namespace tg {

namespace {
constexpr float kDegToRad = 0.017453292519943295f;

int32_t clampI(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : (v > hi ? hi : v); }

bool isEnergising(const CommandMsg& c) {
    switch (static_cast<CommandId>(c.cmd_id)) {
        case CommandId::ARM:
        case CommandId::RESUME:
        case CommandId::CLEAR_EMERGENCY: return true;
        case CommandId::SET_MODE:        return c.arg0 == 1;   // ASSISTED
        default:                         return false;
    }
}
}  // namespace

bool isPilotSource(SetpointSource s) {
    return s == SetpointSource::TOUCH || s == SetpointSource::GAMEPAD || s == SetpointSource::SCRIPT_TEST ||
           s == SetpointSource::PHYS_RECEIVER;
}

bool samePeer(const PeerAddr& a, const PeerAddr& b) { return a.ipv4_be == b.ipv4_be && a.port == b.port; }

bool inSoftApSubnet(const PeerAddr& a) {
    uint8_t b[4];
    std::memcpy(b, &a.ipv4_be, 4);   // network byte order in memory: 192, 168, 4, x
    return b[0] == 192 && b[1] == 168 && b[2] == 4;
}

void setpointFromWire(const SetpointMsg& m, uint16_t seq, uint32_t rx_ms, RxSetpoint& out) {
    out.valid = true;
    out.roll_rad = static_cast<float>(clampI(m.roll_cmd, -3500, 3500)) * 0.01f * kDegToRad;
    out.pitch_rad = static_cast<float>(clampI(m.pitch_cmd, -3500, 3500)) * 0.01f * kDegToRad;
    out.yaw_rate_rad_s = static_cast<float>(clampI(m.yaw_rate_cmd, -2000, 2000)) * 0.1f * kDegToRad;
    if (m.flags & sp_flag::THR_RELATIVE) {
        out.throttle = static_cast<float>(clampI(m.throttle_cmd, -10000, 10000)) / 10000.0f;
    } else {
        out.throttle = static_cast<float>(clampI(m.throttle_cmd, 0, 10000)) / 10000.0f;
    }
    // PHYS_RECEIVER (6) is internal only. Any value the app may not send becomes NONE, which is not a pilot source.
    out.source = (m.source <= static_cast<uint8_t>(SetpointSource::SCRIPT_TEST)) ? static_cast<SetpointSource>(m.source)
                                                                                 : SetpointSource::NONE;
    out.flags = m.flags;
    out.track_age_ms = m.track_age_ms;
    out.track_quality = m.track_quality;
    out.assist_submode = (m.assist_submode <= 4) ? m.assist_submode : 0;
    out.seq = seq;
    out.rx_ms = rx_ms;
    out.loss_permille = 0;
    out.fresh_pilot_200ms = 0;
}

SessionManager::SessionManager(const IClock& clock, TargetType target, uint16_t first_session_id, uint32_t boot_id)
    : clock_(clock), target_(target), boot_id_(boot_id), info_{}, nonce_(0),
      next_session_id_(first_session_id == 0 ? 1 : first_session_id), last_valid_ms_(0), counters_{} {
    clearTrackers();
}

SessionInfo SessionManager::info() const { return info_; }
const RxCounters& SessionManager::counters() const { return counters_; }

uint32_t SessionManager::msSinceLastValid(uint32_t now_ms) const {
    if (!info_.bound) return UINT32_MAX;
    return now_ms - last_valid_ms_;
}

void SessionManager::clearTrackers() {
    for (int i = 0; i < 4; ++i) {
        last_seq_[i] = 0;
        has_seq_[i] = false;
    }
    delay_.reset();
    link_.reset();
}

uint16_t SessionManager::takeNextSessionId() {
    uint16_t id = next_session_id_;
    if (id == 0) id = 1;
    next_session_id_ = static_cast<uint16_t>(id + 1);
    if (next_session_id_ == 0) next_session_id_ = 1;
    return id;
}

void SessionManager::handleHello(const Header& h, const HelloMsg& m, PeerAddr from, FlightState state, uint32_t now_ms,
                                 const HelloAckLimits& limits, RxResult& out) {
    out.kind = RxKind::HELLO;
    out.send_hello_ack = true;
    out.hello_reply_to = from;
    out.video_profile_req = m.video_profile_req > 2 ? 2 : m.video_profile_req;

    HelloAckMsg& a = out.hello_ack;
    a = HelloAckMsg{};
    a.proto_version = kProtoVersion;
    a.target_type = static_cast<uint8_t>(target_);
    a.video_profile = limits.video_profile;
    a.fw_major = TG_FW_MAJOR;
    a.fw_minor = TG_FW_MINOR;
    a.fw_patch = TG_FW_PATCH;
    a.tilt_max_manual = limits.tilt_max_manual;
    a.tilt_max_assist = limits.tilt_max_assist;
    a.yaw_rate_max_manual = limits.yaw_rate_max_manual;
    a.yaw_rate_max_assist = limits.yaw_rate_max_assist;
    a.thr_rel_up = limits.thr_rel_up;
    a.thr_rel_down = limits.thr_rel_down;
    a.session_nonce_echo = m.session_nonce;
    a.capabilities = limits.capabilities;
    a.boot_id = boot_id_;

    if (m.proto_min > kProtoVersion || m.proto_max < kProtoVersion) {
        a.result = hello_result::VERSION;
        return;
    }
    const bool idle_state = state == FlightState::CALIBRATING || state == FlightState::DISARMED_SAFE ||
                            state == FlightState::EMERGENCY_DISARMED;
    if (!info_.bound) {
        info_.session_id = takeNextSessionId();
        out.session_event_kind = 1;
    } else if (m.session_nonce == nonce_) {
        out.session_event_kind = 3;
    } else if (idle_state || (now_ms - last_valid_ms_) >= T_SESSION_IDLE_MS) {
        info_.session_id = takeNextSessionId();
        out.session_event_kind = 2;
    } else {
        a.result = hello_result::BUSY;
        return;
    }
    info_.bound = true;
    info_.control_peer = from;
    info_.video_port = m.video_rx_port;
    info_.generation += 1;
    nonce_ = m.session_nonce;
    clearTrackers();
    delay_.update(now_ms, h.timestamp_ms);   // the estimator restarts from this HELLO
    last_valid_ms_ = now_ms;
    out.session_changed = true;
    a.result = hello_result::OK;
    a.session_id = info_.session_id;
    out.hello_ack_session_id = info_.session_id;
}

void SessionManager::onDatagram(const uint8_t* buf, size_t len, PeerAddr from, FlightState state, bool bench_mode,
                                const HelloAckLimits& limits, RxResult& out) {
    std::memset(&out, 0, sizeof(out));
    out.kind = RxKind::DROPPED;
    const uint32_t now_ms = clock_.nowMs();

    // Steps 1 to 4 in order: a well-formed downlink type is a type error even before its length and CRC are checked.
    if (len >= kMinDatagram && len <= kMaxDatagram && buf[0] == kMagic0 && buf[1] == kMagic1 && buf[2] == kProtoVersion &&
        (buf[3] < 0x01 || buf[3] > 0x04)) {
        ++counters_.drop_type;
        return;
    }

    Header h{};
    const uint8_t* payload = nullptr;
    const Status s = codec::decodeHeader(buf, len, h, payload);
    switch (s) {
        case Status::OK: break;
        case Status::ERR_SHORT: ++counters_.drop_short; return;
        case Status::ERR_FORMAT: ++counters_.drop_magic; return;
        case Status::ERR_UNSUPPORTED:
            if (buf[2] != kProtoVersion) ++counters_.drop_version; else ++counters_.drop_type;
            return;
        case Status::ERR_ARG: ++counters_.drop_len; return;
        case Status::ERR_CRC: ++counters_.drop_crc; return;
        default: ++counters_.drop_short; return;
    }
    const uint8_t type = static_cast<uint8_t>(h.type);
    if (type < 0x01 || type > 0x04) {   // step 4: the drone accepts only app-to-drone types
        ++counters_.drop_type;
        return;
    }

    if (h.type == MsgType::HELLO) {
        if (!bench_mode && !inSoftApSubnet(from)) { ++counters_.drop_peer; return; }    // step 7
        if (h.session_id != 0) { ++counters_.drop_session; return; }                     // step 8 for HELLO
        HelloMsg m{};
        if (codec::decodeHello(payload, h.payload_len, m) != Status::OK) { ++counters_.drop_reserved; return; }  // step 9
        // Step 10 does not apply to HELLO: a HELLO is idempotent and the session rules decide.
        ++counters_.accepted;
        handleHello(h, m, from, state, now_ms, limits, out);
        return;
    }

    if (!info_.bound || !samePeer(from, info_.control_peer)) { ++counters_.drop_peer; return; }   // step 7
    if (h.session_id != info_.session_id) { ++counters_.drop_session; return; }                    // step 8

    SetpointMsg sp{};
    HeartbeatMsg hb{};
    CommandMsg cmd{};
    Status ds = Status::OK;
    if (h.type == MsgType::SETPOINT) ds = codec::decodeSetpoint(payload, h.payload_len, sp);
    else if (h.type == MsgType::HEARTBEAT) ds = codec::decodeHeartbeat(payload, h.payload_len, hb);
    else ds = codec::decodeCommand(payload, h.payload_len, cmd);
    if (ds != Status::OK) { ++counters_.drop_reserved; return; }                                   // step 9

    const int ti = type - 1;
    if (has_seq_[ti] && !seqNewer(h.seq, last_seq_[ti])) { ++counters_.drop_seq; return; }         // step 10
    last_seq_[ti] = h.seq;
    has_seq_[ti] = true;
    last_valid_ms_ = now_ms;

    const uint16_t delay_est = delay_.update(now_ms, h.timestamp_ms);                               // step 11

    if (h.type == MsgType::SETPOINT) {
        out.estop = (sp.flags & sp_flag::ESTOP) != 0;
        setpointFromWire(sp, h.seq, now_ms, out.setpoint);
        const bool fresh = delay_est <= T_SP_DELAY_MAX_MS;
        link_.onSetpoint(h.seq, now_ms, fresh, isPilotSource(out.setpoint.source));
        out.setpoint.loss_permille = link_.lossPermille(now_ms);
        out.setpoint.fresh_pilot_200ms = link_.freshPilotCount200(now_ms);
        if (!fresh) {
            ++counters_.stale_setpoint;
            out.kind = RxKind::STALE_SETPOINT;
            return;
        }
        ++counters_.accepted;
        out.kind = RxKind::SETPOINT;
        return;
    }
    if (h.type == MsgType::HEARTBEAT) {
        ++counters_.accepted;
        out.kind = RxKind::HEARTBEAT;
        RxHeartbeat& r = out.heartbeat;
        r.valid = true;
        r.rtt_ms = hb.rtt_ms;
        r.telem_loss_permille = hb.telem_loss_permille;
        r.video_fps_x10 = hb.video_fps_x10;
        r.video_drop_permille = hb.video_drop_permille;
        r.app_flags = hb.app_flags;
        r.phone_batt_pct = hb.phone_batt_pct;
        r.seq = h.seq;
        r.rx_ms = now_ms;
        return;
    }
    ++counters_.accepted;
    out.kind = RxKind::COMMAND;
    RxCommand& c = out.command;
    c.id = static_cast<CommandId>(cmd.cmd_id);
    c.cmd_seq = cmd.cmd_seq;
    c.arg0 = cmd.arg0;
    c.arg1 = cmd.arg1;
    c.delay_est_ms = delay_est;
    c.rx_ms = now_ms;
    out.estop = c.id == CommandId::ESTOP;
    out.reject_command_busy = isEnergising(cmd) && delay_est > T_CMD_DELAY_MAX_MS;
}

}  // namespace tg
