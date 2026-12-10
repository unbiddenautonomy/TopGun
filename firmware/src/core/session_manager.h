#pragma once
// Receiver validation (3.1.6) and session rules for HELLO. Used only by tg_net_rx, so no lock is needed.
#include <cstddef>
#include <cstdint>
#include "link_monitor.h"
#include "messages.h"
#include "tg_types.h"

namespace tg {

struct HelloAckLimits {                      // values copied into HELLO_ACK
    uint16_t tilt_max_manual, tilt_max_assist, yaw_rate_max_manual, yaw_rate_max_assist, thr_rel_up, thr_rel_down;
    uint8_t  video_profile; uint32_t capabilities;
};

struct RxCounters {
    uint32_t accepted, drop_short, drop_magic, drop_version, drop_type, drop_len, drop_crc, drop_peer,
             drop_session, drop_reserved, drop_seq, stale_setpoint;
};

enum class RxKind : uint8_t { DROPPED = 0, HELLO = 1, SETPOINT = 2, STALE_SETPOINT = 3, HEARTBEAT = 4, COMMAND = 5 };

struct RxResult {
    RxKind      kind;
    bool        send_hello_ack;       // HELLO: an ack must be sent to hello_reply_to
    HelloAckMsg hello_ack;
    uint16_t    hello_ack_session_id; // header session_id of that ack, 0 unless result is OK
    PeerAddr    hello_reply_to;
    bool        session_changed;      // HELLO: SessionInfo changed
    uint8_t     session_event_kind;   // 1 opened, 2 replaced, 3 re-bound
    uint8_t     video_profile_req;    // HELLO
    RxSetpoint  setpoint;             // SETPOINT
    RxHeartbeat heartbeat;            // HEARTBEAT
    RxCommand   command;              // COMMAND
    bool        reject_command_busy;  // COMMAND: energising command older than T_CMD_DELAY_MAX_MS
    bool        estop;                // ESTOP flag on a setpoint, fresh or stale, or an ESTOP command
};

class SessionManager {
public:
    SessionManager(const IClock& clock, TargetType target, uint16_t first_session_id, uint32_t boot_id);
    void onDatagram(const uint8_t* buf, size_t len, PeerAddr from, FlightState state, bool bench_mode,
                    const HelloAckLimits& limits, RxResult& out);
    SessionInfo       info() const;
    const RxCounters& counters() const;
    uint32_t          msSinceLastValid(uint32_t now_ms) const;   // UINT32_MAX when no session is bound
    uint32_t          bootId() const { return boot_id_; }
private:
    void handleHello(const Header& h, const HelloMsg& m, PeerAddr from, FlightState state, uint32_t now_ms,
                     const HelloAckLimits& limits, RxResult& out);
    void clearTrackers();
    uint16_t takeNextSessionId();
    const IClock& clock_; TargetType target_; uint32_t boot_id_;
    SessionInfo info_; uint32_t nonce_; uint16_t next_session_id_;
    uint16_t last_seq_[4]; bool has_seq_[4];       // indexed by msg_type - 1
    uint32_t last_valid_ms_;
    DelayEstimator delay_; LinkMonitor link_; RxCounters counters_;
};

// Clamping of a validated SETPOINT into an RxSetpoint (3.1.4: out-of-range values are clamped, never rejected).
void setpointFromWire(const SetpointMsg& m, uint16_t seq, uint32_t rx_ms, RxSetpoint& out);
bool isPilotSource(SetpointSource s);
bool samePeer(const PeerAddr& a, const PeerAddr& b);
bool inSoftApSubnet(const PeerAddr& a);   // 192.168.4.0/24

}  // namespace tg
