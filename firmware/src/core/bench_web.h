#pragma once
// Bench-check web page (I-27): the rules and formats, kept free of hardware so the host tests cover them.
// The page shows video, battery, checks, and parameters in any browser. It has no way to arm, fly, or run a motor:
// kRoutes is the whole interface, and hal/common/bench_web_server reaches the drone only through its Hooks.
#include <atomic>
#include <cstddef>
#include <cstdint>
#include "param_store.h"
#include "telemetry_builder.h"
#include "tg_types.h"

namespace tg::web {

struct Route { const char* method; const char* path; };
constexpr Route kRoutes[] = {
    {"GET", "/"},                  // the page
    {"GET", "/api/status"},        // StatusView as JSON
    {"GET", "/api/params"},        // every parameter of this target
    {"GET", "/api/frame.jpg"},     // the next camera frame, or 204 when none is ready
    {"POST", "/api/param"},        // id=<id>&value=<value>, the SET_PARAM rules of 3.1.5
    {"POST", "/api/save"},         // the SAVE_PARAMS rules of 3.1.5
};
constexpr size_t kRouteCount = sizeof(kRoutes) / sizeof(kRoutes[0]);

// Every POST must carry this header with the value "1". A page of another site cannot send it without a CORS
// preflight, which the server never grants.
constexpr const char* kWriteHeader = "X-TopGun-Bench";

// ---- When the server may run ----
constexpr uint32_t kAppQuietMs = 2000;     // no heartbeat for this long: the app is gone (T_SESSION_IDLE_MS)
constexpr uint32_t kReopenMs   = 1000;     // every condition must hold for this long before the server starts
constexpr uint8_t  kCloseDegradeLevel = 3; // VIDEO_OFF and CRITICAL need the memory and the processor time back

struct GateInput {
    FlightState state;
    bool        hb_valid; uint32_t hb_rx_ms;   // newest app heartbeat
    uint32_t    session_generation;            // SessionInfo::generation: a change is an app connecting
    uint8_t     degrade_level;
};

// Open only on the ground with the motors stopped and no app in contact. Closing is immediate: the flight link always wins.
class BenchGate {
public:
    bool step(const GateInput& in, uint32_t now_ms);
private:
    uint32_t generation_seen_ = 0, session_ms_ = 0, clear_since_ms_ = 0;
    bool session_recent_ = false, clear_ = false;
};

bool groundState(FlightState s);      // CALIBRATING, DISARMED_SAFE, EMERGENCY_DISARMED
bool editAllowed(FlightState s);      // DISARMED_SAFE, EMERGENCY_DISARMED: also for parameters the app may change in flight

// ---- Requests ----
// True for a dotted IPv4 address with an optional port. A name is refused, so a site that points its own name at the
// drone (DNS rebinding) cannot read the page or the video.
bool hostAllowed(const char* host);
// Exactly "id=<0..255>&value=<int32>" in decimal. Anything else is refused.
bool parseParamForm(const char* body, size_t len, uint8_t& id, int32_t& value);

// ---- Responses. Each returns the length without the terminating zero, or 0 when cap is too small. ----
struct StatusView {
    TargetType target; uint8_t fw_major, fw_minor, fw_patch;
    StateSnapshot snap; SystemStats sys;
    bool can_edit;                     // editAllowed() and no save running
    bool unsaved;                      // a parameter changed since the last boot or save
    bool save_busy; uint32_t save_count; bool save_ok;   // finished saves since boot, and how the last one ended
};
constexpr size_t kStatusJsonMax = 768;
constexpr size_t kParamJsonMax  = 224;
size_t writeStatusJson(char* buf, size_t cap, const StatusView& v);
size_t writeParamJson(char* buf, size_t cap, const ParamDef& d, int32_t value, TargetType target);
size_t writeResultJson(char* buf, size_t cap, CommandResult r, int32_t value);
const char* resultName(CommandResult r);

// ---- One camera frame handed from tg_video to the server, without a lock ----
constexpr size_t   kFrameBytes      = 96 * 1024;   // the camera's own SVGA buffer is 96000 bytes
constexpr uint32_t kFrameWantMs     = 1000;        // a request keeps the copy going for this long
constexpr uint32_t kFrameMaxAgeMs   = 500;         // an older frame is dropped, never shown

class FrameSlot {
public:
    struct Frame { const uint8_t* data; size_t len; uint32_t capture_ms; uint16_t width, height; };
    void attach(uint8_t* buf, size_t cap);         // before both tasks start
    // tg_video. Returns at once unless a browser asked for a frame and the slot is empty.
    void offer(const uint8_t* jpeg, size_t len, uint32_t capture_ms, uint16_t width, uint16_t height, uint32_t now_ms);
    // Server task. want() asks for the next frame. After take() returns true the frame is valid until release().
    void want(uint32_t now_ms);
    bool take(uint32_t now_ms, Frame& out);
    void release();
private:
    uint8_t* buf_ = nullptr; size_t cap_ = 0; Frame frame_{};
    std::atomic<bool> full_{false}, wanted_{false}; std::atomic<uint32_t> want_ms_{0};
};

}  // namespace tg::web
