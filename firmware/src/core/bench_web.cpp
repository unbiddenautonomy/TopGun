#include "bench_web.h"
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace tg::web {

namespace {
// Appends to a fixed buffer. One overflow makes the whole result 0, so a cut-off document is never sent.
class Out {
public:
    Out(char* buf, size_t cap) : buf_(buf), cap_(cap) {}
    __attribute__((format(printf, 2, 3))) void add(const char* fmt, ...) {
        if (!good_) return;
        va_list ap;
        va_start(ap, fmt);
        const int n = std::vsnprintf(buf_ + len_, cap_ - len_, fmt, ap);
        va_end(ap);
        if (n < 0 || static_cast<size_t>(n) >= cap_ - len_) good_ = false;
        else len_ += static_cast<size_t>(n);
    }
    void num(const char* key, long v) { add(",\"%s\":%ld", key, v); }
    void numOrNull(const char* key, bool valid, long v) {
        if (valid) num(key, v);
        else add(",\"%s\":null", key);
    }
    void flag(const char* key, bool v) { add(",\"%s\":%s", key, v ? "true" : "false"); }
    size_t done() const { return good_ ? len_ : 0; }
private:
    char* buf_; size_t cap_; size_t len_ = 0; bool good_ = true;
};

// Decimal digits with an optional minus sign, bounded by lo..hi. Moves p past the number.
bool readInt(const char*& p, const char* end, int64_t lo, int64_t hi, int64_t& out) {
    const bool neg = p < end && *p == '-';
    if (neg) ++p;
    const char* first = p;
    int64_t v = 0;
    while (p < end && *p >= '0' && *p <= '9') {
        if (p - first >= 10) return false;
        v = v * 10 + (*p++ - '0');
    }
    if (p == first) return false;
    out = neg ? -v : v;
    return out >= lo && out <= hi;
}

bool skip(const char*& p, const char* end, const char* text) {
    const size_t n = std::strlen(text);
    if (static_cast<size_t>(end - p) < n || std::memcmp(p, text, n) != 0) return false;
    p += n;
    return true;
}
}  // namespace

bool groundState(FlightState s) {
    return s == FlightState::CALIBRATING || s == FlightState::DISARMED_SAFE || s == FlightState::EMERGENCY_DISARMED;
}

bool editAllowed(FlightState s) { return s == FlightState::DISARMED_SAFE || s == FlightState::EMERGENCY_DISARMED; }

bool BenchGate::step(const GateInput& in, uint32_t now) {
    if (in.session_generation != generation_seen_) {
        generation_seen_ = in.session_generation;
        session_recent_ = true;
        session_ms_ = now;
    }
    if (session_recent_ && static_cast<uint32_t>(now - session_ms_) >= kAppQuietMs) session_recent_ = false;
    // The heartbeat can be newer than now, since tg_net_rx runs meanwhile: that is an age of 0.
    const int32_t hb_age = static_cast<int32_t>(now - in.hb_rx_ms);
    const bool app = session_recent_ || (in.hb_valid && hb_age < static_cast<int32_t>(kAppQuietMs));
    if (!groundState(in.state) || app || in.degrade_level >= kCloseDegradeLevel) {
        clear_ = false;
        return false;
    }
    if (!clear_) {
        clear_ = true;
        clear_since_ms_ = now;
    }
    return static_cast<uint32_t>(now - clear_since_ms_) >= kReopenMs;
}

bool hostAllowed(const char* host) {
    if (host == nullptr) return false;
    const char* p = host;
    const char* end = host + std::strlen(host);
    int64_t v = 0;
    for (int i = 0; i < 4; ++i) {
        if (i > 0 && !skip(p, end, ".")) return false;
        if (p < end && *p == '-') return false;
        if (!readInt(p, end, 0, 255, v)) return false;
    }
    if (p == end) return true;
    return skip(p, end, ":") && p < end && *p != '-' && readInt(p, end, 1, 65535, v) && p == end;
}

bool parseParamForm(const char* body, size_t len, uint8_t& id, int32_t& value) {
    const char* p = body;
    const char* end = body + len;
    int64_t i = 0, v = 0;
    if (!skip(p, end, "id=") || !readInt(p, end, 0, 255, i)) return false;
    if (!skip(p, end, "&value=") || !readInt(p, end, INT32_MIN, INT32_MAX, v) || p != end) return false;
    id = static_cast<uint8_t>(i);
    value = static_cast<int32_t>(v);
    return true;
}

const char* resultName(CommandResult r) {
    switch (r) {
        case CommandResult::OK:              return "OK";
        case CommandResult::ERR_STATE:       return "ERR_STATE";
        case CommandResult::ERR_ARG:         return "ERR_ARG";
        case CommandResult::ERR_UNSUPPORTED: return "ERR_UNSUPPORTED";
        case CommandResult::ERR_PREARM:      return "ERR_PREARM";
        case CommandResult::ERR_BUSY:        return "ERR_BUSY";
        case CommandResult::ERR_TOKEN:       return "ERR_TOKEN";
        case CommandResult::ERR_STORAGE:     return "ERR_STORAGE";
    }
    return "?";
}

size_t writeStatusJson(char* buf, size_t cap, const StatusView& v) {
    const StateSnapshot& s = v.snap;
    const VehicleFeedback& fb = s.fb;
    const SystemStats& y = v.sys;
    Out o(buf, cap);
    o.add("{\"target\":\"%s\",\"fw\":\"%u.%u.%u\"", v.target == TargetType::SINGLE_ESP32 ? "single" : "split",
          v.fw_major, v.fw_minor, v.fw_patch);
    o.num("state", static_cast<long>(s.state));
    o.num("reason", static_cast<long>(s.last_reason));
    o.num("prearm", s.prearm_fail_mask);
    o.num("faults", s.fault_flags);
    o.numOrNull("vbat_mv", fb.vbat_valid, fb.vbat_mv);
    o.numOrNull("current_ca", fb.current_valid, fb.current_ca);
    o.numOrNull("mah_used", fb.current_valid, fb.mah_used);
    o.numOrNull("roll_cdeg", fb.attitude_valid, telemetry::radToCdegWrapped(fb.roll_rad));
    o.numOrNull("pitch_cdeg", fb.attitude_valid, telemetry::radToCdegPitch(fb.pitch_rad));
    o.numOrNull("yaw_cdeg", fb.attitude_valid, telemetry::radToCdegWrapped(fb.yaw_rad));
    o.numOrNull("alt_cm", fb.alt_valid, fb.alt_cm);
    o.num("fc_mode", fb.fc_mode_code);
    o.num("fc_arm_flags", static_cast<long>(fb.fc_arming_flags));
    o.num("fc_arm_count", fb.fc_arming_flag_count);
    o.numOrNull("rssi_dbm", y.rssi_dbm != 0, y.rssi_dbm);
    o.num("wifi_channel", y.wifi_channel);
    o.num("uptime_s", static_cast<long>(y.uptime_s));
    o.num("heap_free_kb", y.heap_free_kb);
    o.num("heap_min_kb", y.heap_min_kb);
    o.num("cpu0_pct", y.cpu0_pct);
    o.num("cpu1_pct", y.cpu1_pct);
    o.num("temp_c", y.temp_c);
    o.num("degrade", s.degrade_level);
    o.num("cam_fps_x10", y.cam_fps_x10);
    o.num("sd_state", static_cast<long>(y.sd_state));
    o.flag("can_edit", v.can_edit);
    o.flag("unsaved", v.unsaved);
    o.flag("save_busy", v.save_busy);
    o.num("save_count", static_cast<long>(v.save_count));
    o.flag("save_ok", v.save_ok);
    o.add("}");
    return o.done();
}

size_t writeParamJson(char* buf, size_t cap, const ParamDef& d, int32_t value, TargetType target) {
    Out o(buf, cap);
    o.add("{\"id\":%u,\"name\":\"%s\"", d.id, d.name);
    o.num("value", value);
    o.num("def", paramDefault(d, target));
    o.num("min", d.min);
    o.num("max", d.max);
    o.flag("boot", (d.flags & param_flag::BOOT) != 0);
    o.add(",\"allowed\":[");
    for (uint8_t i = 0; i < d.allowed_count; ++i) o.add("%s%ld", i == 0 ? "" : ",", static_cast<long>(d.allowed[i]));
    o.add("]}");
    return o.done();
}

size_t writeResultJson(char* buf, size_t cap, CommandResult r, int32_t value) {
    Out o(buf, cap);
    o.add("{\"result\":\"%s\"", resultName(r));
    o.num("value", value);
    o.add("}");
    return o.done();
}

void FrameSlot::attach(uint8_t* buf, size_t cap) {
    buf_ = buf;
    cap_ = cap;
}

void FrameSlot::offer(const uint8_t* jpeg, size_t len, uint32_t capture_ms, uint16_t width, uint16_t height, uint32_t now) {
    if (!wanted_.load(std::memory_order_acquire)) return;
    if (static_cast<int32_t>(now - want_ms_.load(std::memory_order_relaxed)) > static_cast<int32_t>(kFrameWantMs)) return;
    if (full_.load(std::memory_order_acquire) || buf_ == nullptr || len == 0 || len > cap_) return;
    std::memcpy(buf_, jpeg, len);
    frame_ = Frame{buf_, len, capture_ms, width, height};
    full_.store(true, std::memory_order_release);
}

void FrameSlot::want(uint32_t now) {
    want_ms_.store(now, std::memory_order_relaxed);
    wanted_.store(true, std::memory_order_release);
}

bool FrameSlot::take(uint32_t now, Frame& out) {
    if (!full_.load(std::memory_order_acquire)) return false;
    if (static_cast<int32_t>(now - frame_.capture_ms) > static_cast<int32_t>(kFrameMaxAgeMs)) {
        release();
        return false;
    }
    out = frame_;
    return true;
}

void FrameSlot::release() { full_.store(false, std::memory_order_release); }

}  // namespace tg::web
