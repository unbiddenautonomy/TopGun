#pragma once
// Lock-free logic of the event log ring (1.2.1 event_log) and the EVENT rate limit of tg_telem (5.8, step 5).
// EventLog in app/shared_state.h wraps EventRing in a portMUX critical section.
#include <cstddef>
#include <cstdint>

namespace tg {

template <typename T, size_t N>
class EventRing {                     // overwrites the oldest entry when full and counts it as dropped
public:
    void push(const T& e) {
        if (count_ == N) {
            ring_[head_] = e;
            head_ = static_cast<uint16_t>((head_ + 1) % N);
            ++dropped_;
            return;
        }
        ring_[(head_ + count_) % N] = e;
        ++count_;
    }
    bool pop(T& out) {
        if (count_ == 0) return false;
        out = ring_[head_];
        head_ = static_cast<uint16_t>((head_ + 1) % N);
        --count_;
        return true;
    }
    size_t   size() const { return count_; }
    uint32_t dropped() const { return dropped_; }
    static constexpr size_t capacity() { return N; }
private:
    T ring_[N]; uint16_t head_ = 0, count_ = 0; uint32_t dropped_ = 0;
};

// At most kMax sends in any 1000 ms window: a ring of the last kMax send times.
class EventRateLimiter {
public:
    static constexpr uint8_t  kMax = 20;
    static constexpr uint32_t kWindowMs = 1000;
    bool canSend(uint32_t now_ms) const {
        if (count_ < kMax) return true;
        return static_cast<uint32_t>(now_ms - times_[head_]) >= kWindowMs;   // the oldest of the last 20 sends
    }
    void onSend(uint32_t now_ms) {
        times_[head_] = now_ms;
        head_ = static_cast<uint8_t>((head_ + 1) % kMax);
        if (count_ < kMax) ++count_;
    }
private:
    uint32_t times_[kMax] = {}; uint8_t head_ = 0, count_ = 0;
};

}  // namespace tg
