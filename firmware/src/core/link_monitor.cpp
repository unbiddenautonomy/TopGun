#include "link_monitor.h"

namespace tg {

namespace {
constexpr uint32_t kBucketMs = 5000;
constexpr uint32_t kLossBucketMs = 100;
constexpr uint32_t kLossWindowMs = 1000;
}  // namespace

void DelayEstimator::reset() {
    bucket_min_[0] = bucket_min_[1] = 0;
    bucket_used_[0] = bucket_used_[1] = false;
    bucket_start_ms_ = 0;
}

uint16_t DelayEstimator::update(uint32_t rx_ms, uint32_t tx_timestamp_ms) {
    const int32_t d = static_cast<int32_t>(rx_ms - tx_timestamp_ms);
    if (!bucket_used_[0] && !bucket_used_[1]) {
        bucket_start_ms_ = rx_ms;
    } else {
        const uint32_t elapsed = rx_ms - bucket_start_ms_;
        if (elapsed >= 2 * kBucketMs) {               // both buckets are older than the window
            bucket_used_[0] = bucket_used_[1] = false;
            bucket_start_ms_ = rx_ms;
        } else if (elapsed >= kBucketMs) {            // rotate: bucket 1 becomes bucket 0
            bucket_min_[0] = bucket_min_[1];
            bucket_used_[0] = bucket_used_[1];
            bucket_used_[1] = false;
            bucket_start_ms_ += kBucketMs;
        }
    }
    if (!bucket_used_[1] || d < bucket_min_[1]) {
        bucket_min_[1] = d;
        bucket_used_[1] = true;
    }
    int32_t d_min = bucket_min_[1];
    if (bucket_used_[0] && bucket_min_[0] < d_min) d_min = bucket_min_[0];
    const int64_t est = static_cast<int64_t>(d) - static_cast<int64_t>(d_min);
    if (est <= 0) return 0;
    if (est >= 65535) return 65535;
    return static_cast<uint16_t>(est);
}

void LinkMonitor::reset() {
    for (int i = 0; i < 10; ++i) {
        expected_[i] = 0;
        received_[i] = 0;
        bucket_ms_[i] = 0xFFFFFFFFu;
    }
    for (int i = 0; i < 16; ++i) pilot_rx_ms_[i] = 0;
    pilot_head_ = 0;
    pilot_count_ = 0;
    last_seq_ = 0;
    has_seq_ = false;
}

void LinkMonitor::onSetpoint(uint16_t seq, uint32_t rx_ms, bool fresh, bool pilot_source) {
    uint16_t gap = 1;
    if (has_seq_) {
        const uint16_t diff = static_cast<uint16_t>(seq - last_seq_);
        if (static_cast<int16_t>(diff) > 0) gap = diff;
    }
    last_seq_ = seq;
    has_seq_ = true;

    const uint32_t start = rx_ms - (rx_ms % kLossBucketMs);
    const uint32_t idx = (rx_ms / kLossBucketMs) % 10;
    if (bucket_ms_[idx] != start) {
        bucket_ms_[idx] = start;
        expected_[idx] = 0;
        received_[idx] = 0;
    }
    const uint32_t e = static_cast<uint32_t>(expected_[idx]) + gap;
    expected_[idx] = static_cast<uint16_t>(e > 0xFFFF ? 0xFFFF : e);
    if (received_[idx] < 0xFFFF) ++received_[idx];

    if (fresh && pilot_source) {
        pilot_rx_ms_[pilot_head_] = rx_ms;
        pilot_head_ = static_cast<uint8_t>((pilot_head_ + 1) % 16);
        if (pilot_count_ < 16) ++pilot_count_;
    }
}

uint16_t LinkMonitor::lossPermille(uint32_t now_ms) const {
    uint32_t expected = 0, received = 0;
    for (int i = 0; i < 10; ++i) {
        if (bucket_ms_[i] == 0xFFFFFFFFu) continue;
        const uint32_t age = now_ms - bucket_ms_[i];
        if (age >= kLossWindowMs) continue;          // bucket start older than the 1000 ms window
        expected += expected_[i];
        received += received_[i];
    }
    if (expected == 0 || received >= expected) return 0;
    const uint32_t loss = (expected - received) * 1000u / expected;
    return static_cast<uint16_t>(loss > 1000 ? 1000 : loss);
}

uint8_t LinkMonitor::freshPilotCount200(uint32_t now_ms) const {
    uint8_t n = 0;
    for (uint8_t i = 0; i < pilot_count_; ++i) {
        const uint8_t idx = static_cast<uint8_t>((pilot_head_ + 16 - 1 - i) % 16);
        if (now_ms - pilot_rx_ms_[idx] <= 200) ++n;
    }
    return n;
}

}  // namespace tg
