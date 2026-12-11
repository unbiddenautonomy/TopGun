#pragma once
// Delay rule of 3.1.6 and setpoint loss accounting. Used only by tg_net_rx, so no lock is needed.
#include <cstdint>
#include "tg_types.h"

namespace tg {

class DelayEstimator {                       // delay rule of 3.1.6
public:
    void     reset();
    uint16_t update(uint32_t rx_ms, uint32_t tx_timestamp_ms);   // returns delay_est in ms, saturating at 65535
private:
    int32_t  bucket_min_[2] = {0, 0};
    bool     bucket_used_[2] = {false, false};
    uint32_t bucket_start_ms_ = 0;           // start of bucket 1; buckets rotate every 5000 ms
};

class LinkMonitor {
public:
    LinkMonitor() { reset(); }
    void     reset();
    void     onSetpoint(uint16_t seq, uint32_t rx_ms, bool fresh, bool pilot_source);
    uint16_t lossPermille(uint32_t now_ms) const;        // sequence gaps over ten 100 ms buckets
    uint8_t  freshPilotCount200(uint32_t now_ms) const;  // from a ring of the last 16 fresh pilot arrival times
private:
    uint16_t expected_[10]; uint16_t received_[10]; uint32_t bucket_ms_[10];
    uint32_t pilot_rx_ms_[16]; uint8_t pilot_head_; uint8_t pilot_count_;
    uint16_t last_seq_; bool has_seq_;
};

}  // namespace tg
