#pragma once
#include "tg_types.h"

namespace tg {

struct DegradeInputs {
    uint32_t now_ms; FlightState state;
    uint16_t chunk_fail_permille;       // chunks that failed after 3 retries per chunks attempted, last 1000 ms
    uint16_t frame_send_ms_mean;        // mean time to send one frame, last 1000 ms
    bool     station_connected; int8_t rssi_dbm;   // rssi_dbm 0: unknown
    uint16_t sp_loss_permille;
    uint32_t heap_free_bytes, heap_largest_block_bytes;   // internal RAM
    uint16_t ctrl_overruns_1s;          // VehicleFeedback::loop_overruns_1s
    uint16_t ctrl_max_gap_us;           // VehicleFeedback::loop_max_gap_us, 0 on split
    int8_t   temp_c;
};

struct DegradeOutputs {
    uint8_t level;                      // 0..4
    bool    resource_critical;          // level 4
    uint8_t forced_profile;             // 0xFF: none. 0 at levels 1 and 2.
    uint8_t fps_cap;                    // 0: none. 10 at level 2.
    uint8_t quality_offset;             // 0, 4 at level 1, 8 at level 2
    bool    video_enabled;              // false at levels 3 and 4
    bool    sd_allowed;                 // false at level 2 and above
    bool    changed; uint8_t level_before; uint8_t trigger;   // trigger: arg2 codes of EVENT DEGRADE_CHANGE
};

namespace degrade_trigger {
constexpr uint8_t NONE = 0, SEND_FAIL = 1, SEND_TIME = 2, RSSI = 3, SP_LOSS = 4, HEAP = 5, HEAP_BLOCK = 6, CTRL_OVERRUN = 7,
    CTRL_GAP = 8, CRSF_LATE = 9, TEMP = 10, RECOVERY = 11;
}

// Thresholds of the table in 1.3.1.
constexpr uint16_t kDegSendFailPermille = 50;
constexpr uint16_t kDegSendTimeMs = 35;
constexpr int8_t   kDegRssiL1 = -78, kDegRssiL2 = -85;
constexpr uint16_t kDegSpLossPermille = 200;
constexpr uint32_t kDegHeapL2 = 64u * 1024u, kDegHeapL3 = 40u * 1024u, kDegHeapL4 = 24u * 1024u, kDegBlockL3 = 16u * 1024u;
constexpr uint16_t kDegOverrunCount = 5;
constexpr uint16_t kDegGapUs = 5000;
constexpr int8_t   kDegTempL2 = 85, kDegTempL3 = 95;
constexpr uint32_t kDegRaiseWindowMs = 1000, kDegRssiWindowMs = 2000, kDegGapHoldMs = 5000, kDegRecoveryMs = 5000;

class DegradeManager {
public:
    explicit DegradeManager(TargetType target);
    void reset();
    DegradeOutputs step(const DegradeInputs& in);          // every 200 ms
    uint8_t level() const;
private:
    TargetType target_; uint8_t level_;
    uint32_t trigger_since_ms_[11];     // per trigger code 1 to 11. UINT32_MAX: not running.
    uint32_t rssi_l2_since_ms_;         // RSSI below -85 dBm. trigger_since_ms_ holds the -78 dBm timer.
    uint32_t clear_since_ms_, gap_hold_until_ms_;
    bool     gap_hold_active_;
};

}  // namespace tg
