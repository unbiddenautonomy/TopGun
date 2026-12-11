#pragma once
#include "tg_types.h"

namespace tg {

struct BatteryConfig {
    TargetType target;
    uint16_t warn_mv, land_mv, crit_mv, arm_min_mv;   // parameters 9, 10, 11, 12
    uint16_t r_comp_mohm;                              // parameter 13
    float    thr_ceil;                                 // THR_CEIL / 10000
};

struct BatteryInput {
    uint32_t now_ms;
    bool     vbat_valid; uint16_t vbat_mv; uint16_t vbat_fast_mv; uint32_t vbat_sample_count;
    bool     current_valid; uint16_t current_ca;
    float    u_mean;                 // VehicleFeedback::u_mean
};

struct BatteryState {
    bool     valid;                  // at least one voltage sample since boot
    uint16_t vbat_comp_mv;           // V_comp of E18
    uint16_t i_est_ca;               // I_est in 0.01 A
    bool     below_arm_min;          // prearm VBAT_TOO_LOW. True while valid is false.
    bool     warn, land;             // latched until clearLatches()
    bool     crit;                   // either hard-disarm row of 3.3.6 qualified in this tick
    float    thr_ceiling;            // min(THR_CEIL, sag-aware ceiling)
    bool     ceiling_active;         // the sag-aware ceiling is below THR_CEIL
    uint8_t  new_event;              // 0 none. Else arg0 of EVENT BATTERY: 1 warn, 2 land, 3 critical.
    bool     ceiling_event;          // EVENT THR_CEILING is due. At most one per 1000 ms.
};

// Constants of 3.3.6 and E17.
constexpr uint16_t kBattPauseCurrentCa   = 1200;   // warn and land pause above 12 A
constexpr uint16_t kBattWarnQualMs       = 2000;
constexpr uint16_t kBattLandQualMs       = 1500;
constexpr uint16_t kBattCritQualMs       = 500;
constexpr uint16_t kBattRailQualMs       = 300;
constexpr uint16_t kBattRailMv           = 5000;
constexpr uint16_t kBattSagStartMv       = 5800;
constexpr uint16_t kBattSagEndMv         = 5400;
constexpr float    kBattSagMinCeiling    = 0.50f;
constexpr float    kBattSagRecoverPerS   = 0.20f;
constexpr uint32_t kBattCeilingEventMinMs = 1000;
constexpr uint8_t  kBattSplitMinFrames   = 2;

// E17: I_est = 0.20 A + 49.6 A * u_mean^1.70 * (V_meas / 8.3 V). Returns amperes.
float batteryCurrentModelA(float u_mean, uint16_t vbat_mv);

class BatteryMonitor {
public:
    BatteryMonitor();
    void configure(const BatteryConfig& cfg);
    void clearLatches();                                    // on entry to DISARMED_SAFE
    BatteryState step(const BatteryInput& in, float dt_s);  // dt_s is 0.01
    const BatteryState& state() const { return st_; }
private:
    BatteryConfig cfg_; BatteryState st_;
    uint16_t warn_acc_ms_, land_acc_ms_, crit_acc_ms_, rail_acc_ms_;   // qualification time. Warn and land pause above 12 A.
    uint8_t  warn_frames_, land_frames_, crit_frames_, rail_frames_;   // frames below the threshold. 0: timer not running.
    uint32_t last_sample_count_, last_ceiling_event_ms_; float sag_ceiling_;
    bool     have_sample_count_, ceiling_event_sent_;
    float    last_event_ceiling_;
};

}  // namespace tg
