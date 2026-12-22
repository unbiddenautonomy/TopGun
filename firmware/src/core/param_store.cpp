#include "param_store.h"

namespace tg {

namespace {
constexpr int32_t kXclkAllowed[3] = {10000, 16000, 20000};
using namespace param_flag;
}  // namespace

// The parameter table of 3.1.5. Values marked GATE in docs/hardware_gated_values.md are defaults until the gate measures them.
const ParamDef kParamTable[kParamCount] = {
    {1, "TILT_MAX_MANUAL", 2000, 2000, 500, 3500, LIVE, nullptr, 0},
    {2, "TILT_MAX_ASSIST", 800, 800, 200, 1200, LIVE, nullptr, 0},
    {3, "YAW_RATE_MAX_MANUAL", 1500, 1500, 300, 2000, LIVE, nullptr, 0},
    {4, "YAW_RATE_MAX_ASSIST", 450, 450, 100, 600, LIVE, nullptr, 0},
    {5, "THR_CEIL", 8000, 8000, 4000, 10000, LIVE, nullptr, 0},
    {6, "THR_REL_UP", 2000, 2000, 500, 3000, LIVE, nullptr, 0},
    {7, "THR_REL_DOWN", 1000, 1000, 500, 2000, LIVE, nullptr, 0},
    {8, "HOVER_THR_DEFAULT", 2300, 2600, 1000, 6000, 0, nullptr, 0},          // GATE-4: Gate 2 test 8 and Gate 4 test 3 measure hover throttle
    {9, "VBAT_WARN_MV", 7000, 7000, 6600, 7600, 0, nullptr, 0},
    {10, "VBAT_LAND_MV", 6600, 6600, 6200, 7200, 0, nullptr, 0},
    {11, "VBAT_CRIT_MV", 6000, 6000, 5600, 6600, 0, nullptr, 0},
    {12, "VBAT_ARM_MIN_MV", 7400, 7400, 7000, 8000, 0, nullptr, 0},
    {13, "BATT_R_COMP_MOHM", 60, 60, 0, 200, 0, nullptr, 0},                  // GATE-2: Gate 2 test 9 measures R_total
    {14, "WIFI_CHANNEL", 0, 0, 0, 13, BOOT, nullptr, 0},
    {15, "WIFI_TX_POWER_QDBM", 52, 52, 8, 80, 0, nullptr, 0},
    {16, "VIDEO_PROFILE_DEFAULT", 1, 1, 0, 2, 0, nullptr, 0},
    {17, "CAM_XCLK_KHZ", 20000, 20000, 10000, 20000, BOOT, kXclkAllowed, 3},   // GATE-3: Gate 3 test 5 picks the clock
    {18, "CAM_VFLIP", 0, 0, 0, 1, 0, nullptr, 0},
    {19, "CAM_HMIRROR", 0, 0, 0, 1, 0, nullptr, 0},
    {20, "FS_DESCEND_FACTOR", 9200, 9200, 8000, 9800, LIVE, nullptr, 0},
    {21, "VBAT_ADC_SCALE_PPM", 1000000, 1000000, 900000, 1100000, SINGLE_ONLY, nullptr, 0},   // GATE-2: two-point ADC calibration, Gate 2 test 6
    {22, "VBAT_ADC_OFFSET_MV", 0, 0, -300, 300, SINGLE_ONLY, nullptr, 0},                     // GATE-2: two-point ADC calibration, Gate 2 test 6
    {23, "RATE_ROLL_KP", 30000, 30000, 0, 200000, SINGLE_ONLY | LIVE, nullptr, 0},            // GATE-2: starting gains, Gate 2 test 15 tunes rows 23 to 34
    {24, "RATE_ROLL_KI", 150000, 150000, 0, 1000000, SINGLE_ONLY | LIVE, nullptr, 0},
    {25, "RATE_ROLL_KD", 300, 300, 0, 5000, SINGLE_ONLY | LIVE, nullptr, 0},
    {26, "RATE_PITCH_KP", 30000, 30000, 0, 200000, SINGLE_ONLY | LIVE, nullptr, 0},
    {27, "RATE_PITCH_KI", 150000, 150000, 0, 1000000, SINGLE_ONLY | LIVE, nullptr, 0},
    {28, "RATE_PITCH_KD", 300, 300, 0, 5000, SINGLE_ONLY | LIVE, nullptr, 0},
    {29, "RATE_YAW_KP", 40000, 40000, 0, 200000, SINGLE_ONLY | LIVE, nullptr, 0},
    {30, "RATE_YAW_KI", 200000, 200000, 0, 1000000, SINGLE_ONLY | LIVE, nullptr, 0},
    {31, "RATE_YAW_KD", 0, 0, 0, 5000, SINGLE_ONLY | LIVE, nullptr, 0},
    {32, "ANGLE_KP", 6000, 6000, 1000, 12000, SINGLE_ONLY | LIVE, nullptr, 0},
    {33, "GYRO_LPF_HZ", 100, 100, 40, 250, SINGLE_ONLY | LIVE, nullptr, 0},
    {34, "DTERM_LPF_HZ", 60, 60, 20, 150, SINGLE_ONLY | LIVE, nullptr, 0},
    {35, "BENCH_STA_MODE", 0, 0, 0, 1, BOOT, nullptr, 0},
    {36, "IMU_ALIGN", 0, 0, 0, 7, SINGLE_ONLY | BOOT, nullptr, 0},             // GATE-2: orientation check of 4.2
    {37, "FS_DESCEND_HOLD_MS", 3000, 3000, 1000, 15000, 0, nullptr, 0},
    {38, "FC_ATT_SIGNS", 2, 2, 0, 7, SPLIT_ONLY, nullptr, 0},                  // GATE-1: Gate 1 test 7 confirms the signs
    {39, "LEVEL_TRIM_ROLL", 0, 0, -500, 500, SINGLE_ONLY, nullptr, 0},
    {40, "LEVEL_TRIM_PITCH", 0, 0, -500, 500, SINGLE_ONLY, nullptr, 0},
    {41, "CAM_ZOOM", 1, 1, 1, 2, LIVE, nullptr, 0},                           // I-25. GATE-3: Gate 3 checks the 2x window per sensor
    {42, "FC_MSP_STATUS", 1, 1, 0, 1, LIVE | SPLIT_ONLY, nullptr, 0},         // I-22. GATE-1: Gate 1 checks RC timing with it on
    {43, "TOF_STANDOFF", 1, 1, 0, 1, LIVE | SPLIT_ONLY, nullptr, 0},          // I-9. Acts only when the forward sensor is fitted
};

const ParamDef* paramDef(uint8_t id) {
    if (id < 1 || id > kParamCount) return nullptr;
    return &kParamTable[id - 1];
}

bool paramForTarget(const ParamDef& d, TargetType t) {
    if ((d.flags & SPLIT_ONLY) && t != TargetType::SPLIT_FC) return false;
    if ((d.flags & SINGLE_ONLY) && t != TargetType::SINGLE_ESP32) return false;
    return true;
}

bool paramValueAllowed(const ParamDef& d, int32_t v) {
    if (v < d.min || v > d.max) return false;
    if (d.allowed == nullptr) return true;
    for (uint8_t i = 0; i < d.allowed_count; ++i) {
        if (d.allowed[i] == v) return true;
    }
    return false;
}

int32_t paramDefault(const ParamDef& d, TargetType t) {
    return t == TargetType::SINGLE_ESP32 ? d.def_single : d.def_split;
}

ParamStore::ParamStore(IParamBackend& backend, TargetType target)
    : backend_(backend), target_(target), generation_(0) {
    setDefaults();
}

void ParamStore::setDefaults() {
    for (uint8_t i = 0; i < kParamCount; ++i) {
        values_[i].store(paramDefault(kParamTable[i], target_), std::memory_order_relaxed);
    }
}

Status ParamStore::loadAll() {
    setDefaults();
    if (backend_.open() != Status::OK) return Status::ERR_IO;
    Status result = Status::OK;
    for (uint8_t i = 0; i < kParamCount; ++i) {
        const ParamDef& d = kParamTable[i];
        if (!paramForTarget(d, target_)) continue;
        int32_t v = 0;
        const Status s = backend_.load(d.id, v);
        if (s == Status::OK) {
            if (paramValueAllowed(d, v)) values_[i].store(v, std::memory_order_relaxed);
        } else if (s != Status::ERR_NOT_FOUND) {
            result = Status::ERR_IO;   // this key keeps its default
        }
    }
    generation_.fetch_add(1, std::memory_order_release);
    return result;
}

CommandResult ParamStore::set(uint8_t id, int32_t value, FlightState state, int32_t& current_out) {
    const ParamDef* d = paramDef(id);
    current_out = 0;
    if (d == nullptr) return CommandResult::ERR_ARG;
    current_out = values_[id - 1].load(std::memory_order_relaxed);
    if (!paramForTarget(*d, target_)) return CommandResult::ERR_UNSUPPORTED;
    if (state == FlightState::BOOT) return CommandResult::ERR_STATE;
    if (!(d->flags & LIVE) && state != FlightState::CALIBRATING && state != FlightState::DISARMED_SAFE &&
        state != FlightState::EMERGENCY_DISARMED) {
        return CommandResult::ERR_STATE;
    }
    if (!paramValueAllowed(*d, value)) return CommandResult::ERR_ARG;
    values_[id - 1].store(value, std::memory_order_relaxed);
    generation_.fetch_add(1, std::memory_order_release);
    current_out = value;
    return CommandResult::OK;
}

CommandResult ParamStore::get(uint8_t id, int32_t& value_out) const {
    const ParamDef* d = paramDef(id);
    if (d == nullptr) { value_out = 0; return CommandResult::ERR_ARG; }
    value_out = values_[id - 1].load(std::memory_order_relaxed);
    return CommandResult::OK;
}

int32_t ParamStore::value(ParamId id) const {
    const uint8_t i = static_cast<uint8_t>(id);
    if (i < 1 || i > kParamCount) return 0;
    return values_[i - 1].load(std::memory_order_relaxed);
}

Status ParamStore::saveAll() {
    for (uint8_t i = 0; i < kParamCount; ++i) {
        const ParamDef& d = kParamTable[i];
        if (!paramForTarget(d, target_)) continue;
        const Status s = backend_.store(d.id, values_[i].load(std::memory_order_relaxed));
        if (s != Status::OK) return Status::ERR_IO;
    }
    return backend_.commit() == Status::OK ? Status::OK : Status::ERR_IO;
}

uint32_t ParamStore::generation() const { return generation_.load(std::memory_order_acquire); }

}  // namespace tg
