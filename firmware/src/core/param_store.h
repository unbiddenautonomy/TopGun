#pragma once
#include <atomic>
#include "tg_types.h"

namespace tg {

enum class ParamId : uint8_t {
    TILT_MAX_MANUAL = 1, TILT_MAX_ASSIST = 2, YAW_RATE_MAX_MANUAL = 3, YAW_RATE_MAX_ASSIST = 4, THR_CEIL = 5,
    THR_REL_UP = 6, THR_REL_DOWN = 7, HOVER_THR_DEFAULT = 8, VBAT_WARN_MV = 9, VBAT_LAND_MV = 10, VBAT_CRIT_MV = 11,
    VBAT_ARM_MIN_MV = 12, BATT_R_COMP_MOHM = 13, WIFI_CHANNEL = 14, WIFI_TX_POWER_QDBM = 15, VIDEO_PROFILE_DEFAULT = 16,
    CAM_XCLK_KHZ = 17, CAM_VFLIP = 18, CAM_HMIRROR = 19, FS_DESCEND_FACTOR = 20, VBAT_ADC_SCALE_PPM = 21,
    VBAT_ADC_OFFSET_MV = 22, RATE_ROLL_KP = 23, RATE_ROLL_KI = 24, RATE_ROLL_KD = 25, RATE_PITCH_KP = 26,
    RATE_PITCH_KI = 27, RATE_PITCH_KD = 28, RATE_YAW_KP = 29, RATE_YAW_KI = 30, RATE_YAW_KD = 31, ANGLE_KP = 32,
    GYRO_LPF_HZ = 33, DTERM_LPF_HZ = 34, BENCH_STA_MODE = 35, IMU_ALIGN = 36, FS_DESCEND_HOLD_MS = 37,
    FC_ATT_SIGNS = 38, LEVEL_TRIM_ROLL = 39, LEVEL_TRIM_PITCH = 40, CAM_ZOOM = 41, FC_MSP_STATUS = 42,
    TOF_STANDOFF = 43
};
constexpr uint8_t kParamCount = 43;

namespace param_flag {
constexpr uint8_t LIVE = 1u << 0, BOOT = 1u << 1, SPLIT_ONLY = 1u << 2, SINGLE_ONLY = 1u << 3;
}

struct ParamDef {
    uint8_t id; const char* name;
    int32_t def_split, def_single, min, max;
    uint8_t flags;
    const int32_t* allowed; uint8_t allowed_count;   // nullptr and 0: any value in min..max. CAM_XCLK_KHZ: {10000, 16000, 20000}.
};
extern const ParamDef kParamTable[kParamCount];     // row i holds id i + 1

const ParamDef* paramDef(uint8_t id);               // nullptr for an unknown id
bool paramForTarget(const ParamDef& d, TargetType t);
bool paramValueAllowed(const ParamDef& d, int32_t v);
int32_t paramDefault(const ParamDef& d, TargetType t);

class IParamBackend {
public:
    virtual ~IParamBackend() = default;
    virtual Status open() = 0;                                  // ERR_IO on failure
    virtual Status load(uint8_t id, int32_t& value_out) = 0;    // ERR_NOT_FOUND: key missing
    virtual Status store(uint8_t id, int32_t value) = 0;
    virtual Status commit() = 0;
};

class ParamStore {
public:
    ParamStore(IParamBackend& backend, TargetType target);
    Status        loadAll();          // missing key or out-of-range value: default. ERR_IO: backend failed, defaults in use.
    CommandResult set(uint8_t id, int32_t value, FlightState state, int32_t& current_out);   // rules of SET_PARAM in 3.1.5
    CommandResult get(uint8_t id, int32_t& value_out) const;
    int32_t       value(ParamId id) const;                      // lock-free, any task
    Status        saveAll();          // tg_monitor only: store() for every parameter of this target, then commit()
    uint32_t      generation() const; // +1 per successful set(). Consumers re-read their values when it changes.
    TargetType    target() const { return target_; }
    void          setDefaults();      // every value to its default for this target
private:
    IParamBackend& backend_; TargetType target_;
    std::atomic<int32_t> values_[kParamCount]; std::atomic<uint32_t> generation_;
};

}  // namespace tg
