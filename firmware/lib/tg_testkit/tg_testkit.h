#pragma once
// Host-only test doubles and the golden vectors of blueprint 3.1.7.
#include <cstdint>
#include "controller_input.h"
#include "param_store.h"
#include "tg_types.h"
#include "vehicle_output.h"

namespace tg::test {

class FakeClock final : public IClock {
public:
    void     setUs(uint64_t us) { us_ = us; }
    void     advanceMs(uint32_t ms) { us_ += static_cast<uint64_t>(ms) * 1000u; }
    uint32_t nowMs() const override { return static_cast<uint32_t>(us_ / 1000u); }
    uint64_t nowUs() const override { return us_; }
private:
    uint64_t us_ = 0;
};

class FakeParamBackend final : public IParamBackend {
public:
    bool fail_open = false, fail_commit = false, fail_store = false;
    uint8_t corrupt_id = 0;                 // load() of this id returns ERR_IO
    uint32_t commits = 0;
    void preset(uint8_t id, int32_t value);
    bool stored(uint8_t id, int32_t& value_out) const;
    Status open() override;
    Status load(uint8_t id, int32_t& value_out) override;
    Status store(uint8_t id, int32_t value) override;
    Status commit() override;
private:
    bool    has_[kParamCount + 1] = {};
    int32_t val_[kParamCount + 1] = {};
    bool    pending_has_[kParamCount + 1] = {};
    int32_t pending_[kParamCount + 1] = {};
};

class FakeVehicle final : public IVehicleOutput {
public:
    VehicleFeedback fb{}; OutputCommand last{}; uint32_t writes = 0, force_stops = 0; CalKind cal_started = CalKind::NONE;
    bool has_trim = false; int32_t trim_roll = 0, trim_pitch = 0; Status begin_status = Status::OK;
    Status begin() override;
    void   write(const OutputCommand& cmd) override;
    void   forceStop() override;
    bool   readFeedback(VehicleFeedback& out) override;
    Status startCalibration(CalKind kind) override;
    bool   takeLevelTrim(int32_t& roll_cdeg, int32_t& pitch_cdeg) override;
    TargetType target() const override;
    TargetType target_type = TargetType::SPLIT_FC;
};

class FakeController final : public IControllerInput {
public:
    ControllerSample sample{}; bool has = false;
    Status begin() override;
    bool   read(ControllerSample& out) override;
};

// A healthy, level, calibrated-looking feedback snapshot for the given target.
VehicleFeedback healthyFeedback(TargetType t, uint32_t now_ms);

namespace golden {                               // every vector of 3.1.7 as a byte array with its length
extern const uint8_t kHello[32], kHeartbeat[28], kSetpoint[32], kCommand[28], kCommandAck[28], kEvent[32], kVideoHeader[26];
extern const uint8_t kRcDisarmed[26], kRcArmedIdle[26], kRcFlight[26], kRcGyroCal[26];
extern const uint8_t kTlmBattery[12], kTlmAttitude[10], kTlmModeDisarmed[10], kTlmModeArmed[9], kTlmBaro[6];
}
}  // namespace tg::test
