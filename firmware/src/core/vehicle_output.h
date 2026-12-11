#pragma once
// The only seam between core/ and the two targets (blueprint 5.5).
#include "tg_types.h"

namespace tg {

class IVehicleOutput {
public:
    virtual ~IVehicleOutput() = default;
    virtual Status     begin() = 0;                               // outputs are stopped on return. T1 needs OK.
    virtual void       write(const OutputCommand& cmd) = 0;       // tg_state, every 10 ms. Checks estop_latch first.
    virtual void       forceStop() = 0;                           // tg_state. Stops the motors without waiting for the next write.
    virtual bool       readFeedback(VehicleFeedback& out) = 0;    // newest snapshot. False until the first one exists.
    virtual Status     startCalibration(CalKind kind) = 0;        // NONE cancels. ERR_UNSUPPORTED: ACCEL_LEVEL on split. ERR_STATE: gate is not STOP.
    virtual bool       takeLevelTrim(int32_t& roll_cdeg, int32_t& pitch_cdeg) = 0;   // true once after an ACCEL_LEVEL pass. Always false on split.
    virtual TargetType target() const = 0;
};

}  // namespace tg
