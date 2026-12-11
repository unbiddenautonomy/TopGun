#pragma once
#include <cstdint>
#include "controller_input.h"
#include "tg_types.h"

namespace tg {

struct MuxLimits { float tilt_max_rad; float yaw_rate_max_rad_s; };   // TILT_MAX_MANUAL, YAW_RATE_MAX_MANUAL

class SetpointMux {
public:
    explicit SetpointMux(IControllerInput& phys);
    void setLimits(const MuxLimits& limits);
    // Picks the setpoint for this tick. Returns true when the physical controller was chosen.
    bool select(const RxSetpoint& app_sp, uint32_t now_ms, RxSetpoint& out);
private:
    IControllerInput& phys_; MuxLimits limits_;
};

}  // namespace tg
