#pragma once
// Firmware half of the physical controller hook (blueprint 5.5).
#include <cstdint>
#include "tg_types.h"

namespace tg {

struct ControllerSample {             // one physical-controller reading, already in drone sign conventions
    bool     present;                 // a valid frame arrived within the last 100 ms
    bool     override_active;         // the controller asks for control
    bool     estop;                   // the controller's stop switch
    bool     arm_switch;              // reported only. Arming is an app command in protocol version 1.
    float    roll;                    // -1..+1, + right side down
    float    pitch;                   // -1..+1, + nose up
    float    yaw;                     // -1..+1, + clockwise from above
    float    throttle;                // 0..1, absolute
    uint8_t  frames_200ms;            // valid frames in the last 200 ms, saturates at 255
    uint32_t rx_ms;                   // drone clock at the newest valid frame
};

class IControllerInput {
public:
    virtual ~IControllerInput() = default;
    virtual Status begin() = 0;                       // once, from Orchestrator::begin()
    virtual bool   read(ControllerSample& out) = 0;   // from tg_state every tick. Never blocks. False: no controller.
};

class NullControllerInput final : public IControllerInput {   // used when TG_FEATURE_PHYS_CTRL is 0
public:
    Status begin() override;                          // OK
    bool   read(ControllerSample& out) override;      // false, out.present = false
};

}  // namespace tg
