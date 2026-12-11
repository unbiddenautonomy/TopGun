#pragma once
#include "tg_build.h"
#if defined(TARGET_SINGLE_ESP32)
#include <cstdint>
#include "tg_types.h"

namespace tg {

class IMotorOutput {
public:
    virtual ~IMotorOutput() = default;
    virtual Status begin() = 0;                                  // the four lines idle low
    virtual Status writeDshot(const uint16_t value[4]) = 0;      // 0, or 48 to 2047, per motor. tg_ctrl only.
    virtual Status sendCommand(uint8_t motor, uint16_t cmd, uint8_t repeat) = 0;   // motor 0..3, cmd 1..47, telemetry bit set, 1 ms apart. tg_ctrl only.
    virtual void   killFromWatchdog() = 0;                       // tg_wdt only. Pins to GPIO low. Never calls the RMT driver.
};

}  // namespace tg
#endif
