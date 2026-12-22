#pragma once
// Option I-9: the VL53L1X forward rangefinder, ported from ST's VL53L1X Ultra Lite Driver (STSW-IMG009, ULD 3.x).
// Only what the stand-off needs: boot, the default configuration, long distance mode, a 33 ms timing budget, and
// continuous ranging. Register access goes through IRegBus, so the sequence is host-tested; the split target binds
// it to the ESP-IDF I2C master in hal/split_fc/tof_vl53l1x. Registers are 16-bit indices, data big-endian.
#include <cstddef>
#include <cstdint>
#include "forward_standoff.h"
#include "tg_status.h"

namespace tg {

class IRegBus {
public:
    virtual ~IRegBus() = default;
    virtual bool write(uint16_t reg, const uint8_t* data, size_t len) = 0;
    virtual bool read(uint16_t reg, uint8_t* data, size_t len) = 0;
    virtual void delayMs(uint32_t ms) = 0;
};

class Vl53l1xUld {
public:
    static constexpr uint16_t kModelId = 0xEACC;            // IDENTIFICATION__MODEL_ID, 0x010F
    static constexpr uint16_t kTimingBudgetMs = 33;
    static constexpr uint16_t kInterMeasurementMs = 33;     // continuous ranging at about 30 Hz
    static constexpr size_t kDefaultConfigLen = 91;         // registers 0x2D to 0x87
    static const uint8_t kDefaultConfig[kDefaultConfigLen];

    explicit Vl53l1xUld(IRegBus& bus) : bus_(bus) {}
    // ERR_TIMEOUT: no boot within 100 ms. ERR_NOT_FOUND: another model id. ERR_IO: a bus error.
    Status init();
    // One poll: true with a reading when a new one was ready (and its interrupt is cleared). A bus error sets io_error.
    bool poll(RangeStatus& status, uint16_t& range_mm, bool& io_error);
    // RESULT__RANGE_STATUS through the ULD's status table: 0 valid, 2 signal fail and 4 out of bounds (nothing within
    // range) are NO_TARGET, every other code (sigma fail, wrap-around, hardware) is ERROR.
    static RangeStatus classify(uint8_t range_status_reg);

private:
    bool wr8(uint16_t reg, uint8_t v);
    bool wr16(uint16_t reg, uint16_t v);
    bool wr32(uint16_t reg, uint32_t v);
    bool rd8(uint16_t reg, uint8_t& v);
    bool rd16(uint16_t reg, uint16_t& v);
    bool dataReady(bool& ready);
    IRegBus& bus_;
};

}  // namespace tg
