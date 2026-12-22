#pragma once
// Option I-9: the forward VL53L1X on I2C0, GPIO2 (SDA) and GPIO4 (SCL), split target only. The tg_tof task polls it
// every 10 ms and publishes each reading through a one-slot mailbox; tg_state feeds ForwardStandoff from it. The
// camera's SCCB uses I2C1 with the same ESP-IDF i2c_master driver, so the two never share a port or a driver.
#include "tg_build.h"
#if TG_FEATURE_TOF
#include <atomic>
#include <cstdint>
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "tg_types.h"
#include "vl53l1x_uld.h"

namespace tg {

struct RangeReading { uint32_t seq; uint32_t t_ms; uint16_t range_mm; RangeStatus status; };

class TofVl53l1x final : public IRegBus {
public:
    struct Config { int i2c_port; int sda_gpio; int scl_gpio; uint32_t scl_hz; };
    static constexpr uint8_t kAddress = 0x29;          // 7-bit default
    explicit TofVl53l1x(const IClock& clock) : clock_(clock) {}
    // Creates the bus and the mailbox and initialises the sensor. ERR_NOT_FOUND: nothing answers at 0x29, so no
    // sensor is fitted. ERR_FORMAT: another device answers there. ERR_NO_MEM: no mailbox. ERR_TIMEOUT and ERR_IO: the
    // sensor is there but did not start; tg_tof retries every second.
    Status begin(const Config& cfg);
    bool   latest(RangeReading& out) const;            // the newest reading, false before the first
    bool   running() const { return running_.load(); }
    uint32_t ioErrors() const { return io_errors_.load(); }
    void   taskLoop();                                 // body of tg_tof. Never returns.

    bool write(uint16_t reg, const uint8_t* data, size_t len) override;
    bool read(uint16_t reg, uint8_t* data, size_t len) override;
    void delayMs(uint32_t ms) override;

private:
    const IClock& clock_;
    Vl53l1xUld uld_{*this};
    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t dev_ = nullptr;
    QueueHandle_t mailbox_ = nullptr;
    uint32_t seq_ = 0;                                 // tg_tof only
    std::atomic<bool> running_{false};
    std::atomic<uint32_t> io_errors_{0};
};

}  // namespace tg
#endif
