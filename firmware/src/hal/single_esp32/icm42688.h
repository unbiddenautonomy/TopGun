#pragma once
#include "tg_build.h"
#if defined(TARGET_SINGLE_ESP32)
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu.h"

namespace tg {

class Icm42688 final : public IImu {
public:
    struct Config { int spi_host; int sck_gpio, miso_gpio, mosi_gpio, cs_gpio, int_gpio; uint32_t clock_hz; };
    // SPI2_HOST, TG_PIN_IMU_SCK, TG_PIN_IMU_MISO, TG_PIN_IMU_MOSI, TG_PIN_IMU_CS, TG_PIN_IMU_INT, 8000000. SPI mode 3.
    explicit Icm42688(const Config& cfg);
    Status  begin() override;
    Status  read(ImuSample& out) override;      // spi_device_polling_transmit. The bus is acquired once in begin().
    Status  attachDataReady(TaskHandle_t task_to_notify);   // called from tg_ctrl, so the interrupt is serviced on core 1
    int64_t lastDataReadyUs() const;            // time stamp stored by the handler
    bool    lastRawEquals(const uint8_t raw[12]) const;     // gyro and accelerometer bytes of the previous read, for the stuck check
    const uint8_t* lastRaw() const { return raw_; }
private:
    static void IRAM_ATTR isrHandler(void* arg);            // stores esp_timer_get_time(), then notifies tg_ctrl
    Status writeReg(uint8_t reg, uint8_t value);
    Status readRegs(uint8_t reg, uint8_t* out, size_t n);
    Status selectBank(uint8_t bank);
    Config cfg_; spi_device_handle_t dev_ = nullptr; TaskHandle_t task_ = nullptr; volatile int64_t drdy_us_ = 0;
    uint8_t raw_[12] = {};
};

}  // namespace tg
#endif
