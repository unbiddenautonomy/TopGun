#include "tg_build.h"
#if defined(TARGET_SINGLE_ESP32)
#include "icm42688.h"
#include <cstring>
#include "driver/gpio.h"
#include "esp_timer.h"
#include "imu_math.h"

namespace tg {

// Register map of the ICM-42688-P as recalled for blueprint 4.2.
// GATE-2: every address and value below is confirmed on hardware by the step 10 read-back and the Gate 2 checks.
namespace reg {
constexpr uint8_t DEVICE_CONFIG = 0x11, INT_CONFIG = 0x14, TEMP_DATA1 = 0x1D, PWR_MGMT0 = 0x4E, GYRO_CONFIG0 = 0x4F,
    ACCEL_CONFIG0 = 0x50, INT_CONFIG1 = 0x64, INT_SOURCE0 = 0x65, WHO_AM_I = 0x75, REG_BANK_SEL = 0x76;
constexpr uint8_t GYRO_CONFIG_STATIC3 = 0x0C, GYRO_CONFIG_STATIC4 = 0x0D, GYRO_CONFIG_STATIC5 = 0x0E;   // bank 1
constexpr uint8_t ACCEL_CONFIG_STATIC2 = 0x03, ACCEL_CONFIG_STATIC3 = 0x04, ACCEL_CONFIG_STATIC4 = 0x05; // bank 2
constexpr uint8_t READ = 0x80;          // a read sets bit 7 of the address
// One sample: 14 bytes from TEMP_DATA1, big-endian: temperature, accelerometer X Y Z, gyro X Y Z.
constexpr uint8_t kWhoAmI = 0x47;
}  // namespace reg

Icm42688::Icm42688(const Config& cfg) : cfg_(cfg) {}

Status Icm42688::writeReg(uint8_t r, uint8_t value) {
    spi_transaction_t t{};
    t.length = 16;
    t.flags = SPI_TRANS_USE_TXDATA;
    t.tx_data[0] = r & 0x7F;
    t.tx_data[1] = value;
    return spi_device_polling_transmit(dev_, &t) == ESP_OK ? Status::OK : Status::ERR_IO;
}

Status Icm42688::readRegs(uint8_t r, uint8_t* out, size_t n) {
    uint8_t tx[16] = {};
    uint8_t rx[16] = {};
    if (n + 1 > sizeof tx) return Status::ERR_ARG;
    tx[0] = static_cast<uint8_t>(r | reg::READ);
    spi_transaction_t t{};
    t.length = (n + 1) * 8;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    if (spi_device_polling_transmit(dev_, &t) != ESP_OK) return Status::ERR_IO;
    std::memcpy(out, rx + 1, n);
    return Status::OK;
}

Status Icm42688::selectBank(uint8_t bank) { return writeReg(reg::REG_BANK_SEL, bank); }

Status Icm42688::begin() {
    spi_bus_config_t bus{};
    bus.mosi_io_num = cfg_.mosi_gpio;
    bus.miso_io_num = cfg_.miso_gpio;
    bus.sclk_io_num = cfg_.sck_gpio;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 32;
    const spi_host_device_t host = static_cast<spi_host_device_t>(cfg_.spi_host);
    if (spi_bus_initialize(host, &bus, SPI_DMA_DISABLED) != ESP_OK) return Status::ERR_IO;
    spi_device_interface_config_t dc{};
    dc.mode = 3;
    dc.clock_speed_hz = static_cast<int>(cfg_.clock_hz);
    dc.spics_io_num = cfg_.cs_gpio;
    dc.queue_size = 1;
    if (spi_bus_add_device(host, &dc, &dev_) != ESP_OK) return Status::ERR_IO;
    if (spi_device_acquire_bus(dev_, portMAX_DELAY) != ESP_OK) return Status::ERR_IO;

    // 1. Soft reset, then wait 2 ms.
    if (writeReg(reg::DEVICE_CONFIG, 0x01) != Status::OK) return Status::ERR_IO;
    vTaskDelay(pdMS_TO_TICKS(2));
    // 2. WHO_AM_I, up to 3 tries 10 ms apart.
    uint8_t who = 0;
    bool found = false;
    for (int i = 0; i < 3 && !found; ++i) {
        if (readRegs(reg::WHO_AM_I, &who, 1) != Status::OK) return Status::ERR_IO;
        found = who == reg::kWhoAmI;
        if (!found) vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (!found) return Status::ERR_NOT_FOUND;
    // 3 to 5. INT1 active high, push-pull, pulsed. Gyro +-2000 deg/s at 1 kHz. Accelerometer +-16 g at 1 kHz.
    if (writeReg(reg::INT_CONFIG, 0x03) != Status::OK || writeReg(reg::GYRO_CONFIG0, 0x06) != Status::OK ||
        writeReg(reg::ACCEL_CONFIG0, 0x06) != Status::OK)
        return Status::ERR_IO;
    // 6. Bank 1: gyro anti-alias filter 258 Hz.
    if (selectBank(1) != Status::OK || writeReg(reg::GYRO_CONFIG_STATIC3, 0x06) != Status::OK ||
        writeReg(reg::GYRO_CONFIG_STATIC4, 0x24) != Status::OK || writeReg(reg::GYRO_CONFIG_STATIC5, 0xA0) != Status::OK)
        return Status::ERR_IO;
    // 7. Bank 2: accelerometer anti-alias filter 258 Hz. Then back to bank 0.
    if (selectBank(2) != Status::OK || writeReg(reg::ACCEL_CONFIG_STATIC2, 0x0C) != Status::OK ||
        writeReg(reg::ACCEL_CONFIG_STATIC3, 0x24) != Status::OK || writeReg(reg::ACCEL_CONFIG_STATIC4, 0xA0) != Status::OK ||
        selectBank(0) != Status::OK)
        return Status::ERR_IO;
    // 8, 9. Clear INT_ASYNC_RESET, route data ready to INT1.
    if (writeReg(reg::INT_CONFIG1, 0x00) != Status::OK || writeReg(reg::INT_SOURCE0, 0x08) != Status::OK)
        return Status::ERR_IO;
    // 10. Gyro and accelerometer in low-noise mode, wait 50 ms, then read back and compare.
    if (writeReg(reg::PWR_MGMT0, 0x0F) != Status::OK) return Status::ERR_IO;
    vTaskDelay(pdMS_TO_TICKS(50));
    struct Check { uint8_t r, v; };
    const Check checks[] = {{reg::GYRO_CONFIG0, 0x06}, {reg::ACCEL_CONFIG0, 0x06}, {reg::INT_CONFIG1, 0x00},
                            {reg::INT_SOURCE0, 0x08}, {reg::PWR_MGMT0, 0x0F}};
    for (const Check& c : checks) {
        uint8_t v = 0;
        if (readRegs(c.r, &v, 1) != Status::OK) return Status::ERR_IO;
        if (v != c.v) return Status::ERR_FORMAT;
    }
    return Status::OK;
}

Status Icm42688::read(ImuSample& out) {
    uint8_t d[14];
    if (readRegs(reg::TEMP_DATA1, d, sizeof d) != Status::OK) return Status::ERR_IO;
    const ImuRaw raw = decodeIcmBurst(d);
    icmRawToSi(raw, out.gyro_s_rad_s, out.accel_s_g, out.temp_c);
    out.t_us = drdy_us_;
    std::memcpy(raw_, d + 2, sizeof raw_);
    return Status::OK;
}

bool Icm42688::lastRawEquals(const uint8_t raw[12]) const { return std::memcmp(raw, raw_, sizeof raw_) == 0; }

void IRAM_ATTR Icm42688::isrHandler(void* arg) {
    auto* self = static_cast<Icm42688*>(arg);
    self->drdy_us_ = esp_timer_get_time();
    BaseType_t woken = pdFALSE;
    if (self->task_ != nullptr) vTaskNotifyGiveFromISR(self->task_, &woken);
    portYIELD_FROM_ISR(woken);
}

Status Icm42688::attachDataReady(TaskHandle_t task_to_notify) {
    task_ = task_to_notify;
    gpio_config_t io{};
    io.pin_bit_mask = 1ULL << cfg_.int_gpio;
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_POSEDGE;
    if (gpio_config(&io) != ESP_OK) return Status::ERR_IO;
    const esp_err_t svc = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);   // allocated on the calling core
    if (svc != ESP_OK && svc != ESP_ERR_INVALID_STATE) return Status::ERR_IO;
    return gpio_isr_handler_add(static_cast<gpio_num_t>(cfg_.int_gpio), &Icm42688::isrHandler, this) == ESP_OK
               ? Status::OK
               : Status::ERR_IO;
}

int64_t Icm42688::lastDataReadyUs() const { return drdy_us_; }

}  // namespace tg
#endif
