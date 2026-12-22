#include "tof_vl53l1x.h"
#if TG_FEATURE_TOF
#include <cstring>
#include "esp_log.h"
#include "freertos/task.h"

namespace tg {
namespace {
constexpr const char* kTag = "tg_tof";
constexpr int kXferTimeoutMs = 10;
constexpr uint32_t kPollMs = 10;              // readings come every 33 ms
constexpr uint32_t kRetryMs = 1000;           // a sensor that stopped answering is started again this often
constexpr uint8_t kErrorsForRestart = 10;     // consecutive bus errors
}  // namespace

Status TofVl53l1x::begin(const Config& cfg) {
    mailbox_ = xQueueCreate(1, sizeof(RangeReading));
    if (!mailbox_) return Status::ERR_NO_MEM;
    i2c_master_bus_config_t bc{};
    bc.i2c_port = static_cast<i2c_port_num_t>(cfg.i2c_port);
    bc.sda_io_num = static_cast<gpio_num_t>(cfg.sda_gpio);
    bc.scl_io_num = static_cast<gpio_num_t>(cfg.scl_gpio);
    bc.clk_source = I2C_CLK_SRC_DEFAULT;
    bc.glitch_ignore_cnt = 7;
    bc.flags.enable_internal_pullup = 1;      // the 4.7 kOhm pull-ups of 5.2 do the real work
    if (i2c_new_master_bus(&bc, &bus_) != ESP_OK) return Status::ERR_IO;
    if (i2c_master_probe(bus_, kAddress, 50) != ESP_OK) return Status::ERR_NOT_FOUND;
    i2c_device_config_t dc{};
    dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dc.device_address = kAddress;
    dc.scl_speed_hz = cfg.scl_hz;
    if (i2c_master_bus_add_device(bus_, &dc, &dev_) != ESP_OK) return Status::ERR_IO;
    Status st = uld_.init();
    if (st == Status::ERR_NOT_FOUND) st = Status::ERR_FORMAT;   // something else answers at 0x29
    running_.store(st == Status::OK);
    if (st != Status::OK) ESP_LOGE(kTag, "VL53L1X init failed (%u)", static_cast<unsigned>(st));
    return st;
}

bool TofVl53l1x::write(uint16_t reg, const uint8_t* data, size_t len) {
    uint8_t buf[2 + Vl53l1xUld::kDefaultConfigLen];
    if (!dev_ || len > Vl53l1xUld::kDefaultConfigLen) return false;
    buf[0] = static_cast<uint8_t>(reg >> 8);
    buf[1] = static_cast<uint8_t>(reg);
    std::memcpy(buf + 2, data, len);
    return i2c_master_transmit(dev_, buf, len + 2, kXferTimeoutMs) == ESP_OK;
}

bool TofVl53l1x::read(uint16_t reg, uint8_t* data, size_t len) {
    if (!dev_) return false;
    const uint8_t idx[2] = {static_cast<uint8_t>(reg >> 8), static_cast<uint8_t>(reg)};
    return i2c_master_transmit_receive(dev_, idx, 2, data, len, kXferTimeoutMs) == ESP_OK;
}

void TofVl53l1x::delayMs(uint32_t ms) { vTaskDelay(pdMS_TO_TICKS(ms ? ms : 1)); }

bool TofVl53l1x::latest(RangeReading& out) const {
    return mailbox_ && xQueuePeek(mailbox_, &out, 0) == pdTRUE;
}

void TofVl53l1x::taskLoop() {
    uint8_t error_streak = 0;
    uint32_t next_retry_ms = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(kPollMs));
        const uint32_t now = clock_.nowMs();
        if (!running_.load()) {
            // No reading is published, so ForwardStandoff goes to FAULT after 250 ms and stays there.
            if (static_cast<int32_t>(now - next_retry_ms) < 0) continue;
            next_retry_ms = now + kRetryMs;
            running_.store(uld_.init() == Status::OK);
            error_streak = 0;
            continue;
        }
        RangeStatus st = RangeStatus::ERROR;
        uint16_t mm = 0;
        bool io_error = false;
        if (uld_.poll(st, mm, io_error)) {
            error_streak = 0;
            const RangeReading r{++seq_, now, mm, st};
            xQueueOverwrite(mailbox_, &r);
        } else if (io_error) {
            io_errors_.fetch_add(1);
            if (++error_streak >= kErrorsForRestart) {
                ESP_LOGE(kTag, "VL53L1X stopped answering; restarting it");
                running_.store(false);
                next_retry_ms = now;
            }
        }
    }
}

}  // namespace tg
#endif
