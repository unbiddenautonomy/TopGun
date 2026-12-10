#pragma once
#include "tg_build.h"
#if defined(TARGET_SINGLE_ESP32)
#include <atomic>
#include <cstdint>
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "motor_output.h"

namespace tg {

class SingleEsp32DshotOutput final : public IMotorOutput {      // fills the role of SingleEsp32PwmOutput in the brief
public:
    struct Config { int gpio[4]; uint32_t resolution_hz; uint16_t bit_ticks, t1h_ticks, t0h_ticks; };
    // {TG_PIN_M1, TG_PIN_M2, TG_PIN_M3, TG_PIN_M4}, 40000000, 133, 100, 50
    explicit SingleEsp32DshotOutput(const Config& cfg);
    Status begin() override;                    // RMT setup of 4.4: four TX channels, bytes encoders, channels enabled
    Status writeDshot(const uint16_t value[4]) override;         // four rmt_transmit calls of 2 bytes each. ERR_IO if any call fails.
    Status sendCommand(uint8_t motor, uint16_t cmd, uint8_t repeat) override;
    void   killFromWatchdog() override;         // gpio_set_level(pin, 0), then esp_rom_gpio_connect_out_signal(pin, SIG_GPIO_OUT_IDX, false, false)
    uint32_t errorCount() const;
private:
    Status transmit(uint8_t motor, uint16_t frame);
    Config cfg_; rmt_channel_handle_t chan_[4] = {}; rmt_encoder_handle_t encoder_[4] = {}; uint8_t frame_bytes_[4][2] = {};
    std::atomic<uint32_t> errors_{0}; std::atomic<bool> killed_{false};
};

}  // namespace tg
#endif
