#include "tg_build.h"
#if defined(TARGET_SINGLE_ESP32)
#include "single_esp32_dshot_output.h"
#include "driver/gpio.h"
#include "dshot_frame.h"
#include "esp_rom_gpio.h"
#include "esp_rom_sys.h"
#include "soc/gpio_sig_map.h"

namespace tg {

SingleEsp32DshotOutput::SingleEsp32DshotOutput(const Config& cfg) : cfg_(cfg) {}

Status SingleEsp32DshotOutput::begin() {
    for (int i = 0; i < 4; ++i) {
        rmt_tx_channel_config_t tc{};
        tc.gpio_num = static_cast<gpio_num_t>(cfg_.gpio[i]);
        tc.clk_src = RMT_CLK_SRC_DEFAULT;
        tc.resolution_hz = cfg_.resolution_hz;
        tc.mem_block_symbols = 48;
        tc.trans_queue_depth = 1;
        if (rmt_new_tx_channel(&tc, &chan_[i]) != ESP_OK) return Status::ERR_IO;

        // DShot300 at 40 MHz: bit period 133 ticks. Bit 1 is high 100 ticks, bit 0 high 50 ticks. MSB first.
        rmt_bytes_encoder_config_t ec{};
        ec.bit0.level0 = 1;
        ec.bit0.duration0 = cfg_.t0h_ticks;
        ec.bit0.level1 = 0;
        ec.bit0.duration1 = static_cast<uint16_t>(cfg_.bit_ticks - cfg_.t0h_ticks);
        ec.bit1.level0 = 1;
        ec.bit1.duration0 = cfg_.t1h_ticks;
        ec.bit1.level1 = 0;
        ec.bit1.duration1 = static_cast<uint16_t>(cfg_.bit_ticks - cfg_.t1h_ticks);
        ec.flags.msb_first = 1;
        if (rmt_new_bytes_encoder(&ec, &encoder_[i]) != ESP_OK) return Status::ERR_IO;
        if (rmt_enable(chan_[i]) != ESP_OK) return Status::ERR_IO;   // the line idles low
    }
    return Status::OK;
}

Status SingleEsp32DshotOutput::transmit(uint8_t motor, uint16_t frame) {
    frame_bytes_[motor][0] = static_cast<uint8_t>(frame >> 8);
    frame_bytes_[motor][1] = static_cast<uint8_t>(frame & 0xFF);
    rmt_transmit_config_t tx{};
    tx.loop_count = 0;
    tx.flags.eot_level = 0;
    tx.flags.queue_nonblocking = 1;
    if (rmt_transmit(chan_[motor], encoder_[motor], frame_bytes_[motor], 2, &tx) != ESP_OK) {
        errors_.fetch_add(1);
        return Status::ERR_IO;
    }
    return Status::OK;
}

Status SingleEsp32DshotOutput::writeDshot(const uint16_t value[4]) {
    if (killed_.load()) return Status::OK;   // the watchdog owns the pins now
    Status result = Status::OK;
    for (uint8_t i = 0; i < 4; ++i) {
        const uint16_t v = value[i] == 0 ? 0 : (value[i] < 48 ? 48 : (value[i] > 2047 ? 2047 : value[i]));
        if (transmit(i, dshotFrame(v, false)) != Status::OK) result = Status::ERR_IO;
    }
    return result;
}

Status SingleEsp32DshotOutput::sendCommand(uint8_t motor, uint16_t cmd, uint8_t repeat) {
    if (motor > 3 || cmd < 1 || cmd > 47) return Status::ERR_ARG;
    if (killed_.load()) return Status::ERR_STATE;
    for (uint8_t r = 0; r < repeat; ++r) {
        if (r > 0) esp_rom_delay_us(1000);
        if (transmit(motor, dshotFrame(cmd, true)) != Status::OK) return Status::ERR_IO;
    }
    return Status::OK;
}

void SingleEsp32DshotOutput::killFromWatchdog() {
    killed_.store(true);
    for (int i = 0; i < 4; ++i) {
        gpio_set_level(static_cast<gpio_num_t>(cfg_.gpio[i]), 0);
        esp_rom_gpio_connect_out_signal(static_cast<uint32_t>(cfg_.gpio[i]), SIG_GPIO_OUT_IDX, false, false);
    }
}

uint32_t SingleEsp32DshotOutput::errorCount() const { return errors_.load(); }

}  // namespace tg
#endif
