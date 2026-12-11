#include "tg_build.h"
#if TG_FEATURE_PHYS_CTRL
#include "crsf_controller_input.h"
#include "driver/uart.h"
#include "hal_policy.h"

namespace tg {

namespace {
constexpr uint32_t kPresentMs = 100;
constexpr uint32_t kCountWindowMs = 200;
}

CrsfControllerInput::CrsfControllerInput(const Config& cfg, const IClock& clock) : cfg_(cfg), clock_(clock) {}

Status CrsfControllerInput::begin() {
    sample_mailbox_ = xQueueCreate(1, sizeof(ControllerSample));
    if (sample_mailbox_ == nullptr) return Status::ERR_NO_MEM;
    const uart_port_t port = static_cast<uart_port_t>(cfg_.uart_num);
    uart_config_t uc{};
    uc.baud_rate = static_cast<int>(cfg_.baud);
    uc.data_bits = UART_DATA_8_BITS;
    uc.parity = UART_PARITY_DISABLE;
    uc.stop_bits = UART_STOP_BITS_1;
    uc.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uc.source_clk = UART_SCLK_DEFAULT;
    if (uart_driver_install(port, 512, 0, 16, &uart_events_, 0) != ESP_OK) return Status::ERR_IO;
    if (uart_param_config(port, &uc) != ESP_OK) return Status::ERR_IO;
    // The transmit pin of the hook is reserved and stays unconfigured.
    if (uart_set_pin(port, UART_PIN_NO_CHANGE, cfg_.rx_gpio, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK)
        return Status::ERR_IO;
    return Status::OK;
}

bool CrsfControllerInput::read(ControllerSample& out) {
    if (sample_mailbox_ == nullptr || xQueuePeek(sample_mailbox_, &out, 0) != pdTRUE) {
        out = ControllerSample{};
        return false;
    }
    out.present = static_cast<uint32_t>(clock_.nowMs() - out.rx_ms) <= kPresentMs;
    return true;
}

void CrsfControllerInput::taskLoop() {
    const uart_port_t port = static_cast<uart_port_t>(cfg_.uart_num);
    uint8_t buf[128];
    for (;;) {
        uart_event_t ev{};
        if (xQueueReceive(uart_events_, &ev, portMAX_DELAY) != pdTRUE) continue;
        if (ev.type == UART_FIFO_OVF || ev.type == UART_BUFFER_FULL) {
            uart_flush_input(port);
            xQueueReset(uart_events_);
            parser_.reset();
            continue;
        }
        if (ev.type != UART_DATA) continue;
        size_t left = ev.size;
        while (left > 0) {
            const int n = uart_read_bytes(port, buf, left < sizeof buf ? left : sizeof buf, 0);
            if (n <= 0) break;
            left -= static_cast<size_t>(n);
            for (int i = 0; i < n; ++i) {
                uint8_t type = 0, plen = 0;
                const uint8_t* payload = nullptr;
                if (!parser_.feed(buf[i], type, payload, plen)) continue;
                if (type != static_cast<uint8_t>(CrsfCodec::FrameType::RC_CHANNELS)) continue;
                CrsfCodec::RcChannels rc{};
                if (CrsfCodec::decodeRcChannels(payload, plen, rc) != Status::OK) continue;
                const uint32_t now = clock_.nowMs();
                frame_ms_[frame_head_] = now;
                frame_head_ = static_cast<uint8_t>((frame_head_ + 1) % 32);
                if (frame_count_ < 32) ++frame_count_;
                uint8_t recent = 0;
                for (uint8_t k = 0; k < frame_count_; ++k)
                    if (static_cast<uint32_t>(now - frame_ms_[k]) <= kCountWindowMs) ++recent;
                ControllerSample s{};
                controllerFromChannels(rc.us, s);
                s.present = true;
                s.frames_200ms = recent;
                s.rx_ms = now;
                xQueueOverwrite(sample_mailbox_, &s);
            }
        }
    }
}

}  // namespace tg
#endif
