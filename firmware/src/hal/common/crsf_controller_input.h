#pragma once
#include "tg_build.h"
#if TG_FEATURE_PHYS_CTRL
#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "controller_input.h"
#include "crsf_codec.h"

namespace tg {

class CrsfControllerInput final : public IControllerInput {
public:
    struct Config { int uart_num; int rx_gpio; uint32_t baud; };
    // split: UART_NUM_2, TG_PIN_PHYS_RX (GPIO44), 420000.  single: UART_NUM_1, TG_PIN_PHYS_RX (GPIO43), 420000.
    CrsfControllerInput(const Config& cfg, const IClock& clock);
    Status begin() override;                      // UART driver with a 512-byte RX ring and no TX, plus a 1-deep sample mailbox
    bool   read(ControllerSample& out) override;  // xQueuePeek with no wait, then present is recomputed from the sample age
    void   taskLoop();                            // body of tg_phys. Never returns.
private:
    Config cfg_; const IClock& clock_; QueueHandle_t uart_events_ = nullptr, sample_mailbox_ = nullptr;
    CrsfCodec parser_; uint32_t frame_ms_[32] = {}; uint8_t frame_head_ = 0; uint8_t frame_count_ = 0;
};

}  // namespace tg
#endif
