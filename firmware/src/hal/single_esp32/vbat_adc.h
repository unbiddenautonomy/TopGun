#pragma once
#include "tg_build.h"
#if defined(TARGET_SINGLE_ESP32)
#include <cstdint>
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_oneshot.h"
#include "tg_types.h"

namespace tg {

class VbatAdc {
public:
    Status begin();                             // ADC_UNIT_1 channel 0 (GPIO1), 12 dB attenuation, 12 bits, curve-fitting calibration
    Status sampleMv(uint16_t& pin_mv_out);      // one conversion, about 45 us
    static uint16_t packMv(uint16_t pin_mv, int32_t scale_ppm, int32_t offset_mv);   // pin_mv * 133 / 33 * scale_ppm / 1000000 + offset_mv
private:
    adc_oneshot_unit_handle_t unit_ = nullptr; adc_cali_handle_t cali_ = nullptr;
};

}  // namespace tg
#endif
