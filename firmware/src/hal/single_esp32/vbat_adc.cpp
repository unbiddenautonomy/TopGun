#include "tg_build.h"
#if defined(TARGET_SINGLE_ESP32)
#include "vbat_adc.h"
#include "esp_adc/adc_cali_scheme.h"

namespace tg {

namespace {
constexpr adc_channel_t kChannel = ADC_CHANNEL_0;   // GPIO1
}

Status VbatAdc::begin() {
    adc_oneshot_unit_init_cfg_t unit{};
    unit.unit_id = ADC_UNIT_1;
    if (adc_oneshot_new_unit(&unit, &unit_) != ESP_OK) return Status::ERR_IO;
    adc_oneshot_chan_cfg_t ch{};
    ch.atten = ADC_ATTEN_DB_12;
    ch.bitwidth = ADC_BITWIDTH_12;
    if (adc_oneshot_config_channel(unit_, kChannel, &ch) != ESP_OK) return Status::ERR_IO;
    adc_cali_curve_fitting_config_t cc{};
    cc.unit_id = ADC_UNIT_1;
    cc.chan = kChannel;
    cc.atten = ADC_ATTEN_DB_12;
    cc.bitwidth = ADC_BITWIDTH_12;
    if (adc_cali_create_scheme_curve_fitting(&cc, &cali_) != ESP_OK) return Status::ERR_IO;
    return Status::OK;
}

Status VbatAdc::sampleMv(uint16_t& pin_mv_out) {
    int raw = 0, mv = 0;
    if (adc_oneshot_read(unit_, kChannel, &raw) != ESP_OK) return Status::ERR_IO;
    if (adc_cali_raw_to_voltage(cali_, raw, &mv) != ESP_OK) return Status::ERR_IO;
    pin_mv_out = static_cast<uint16_t>(mv < 0 ? 0 : (mv > 65535 ? 65535 : mv));
    return Status::OK;
}

uint16_t VbatAdc::packMv(uint16_t pin_mv, int32_t scale_ppm, int32_t offset_mv) {
    // Divider 100 kOhm over 33 kOhm: the pack is 133 / 33 times the pin voltage. GATE-2: scale and offset
    // come from the two-point calibration of Gate 2 test 6.
    const int64_t v = static_cast<int64_t>(pin_mv) * 133 * scale_ppm / 33 / 1000000 + offset_mv;
    return static_cast<uint16_t>(v < 0 ? 0 : (v > 65535 ? 65535 : v));
}

}  // namespace tg
#endif
