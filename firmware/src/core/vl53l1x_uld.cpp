// The default configuration, the status table, and the register sequence below come from ST's VL53L1X Ultra Lite
// Driver (vl53l1x_api.c, STSW-IMG009), which ST dual-licenses; it is used here under its BSD 3-clause option:
//
// Copyright (c) 2017, STMicroelectronics - All Rights Reserved
//
// License terms: BSD 3-clause "New" or "Revised" License.
//
// Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
// following conditions are met:
// 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the
//    following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
//    following disclaimer in the documentation and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
//    products derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
// INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
// WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
// USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
#include "vl53l1x_uld.h"

namespace tg {
namespace {
constexpr uint16_t kVhvConfigTimeoutMacropLoopBound = 0x0008;
constexpr uint16_t kGpioHvMuxCtrl = 0x0030;
constexpr uint16_t kGpioTioHvStatus = 0x0031;
constexpr uint16_t kPhasecalConfigTimeoutMacrop = 0x004B;
constexpr uint16_t kRangeConfigTimeoutMacropAHi = 0x005E;
constexpr uint16_t kRangeConfigVcselPeriodA = 0x0060;
constexpr uint16_t kRangeConfigTimeoutMacropBHi = 0x0061;
constexpr uint16_t kRangeConfigVcselPeriodB = 0x0063;
constexpr uint16_t kRangeConfigValidPhaseHigh = 0x0069;
constexpr uint16_t kSystemIntermeasurementPeriod = 0x006C;
constexpr uint16_t kSdConfigWoiSd0 = 0x0078;
constexpr uint16_t kSdConfigInitialPhaseSd0 = 0x007A;
constexpr uint16_t kSystemInterruptClear = 0x0086;
constexpr uint16_t kSystemModeStart = 0x0087;
constexpr uint16_t kResultRangeStatus = 0x0089;
constexpr uint16_t kResultFinalRangeMmSd0 = 0x0096;
constexpr uint16_t kResultOscCalibrateVal = 0x00DE;
constexpr uint16_t kFirmwareSystemStatus = 0x00E5;
constexpr uint16_t kIdentificationModelId = 0x010F;

// status_rtn of the ULD: RESULT__RANGE_STATUS bits 0-4 to the ULD range status (255: none).
constexpr uint8_t kStatusRtn[24] = {255, 255, 255, 5, 2, 4, 1, 7, 3, 0, 255, 255, 9, 13, 255, 255, 255, 255, 10, 6,
                                    255, 255, 11, 12};
}  // namespace

// VL51L1X_DEFAULT_CONFIGURATION of the ULD, registers 0x2D to 0x87. 0x2E is 0x01: I2C pulled up to 3V3 (AVDD).
const uint8_t Vl53l1xUld::kDefaultConfig[kDefaultConfigLen] = {
    0x00, 0x01, 0x00, 0x01, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00,   // 0x2D
    0x00, 0xFF, 0x00, 0x0F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0B, 0x00, 0x00, 0x02, 0x0A, 0x21,   // 0x3D
    0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xC8, 0x00, 0x00, 0x38, 0xFF, 0x01, 0x00, 0x08, 0x00,   // 0x4D
    0x00, 0x01, 0xCC, 0x0F, 0x01, 0xF1, 0x0D, 0x01, 0x68, 0x00, 0x80, 0x08, 0xB8, 0x00, 0x00, 0x00,   // 0x5D
    0x00, 0x0F, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x0F, 0x0D, 0x0E, 0x0E, 0x00,   // 0x6D
    0x00, 0x02, 0xC7, 0xFF, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00,                                 // 0x7D
};

bool Vl53l1xUld::wr8(uint16_t reg, uint8_t v) { return bus_.write(reg, &v, 1); }
bool Vl53l1xUld::wr16(uint16_t reg, uint16_t v) {
    const uint8_t b[2] = {static_cast<uint8_t>(v >> 8), static_cast<uint8_t>(v)};
    return bus_.write(reg, b, 2);
}
bool Vl53l1xUld::wr32(uint16_t reg, uint32_t v) {
    const uint8_t b[4] = {static_cast<uint8_t>(v >> 24), static_cast<uint8_t>(v >> 16), static_cast<uint8_t>(v >> 8),
                          static_cast<uint8_t>(v)};
    return bus_.write(reg, b, 4);
}
bool Vl53l1xUld::rd8(uint16_t reg, uint8_t& v) { return bus_.read(reg, &v, 1); }
bool Vl53l1xUld::rd16(uint16_t reg, uint16_t& v) {
    uint8_t b[2] = {};
    if (!bus_.read(reg, b, 2)) return false;
    v = static_cast<uint16_t>(b[0] << 8 | b[1]);
    return true;
}

bool Vl53l1xUld::dataReady(bool& ready) {
    uint8_t mux = 0, tio = 0;
    if (!rd8(kGpioHvMuxCtrl, mux) || !rd8(kGpioTioHvStatus, tio)) return false;
    const uint8_t active_level = (mux & 0x10) ? 0 : 1;        // bit 4 set: active-low interrupt
    ready = (tio & 0x01) == active_level;
    return true;
}

Status Vl53l1xUld::init() {
    // VL53L1X_BootState: firmware booted.
    uint8_t booted = 0;
    for (int i = 0; i < 100 && !(booted & 0x01); ++i) {
        if (!rd8(kFirmwareSystemStatus, booted)) booted = 0;
        if (!(booted & 0x01)) bus_.delayMs(1);
    }
    if (!(booted & 0x01)) return Status::ERR_TIMEOUT;
    uint16_t id = 0;
    if (!rd16(kIdentificationModelId, id)) return Status::ERR_IO;
    if (id != kModelId) return Status::ERR_NOT_FOUND;

    // VL53L1X_SensorInit: the default configuration, one ranging to run VHV, then the VHV settings.
    if (!bus_.write(0x002D, kDefaultConfig, kDefaultConfigLen)) return Status::ERR_IO;
    if (!wr8(kSystemModeStart, 0x40)) return Status::ERR_IO;
    bool ready = false;
    for (int i = 0; i < 200 && !ready; ++i) {
        if (!dataReady(ready)) return Status::ERR_IO;
        if (!ready) bus_.delayMs(1);
    }
    if (!ready) return Status::ERR_TIMEOUT;
    if (!wr8(kSystemInterruptClear, 0x01) || !wr8(kSystemModeStart, 0x00)) return Status::ERR_IO;
    if (!wr8(kVhvConfigTimeoutMacropLoopBound, 0x09) || !wr8(0x000B, 0x00)) return Status::ERR_IO;   // two VHV bounds

    // VL53L1X_SetDistanceMode(2): long, up to about 4 m indoors.
    if (!wr8(kPhasecalConfigTimeoutMacrop, 0x0A) || !wr8(kRangeConfigVcselPeriodA, 0x0F) ||
        !wr8(kRangeConfigVcselPeriodB, 0x0D) || !wr8(kRangeConfigValidPhaseHigh, 0xB8) ||
        !wr16(kSdConfigWoiSd0, 0x0F0D) || !wr16(kSdConfigInitialPhaseSd0, 0x0E0E))
        return Status::ERR_IO;
    // VL53L1X_SetTimingBudgetInMs(33) in long mode.
    if (!wr16(kRangeConfigTimeoutMacropAHi, 0x0060) || !wr16(kRangeConfigTimeoutMacropBHi, 0x006E)) return Status::ERR_IO;
    // VL53L1X_SetInterMeasurementInMs(33): oscillator ticks times 1.075.
    uint16_t clock_pll = 0;
    if (!rd16(kResultOscCalibrateVal, clock_pll)) return Status::ERR_IO;
    clock_pll &= 0x3FF;
    if (!wr32(kSystemIntermeasurementPeriod, static_cast<uint32_t>(clock_pll) * kInterMeasurementMs * 1075u / 1000u))
        return Status::ERR_IO;
    // VL53L1X_StartRanging.
    if (!wr8(kSystemModeStart, 0x40)) return Status::ERR_IO;
    return Status::OK;
}

RangeStatus Vl53l1xUld::classify(uint8_t range_status_reg) {
    const uint8_t raw = range_status_reg & 0x1F;
    const uint8_t uld = raw < sizeof kStatusRtn ? kStatusRtn[raw] : 255;
    if (uld == 0) return RangeStatus::OK;
    if (uld == 2 || uld == 4) return RangeStatus::NO_TARGET;
    return RangeStatus::ERROR;
}

bool Vl53l1xUld::poll(RangeStatus& status, uint16_t& range_mm, bool& io_error) {
    io_error = false;
    bool ready = false;
    if (!dataReady(ready)) {
        io_error = true;
        return false;
    }
    if (!ready) return false;
    // RESULT__RANGE_STATUS (0x89) to RESULT__FINAL_CROSSTALK_CORRECTED_RANGE_MM_SD0 (0x96, 0x97) in one read.
    uint8_t r[kResultFinalRangeMmSd0 - kResultRangeStatus + 2] = {};
    if (!bus_.read(kResultRangeStatus, r, sizeof r) || !wr8(kSystemInterruptClear, 0x01)) {
        io_error = true;
        return false;
    }
    status = classify(r[0]);
    const size_t at = kResultFinalRangeMmSd0 - kResultRangeStatus;
    range_mm = static_cast<uint16_t>(r[at] << 8 | r[at + 1]);
    return true;
}

}  // namespace tg
