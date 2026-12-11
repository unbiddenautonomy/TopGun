#pragma once
// Pure rules used by the hardware layer, kept in core/ so the host tests cover them:
// CRSF RC channels per motor gate (3.3.4, 4.5), the physical controller channel mapping (5.7),
// FC attitude signs (FC_ATT_SIGNS), video profile resolution (5.7 tg_video step 4), and the Wi-Fi channel pick (0.2).
#include <cstddef>
#include <cstdint>
#include "controller_input.h"
#include "tg_types.h"

namespace tg {

// ---- Split target: CRSF RC channels in microseconds, CH1..CH16 ----
constexpr uint32_t kGyroCalFrameMs = 600;       // gyro calibration stick frame duration (3.3.3)
void rcDisarmedChannels(uint16_t ch_us[16]);                         // 1500 1500 988 1500 1000 1800 1000 1000, rest 1500
void rcArmedIdleChannels(uint16_t ch_us[16]);                        // disarmed frame with CH5 1800
void rcGyroCalChannels(uint16_t ch_us[16]);                          // 1500 988 988 988 1000 1800 1000 1000, rest 1500
void rcFlightChannels(const AttitudeSetpoint& sp, uint16_t ch_us[16]);   // formulas of 4.5
// Frame for one write(): estop or STOP gives the disarmed frame (or the gyro-cal frame while gyro_cal_active),
// IDLE the armed-idle frame, RUN the flight frame.
void rcChannelsFor(MotorGate gate, bool estop, bool gyro_cal_active, const AttitudeSetpoint& sp, uint16_t ch_us[16]);

// FC_ATT_SIGNS: bit 0 negates roll, bit 1 pitch, bit 2 yaw.
void applyAttSigns(uint8_t signs, float& roll_rad, float& pitch_rad, float& yaw_rad);
float wrapPi(float a_rad);

// ---- Physical controller hook: channel mapping of 5.7 ----
constexpr float kPhysDeadband = 0.04f;
constexpr uint16_t kPhysSwitchUs = 1700;
// Fills roll, pitch, yaw, throttle, arm_switch, override_active, estop. present, frames_200ms, rx_ms are left to the caller.
void controllerFromChannels(const uint16_t ch_us[16], ControllerSample& out);

// ---- Video profile resolution (tg_video step 4) ----
struct VideoSettings { uint8_t profile; uint8_t fps_cap; uint8_t jpeg_quality; uint8_t zoom; };   // zoom 1 or 2 (I-25)
VideoSettings resolveVideo(const VideoControl& vc);
uint32_t frameIntervalMs(uint8_t fps_cap);      // 1000 / cap, 0 for cap 0

// ---- Wi-Fi channel pick: the channel in {1, 6, 11} with the lowest summed linear RSSI power ----
// Each access point found by the scan counts towards every candidate whose 20 MHz channel overlaps its primary channel
// (primary channels 4 or fewer apart).
uint8_t pickQuietChannel(const uint8_t* primary, const int8_t* rssi_dbm, size_t n);

}  // namespace tg
