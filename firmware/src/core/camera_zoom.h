#pragma once
// I-25 digital zoom by sensor windowing. A 2x window is a centred crop of half the width and half the height of the
// field the profile normally shows, read out at the same output size, so the JPEG size and the video profiles stay as
// they are. The windows are arguments of esp32-camera's sensor_t::set_res_raw().
//
// Every constant comes from esp32-camera 2.2.0 itself: the 4:3 row of each sensor's ratio_table
// (sensors/private_include/ov2640_settings.h, ov3660_settings.h, ov5640_settings.h) and the rules of each sensor's
// set_framesize() (sensors/ov2640.c, ov3660.c, ov5640.c). cameraNormalWindow() mirrors set_framesize() so the host
// tests can check that the 2x window covers exactly half of it and keeps its centre. Nothing here was run on a
// camera: GATE-3 (docs/hardware_gated_values.md) checks the image, the field of view, and the frame rate per sensor.
#include <cstdint>

namespace tg {

constexpr uint16_t kSensorPidOV2640 = 0x26, kSensorPidOV3660 = 0x3660, kSensorPidOV5640 = 0x5640;

// OV2640 DSP modes of esp32-camera (ov2640_sensor_mode_t): the sensor readout the window is taken from.
enum class Ov2640Mode : uint8_t { UXGA = 0, SVGA = 1, CIF = 2 };

struct SensorWindow {
    bool    ok;                              // false: no window for this sensor or profile
    // set_res_raw() arguments, in its order. OV2640 reads start_x as the DSP mode and ignores start_y, end_x, end_y,
    // and binning; offset_x, offset_y, total_x, total_y are its window in the mode's own pixels.
    int32_t start_x, start_y, end_x, end_y;
    int32_t offset_x, offset_y, total_x, total_y;
    int32_t output_x, output_y;
    bool    scale, binning;
    // Geometry, in full-resolution sensor pixels: the area read into the image and its centre.
    int32_t area_w, area_h;
    int32_t centre_x2, centre_y2;            // twice the centre, so odd sizes stay exact
};

void         videoProfileSize(uint8_t profile, uint16_t& w, uint16_t& h);    // 0 QVGA, 1 VGA, 2 SVGA (others: VGA)
bool         cameraZoomSupported(uint16_t sensor_pid);
SensorWindow cameraNormalWindow(uint16_t sensor_pid, uint8_t profile);        // what set_framesize() sets
SensorWindow cameraZoomWindow(uint16_t sensor_pid, uint8_t profile);          // the 2x window

}  // namespace tg
