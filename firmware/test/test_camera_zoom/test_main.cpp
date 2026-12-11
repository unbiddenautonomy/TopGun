#include <unity.h>
#include "camera_zoom.h"

using namespace tg;

void setUp() {}
void tearDown() {}

static const uint16_t kPids[3] = {kSensorPidOV2640, kSensorPidOV3660, kSensorPidOV5640};

// Within 0.5 % of the expected length: the OV3660 binned rows are odd, so one row pair can round.
static void assertNear(int32_t expected, int32_t actual) {
    TEST_ASSERT_INT_WITHIN(expected / 200 + 1, expected, actual);
}

void test_profile_sizes() {
    uint16_t w = 0, h = 0;
    videoProfileSize(0, w, h); TEST_ASSERT_EQUAL_UINT16(320, w); TEST_ASSERT_EQUAL_UINT16(240, h);
    videoProfileSize(1, w, h); TEST_ASSERT_EQUAL_UINT16(640, w); TEST_ASSERT_EQUAL_UINT16(480, h);
    videoProfileSize(2, w, h); TEST_ASSERT_EQUAL_UINT16(800, w); TEST_ASSERT_EQUAL_UINT16(600, h);
    videoProfileSize(9, w, h); TEST_ASSERT_EQUAL_UINT16(640, w);
}

void test_unknown_sensor_has_no_window() {
    TEST_ASSERT_FALSE(cameraZoomSupported(0));
    TEST_ASSERT_FALSE(cameraZoomSupported(0x7725));      // OV7725
    TEST_ASSERT_FALSE(cameraZoomWindow(0x7725, 1).ok);
    TEST_ASSERT_FALSE(cameraNormalWindow(0, 1).ok);
    for (uint16_t pid : kPids) TEST_ASSERT_TRUE(cameraZoomSupported(pid));
}

// The normal windows reproduce what esp32-camera 2.2.0 set_framesize() writes.
void test_normal_windows_mirror_set_framesize() {
    SensorWindow n = cameraNormalWindow(kSensorPidOV2640, 0);
    TEST_ASSERT_TRUE(n.ok);
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(Ov2640Mode::CIF), n.start_x);
    TEST_ASSERT_EQUAL_INT32(400, n.total_x); TEST_ASSERT_EQUAL_INT32(296, n.total_y);
    n = cameraNormalWindow(kSensorPidOV2640, 2);
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(Ov2640Mode::SVGA), n.start_x);
    TEST_ASSERT_EQUAL_INT32(800, n.total_x); TEST_ASSERT_EQUAL_INT32(600, n.total_y);
    TEST_ASSERT_EQUAL_INT32(1600, n.area_w); TEST_ASSERT_EQUAL_INT32(1200, n.area_h);

    n = cameraNormalWindow(kSensorPidOV3660, 1);           // binned: offsets 8, 2 and totals 2300, 783
    TEST_ASSERT_TRUE(n.binning && n.scale);
    TEST_ASSERT_EQUAL_INT32(8, n.offset_x); TEST_ASSERT_EQUAL_INT32(2, n.offset_y);
    TEST_ASSERT_EQUAL_INT32(2300, n.total_x); TEST_ASSERT_EQUAL_INT32(783, n.total_y);
    TEST_ASSERT_EQUAL_INT32(2079, n.end_x); TEST_ASSERT_EQUAL_INT32(1547, n.end_y);

    n = cameraNormalWindow(kSensorPidOV5640, 2);           // binned, width 920 or less: totals 2060, 984
    TEST_ASSERT_TRUE(n.binning && n.scale);
    TEST_ASSERT_EQUAL_INT32(16, n.offset_x); TEST_ASSERT_EQUAL_INT32(8, n.offset_y);
    TEST_ASSERT_EQUAL_INT32(2060, n.total_x); TEST_ASSERT_EQUAL_INT32(984, n.total_y);
    TEST_ASSERT_EQUAL_INT32(2560, n.area_w); TEST_ASSERT_EQUAL_INT32(1920, n.area_h);
}

// Every sensor and profile: half the width and height of the normal field, the same centre, the same output size,
// and never fewer sensor pixels than output pixels.
void test_zoom_is_a_centred_half_crop_everywhere() {
    for (uint16_t pid : kPids) {
        for (uint8_t profile = 0; profile <= 2; ++profile) {
            const SensorWindow n = cameraNormalWindow(pid, profile);
            const SensorWindow z = cameraZoomWindow(pid, profile);
            TEST_ASSERT_TRUE(n.ok);
            TEST_ASSERT_TRUE(z.ok);
            assertNear(n.area_w / 2, z.area_w);
            assertNear(n.area_h / 2, z.area_h);
            TEST_ASSERT_EQUAL_INT32(n.centre_x2, z.centre_x2);
            TEST_ASSERT_EQUAL_INT32(n.centre_y2, z.centre_y2);
            TEST_ASSERT_EQUAL_INT32(n.output_x, z.output_x);
            TEST_ASSERT_EQUAL_INT32(n.output_y, z.output_y);
            const int32_t f = pid == kSensorPidOV2640 ? (z.start_x == static_cast<int32_t>(Ov2640Mode::SVGA) ? 2 : 1)
                                                      : (z.binning ? 2 : 1);
            TEST_ASSERT_GREATER_OR_EQUAL(z.output_x, z.area_w / f);
            TEST_ASSERT_GREATER_OR_EQUAL(z.output_y, z.area_h / f);
            TEST_ASSERT_TRUE(z.offset_x >= 0 && z.offset_y >= 0);
        }
    }
}

void test_ov2640_zoom_uses_the_next_finer_mode() {
    SensorWindow z = cameraZoomWindow(kSensorPidOV2640, 0);   // QVGA: SVGA mode, 400 x 296 at 200, 148
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(Ov2640Mode::SVGA), z.start_x);
    TEST_ASSERT_EQUAL_INT32(200, z.offset_x); TEST_ASSERT_EQUAL_INT32(148, z.offset_y);
    TEST_ASSERT_EQUAL_INT32(400, z.total_x); TEST_ASSERT_EQUAL_INT32(296, z.total_y);
    z = cameraZoomWindow(kSensorPidOV2640, 1);                // VGA: UXGA mode, 800 x 600 at 400, 300
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(Ov2640Mode::UXGA), z.start_x);
    TEST_ASSERT_EQUAL_INT32(400, z.offset_x); TEST_ASSERT_EQUAL_INT32(300, z.offset_y);
    TEST_ASSERT_EQUAL_INT32(800, z.total_x); TEST_ASSERT_EQUAL_INT32(600, z.total_y);
    TEST_ASSERT_EQUAL_INT32(640, z.output_x); TEST_ASSERT_EQUAL_INT32(480, z.output_y);
    TEST_ASSERT_EQUAL_INT32(0, z.total_x % 4);
}

void test_ov3660_and_ov5640_binning_and_scaling() {
    SensorWindow z = cameraZoomWindow(kSensorPidOV5640, 1);   // VGA: binned 640 x 480 crop, no scaling
    TEST_ASSERT_TRUE(z.binning);
    TEST_ASSERT_FALSE(z.scale);
    TEST_ASSERT_EQUAL_INT32(336, z.offset_x); TEST_ASSERT_EQUAL_INT32(248, z.offset_y);
    TEST_ASSERT_EQUAL_INT32(2060, z.total_x); TEST_ASSERT_EQUAL_INT32(984, z.total_y);
    z = cameraZoomWindow(kSensorPidOV5640, 2);                // SVGA: a binned crop would be 640 x 480, so full resolution
    TEST_ASSERT_FALSE(z.binning);
    TEST_ASSERT_TRUE(z.scale);
    TEST_ASSERT_EQUAL_INT32(672, z.offset_x); TEST_ASSERT_EQUAL_INT32(496, z.offset_y);
    TEST_ASSERT_EQUAL_INT32(2844, z.total_x); TEST_ASSERT_EQUAL_INT32(1968, z.total_y);
    z = cameraZoomWindow(kSensorPidOV3660, 0);                // QVGA: binned 512 x 386 crop
    TEST_ASSERT_TRUE(z.binning && z.scale);
    TEST_ASSERT_EQUAL_INT32(264, z.offset_x); TEST_ASSERT_EQUAL_INT32(194, z.offset_y);
    TEST_ASSERT_EQUAL_INT32(783, z.total_y);
    z = cameraZoomWindow(kSensorPidOV3660, 1);                // VGA: full resolution 1024 x 770
    TEST_ASSERT_FALSE(z.binning);
    TEST_ASSERT_EQUAL_INT32(528, z.offset_x); TEST_ASSERT_EQUAL_INT32(389, z.offset_y);
    TEST_ASSERT_EQUAL_INT32(1024, z.area_w); TEST_ASSERT_EQUAL_INT32(770, z.area_h);
    TEST_ASSERT_EQUAL_INT32(1564, z.total_y);
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_profile_sizes);
    RUN_TEST(test_unknown_sensor_has_no_window);
    RUN_TEST(test_normal_windows_mirror_set_framesize);
    RUN_TEST(test_zoom_is_a_centred_half_crop_everywhere);
    RUN_TEST(test_ov2640_zoom_uses_the_next_finer_mode);
    RUN_TEST(test_ov3660_and_ov5640_binning_and_scaling);
    return UNITY_END();
}
