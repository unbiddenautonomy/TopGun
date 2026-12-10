#pragma once
// Sensor-to-body conversion and the calibration window of TARGET_SINGLE_ESP32 (blueprint 4.2 and 3.3.3).
// Hardware-agnostic so the host tests cover it. Icm42688 and SingleEsp32FlightControl use these.
#include <cstdint>
#include "tg_types.h"

namespace tg {

struct Mat3 { float m[3][3]; };

Mat3 mat3Identity();
Mat3 mat3Mul(const Mat3& a, const Mat3& b);
Vec3 mat3Apply(const Mat3& a, const Vec3& v);
Mat3 rotX(float a_rad);                         // [1 0 0; 0 c -s; 0 s c]
Mat3 rotY(float a_rad);                         // [c 0 s; 0 1 0; -s 0 c]
Mat3 imuAlignMatrix(uint8_t code);              // A[IMU_ALIGN], table of 4.2. Codes above 7 give code 0.
// M = Ry(LEVEL_TRIM_PITCH) * Rx(LEVEL_TRIM_ROLL) * A[IMU_ALIGN]
Mat3 imuBodyMatrix(uint8_t align_code, float trim_roll_rad, float trim_pitch_rad);
// LEVEL_TRIM_ROLL = atan2(-f_y, -f_z), LEVEL_TRIM_PITCH = atan2(f_x, sqrt(f_y^2 + f_z^2))
void levelTrimFromForce(const Vec3& f_mean_g, float& roll_rad, float& pitch_rad);
float vec3Norm(const Vec3& v);

// ICM-42688-P burst from register 0x1D: 14 bytes, big-endian int16: temperature, accel X Y Z, gyro X Y Z.
struct ImuRaw { int16_t temp, ax, ay, az, gx, gy, gz; };
ImuRaw decodeIcmBurst(const uint8_t d[14]);
constexpr float kIcmGyroLsbPerDps = 16.4f;      // +-2000 deg/s
constexpr float kIcmAccelLsbPerG = 2048.0f;     // +-16 g
void icmRawToSi(const ImuRaw& r, Vec3& gyro_rad_s, Vec3& accel_g, float& temp_c);   // temp = raw / 132.48 + 25

namespace cal_detail {
constexpr uint8_t NONE = 0, MOTION = 1, ACCEL_NORM = 2, FC_TELEMETRY = 3, TRIM_TOO_LARGE = 4;
}

struct CalWindowResult {
    Vec3  gyro_mean_rad_s;        // window mean of the aligned gyro: the bias
    Vec3  accel_mean_g;           // window mean of the aligned specific force
    float trim_roll_rad, trim_pitch_rad;   // ACCEL_LEVEL only
};

// Stillness window of 3.3.3: 2000 consecutive samples in which, on every axis, gyro peak-to-peak is 0.035 rad/s or less,
// and the mean accelerometer norm is 0.9 g to 1.1 g. Movement restarts the window. ACCEL_LEVEL also needs both trim
// angles within 5 degrees. Samples are aligned by A[IMU_ALIGN] alone, before level trim and bias.
class StillnessCalibrator {
public:
    static constexpr uint32_t kWindowSamples = 2000;
    static constexpr float    kGyroP2pRadS = 0.035f;
    static constexpr float    kNormMinG = 0.9f, kNormMaxG = 1.1f;
    static constexpr float    kTrimMaxRad = 0.0872665f;   // 5 degrees

    void    start(CalKind kind);
    void    cancel();
    bool    running() const { return running_; }
    CalKind kind() const { return kind_; }
    uint8_t failDetail() const { return detail_; }   // reason of the most recent restart, 0 when none
    // True when this sample completed a passing window. The calibrator then stops.
    bool    step(const Vec3& gyro_a_rad_s, const Vec3& accel_a_g, CalWindowResult& out);
private:
    void restart(const Vec3& g, const Vec3& a);
    bool running_ = false; CalKind kind_ = CalKind::NONE; uint8_t detail_ = 0;
    uint32_t n_ = 0; Vec3 gmin_{}, gmax_{}; double gsum_[3] = {0, 0, 0}, asum_[3] = {0, 0, 0}, norm_sum_ = 0.0;
};

}  // namespace tg
