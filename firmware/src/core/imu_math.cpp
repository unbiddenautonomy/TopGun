#include "imu_math.h"
#include <cmath>

namespace tg {

Mat3 mat3Identity() { return Mat3{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}; }

Mat3 mat3Mul(const Mat3& a, const Mat3& b) {
    Mat3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            float s = 0.0f;
            for (int k = 0; k < 3; ++k) s += a.m[i][k] * b.m[k][j];
            r.m[i][j] = s;
        }
    return r;
}

Vec3 mat3Apply(const Mat3& a, const Vec3& v) {
    return Vec3{a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
                a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
                a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z};
}

Mat3 rotX(float a) {
    const float c = std::cos(a), s = std::sin(a);
    return Mat3{{{1, 0, 0}, {0, c, -s}, {0, s, c}}};
}

Mat3 rotY(float a) {
    const float c = std::cos(a), s = std::sin(a);
    return Mat3{{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}};
}

Mat3 imuAlignMatrix(uint8_t code) {
    // Rows give body X, Y, Z as combinations of the sensor axes (x_s, y_s, z_s).
    static const Mat3 kTable[8] = {
        {{{1, 0, 0}, {0, -1, 0}, {0, 0, -1}}},    // 0 chip up, +X forward:  x, -y, -z
        {{{0, 1, 0}, {1, 0, 0}, {0, 0, -1}}},     // 1 chip up, +X right:    y,  x, -z
        {{{-1, 0, 0}, {0, 1, 0}, {0, 0, -1}}},    // 2 chip up, +X back:    -x,  y, -z
        {{{0, -1, 0}, {-1, 0, 0}, {0, 0, -1}}},   // 3 chip up, +X left:    -y, -x, -z
        {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}},      // 4 chip down, +X forward: x,  y,  z
        {{{0, -1, 0}, {1, 0, 0}, {0, 0, 1}}},     // 5 chip down, +X right:  -y,  x,  z
        {{{-1, 0, 0}, {0, -1, 0}, {0, 0, 1}}},    // 6 chip down, +X back:   -x, -y,  z
        {{{0, 1, 0}, {-1, 0, 0}, {0, 0, 1}}},     // 7 chip down, +X left:    y, -x,  z
    };
    return kTable[code > 7 ? 0 : code];
}

Mat3 imuBodyMatrix(uint8_t align_code, float trim_roll_rad, float trim_pitch_rad) {
    return mat3Mul(mat3Mul(rotY(trim_pitch_rad), rotX(trim_roll_rad)), imuAlignMatrix(align_code));
}

void levelTrimFromForce(const Vec3& f, float& roll_rad, float& pitch_rad) {
    roll_rad = std::atan2(-f.y, -f.z);
    pitch_rad = std::atan2(f.x, std::sqrt(f.y * f.y + f.z * f.z));
}

float vec3Norm(const Vec3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }

ImuRaw decodeIcmBurst(const uint8_t d[14]) {
    auto be = [d](int i) { return static_cast<int16_t>(static_cast<uint16_t>((d[i] << 8) | d[i + 1])); };
    return ImuRaw{be(0), be(2), be(4), be(6), be(8), be(10), be(12)};
}

void icmRawToSi(const ImuRaw& r, Vec3& g, Vec3& a, float& temp_c) {
    constexpr float kG = 3.14159265358979323846f / 180.0f / kIcmGyroLsbPerDps;
    constexpr float kA = 1.0f / kIcmAccelLsbPerG;
    g = Vec3{r.gx * kG, r.gy * kG, r.gz * kG};
    a = Vec3{r.ax * kA, r.ay * kA, r.az * kA};
    temp_c = static_cast<float>(r.temp) / 132.48f + 25.0f;
}

void StillnessCalibrator::start(CalKind kind) {
    running_ = true;
    kind_ = kind;
    detail_ = cal_detail::NONE;
    n_ = 0;
}

void StillnessCalibrator::cancel() {
    running_ = false;
    kind_ = CalKind::NONE;
    n_ = 0;
}

void StillnessCalibrator::restart(const Vec3& g, const Vec3& a) {
    n_ = 1;
    gmin_ = g;
    gmax_ = g;
    gsum_[0] = g.x; gsum_[1] = g.y; gsum_[2] = g.z;
    asum_[0] = a.x; asum_[1] = a.y; asum_[2] = a.z;
    norm_sum_ = vec3Norm(a);
}

bool StillnessCalibrator::step(const Vec3& g, const Vec3& a, CalWindowResult& out) {
    if (!running_) return false;
    if (n_ == 0) { restart(g, a); return false; }

    Vec3 mn{std::fmin(gmin_.x, g.x), std::fmin(gmin_.y, g.y), std::fmin(gmin_.z, g.z)};
    Vec3 mx{std::fmax(gmax_.x, g.x), std::fmax(gmax_.y, g.y), std::fmax(gmax_.z, g.z)};
    if (mx.x - mn.x > kGyroP2pRadS || mx.y - mn.y > kGyroP2pRadS || mx.z - mn.z > kGyroP2pRadS) {
        detail_ = cal_detail::MOTION;
        restart(g, a);                    // movement restarts the window at this sample
        return false;
    }
    gmin_ = mn;
    gmax_ = mx;
    gsum_[0] += g.x; gsum_[1] += g.y; gsum_[2] += g.z;
    asum_[0] += a.x; asum_[1] += a.y; asum_[2] += a.z;
    norm_sum_ += vec3Norm(a);
    ++n_;
    if (n_ < kWindowSamples) return false;

    const double inv = 1.0 / static_cast<double>(n_);
    const float norm_mean = static_cast<float>(norm_sum_ * inv);
    CalWindowResult r{};
    r.gyro_mean_rad_s = Vec3{static_cast<float>(gsum_[0] * inv), static_cast<float>(gsum_[1] * inv),
                             static_cast<float>(gsum_[2] * inv)};
    r.accel_mean_g = Vec3{static_cast<float>(asum_[0] * inv), static_cast<float>(asum_[1] * inv),
                          static_cast<float>(asum_[2] * inv)};
    n_ = 0;                               // the next sample starts a new window if this one fails
    if (norm_mean < kNormMinG || norm_mean > kNormMaxG) {
        detail_ = cal_detail::ACCEL_NORM;
        return false;
    }
    if (kind_ == CalKind::ACCEL_LEVEL) {
        levelTrimFromForce(r.accel_mean_g, r.trim_roll_rad, r.trim_pitch_rad);
        if (std::fabs(r.trim_roll_rad) > kTrimMaxRad || std::fabs(r.trim_pitch_rad) > kTrimMaxRad) {
            detail_ = cal_detail::TRIM_TOO_LARGE;
            return false;
        }
    }
    out = r;
    running_ = false;
    detail_ = cal_detail::NONE;
    return true;
}

}  // namespace tg
