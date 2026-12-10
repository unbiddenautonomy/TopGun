#pragma once
// Small filters shared by the shaper, the battery monitor, and the single-target control loop (blueprint 5.6).
#include <cstddef>
#include <cstdint>

namespace tg {

constexpr float kPi = 3.14159265358979323846f;

class Pt1 {                                   // y += a * (x - y),  a = dt / (dt + 1 / (2 * pi * fc))
public:
    void setCutoff(float fc_hz, float dt_s) {
        if (fc_hz <= 0.0f || dt_s <= 0.0f) { a_ = 1.0f; return; }
        a_ = dt_s / (dt_s + 1.0f / (2.0f * kPi * fc_hz));
    }
    float apply(float x) { y_ += a_ * (x - y_); return y_; }
    void  reset(float y) { y_ = y; }
    float value() const { return y_; }
    float alpha() const { return a_; }
private:
    float a_ = 1.0f, y_ = 0.0f;
};

class SlewLimiter {                           // the output moves toward the target by at most rate * dt per call
public:
    float apply(float target, float rate_up_per_s, float rate_down_per_s, float dt_s) {
        const float up = rate_up_per_s * dt_s;
        const float down = rate_down_per_s * dt_s;
        if (target > y_ + up) y_ += up;
        else if (target < y_ - down) y_ -= down;
        else y_ = target;
        return y_;
    }
    void  reset(float y) { y_ = y; }
    float value() const { return y_; }
private:
    float y_ = 0.0f;
};

template <size_t N> class Boxcar {            // mean of the last N samples. N is 16 for the battery ADC.
public:
    void push(float x) {
        if (count_ == N) sum_ -= buf_[head_]; else ++count_;
        buf_[head_] = x;
        sum_ += x;
        head_ = (head_ + 1) % N;
    }
    float mean() const { return count_ == 0 ? 0.0f : sum_ / static_cast<float>(count_); }   // over the samples pushed so far
    bool  full() const { return count_ == N; }
    void  reset() { sum_ = 0.0f; count_ = 0; head_ = 0; }
private:
    float buf_[N] = {}; float sum_ = 0.0f; size_t count_ = 0, head_ = 0;
};

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace tg
