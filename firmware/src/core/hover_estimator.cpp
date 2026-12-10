#include "hover_estimator.h"

#include <cmath>

#include "filters.h"

namespace tg {

void HoverEstimator::configure(float h0) {
    h0_ = h0;
    est_ = h0;
    gated_ms_ = 0;
    gated_acc_ms_ = 0.0f;
}

void HoverEstimator::onTakeoff() {
    est_ = h0_;
    gated_ms_ = 0;
    gated_acc_ms_ = 0.0f;
}

void HoverEstimator::step(const HoverInput& in, float dt_s) {
    // Vario history: one entry per new barometric sample.
    if (in.alt_valid && in.alt_sample_count != last_alt_count_) {
        last_alt_count_ = in.alt_sample_count;
        for (int i = 3; i > 0; --i) {
            alt_hist_cm_[i] = alt_hist_cm_[i - 1];
            alt_hist_ms_[i] = alt_hist_ms_[i - 1];
        }
        alt_hist_cm_[0] = in.alt_cm;
        alt_hist_ms_[0] = in.now_ms;
        if (alt_n_ < 4) ++alt_n_;
    }

    bool vertical_steady = true;
    float tau = 4.0f;
    if (in.inertial_valid) {
        vertical_steady = std::fabs(in.a_up_g - 1.0f) < 0.05f;
        tau = 1.0f;
    } else if (in.alt_valid) {
        tau = 1.0f;
        vertical_steady = false;
        if (alt_n_ >= 4) {
            const uint32_t elapsed_ms = alt_hist_ms_[0] - alt_hist_ms_[3];
            if (elapsed_ms > 0) {
                const float vario = (static_cast<float>(alt_hist_cm_[0] - alt_hist_cm_[3]) / 100.0f) /
                                    (static_cast<float>(elapsed_ms) / 1000.0f);
                vertical_steady = std::fabs(vario) < 0.2f;
            }
        }
    }

    const bool flying = in.state == FlightState::MANUAL_FLIGHT || in.state == FlightState::ASSISTED_TRACKING;
    const bool gate = flying && in.flight_time_ms >= 1500 && in.tilt_rad <= 0.175f &&
                      (!in.thr_relative || std::fabs(in.c) <= 0.40f) &&
                      in.thr_pre_tilt >= 0.80f * h0_ && in.thr_pre_tilt <= 1.50f * h0_ && vertical_steady;
    if (gate) {
        est_ += (dt_s / tau) * (in.thr_pre_tilt - est_);
        gated_acc_ms_ += dt_s * 1000.0f;
        if (gated_acc_ms_ >= 1.0f) {
            const uint32_t whole = static_cast<uint32_t>(gated_acc_ms_);
            gated_ms_ += whole;
            gated_acc_ms_ -= static_cast<float>(whole);
        }
    }
    est_ = clampf(est_, 0.80f * h0_, 1.50f * h0_);
}

float HoverEstimator::value() const { return est_; }
bool HoverEstimator::valid() const { return gated_ms_ >= 2000; }

}  // namespace tg
