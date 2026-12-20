#pragma once
// =============================================================================
//  safety_monitor.hpp  —  plausibility checks of the sensorless drive
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 09-foc-pwm-eps-fault-detection
//  Three checks, each debounced:
//    - current sum : the three phase currents must add up to zero
//    - saliency    : the d-axis response to the injection must stay at the value
//                    learned at startup. It drops when the estimate leaves the
//                    d axis, and rises when d points to the S pole, because the
//                    demagnetizing current then saturates the iron instead.
//    - back-EMF    : while the injection is off, the EMF must match the speed
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <algorithm>
#include <cmath>
#include <Eigen/Dense>
#include "rotor_estimator.hpp"
#include "sim_params.hpp"

enum class Fault { None, CurrentSum, Saliency, BackEmf };

[[nodiscard]] inline const char* to_string(Fault f) {
    switch (f) {
        case Fault::None:
            return "NONE";
        case Fault::CurrentSum:
            return "CURRENT_SUM";
        case Fault::Saliency:
            return "SALIENCY";
        case Fault::BackEmf:
            return "BACK_EMF";
    }
    return "?";
}

class SafetyMonitor {
    MotorParams p_;
    double      learned_     = 0.0; // healthy d-axis response
    double      ratio_       = 1.0; // present response / learned response
    int         sum_count_   = 0;
    int         ratio_count_ = 0;
    int         emf_count_   = 0;
    int         settle_      = 0; // periods since the check became valid

    static bool debounce(bool bad, int& count, int limit) {
        count = bad ? count + 1 : 0;
        return count >= limit;
    }

    // d-axis carrier response, 1/Ld in normalized form.
    [[nodiscard]] double response(const RotorEstimator& est) const {
        return 0.5 * (p_.ld + p_.lq) - 0.5 * (p_.ld - p_.lq) * est.mirror_component()(1);
    }

public:
    explicit SafetyMonitor(const MotorParams& p) : p_(p) {}

    // Call kStepsLearnAverage times while the bias current flows. Learning without
    // current would not do: what is left of the dead time error depends on it.
    void learn(const RotorEstimator& est) { learned_ += response(est) / kStepsLearnAverage; }

    [[nodiscard]] double ratio() const { return ratio_; }

    [[nodiscard]] Fault check(const Eigen::Vector3d& i_uvw, const RotorEstimator& est) {
        if (debounce(std::abs(i_uvw.sum()) > kSumLimit, sum_count_, kSumDebounce))
            return Fault::CurrentSum;

        // Compare like with like: only while the bias current flows, and after the
        // demodulator has settled.
        const bool valid = est.injecting() && est.current_avg()(0) < -0.8 * kPolarityBias;
        settle_          = valid ? std::min(settle_ + 1, 3 * kInjSamples) : 0;
        if (settle_ == 3 * kInjSamples) {
            ratio_ = response(est) / learned_;
            if (debounce(ratio_ < kRatioLow || ratio_ > kRatioHigh, ratio_count_, kRatioDebounce))
                return Fault::Saliency;
        } else {
            ratio_count_ = 0;
        }

        if (!est.injecting()) {
            const double expected = est.omega() * ((p_.ld - p_.lq) * est.current_avg()(0) + p_.psi);
            const double emf_ratio = est.emf()(1) / expected;
            if (debounce(emf_ratio < kEmfLow || emf_ratio > kEmfHigh, emf_count_, kEmfDebounce))
                return Fault::BackEmf;
        } else {
            emf_count_ = 0;
        }
        return Fault::None;
    }
};
