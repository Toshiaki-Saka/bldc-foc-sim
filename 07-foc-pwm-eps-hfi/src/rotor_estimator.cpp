// =============================================================================
//  rotor_estimator.cpp  —  rotor angle / speed estimator — implementation
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim (shared by models 06-10)
//  See docs_en/theory/ipmsm-hfi.md for the derivation.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include "rotor_estimator.hpp"
#include <algorithm>
#include <cmath>
#include "frame.hpp"

namespace {
constexpr double kPhaseStep = 2.0 * frame::kPi / kInjSamples;
}

/*** PeriodAverage ***/

void PeriodAverage::reset() {
    buf_.fill(Eigen::Vector2d::Zero());
    mean_.setZero();
    pos_ = 0;
}

const Eigen::Vector2d& PeriodAverage::update(const Eigen::Vector2d& x) {
    buf_[pos_] = x;
    pos_       = (pos_ + 1) % buf_.size();
    mean_.setZero();
    for (const auto& b : buf_)
        mean_ += b;
    mean_ /= kInjSamples;
    return mean_;
}

Eigen::Vector2d PeriodAverage::rotating_mean(double theta, double step) const {
    Eigen::Vector2d sum   = Eigen::Vector2d::Zero();
    std::size_t     index = pos_; // oldest sample
    for (int age = kInjSamples - 1; age >= 0; --age) {
        const double           a = theta - age * step;
        const Eigen::Vector2d& x = buf_[index];
        sum += Eigen::Vector2d(std::cos(a) * x(0) + std::sin(a) * x(1),
                               -std::sin(a) * x(0) + std::cos(a) * x(1));
        index = (index + 1) % buf_.size();
    }
    return sum / kInjSamples;
}

/*** RotorEstimator ***/

double RotorEstimator::injection() const {
    return injecting_ ? kInjVolt * std::cos(kPhaseStep * carrier_) : 0.0;
}

double RotorEstimator::emf_weight() const {
    return std::clamp((std::abs(omega_) - kBlendLow) / (kBlendHigh - kBlendLow), 0.0, 1.0);
}

// Injecting v on the estimated d axis gives  di/dt = L^-1 * [v, 0]  with
//   L^-1 = (Li*I - Lm*Q(delta)) / (Ld*Lq),
// so the q current carries only the mirror term (sin 2*delta) and the d current
// carries the common term plus the mirror term (cos 2*delta).
Eigen::Vector2d RotorEstimator::mirror_component() const {
    // Integral of the sampled-and-held carrier (exact for zero-order hold).
    const double flux_amp = kInjVolt * kDt / (2.0 * std::sin(0.5 * kPhaseStep));
    const double li       = 0.5 * (p_.ld + p_.lq);
    const double lm       = 0.5 * (p_.ld - p_.lq);

    const Eigen::Vector2d y = 2.0 * demod_.value() * p_.ld * p_.lq / flux_amp;
    return {-y(1) / lm, (li - y(0)) / lm};
}

void RotorEstimator::detect(const Eigen::Vector2d& v_prev) {
    // HFI: remove the fundamental, then demodulate synchronously. The held
    // carrier produces a current that lags by 90 deg plus half a sample.
    // i_avg_ assumes a smoothly turning frame. Averaging i_ itself would turn any
    // ripple of theta_ into a false carrier signal proportional to the load
    // current, which makes the loop oscillate at half the injection frequency.
    const Eigen::Vector2d hf  = i_ - i_avg_;
    const double          ref = injecting_ ? std::sin(kPhaseStep * (carrier_ - 0.5)) : 0.0;
    demod_.update(hf * ref);

    // Extended EMF: e = v - R*i - Ld*di/dt - w*Lq*J*i. It is (0, E) in the true
    // frame and (-E*sin(delta), E*cos(delta)) in the estimated frame.
    const Eigen::Vector2d im = 0.5 * (i_ + i_prev_);
    const Eigen::Vector2d j_im{-im(1), im(0)};
    const Eigen::Vector2d e =
        v_prev - p_.r * im - p_.ld * (i_ - i_prev_) / kDt - omega_ * p_.lq * j_im;
    emf_ += (1.0 - std::exp(-kEmfLpf * kDt)) * (e - emf_);
}

void RotorEstimator::update(const Eigen::Vector3d& i_uvw, const Eigen::Vector2d& v_prev,
                            bool track) {
    i_prev_ = i_;
    i_      = frame::to_dq(i_uvw, theta_);
    i_stationary_.update(frame::to_dq(i_uvw, 0.0));
    i_avg_ = i_stationary_.rotating_mean(theta_, omega_ * kDt);
    detect(v_prev);
    if (!track)
        return;

    const double w       = emf_weight();
    const double sgn     = omega_ < 0.0 ? -1.0 : 1.0;
    const double err_hfi = 0.5 * std::clamp(mirror_component()(0), -1.0, 1.0);
    const double err_emf = w > 0.0 ? std::atan2(-sgn * emf_(0), sgn * emf_(1)) : 0.0;
    const double err     = (1.0 - w) * err_hfi + w * err_emf;

    // Third-order observer: angle, speed, and the (unmeasured) load. The motor's
    // own torque is fed forward from the measured current.
    const Eigen::Vector2d& ia = i_avg_;
    const double te   = 1.5 * p_.pole_pairs * (p_.psi * ia(1) + (p_.ld - p_.lq) * ia(0) * ia(1));
    const double pole = kObsPole + w * (kObsPoleEmf - kObsPole);
    disturbance_ += pole * pole * pole * err * kDt;
    omega_ += (p_.pole_pairs * te / p_.j + disturbance_ + 3.0 * pole * pole * err) * kDt;
    theta_ = frame::wrap(theta_ + 3.0 * pole * err * kDt);
}

void RotorEstimator::advance() {
    theta_   = frame::wrap(theta_ + omega_ * kDt);
    carrier_ = (carrier_ + 1) % kInjSamples;

    const double speed = std::abs(omega_);
    if (speed > kInjOffSpeed)
        injecting_ = false;
    else if (speed < kInjOnSpeed)
        injecting_ = true;
}

void RotorEstimator::rotate(double angle) {
    theta_       = frame::wrap(theta_ + angle);
    omega_       = 0.0;
    disturbance_ = 0.0;
    demod_.reset();
    i_.setZero();
    i_prev_.setZero();
    emf_.setZero();
}
