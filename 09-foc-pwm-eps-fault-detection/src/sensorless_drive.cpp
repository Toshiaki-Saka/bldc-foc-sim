// =============================================================================
//  sensorless_drive.cpp  —  sensorless drive — implementation
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 09-foc-pwm-eps-fault-detection
//  Startup sequence, MTPA and current control.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include "sensorless_drive.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include "frame.hpp"
#include "power_stage.hpp"

const char* to_string(DriveState s) {
    switch (s) {
        case DriveState::Calibrate:
            return "CALIBRATE";
        case DriveState::Probe:
            return "PROBE";
        case DriveState::Track:
            return "TRACK";
        case DriveState::PulsePlus:
        case DriveState::DecayPlus:
        case DriveState::PulseMinus:
        case DriveState::DecayMinus:
            return "POLARITY";
        case DriveState::Learn:
            return "LEARN";
        case DriveState::Run:
            return "RUN";
        case DriveState::Failed:
            return "FAILED";
        case DriveState::Safe:
            return "SAFE";
    }
    return "?";
}

SensorlessDrive::SensorlessDrive(const MotorParams& nominal, double vdc, const Compensation& comp,
                                 bool monitoring)
    : p_(nominal), est_(nominal), vdc_(vdc), comp_(comp), monitor_(nominal),
      monitoring_(monitoring) {
    // Without saliency there is no mirror component, hence nothing to detect.
    if (p_.lq / p_.ld < kMinSaliency)
        state_ = DriveState::Failed;
}

void SensorlessDrive::enter(DriveState s) {
    state_ = s;
    count_ = 0;
}

void SensorlessDrive::sequence() {
    ++count_;
    switch (state_) {
        case DriveState::Calibrate: // handled in step()
            break;
        case DriveState::Probe:
            if (count_ >= kStepsProbe) {
                const Eigen::Vector2d m = est_.mirror_component();
                est_.rotate(0.5 * std::atan2(m(0), m(1)));
                enter(DriveState::Track);
            }
            break;
        case DriveState::Track:
            if (count_ >= kStepsTrack) {
                // The angle is held during the pulses. Clear the speed estimate,
                // otherwise its noise would make the held angle drift away.
                est_.rotate(0.0);
                enter(DriveState::PulsePlus);
            }
            break;
        case DriveState::PulsePlus:
            peak_plus_ = std::max(peak_plus_, est_.current()(0));
            if (count_ >= kStepsPulse)
                enter(DriveState::DecayPlus);
            break;
        case DriveState::DecayPlus:
            if (count_ >= kStepsDecay)
                enter(DriveState::PulseMinus);
            break;
        case DriveState::PulseMinus:
            peak_minus_ = std::max(peak_minus_, -est_.current()(0));
            if (count_ >= kStepsPulse)
                enter(DriveState::DecayMinus);
            break;
        case DriveState::DecayMinus:
            if (count_ >= kStepsDecay)
                decide_polarity();
            break;
        case DriveState::Learn:
            if (count_ > kStepsLearn - kStepsLearnAverage)
                monitor_.learn(est_);
            if (count_ >= kStepsLearn)
                enter(DriveState::Run);
            break;
        case DriveState::Run:
        case DriveState::Failed:
        case DriveState::Safe:
            break;
    }
}

// The pulse that magnetizes along N saturates the iron and therefore draws the
// larger current.
void SensorlessDrive::decide_polarity() {
    polarity_gap_ = (peak_plus_ - peak_minus_) / (0.5 * (peak_plus_ + peak_minus_));
    if (std::abs(polarity_gap_) < kMinPolarityGap) {
        enter(DriveState::Failed);
        return;
    }
    est_.rotate(polarity_gap_ > 0.0 ? 0.0 : frame::kPi);
    current_int_.setZero();
    enter(monitoring_ ? DriveState::Learn : DriveState::Run);
}

// MTPA: the current vector with the smallest magnitude that gives the torque.
Eigen::Vector2d SensorlessDrive::current_reference(double torque_ref) const {
    const double dl    = p_.lq - p_.ld;
    const auto   id_of = [&](double iq) {
        return (p_.psi - std::hypot(p_.psi, 2.0 * dl * iq)) / (2.0 * dl);
    };
    // Torque rises monotonically with iq, and reluctance torque only helps, so
    // the solution lies between 0 and the current needed by the magnet alone.
    const double target = std::abs(torque_ref);
    double       low    = 0.0;
    double       high   = target / (1.5 * p_.pole_pairs * p_.psi);
    for (int n = 0; n < 30; ++n) {
        const double iq                = 0.5 * (low + high);
        const double torque            = 1.5 * p_.pole_pairs * (p_.psi - dl * id_of(iq)) * iq;
        (torque < target ? low : high) = iq;
    }
    const double bias = kPolarityBias * std::min(1.0, target / kPolarityBiasTorque);
    const double id   = monitoring_ ? std::min(id_of(high), -bias) : id_of(high);
    // The bias adds reluctance torque: reduce iq so that the torque is unchanged.
    const double iq = target / (1.5 * p_.pole_pairs * (p_.psi - dl * id));
    return {id, std::copysign(iq, torque_ref)};
}

Eigen::Vector2d SensorlessDrive::current_control(const Eigen::Vector2d& ref) {
    const Eigen::Vector2d i   = est_.current_avg();
    const Eigen::Vector2d err = ref - i;
    const double          we  = est_.omega();
    const Eigen::Vector2d decoupling{-we * p_.lq * i(1), we * (p_.ld * i(0) + p_.psi)};

    const Eigen::Vector2d kp{kCurrentBw * p_.ld, kCurrentBw * p_.lq};
    Eigen::Vector2d       v = kp.cwiseProduct(err) + current_int_ + decoupling;

    // Keep room for the injection inside the voltage limit; stop integrating
    // while the limit is active.
    const double v_max =
        kVoltUtil * vdc_ / std::numbers::sqrt3 - (est_.injecting() ? kInjVolt : 0.0);
    if (v.norm() > v_max)
        v *= v_max / v.norm();
    else
        current_int_ += kCurrentBw * p_.r * err * kDt;

    v(0) += est_.injection();
    return v;
}

Eigen::Vector3d SensorlessDrive::step(const Eigen::Vector3d& i_measured, double torque_ref) {
    if (!gates_on())
        return Eigen::Vector3d::Zero();

    // With no voltage applied the true current is zero: whatever the sensors
    // read is their offset.
    if (state_ == DriveState::Calibrate) {
        if (comp_.offset)
            offset_ += i_measured / kStepsCalibrate;
        if (++count_ >= kStepsCalibrate)
            enter(DriveState::Probe);
        return Eigen::Vector3d::Zero();
    }
    const Eigen::Vector3d i_uvw = i_measured - offset_;

    const bool track =
        state_ == DriveState::Track || state_ == DriveState::Learn || state_ == DriveState::Run;
    est_.update(i_uvw, v_cmd_, track && !frozen_);
    sequence();
    if (monitoring_ && state_ == DriveState::Run) {
        fault_ = monitor_.check(i_uvw, est_);
        if (fault_ != Fault::None) {
            enter(DriveState::Safe);
            return Eigen::Vector3d::Zero();
        }
    }

    switch (state_) {
        case DriveState::Calibrate:
            break;
        case DriveState::Probe:
        case DriveState::Track:
            v_cmd_ = current_control(Eigen::Vector2d::Zero());
            break;
        case DriveState::PulsePlus:
            v_cmd_ = {kPulseVolt, 0.0};
            break;
        case DriveState::PulseMinus:
            v_cmd_ = {-kPulseVolt, 0.0};
            break;
        case DriveState::Learn:
            v_cmd_ = current_control({-kPolarityBias, 0.0});
            break;
        case DriveState::Run:
            v_cmd_ = current_control(current_reference(torque_ref));
            break;
        case DriveState::DecayPlus:
        case DriveState::DecayMinus:
        case DriveState::Failed:
        case DriveState::Safe:
            v_cmd_.setZero();
            break;
    }

    // The rotor keeps turning while the voltage is held: aim at mid-period.
    const double theta_v = est_.theta() + 0.5 * est_.omega() * kDt;
    est_.advance();
    Eigen::Vector3d v = MotorVectorConv::apply_midpoint_modulation(frame::to_uvw(v_cmd_, theta_v));

    // v_cmd_ stays the voltage the motor should see, so the estimator is right
    // as long as the compensation is. The current is extrapolated to the middle
    // of the coming period because the injected current crosses zero quickly.
    if (comp_.dead_time) {
        const Eigen::Vector3d i_mid = i_uvw + 0.5 * (i_uvw - i_prev_);
        v += dead_time_error(i_mid, comp_.dead_time_s);
    }
    i_prev_ = i_uvw;
    return v;
}
