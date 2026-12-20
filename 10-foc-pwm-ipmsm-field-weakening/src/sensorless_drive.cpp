// =============================================================================
//  sensorless_drive.cpp  —  sensorless drive — implementation
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 10-foc-pwm-ipmsm-field-weakening
//  Startup sequence, MTPA, speed and current control.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include "sensorless_drive.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#include "frame.hpp"

const char* to_string(DriveState s) {
    switch (s) {
        case DriveState::Probe:
            return "PROBE";
        case DriveState::Track:
            return "TRACK";
        case DriveState::PulsePlus:
        case DriveState::DecayPlus:
        case DriveState::PulseMinus:
        case DriveState::DecayMinus:
            return "POLARITY";
        case DriveState::Run:
            return "RUN";
        case DriveState::Failed:
            return "FAILED";
    }
    return "?";
}

SensorlessDrive::SensorlessDrive(const MotorParams& nominal, double vdc, bool field_weakening)
    : p_(nominal), est_(nominal), vdc_(vdc), field_weakening_(field_weakening) {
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
        case DriveState::Run:
        case DriveState::Failed:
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
    enter(DriveState::Run);
}

double SensorlessDrive::voltage_limit() const {
    // Keep room for the injection.
    return kVoltUtil * vdc_ / std::numbers::sqrt3 - (est_.injecting() ? kInjVolt : 0.0);
}

// Voltage loop: when the current controller asks for nearly all the voltage there
// is, shift id to the negative side until the demand fits. It only needs the
// voltage demand, no motor map and no speed threshold.
void SensorlessDrive::update_field_weakening() {
    if (!field_weakening_)
        return;
    // |v| changes by about w*Ld per ampere of id, so dividing by it keeps the
    // loop bandwidth the same at every speed.
    const double slope = std::max(std::abs(est_.omega()), kInjOffSpeed) * p_.ld;
    const double err   = kFwMargin * voltage_limit() - v_demand_;
    id_fw_             = std::clamp(id_fw_ + kFwBw / slope * err * kDt, -2.0 * kCurrentMax, 0.0);
}

Eigen::Vector2d SensorlessDrive::current_reference(double speed_ref) {
    update_field_weakening();

    const double kt      = 1.5 * p_.pole_pairs * p_.psi;
    const double kp      = p_.j * kSpeedBw / kt;
    const double ki      = kp * kSpeedBw / 4.0;
    const double err     = speed_ref - est_.omega() / p_.pole_pairs;
    const double iq_wish = kp * err + speed_int_;

    // MTPA: the id that gives the most torque per ampere for this iq.
    const double dl      = p_.lq - p_.ld;
    const double iq_mtpa = std::clamp(iq_wish, -kCurrentMax, kCurrentMax);
    const double id_mtpa = (p_.psi - std::hypot(p_.psi, 2.0 * dl * iq_mtpa)) / (2.0 * dl);

    // Below -psi/Ld the d-axis flux changes sign and the voltage rises again.
    const double id_min = -std::min(p_.psi / p_.ld, kIdShare * kCurrentMax);
    const double id_ask = id_mtpa + id_fw_;
    const double id     = std::max(id_ask, id_min);

    // What the voltage loop asks for beyond that point is taken from iq instead.
    // An ampere of iq costs Lq/Ld times the voltage of an ampere of id.
    const double excess = (id - id_ask) * p_.ld / p_.lq;
    const double iq_max = std::max(std::sqrt(kCurrentMax * kCurrentMax - id * id) - excess, 0.0);
    const double iq     = std::clamp(iq_wish, -iq_max, iq_max);

    // Stop integrating while the current limit is active, unless it helps.
    if (iq == iq_wish || err * iq_wish < 0.0)
        speed_int_ += ki * err * kDt;
    return {id, iq};
}

Eigen::Vector2d SensorlessDrive::current_control(const Eigen::Vector2d& ref) {
    // The average over 1 ms hides the injected current, but at high speed it is far
    // too slow for the decoupling. Without injection there is nothing to hide.
    const Eigen::Vector2d i   = est_.injecting() ? est_.current_avg() : est_.current();
    const Eigen::Vector2d err = ref - i;
    const double          we  = est_.omega();
    const Eigen::Vector2d decoupling{-we * p_.lq * i(1), we * (p_.ld * i(0) + p_.psi)};

    const Eigen::Vector2d kp{kCurrentBw * p_.ld, kCurrentBw * p_.lq};
    Eigen::Vector2d       v = kp.cwiseProduct(err) + current_int_ + decoupling;

    const double v_max = voltage_limit();
    v_demand_          = v.norm();
    if (!field_weakening_) {
        // Model 06: shrink both axes by the same factor, stop both integrators.
        if (v_demand_ > v_max)
            v *= v_max / v_demand_;
        else
            current_int_ += kCurrentBw * p_.r * err * kDt;
    } else {
        // The d axis gets the voltage first. With a common factor id would never
        // reach its reference, the field would not be weakened any further, and
        // the drive would stay stuck at the voltage limit. A part is reserved for
        // the q axis, which must always be able to reduce the torque.
        const double vd_max = kVdShare * v_max;
        const double vd     = std::clamp(v(0), -vd_max, vd_max);
        const double vq_max = std::sqrt(v_max * v_max - vd * vd);
        const double vq     = std::clamp(v(1), -vq_max, vq_max);

        // Stop an integrator only if it would push further into the limit. If it
        // also stopped on the way back, an error of the motor data could lock the
        // drive at high speed, deaf to the speed command.
        const Eigen::Vector2d cut = v - Eigen::Vector2d(vd, vq);
        for (int n = 0; n < 2; ++n) {
            if (cut(n) * err(n) <= 0.0)
                current_int_(n) += kCurrentBw * p_.r * err(n) * kDt;
        }
        v = {vd, vq};
    }

    v(0) += est_.injection();
    return v;
}

Eigen::Vector3d SensorlessDrive::step(const Eigen::Vector3d& i_uvw, double speed_ref) {
    if (state_ == DriveState::Failed)
        return Eigen::Vector3d::Zero();

    const bool track = state_ == DriveState::Track || state_ == DriveState::Run;
    est_.update(i_uvw, v_cmd_, track);
    sequence();

    switch (state_) {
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
        case DriveState::Run:
            v_cmd_ = current_control(current_reference(speed_ref));
            break;
        case DriveState::DecayPlus:
        case DriveState::DecayMinus:
        case DriveState::Failed:
            v_cmd_.setZero();
            break;
    }

    // The rotor keeps turning while the voltage is held: aim at mid-period.
    const double theta_v = est_.theta() + 0.5 * est_.omega() * kDt;
    est_.advance();
    return MotorVectorConv::apply_midpoint_modulation(frame::to_uvw(v_cmd_, theta_v));
}
