#pragma once
// =============================================================================
//  rotor_estimator.hpp  —  rotor angle / speed estimator — declaration
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim (shared by models 06-10)
//  Two angle-error detectors feed one tracking observer:
//    - HFI  : reads the mirror component of the injected current (low speed)
//    - EEMF : extended back-EMF, valid for Ld != Lq (medium / high speed)
//  Inputs are the commanded voltage and the measured phase currents only.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <array>
#include <Eigen/Dense>
#include "sim_params.hpp"

// Moving average over exactly one injection period: removes the carrier.
class PeriodAverage {
    std::array<Eigen::Vector2d, kInjSamples> buf_;
    Eigen::Vector2d                          mean_;
    std::size_t                              pos_ = 0;

public:
    PeriodAverage() { reset(); }
    void                                 reset();
    const Eigen::Vector2d&               update(const Eigen::Vector2d& x);
    [[nodiscard]] const Eigen::Vector2d& value() const { return mean_; }

    // Average of stationary-frame samples as seen from a frame that is at angle
    // theta now and has been turning by step [rad] per sample.
    [[nodiscard]] Eigen::Vector2d rotating_mean(double theta, double step) const;
};

class RotorEstimator {
    MotorParams     p_;
    double          theta_       = 0.0; // estimated electrical angle [rad]
    double          omega_       = 0.0; // estimated electrical speed [rad/s]
    double          disturbance_ = 0.0; // estimated load acceleration [rad/s^2]
    int             carrier_     = 0;   // carrier phase index, 0..kInjSamples-1
    bool            injecting_   = true;
    PeriodAverage   i_stationary_;    // current history in the stationary frame [A]
    Eigen::Vector2d i_avg_{0.0, 0.0}; // fundamental current, estimated frame [A]
    PeriodAverage   demod_;
    Eigen::Vector2d i_{0.0, 0.0}; // measured current in the estimated frame [A]
    Eigen::Vector2d i_prev_{0.0, 0.0};
    Eigen::Vector2d emf_{0.0, 0.0}; // filtered extended EMF [V]

    void detect(const Eigen::Vector2d& v_prev);

public:
    explicit RotorEstimator(const MotorParams& p) : p_(p) {}

    // Takes the new current sample. v_prev is the dq voltage commanded for the
    // control period that has just ended. With track = false the angle is held.
    void update(const Eigen::Vector3d& i_uvw, const Eigen::Vector2d& v_prev, bool track);

    // Advances the carrier and the angle prediction to the next sample.
    void advance();

    // d-axis injection voltage for the coming control period.
    [[nodiscard]] double injection() const;

    // sin(2*delta) and cos(2*delta) read from the mirror component of the
    // high-frequency current, delta = true angle - estimated angle.
    [[nodiscard]] Eigen::Vector2d mirror_component() const;

    void rotate(double angle); // shift the estimate and restart the filters

    // Fault injection only: changes the stored angle behind the estimator's back.
    void corrupt_angle(double angle) { theta_ += angle; }

    [[nodiscard]] double                 theta() const { return theta_; }
    [[nodiscard]] double                 omega() const { return omega_; }
    [[nodiscard]] double                 emf_weight() const;          // 0 = HFI only, 1 = EMF only
    [[nodiscard]] const Eigen::Vector2d& emf() const { return emf_; } // extended EMF [V]
    [[nodiscard]] bool                   injecting() const { return injecting_; }
    [[nodiscard]] const Eigen::Vector2d& current() const { return i_; }
    [[nodiscard]] const Eigen::Vector2d& current_avg() const { return i_avg_; }
};
