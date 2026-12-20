#pragma once
// =============================================================================
//  ipmsm_model.hpp  —  salient motor model (plant) — declaration
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim (shared by models 06 and 07)
//  dq model with Ld != Lq, cross-coupling, reluctance torque and d-axis
//  saturation on the magnet side (needed to tell N from S).
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <Eigen/Dense>
#include "sim_params.hpp"

class IpmsmModel {
    MotorParams     p_;
    Eigen::Vector2d i_{0.0, 0.0}; // true dq current [A]
    double          theta_ = 0.0; // electrical angle [rad]
    double          omega_ = 0.0; // mechanical speed [rad/s]

public:
    IpmsmModel(const MotorParams& p, double theta0) : p_(p), theta_(theta0) {}

    // Holds the phase voltage for one control period.
    void step(const Eigen::Vector3d& v_uvw, double load_torque);

    [[nodiscard]] Eigen::Vector3d phase_current() const; // all a real drive can measure

    // True values, for logging and tests only.
    [[nodiscard]] double          theta() const { return theta_; }
    [[nodiscard]] double          omega() const { return omega_; }
    [[nodiscard]] Eigen::Vector2d current_dq() const { return i_; }
    [[nodiscard]] double          torque() const;
    [[nodiscard]] Eigen::Vector2d flux() const;
    [[nodiscard]] double          ld_incremental() const; // d(lambda_d)/d(id)

    void set_speed(double omega) { omega_ = omega; }
};
