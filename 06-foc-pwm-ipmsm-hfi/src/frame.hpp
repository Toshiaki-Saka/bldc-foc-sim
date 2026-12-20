#pragma once
// =============================================================================
//  frame.hpp  —  dq frame helpers and the mirror matrix
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim (shared by models 06 and 07)
//  Thin wrappers over the shared MotorVectorConv. The shared transform rotates
//  by -theta and uses RMS-scaled dq values, which reverses the cross-coupling
//  signs of the textbook equations. These wrappers restore the usual orientation
//  (q axis 90 deg ahead of d in the direction of rotation) and peak-value dq
//  scaling (Te = 1.5*p*(...)).
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <cmath>
#include <numbers>
#include <Eigen/Dense>
#include "motor_vector_conv.hpp"

namespace frame {

constexpr double kPi = std::numbers::pi;

inline Eigen::Vector2d to_dq(const Eigen::Vector3d& uvw, double theta) {
    return std::numbers::sqrt2 * MotorVectorConv::uvw_to_dq(uvw, -theta * 180.0 / kPi);
}

inline Eigen::Vector3d to_uvw(const Eigen::Vector2d& dq, double theta) {
    return MotorVectorConv::dq_to_uvw(dq / std::numbers::sqrt2, -theta * 180.0 / kPi);
}

// Wrap to [-pi, pi].
inline double wrap(double a) {
    return std::remainder(a, 2.0 * kPi);
}

// Mirror matrix Q(theta): reflects a vector about the axis at angle theta, i.e.
// a vector at angle phi goes to 2*theta - phi. The inductance seen from a frame
// that is theta away from the d axis is  L = Li*I + Lm*Q(theta)  with
// Li = (Ld+Lq)/2 and Lm = (Ld-Lq)/2.
inline Eigen::Matrix2d mirror(double theta) {
    const double    c = std::cos(2.0 * theta);
    const double    s = std::sin(2.0 * theta);
    Eigen::Matrix2d q;
    q << c, s, s, -c;
    return q;
}

} // namespace frame
