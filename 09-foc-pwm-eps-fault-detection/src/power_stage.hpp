#pragma once
// =============================================================================
//  power_stage.hpp  —  imperfect inverter and current sensors
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 09-foc-pwm-eps-fault-detection
//  Dead time makes the inverter deliver a voltage that differs from the command
//  by a fixed amount whose sign follows the phase current. Current sensors have
//  an offset, a gain error, noise and a finite resolution.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <algorithm>
#include <cmath>
#include <random>
#include <Eigen/Dense>
#include "sim_params.hpp"

constexpr double kOffResistance = 1.0;    // stands for the body diodes when the gates are off [Ohm]
constexpr double kPwmFreq       = 40.0e3; // carrier frequency, as in models 02-05 [Hz]

// Average voltage lost to dead time in each phase, as a function of its current.
// Around zero the ripple current changes sign within a PWM period, so the error
// passes through zero gradually instead of jumping.
inline Eigen::Vector3d dead_time_error(const Eigen::Vector3d& i_uvw, double dead_time) {
    constexpr double kRippleCurrent = 1.0; // half width of the transition [A]
    const double     dv             = kVdc * dead_time * kPwmFreq;
    return dv * (i_uvw / kRippleCurrent).cwiseMax(-1.0).cwiseMin(1.0);
}

struct PowerStageErrors {
    double          dead_time = 1.0e-6;          // [s]
    Eigen::Vector3d offset{2.0, -1.5, 1.0};      // current sensor offset [A]
    Eigen::Vector3d gain{1.02, 0.98, 1.01};      // current sensor gain [-]
    double          noise      = 0.1;            // standard deviation [A]
    double          resolution = 300.0 / 4096.0; // 12 bit over +-150 A [A]
};

class PowerStage {
    PowerStageErrors           e_;
    std::mt19937               rng_;
    std::normal_distribution<> gauss_{0.0, 1.0};

public:
    PowerStage(const PowerStageErrors& e, unsigned seed) : e_(e), rng_(seed) {}

    // With the gates off only the body diodes conduct: they oppose the current
    // until it is gone. Modeled as a resistance, limited to the diode clamp.
    [[nodiscard]] Eigen::Vector3d output(const Eigen::Vector3d& v_cmd, const Eigen::Vector3d& i_uvw,
                                         bool gates_on) const {
        if (!gates_on)
            return (-kOffResistance * i_uvw).cwiseMax(-0.5 * kVdc).cwiseMin(0.5 * kVdc);
        return v_cmd - dead_time_error(i_uvw, e_.dead_time);
    }

    [[nodiscard]] Eigen::Vector3d measure(const Eigen::Vector3d& i_uvw) {
        Eigen::Vector3d m = i_uvw.cwiseProduct(e_.gain) + e_.offset;
        for (int n = 0; n < 3; ++n) {
            m(n) += e_.noise * gauss_(rng_);
            if (e_.resolution > 0.0)
                m(n) = e_.resolution * std::round(m(n) / e_.resolution);
        }
        return m;
    }
};
