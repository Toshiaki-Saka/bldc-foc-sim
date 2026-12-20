#pragma once
// =============================================================================
//  scenario.hpp  —  closed-loop scenario runner
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 10-foc-pwm-ipmsm-field-weakening
//  Connects plant and drive, and scores the estimate against the true angle.
//  Shared by main.cpp and the tests.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <algorithm>
#include <cmath>
#include <functional>
#include <random>
#include "frame.hpp"
#include "ipmsm_model.hpp"
#include "sensorless_drive.hpp"
#include "sim_params.hpp"

constexpr double kRampStart   = 0.2; // [s]
constexpr double kRampTime    = 0.5; // [s]
constexpr double kMeasureTime = 1.4; // end of the hold phase: steady state is read here [s]

struct Scenario {
    MotorParams plant{};                  // the real motor
    MotorParams nominal{};                // what the controller believes
    double      theta0          = 0.0;    // initial electrical angle [rad]
    double      speed           = 1000.0; // top mechanical speed [rad/s]
    double      tload           = 0.2;    // load torque on top of the viscous damping [Nm]
    double      noise           = 0.1;    // phase current noise, standard deviation [A]
    double      vdc             = kVdc;
    double      span            = kCalcSpan;
    unsigned    seed            = 1;
    bool        field_weakening = true;

    // standstill -> ramp up -> hold -> ramp down to zero
    [[nodiscard]] double speed_ref(double t) const {
        const double up   = std::clamp((t - kRampStart) / kRampTime, 0.0, 1.0);
        const double down = std::clamp((t - kMeasureTime) / kRampTime, 0.0, 1.0);
        return speed * (up - down);
    }
    [[nodiscard]] double load(double t) const {
        return t < kRampStart ? 0.0 : std::copysign(tload, speed);
    }
};

struct Sample {
    double                 t;
    double                 speed_ref;
    double                 load;
    double                 angle_err; // true - estimated [rad]
    const Eigen::Vector3d& i_uvw;
    const IpmsmModel&      motor;
    const SensorlessDrive& drive;
};

struct ScenarioResult {
    DriveState state        = DriveState::Probe;
    double     polarity_gap = 0.0;
    double     start_err    = 0.0; // angle error when RUN begins [rad]
    double     max_err      = 0.0; // worst angle error during RUN [rad]
    double     final_err    = 0.0; // [rad]
    double     omega_final  = 0.0; // [rad/s]
    // Steady state: averages over the last 50 ms of the hold phase.
    double speed       = 0.0; // [rad/s]
    double id          = 0.0; // [A]
    double iq          = 0.0; // [A]
    double torque      = 0.0; // [Nm]
    double v_demand    = 0.0; // [V]
    double max_current = 0.0; // longest current vector during RUN [A]
};

inline ScenarioResult run_scenario(const Scenario&                           s,
                                   const std::function<void(const Sample&)>& log = {}) {
    IpmsmModel                 motor(s.plant, s.theta0);
    SensorlessDrive            drive(s.nominal, s.vdc, s.field_weakening);
    std::mt19937               rng(s.seed);
    std::normal_distribution<> gauss(0.0, 1.0);
    ScenarioResult             r;

    const int steps   = static_cast<int>(std::lround(s.span / kDt));
    const int measure = static_cast<int>(std::lround(kMeasureTime / kDt));
    const int average = static_cast<int>(std::lround(0.05 / kDt));
    bool      running = false;
    for (int k = 0; k < steps; ++k) {
        const double    t = k * kDt;
        Eigen::Vector3d i = motor.phase_current();
        for (int n = 0; n < 3; ++n)
            i(n) += s.noise * gauss(rng);

        // Compare at the sampling instant, before either side moves on.
        const double err    = frame::wrap(motor.theta() - drive.estimator().theta());
        const double ref    = s.speed_ref(t);
        const double load   = s.load(t);
        const bool   in_run = drive.state() == DriveState::Run;
        if (in_run) {
            if (!running)
                r.start_err = err;
            r.max_err     = std::max(r.max_err, std::abs(err));
            r.max_current = std::max(r.max_current, motor.current_dq().norm());
        }
        running     = in_run;
        r.final_err = err;
        if (k >= measure - average && k < measure) {
            r.speed += motor.omega() / average;
            r.id += motor.current_dq()(0) / average;
            r.iq += motor.current_dq()(1) / average;
            r.torque += motor.torque() / average;
            r.v_demand += drive.voltage_demand() / average;
        }
        if (log)
            log({t, ref, load, err, i, motor, drive});

        motor.step(drive.step(i, ref), load);
    }
    r.state        = drive.state();
    r.polarity_gap = drive.polarity_gap();
    r.omega_final  = motor.omega();
    return r;
}
