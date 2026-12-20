#pragma once
// =============================================================================
//  scenario.hpp  —  closed-loop scenario runner
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 06-foc-pwm-ipmsm-hfi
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

struct Scenario {
    MotorParams plant{};        // the real motor
    MotorParams nominal{};      // what the controller believes
    double      theta0 = 0.0;   // initial electrical angle [rad]
    double      speed  = 150.0; // top mechanical speed [rad/s]
    double      tload  = 1.0;   // load step [Nm]
    double      noise  = 0.1;   // phase current noise, standard deviation [A]
    double      vdc    = kVdc;
    double      span   = kCalcSpan;
    unsigned    seed   = 1;

    // standstill -> crawl (load step at 0.5 s) -> top speed -> back to zero
    [[nodiscard]] double speed_ref(double t) const {
        const double crawl = std::copysign(std::min(5.0, std::abs(speed)), speed);
        if (t < 0.2)
            return 0.0;
        if (t < 0.8)
            return crawl;
        if (t < 1.1)
            return crawl + (speed - crawl) * (t - 0.8) / 0.3;
        if (t < 1.4)
            return speed;
        if (t < 1.7)
            return speed * (1.7 - t) / 0.3;
        return 0.0;
    }
    [[nodiscard]] double load(double t) const { return t < 0.5 ? 0.0 : tload; }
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
    DriveState state         = DriveState::Probe;
    double     polarity_gap  = 0.0;
    double     start_err     = 0.0; // angle error when RUN begins [rad]
    double     max_err       = 0.0; // worst angle error during RUN [rad]
    double     final_err     = 0.0; // [rad]
    double     omega_final   = 0.0; // [rad/s]
    double     top_speed_err = 0.0; // speed error at t = 1.4 s [rad/s]
};

inline ScenarioResult run_scenario(const Scenario&                           s,
                                   const std::function<void(const Sample&)>& log = {}) {
    IpmsmModel                 motor(s.plant, s.theta0);
    SensorlessDrive            drive(s.nominal, s.vdc);
    std::mt19937               rng(s.seed);
    std::normal_distribution<> gauss(0.0, 1.0);
    ScenarioResult             r;

    const int steps   = static_cast<int>(std::lround(s.span / kDt));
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
            r.max_err = std::max(r.max_err, std::abs(err));
        }
        running     = in_run;
        r.final_err = err;
        if (t < 1.4)
            r.top_speed_err = motor.omega() - ref;
        if (log)
            log({t, ref, load, err, i, motor, drive});

        motor.step(drive.step(i, ref), load);
    }
    r.state        = drive.state();
    r.polarity_gap = drive.polarity_gap();
    r.omega_final  = motor.omega();
    return r;
}
