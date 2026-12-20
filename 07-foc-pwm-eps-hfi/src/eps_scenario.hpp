#pragma once
// =============================================================================
//  eps_scenario.hpp  —  closed-loop EPS scenario runner
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 07-foc-pwm-eps-hfi
//  Connects the steering mechanism, the salient motor and the sensorless drive,
//  and scores the estimate against the true angle. Shared by eps_main.cpp and
//  the tests.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include "eps_controller.hpp"
#include "eps_gearbox_model.hpp"
#include "eps_sim_params.hpp"
#include "frame.hpp"
#include "ipmsm_model.hpp"
#include "sensorless_drive.hpp"
#include "sim_params.hpp"

struct EpsScenario {
    MotorParams motor{};                         // the real motor
    double      theta0      = 0.0;               // initial electrical angle [rad]
    double      tmax        = kEpsHandTorqueMax; // driver torque [Nm]
    double      ramp        = kEpsRampDuration;  // 0 -> tmax and tmax -> -tmax [s]
    double      steer_start = kEpsSteerStart;    // the driver starts steering [s]
    double      noise       = 0.1;               // phase current noise, std. deviation [A]
    double      span        = kEpsCalcSpan;      // [s]
    unsigned    seed        = 1;

    // ramp to +tmax, hold, ramp to -tmax, hold
    [[nodiscard]] double hand_torque(double t) const {
        const double up   = std::clamp((t - steer_start) / ramp, 0.0, 1.0);
        const double down = std::clamp((t - steer_start - ramp - kEpsHold) / ramp, 0.0, 1.0);
        return tmax * (up - 2.0 * down);
    }
};

struct EpsSample {
    double                 t;
    double                 hand_torque;
    double                 sensor_filt;
    double                 torque_ref;
    double                 angle_err; // true - estimated [rad]
    const EpsGearboxState& gearbox;
    const IpmsmModel&      motor;
    const SensorlessDrive& drive;
};

struct EpsResult {
    DriveState      state        = DriveState::Probe;
    double          start_err    = 0.0; // angle error when RUN begins [rad]
    double          max_err      = 0.0; // worst angle error during RUN [rad]
    double          final_err    = 0.0; // [rad]
    double          wrong_assist = 0.0; // largest assist torque opposing its command [Nm]
    double          torque_ref   = 0.0; // last motor torque command [Nm]
    double          motor_speed  = 0.0; // largest motor speed [rad/s]
    EpsGearboxState gearbox{};
};

inline EpsResult run_eps(const EpsScenario&                           s,
                         const std::function<void(const EpsSample&)>& log = {}) {
    EpsGearboxModel gearbox{EpsGearboxConfig{
        .jsw           = kJsw,
        .jcol          = kJcolBase,
        .jmotor        = s.motor.j,
        .rack_mass     = kRackMass,
        .ktb           = kTorsionBarStiffness,
        .ctb           = kTorsionBarDamping,
        .gear_ratio    = kEpsGearRatio,
        .pinion_radius = kPinionRadius,
        .spring_const  = kRackSpringConst,
        .damping_const = kRackDampingConst,
        .resolution    = kDt,
    }};
    EpsController   assist{
        EpsControllerConfig{.deadzone = kEpsDeadzone, .gain = kEpsAssistGain, .iq_max = kEpsIqMax}};

    // The gearbox is rigid and already carries the rotor inertia, so it dictates
    // the motor speed. An infinite inertia switches off the motor's own dynamics.
    MotorParams plant = s.motor;
    plant.j           = std::numeric_limits<double>::infinity();
    IpmsmModel motor(plant, s.theta0);

    // The observer needs the inertia that the motor torque really accelerates.
    MotorParams nominal{};
    nominal.j = kEpsMotorSideInertia;
    SensorlessDrive drive(nominal, kVdc);

    std::mt19937               rng(s.seed);
    std::normal_distribution<> gauss(0.0, 1.0);
    EpsResult                  r;
    double                     sensor_filt = 0.0;
    bool                       running     = false;

    const int steps = static_cast<int>(std::lround(s.span / kDt));
    for (int k = 0; k < steps; ++k) {
        const double t    = k * kDt;
        const double hand = s.hand_torque(t);

        // Steering torque sensor -> assist map. The map is the one of model 05;
        // its current is converted to the torque it produces there.
        sensor_filt += (r.gearbox.torsion_torque - sensor_filt) * kEpsSensorLpfOmega * kDt;
        const double torque_ref = kKt * assist.compute_iq_ref(sensor_filt);

        Eigen::Vector3d i = motor.phase_current();
        for (int n = 0; n < 3; ++n)
            i(n) += s.noise * gauss(rng);

        const double err    = frame::wrap(motor.theta() - drive.estimator().theta());
        const bool   in_run = drive.state() == DriveState::Run;
        if (in_run) {
            if (!running)
                r.start_err = err;
            r.max_err = std::max(r.max_err, std::abs(err));
            if (std::abs(torque_ref) > 0.2)
                r.wrong_assist = std::max(r.wrong_assist, -kEpsGearRatio * motor.torque() *
                                                              std::copysign(1.0, torque_ref));
        }
        running       = in_run;
        r.final_err   = err;
        r.torque_ref  = torque_ref;
        r.motor_speed = std::max(r.motor_speed, std::abs(motor.omega()));
        if (log)
            log({t, hand, sensor_filt, torque_ref, err, r.gearbox, motor, drive});

        motor.set_speed(kEpsGearRatio * r.gearbox.omega_col);
        motor.step(drive.step(i, torque_ref), 0.0);
        r.gearbox = gearbox.update(hand, motor.torque());
    }
    r.state = drive.state();
    return r;
}
