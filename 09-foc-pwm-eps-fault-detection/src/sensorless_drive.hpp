#pragma once
// =============================================================================
//  sensorless_drive.hpp  —  sensorless drive — declaration
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 09-foc-pwm-eps-fault-detection
//  Startup sequence and torque (current) control. The only measurement
//  that enters this class is the phase current: there is no way to pass it the
//  true rotor angle or speed.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <Eigen/Dense>
#include "rotor_estimator.hpp"
#include "safety_monitor.hpp"
#include "sim_params.hpp"

enum class DriveState {
    Calibrate,  // no voltage, no current: measure the sensor offsets
    Probe,      // angle held: read sin/cos(2*delta) directly
    Track,      // tracking loop closed, angle known except for 180 deg
    PulsePlus,  // polarity pulse on +d
    DecayPlus,  // zero voltage until the current is gone
    PulseMinus, // polarity pulse on -d
    DecayMinus, // zero voltage until the current is gone
    Learn,      // no torque: record the healthy saliency under the bias current
    Run,        // torque control
    Failed,     // not enough saliency or saturation: output disabled
    Safe        // fault detected while running: output disabled, latched
};

[[nodiscard]] const char* to_string(DriveState s);

struct Compensation {
    bool   offset      = true;   // remove the sensor offsets measured at power-up
    bool   dead_time   = true;   // add the voltage lost to dead time
    double dead_time_s = 1.0e-6; // dead time known to the controller [s]
};

class SensorlessDrive {
    MotorParams     p_;
    RotorEstimator  est_;
    double          vdc_;
    DriveState      state_        = DriveState::Calibrate;
    int             count_        = 0;
    double          peak_plus_    = 0.0;
    double          peak_minus_   = 0.0;
    double          polarity_gap_ = 0.0;
    Compensation    comp_;
    SafetyMonitor   monitor_;
    bool            monitoring_;
    bool            frozen_ = false;
    Fault           fault_  = Fault::None;
    Eigen::Vector3d offset_{0.0, 0.0, 0.0}; // measured sensor offset [A]
    Eigen::Vector3d i_prev_{0.0, 0.0, 0.0};
    Eigen::Vector2d current_int_{0.0, 0.0};
    Eigen::Vector2d v_cmd_{0.0, 0.0};

    void                          enter(DriveState s);
    void                          sequence();
    void                          decide_polarity();
    [[nodiscard]] Eigen::Vector2d current_reference(double torque_ref) const;
    [[nodiscard]] Eigen::Vector2d current_control(const Eigen::Vector2d& ref);

public:
    SensorlessDrive(const MotorParams& nominal, double vdc, const Compensation& comp,
                    bool monitoring);

    // One control period: phase current in, phase voltage out.
    [[nodiscard]] Eigen::Vector3d step(const Eigen::Vector3d& i_measured, double torque_ref);

    // Fault injection only.
    void inject_angle_error(double angle) { est_.corrupt_angle(angle); }
    void inject_frozen_estimator() { frozen_ = true; }

    [[nodiscard]] bool gates_on() const {
        return state_ != DriveState::Failed && state_ != DriveState::Safe;
    }
    [[nodiscard]] Fault                  fault() const { return fault_; }
    [[nodiscard]] const SafetyMonitor&   monitor() const { return monitor_; }
    [[nodiscard]] DriveState             state() const { return state_; }
    [[nodiscard]] const Eigen::Vector3d& offset() const { return offset_; }
    [[nodiscard]] double                 polarity_gap() const { return polarity_gap_; }
    [[nodiscard]] const RotorEstimator&  estimator() const { return est_; }
};
