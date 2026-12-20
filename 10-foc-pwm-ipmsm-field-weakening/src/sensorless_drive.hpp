#pragma once
// =============================================================================
//  sensorless_drive.hpp  —  sensorless drive — declaration
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 10-foc-pwm-ipmsm-field-weakening
//  Startup sequence, speed control and current control. The only measurement
//  that enters this class is the phase current: there is no way to pass it the
//  true rotor angle or speed.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <Eigen/Dense>
#include "rotor_estimator.hpp"
#include "sim_params.hpp"

enum class DriveState {
    Probe,      // angle held: read sin/cos(2*delta) directly
    Track,      // tracking loop closed, angle known except for 180 deg
    PulsePlus,  // polarity pulse on +d
    DecayPlus,  // zero voltage until the current is gone
    PulseMinus, // polarity pulse on -d
    DecayMinus, // zero voltage until the current is gone
    Run,        // speed control
    Failed      // not enough saliency or saturation: output disabled
};

[[nodiscard]] const char* to_string(DriveState s);

class SensorlessDrive {
    MotorParams     p_;
    RotorEstimator  est_;
    double          vdc_;
    DriveState      state_        = DriveState::Probe;
    int             count_        = 0;
    double          peak_plus_    = 0.0;
    double          peak_minus_   = 0.0;
    double          polarity_gap_ = 0.0;
    double          speed_int_    = 0.0;
    double          id_fw_        = 0.0; // extra d-axis current of the field weakening, <= 0 [A]
    double          v_demand_     = 0.0; // voltage asked for by the current controller [V]
    bool            field_weakening_;
    Eigen::Vector2d current_int_{0.0, 0.0};
    Eigen::Vector2d v_cmd_{0.0, 0.0};

    void                          enter(DriveState s);
    void                          sequence();
    void                          decide_polarity();
    void                          update_field_weakening();
    [[nodiscard]] Eigen::Vector2d current_reference(double speed_ref);
    [[nodiscard]] Eigen::Vector2d current_control(const Eigen::Vector2d& ref);

public:
    SensorlessDrive(const MotorParams& nominal, double vdc, bool field_weakening);

    [[nodiscard]] double voltage_limit() const; // for the fundamental [V]
    [[nodiscard]] double voltage_demand() const { return v_demand_; }

    // One control period: phase current in, phase voltage out.
    [[nodiscard]] Eigen::Vector3d step(const Eigen::Vector3d& i_uvw, double speed_ref);

    [[nodiscard]] DriveState            state() const { return state_; }
    [[nodiscard]] double                polarity_gap() const { return polarity_gap_; }
    [[nodiscard]] const RotorEstimator& estimator() const { return est_; }
};
