#pragma once
// =============================================================================
//  sim_params.hpp  —  motor constants / control settings
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 09-foc-pwm-eps-fault-detection
//  IPMSM parameters, timing, and the tuning of injection, estimator and startup.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <numbers>

// --- Timing ------------------------------------------------------------------
//  Models 01-05 run at 250 us. Here the control period is 50 us so that a 1 kHz
//  injection gets 20 samples per period. The plant is integrated 10x finer.
constexpr double kDt           = 50.0e-6; // control period [s] (20 kHz)
constexpr int    kPlantSubstep = 10;      // plant integration steps per control period
constexpr double kCalcSpan     = 2.2;     // default simulated time [s]

// --- Motor -------------------------------------------------------------------
//  R, J, B, pole pairs, Vdc and the magnet torque constant (1.5*p*psi = 0.0533
//  Nm/A) follow models 01-05. Ld, Lq and the saturation values are illustrative
//  assumptions (not taken from a datasheet): Ld equals the inductance of the
//  earlier models and Lq is set to twice that.
struct MotorParams {
    double r          = 0.1;                               // phase resistance [Ohm]
    double ld         = 1.0e-4;                            // d-axis inductance [H]
    double lq         = 2.0e-4;                            // q-axis inductance [H]
    double psi        = 0.0533 / (1.5 * 4.0);              // magnet flux linkage [Wb]
    double pole_pairs = 4.0;                               // [-]
    double j          = 3.5e-4;                            // inertia [kg m^2]
    double b          = 1.0e-2 / (2.0 * std::numbers::pi); // viscous damping [Nm s/rad]
    double ld_sat     = 0.5;  // Ld(id >> 0) / Ld: the magnet side saturates [-]
    double i_sat      = 40.0; // current scale of that saturation [A]
};

constexpr double kVdc      = 48.0; // DC link voltage [V]
constexpr double kIqMax    = 90.0; // speed controller output limit [A]
constexpr double kVoltUtil = 0.95; // usable share of Vdc/sqrt(3)

// --- High-frequency injection ------------------------------------------------
constexpr int    kInjSamples = 20;  // control periods per injection period (1 kHz)
constexpr double kInjVolt    = 4.0; // injected d-axis amplitude [V]

// --- Estimator (third-order observer, triple pole) ---------------------------
constexpr double kObsPole     = 150.0;  // with HFI [rad/s]
constexpr double kObsPoleEmf  = 150.0;  // with the EMF [rad/s]
constexpr double kEmfLpf      = 1000.0; // EMF low-pass cutoff (rotating frame) [rad/s]
constexpr double kBlendLow    = 200.0;  // below this electrical speed: HFI only [rad/s]
constexpr double kBlendHigh   = 350.0;  // above this electrical speed: EMF only [rad/s]
constexpr double kInjOffSpeed = 450.0;  // injection is switched off above this speed [rad/s]
constexpr double kInjOnSpeed  = 400.0;  // ... and on again below this speed [rad/s]

// --- Controllers -------------------------------------------------------------
constexpr double kCurrentBw = 500.0; // current loop bandwidth [rad/s]
constexpr double kSpeedBw   = 40.0;  // speed loop bandwidth [rad/s]

// --- Startup sequence [control periods] --------------------------------------
constexpr int    kStepsCalibrate    = 200;  // 10 ms: average the sensor offsets
constexpr int    kStepsProbe        = 400;  // 20 ms: direct angle measurement at standstill
constexpr int    kStepsTrack        = 1000; // 50 ms: close the tracking loop
constexpr int    kStepsPulse        = 10;   // 0.5 ms: one polarity pulse
constexpr int    kStepsDecay        = 300;  // 15 ms: let the current decay
constexpr double kPulseVolt         = 12.0; // polarity pulse amplitude [V]
constexpr int    kStepsLearn        = 600;  // 30 ms: learn the healthy saliency
constexpr int    kStepsLearnAverage = 400;  // the last 20 ms of it are averaged
constexpr double kMinSaliency       = 1.1;  // Lq/Ld below this: HFI is refused
constexpr double kMinPolarityGap    = 0.05; // relative peak difference needed to decide N/S

// --- Safety monitor ----------------------------------------------------------
//  Limits sit between the healthy spread (parameter, sensor and dead time errors
//  of model 08) and the signature of a fault. See tests/test_fault_detection.cpp.
constexpr double kSumLimit      = 8.0;  // |iu + iv + iw| [A]
constexpr int    kSumDebounce   = 20;   // 1 ms
constexpr double kRatioLow      = 0.85; // d-axis carrier response relative to the learned one
constexpr double kRatioHigh     = 1.15;
constexpr int    kRatioDebounce = 200; // 10 ms
constexpr double kEmfLow        = 0.5; // EMF relative to the value expected at this speed
constexpr double kEmfHigh       = 1.5;
constexpr int    kEmfDebounce   = 100; // 5 ms

// Demagnetizing current applied as soon as torque is requested. Without it a 180
// deg error could hide until the load current is large. See the README.
constexpr double kPolarityBias       = 30.0; // [A]
constexpr double kPolarityBiasTorque = 0.1;  // motor torque at which it is fully applied [Nm]
