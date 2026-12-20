// =============================================================================
//  test_fault_detection.cpp  —  tests for model 09
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 09-foc-pwm-eps-fault-detection
//  A safety monitor must do two things at once: react to every dangerous fault
//  in time, and never switch off a healthy system.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <cmath>
#include <cstdio>
#include "eps_scenario.hpp"

namespace {

int              g_failures = 0;
constexpr double kDeg       = 180.0 / frame::kPi;
constexpr double kFtti      = 0.100; // unintended steering torque, functional-safety.md [s]

void check(bool ok, const char* what, double value) {
    if (!ok) {
        ++g_failures;
        std::printf("  [FAIL] %s (value %.6g)\n", what, value);
    }
}

EpsScenario at(int deg) {
    EpsScenario s;
    s.theta0 = frame::wrap(deg / kDeg);
    s.seed   = static_cast<unsigned>(1000 + deg);
    return s;
}

void healthy(const char* name, const EpsScenario& s, double& low, double& high) {
    const EpsResult r = run_eps(s);
    if (r.state != DriveState::Run) {
        std::printf("  %s: %s\n", name, to_string(r.detected));
        check(false, "no false alarm", s.theta0 * kDeg);
    }
    check(r.hazard_time == 0.0, "healthy system never assists the wrong way", r.hazard_time);
    low  = std::min(low, r.ratio_min);
    high = std::max(high, r.ratio_max);
}

void test_no_false_alarm() {
    std::puts("healthy system with tolerances");
    double low  = 1.0;
    double high = 1.0;
    // Angles and seeds differ from those used to choose the limits.
    for (int deg = 15; deg < 360; deg += 60) {
        EpsScenario s = at(deg);
        healthy("nominal", s, low, high);
        s.ramp = 0.1;
        healthy("fast steering", s, low, high);

        for (double f : {0.9, 1.1}) {
            s          = at(deg);
            s.motor.ld = f * MotorParams{}.ld;
            s.motor.lq = f * MotorParams{}.lq;
            healthy("inductance +-10 %", s, low, high);
            s           = at(deg);
            s.motor.psi = f * MotorParams{}.psi;
            healthy("magnet flux +-10 %", s, low, high);
            s         = at(deg);
            s.motor.r = (f < 1.0 ? 0.8 : 1.4) * MotorParams{}.r;
            healthy("resistance -20 / +40 %", s, low, high);
            s                  = at(deg);
            s.comp.dead_time_s = (f < 1.0 ? 0.8 : 1.2) * s.errors.dead_time;
            healthy("dead time +-20 %", s, low, high);
        }
    }
    std::printf("  short-term saliency ratio %.3f .. %.3f\n", low, high);
}

void test_faults() {
    struct Case {
        const char*   name;
        InjectedFault fault;
    };
    const Case cases[] = {
        {"angle +180 deg", InjectedFault::AngleFlip},
        {"angle +90 deg", InjectedFault::AngleJump},
        {"estimator frozen", InjectedFault::EstimatorFrozen},
        {"sensor reads zero", InjectedFault::SensorZero},
        {"sensor offset 30 A", InjectedFault::SensorOffset},
    };
    std::puts("injected faults: longest wrong-way assist, monitor off -> on");
    for (const Case& c : cases) {
        double off      = 0.0;
        double on       = 0.0;
        int    detected = 0;
        int    runs     = 0;
        for (int deg : {15, 135, 285}) {
            for (double t : {0.3, 0.6, 0.9, 1.6, 2.6}) {
                EpsScenario s = at(deg);
                s.fault       = c.fault;
                s.fault_time  = t;
                s.monitoring  = false;
                off           = std::max(off, run_eps(s).hazard_time);
                s.monitoring  = true;

                const EpsResult r = run_eps(s);
                on                = std::max(on, r.hazard_time);
                ++runs;
                // An undetected fault is acceptable only if the estimator recovered.
                if (r.state == DriveState::Safe)
                    ++detected;
                else
                    check(std::abs(r.final_err) * kDeg < 10.0, "undetected but not recovered", t);
            }
        }
        std::printf("  %-18s %4.0f ms -> %4.0f ms, detected %d of %d\n", c.name, off * 1e3,
                    on * 1e3, detected, runs);
        check(on < kFtti, "safe state within the FTTI", on);
        if (c.fault != InjectedFault::AngleJump)
            check(detected == runs, "every fault is detected", detected);
    }
}

} // namespace

int main() {
    test_no_false_alarm();
    test_faults();
    std::printf("RESULT unit_fault_detection %s (%d failures)\n", g_failures == 0 ? "PASS" : "FAIL",
                g_failures);
    return g_failures == 0 ? 0 : 1;
}
