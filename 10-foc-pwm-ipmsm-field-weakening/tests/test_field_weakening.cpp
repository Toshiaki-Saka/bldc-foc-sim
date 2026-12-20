// =============================================================================
//  test_field_weakening.cpp  —  tests for model 10
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 10-foc-pwm-ipmsm-field-weakening
//  Compares the drive with the best operating points that the voltage and
//  current limits allow, found by brute force from the motor equations.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <cmath>
#include <cstdio>
#include <numbers>
#include "scenario.hpp"

namespace {

int              g_failures = 0;
constexpr double kDeg       = 180.0 / frame::kPi;

void check(bool ok, const char* what, double value) {
    if (!ok) {
        ++g_failures;
        std::printf("  [FAIL] %s (value %.6g)\n", what, value);
    }
}

double target_voltage(double vdc) {
    return kFwMargin * kVoltUtil * vdc / std::numbers::sqrt3;
}

// Steady-state voltage and torque of the motor equations, id <= 0.
double voltage(const MotorParams& p, double speed, double id, double iq) {
    const double we = p.pole_pairs * speed;
    return std::hypot(p.r * id - we * p.lq * iq, p.r * iq + we * (p.ld * id + p.psi));
}
double torque(const MotorParams& p, double id, double iq) {
    return 1.5 * p.pole_pairs * (p.psi + (p.ld - p.lq) * id) * iq;
}

// Shortest current vector that can hold the speed, or a negative value if none.
double smallest_current(const MotorParams& p, double speed, double load, double vdc) {
    const double need = load + p.b * speed;
    double       best = -1.0;
    for (double id = 0.0; id >= -kCurrentMax; id -= 0.1) {
        const double iq     = need / torque(p, id, 1.0);
        const double length = std::hypot(id, iq);
        if (length <= kCurrentMax && voltage(p, speed, id, iq) <= target_voltage(vdc) &&
            (best < 0.0 || length < best))
            best = length;
    }
    return best;
}

double highest_speed(const MotorParams& p, double load, double vdc) {
    double speed = 100.0;
    while (smallest_current(p, speed, load, vdc) >= 0.0)
        speed += 1.0;
    return speed;
}

void test_operating_point() {
    std::puts("operating point against the shortest possible current vector");
    for (double speed : {300.0, 700.0, 850.0, 1000.0}) {
        Scenario s;
        s.speed                   = speed;
        const ScenarioResult r    = run_scenario(s);
        const double         used = std::hypot(r.id, r.iq);
        const double         best = smallest_current(s.plant, speed, s.tload, s.vdc);
        std::printf("  %4.0f rad/s: %.1f A, best possible %.1f A\n", speed, used, best);
        check(std::abs(r.speed - speed) < 1.0, "speed reached", r.speed);
        check(std::abs(used - best) < 0.02 * best + 0.3, "current is close to the minimum", used);
        check(r.max_err * kDeg < 5.0, "angle error", r.max_err * kDeg);
    }
}

void test_highest_speed() {
    std::puts("highest speed against the theoretical limit");
    for (double load : {0.2, 1.0, 2.0}) {
        for (double direction : {1.0, -1.0}) {
            Scenario s;
            s.speed                = direction * 1400.0;
            s.tload                = load;
            const ScenarioResult r = run_scenario(s);

            const double limit = highest_speed(s.plant, load, s.vdc);
            std::printf("  %.1f Nm: %.0f rad/s, limit %.0f rad/s\n", load, r.speed, limit);
            check(direction * r.speed > 0.98 * limit, "reaches the limit", r.speed);
            check(r.max_err * kDeg < 25.0, "rotor not lost", r.max_err * kDeg);
            check(std::abs(r.omega_final) < 30.0, "stops on command", r.omega_final);
            check(r.max_current < 1.05 * kCurrentMax, "current limit respected", r.max_current);
        }
    }
}

void test_without_field_weakening() {
    std::puts("controller of model 06 for comparison");
    Scenario s;
    s.field_weakening      = false;
    const ScenarioResult r = run_scenario(s);
    std::printf("  stops at %.0f rad/s\n", r.speed);
    check(r.speed < 700.0, "voltage limit stops the motor", r.speed);
}

void test_tolerances() {
    std::puts("motor differs from the controller's data");
    for (double f : {0.8, 0.9, 1.1, 1.2}) {
        Scenario s;
        s.theta0               = f;
        s.plant.ld             = f * s.nominal.ld;
        s.plant.lq             = f * s.nominal.lq;
        const ScenarioResult a = run_scenario(s);
        check(std::abs(a.omega_final) < 30.0, "stops on command", a.omega_final);
        check(std::abs(a.speed - 1000.0) < 10.0 && a.max_err * kDeg < 15.0, "inductance", a.speed);

        s.plant                = s.nominal;
        s.plant.psi            = f * s.nominal.psi;
        const ScenarioResult b = run_scenario(s);
        check(std::abs(b.omega_final) < 30.0, "stops on command", b.omega_final);
        check(std::abs(b.speed - 1000.0) < 10.0 && b.max_err * kDeg < 15.0, "magnet flux", b.speed);
        std::printf("  x%.1f: L %.0f rad/s, %.1f deg; psi %.0f rad/s, %.1f deg\n", f, a.speed,
                    a.max_err * kDeg, b.speed, b.max_err * kDeg);
    }
}

} // namespace

int main() {
    test_operating_point();
    test_highest_speed();
    test_without_field_weakening();
    test_tolerances();
    std::printf("RESULT unit_field_weakening %s (%d failures)\n", g_failures == 0 ? "PASS" : "FAIL",
                g_failures);
    return g_failures == 0 ? 0 : 1;
}
