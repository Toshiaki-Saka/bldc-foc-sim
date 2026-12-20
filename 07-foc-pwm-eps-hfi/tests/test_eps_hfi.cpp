// =============================================================================
//  test_eps_hfi.cpp  —  closed-loop tests for model 07
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 07-foc-pwm-eps-hfi
//  Sensorless assist from unknown rotor angles, including a steering reversal.
//  The estimator itself is tested in model 06 (identical source files).
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <cmath>
#include <cstdio>
#include "eps_scenario.hpp"

namespace {

int              g_failures = 0;
constexpr double kDeg       = 180.0 / frame::kPi;

void check(bool ok, const char* what, double value) {
    if (!ok) {
        ++g_failures;
        std::printf("  [FAIL] %s (value %.6g)\n", what, value);
    }
}

void expect_good_assist(const char* name, const EpsScenario& s, double tolerance = 0.02) {
    const EpsResult r = run_eps(s);
    std::printf("  %-22s max %6.2f deg, final %6.2f deg, assist %7.3f Nm, speed %5.1f rad/s\n",
                name, r.max_err * kDeg, r.final_err * kDeg, r.gearbox.assist_torque, r.motor_speed);
    check(r.state == DriveState::Run, "startup completes", 0.0);
    check(r.max_err * kDeg < 20.0, "never loses the rotor", r.max_err * kDeg);
    check(r.wrong_assist < 0.5, "never assists the wrong way", r.wrong_assist);

    // Steady state after the reversal: delivered = commanded assist torque.
    const double expected = kEpsGearRatio * r.torque_ref;
    check(expected < -1.0, "driver is steering to the other side", expected);
    check(std::abs(r.gearbox.assist_torque - expected) < tolerance * std::abs(expected),
          "assist torque matches its command", r.gearbox.assist_torque);
}

} // namespace

int main() {
    std::puts("assist from 12 unknown rotor angles");
    for (int deg = 0; deg < 360; deg += 30) {
        EpsScenario s;
        s.theta0 = frame::wrap(deg / kDeg);
        s.seed   = static_cast<unsigned>(deg + 1);
        char name[32];
        std::snprintf(name, sizeof name, "theta0 = %d deg", deg);
        expect_good_assist(name, s);
    }

    std::puts("variations");
    EpsScenario s;
    s.theta0 = 2.0;
    s.ramp   = 0.1;
    expect_good_assist("fast steering (0.1 s)", s);

    s             = {};
    s.theta0      = 2.0;
    s.steer_start = 0.0;
    expect_good_assist("steering at power-up", s);

    // About 30 % of the torque is reluctance torque, proportional to Lq - Ld, so
    // a 10 % inductance error costs about 3 % of the torque.
    for (double k : {0.9, 1.1}) {
        s          = {};
        s.theta0   = 2.0;
        s.motor.ld = k * MotorParams{}.ld;
        s.motor.lq = k * MotorParams{}.lq;
        expect_good_assist(k < 1.0 ? "inductance -10 %" : "inductance +10 %", s, 0.04);
    }

    std::printf("RESULT unit_eps_hfi %s (%d failures)\n", g_failures == 0 ? "PASS" : "FAIL",
                g_failures);
    return g_failures == 0 ? 0 : 1;
}
