// =============================================================================
//  test_inverter_errors.cpp  —  tests for model 08
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 08-foc-pwm-eps-inverter-errors
//  Shows that dead time breaks the sensorless startup and that compensation
//  restores it.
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

bool works(const EpsResult& r) {
    return r.state == DriveState::Run && r.max_err * kDeg < 10.0 && r.wrong_assist < 0.1;
}

EpsScenario at(int deg) {
    EpsScenario s;
    s.theta0 = frame::wrap(deg / kDeg);
    s.seed   = static_cast<unsigned>(deg + 1);
    return s;
}

void test_dead_time_error() {
    std::puts("dead time error");
    const Eigen::Vector3d e = dead_time_error({50.0, -50.0, 0.0}, 1.0e-6);
    check(std::abs(e(0) - 1.92) < 1e-12, "Vdc * td * fsw for positive current", e(0));
    check(std::abs(e(1) + 1.92) < 1e-12, "opposite sign for negative current", e(1));
    check(e(2) == 0.0, "zero at zero current", e(2));
}

void test_offset_calibration() {
    std::puts("offset calibration");
    const PowerStageErrors errors;
    PowerStage             power(errors, 1);
    SensorlessDrive        drive(MotorParams{}, kVdc, Compensation{});
    while (drive.state() == DriveState::Calibrate)
        (void) drive.step(power.measure(Eigen::Vector3d::Zero()), 0.0);
    const double residual = (drive.offset() - errors.offset).cwiseAbs().maxCoeff();
    check(residual < 0.05, "offset found within 50 mA", residual);
}

void test_compensated() {
    std::puts("with compensation, 12 rotor angles");
    double worst = 0.0;
    for (int deg = 0; deg < 360; deg += 30) {
        const EpsResult r = run_eps(at(deg));
        check(works(r), "assist works", deg);
        worst = std::max(worst, r.max_err * kDeg);
    }
    std::printf("  worst angle error %.2f deg\n", worst);

    for (double assumed : {0.8e-6, 1.2e-6}) {
        EpsScenario s      = at(120);
        s.comp.dead_time_s = assumed;
        check(works(run_eps(s)), "tolerates 20 % error of the assumed dead time", assumed);
    }
}

void test_uncompensated() {
    std::puts("without dead time compensation, 12 rotor angles");
    int refused = 0;
    int lost    = 0;
    for (int deg = 0; deg < 360; deg += 30) {
        EpsScenario s     = at(deg);
        s.comp.dead_time  = false;
        const EpsResult r = run_eps(s);
        if (r.state == DriveState::Failed)
            ++refused;
        else if (!works(r))
            ++lost;
    }
    std::printf("  startup refused %d, rotor lost or large error %d, fine %d\n", refused, lost,
                12 - refused - lost);
    check(refused + lost >= 10, "dead time breaks the uncompensated drive", refused + lost);
}

} // namespace

int main() {
    test_dead_time_error();
    test_offset_calibration();
    test_compensated();
    test_uncompensated();
    std::printf("RESULT unit_inverter_errors %s (%d failures)\n", g_failures == 0 ? "PASS" : "FAIL",
                g_failures);
    return g_failures == 0 ? 0 : 1;
}
