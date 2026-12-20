// =============================================================================
//  test_ipmsm_hfi.cpp  —  numerical tests for model 06
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 06-foc-pwm-ipmsm-hfi
//  Mirror matrix, plant physics, and sensorless startup from unknown angles.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <cmath>
#include <cstdio>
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

void test_mirror_matrix() {
    std::puts("mirror matrix");
    const MotorParams     p;
    const Eigen::Matrix2d eye = Eigen::Matrix2d::Identity();
    for (double th = -3.0; th < 3.1; th += 0.37) {
        const Eigen::Matrix2d q = frame::mirror(th);
        check((q * q - eye).norm() < 1e-12, "Q*Q = I", th);

        const double          phi = 0.4;
        const Eigen::Vector2d r   = q * Eigen::Vector2d(std::cos(phi), std::sin(phi));
        check(std::abs(frame::wrap(std::atan2(r(1), r(0)) - (2.0 * th - phi))) < 1e-12,
              "reflection about the d axis", th);

        Eigen::Matrix2d rot;
        rot << std::cos(th), -std::sin(th), std::sin(th), std::cos(th);
        const Eigen::Matrix2d l = rot * Eigen::Vector2d(p.ld, p.lq).asDiagonal() * rot.transpose();
        const Eigen::Matrix2d lmq = 0.5 * (p.ld + p.lq) * eye + 0.5 * (p.ld - p.lq) * q;
        check((l - lmq).norm() < 1e-15, "L = Li*I + Lm*Q", th);
    }
}

// Integrates d(lambda)/dt = v - R*i in the stationary frame, where no
// cross-coupling or back-EMF term appears, and obtains i from the mirror-matrix
// inductance. It shares no equation with the plant's dq form.
void test_plant_against_stationary_frame(double lq) {
    std::printf("plant vs stationary-frame flux model (Lq = %.1e)\n", lq);
    MotorParams p;
    p.lq     = lq;
    p.ld_sat = 1.0;
    p.j      = 1.0e9; // constant speed
    IpmsmModel motor(p, 0.7);
    motor.set_speed(100.0);

    const double    we = 100.0 * p.pole_pairs;
    double          th = 0.7;
    Eigen::Vector2d lambda(p.psi * std::cos(th), p.psi * std::sin(th));
    const auto      current = [&](const Eigen::Vector2d& f, double a) -> Eigen::Vector2d {
        const Eigen::Matrix2d l = 0.5 * (p.ld + p.lq) * Eigen::Matrix2d::Identity() +
                                  0.5 * (p.ld - p.lq) * frame::mirror(a);
        return l.inverse() * (f - p.psi * Eigen::Vector2d(std::cos(a), std::sin(a)));
    };

    double       worst = 0.0;
    double       peak  = 0.0;
    const int    sub   = 100;
    const double h     = kDt / sub;
    for (int k = 0; k < 400; ++k) {
        const double          a = 350.0 * k * kDt;
        const Eigen::Vector2d v(6.0 * std::cos(a), 6.0 * std::sin(a));
        motor.step(frame::to_uvw(v, 0.0), 0.0);
        for (int n = 0; n < sub; ++n) {
            const Eigen::Vector2d mid = lambda + 0.5 * h * (v - p.r * current(lambda, th));
            lambda += h * (v - p.r * current(mid, th + 0.5 * we * h));
            th += we * h;
        }
        const Eigen::Vector2d i = current(lambda, th);

        worst = std::max(worst, (frame::to_dq(motor.phase_current(), 0.0) - i).norm());
        peak  = std::max(peak, i.norm());
    }
    check(peak > 10.0, "test excites a meaningful current", peak);
    check(worst < 1e-3 * peak, "currents agree within 0.1 %", worst / peak);
}

void test_startup_from_any_angle() {
    std::puts("startup from 24 unknown angles");
    double worst = 0.0;
    for (int deg = 0; deg < 360; deg += 15) {
        Scenario s;
        s.theta0               = frame::wrap(deg / kDeg);
        s.seed                 = static_cast<unsigned>(deg + 1);
        const ScenarioResult r = run_scenario(s);
        check(r.state == DriveState::Run, "startup completes", deg);
        check(std::abs(r.start_err) * kDeg < 5.0, "angle and polarity correct", r.start_err * kDeg);
        check(r.max_err * kDeg < 30.0, "never loses the rotor", r.max_err * kDeg);
        check(std::abs(r.final_err) * kDeg < 5.0, "holds standstill under load",
              r.final_err * kDeg);
        check(std::abs(r.top_speed_err) < 3.0, "reaches the top speed", r.top_speed_err);
        worst = std::max(worst, r.max_err * kDeg);
    }
    std::printf("  worst angle error during RUN: %.2f deg\n", worst);
}

void test_variations() {
    std::puts("reverse rotation, no noise, parameter mismatch");
    const auto run = [](const char* name, const Scenario& s) {
        const ScenarioResult r = run_scenario(s);
        std::printf("  %-18s max %6.2f deg, final %6.2f deg, speed error %6.2f rad/s\n", name,
                    r.max_err * kDeg, r.final_err * kDeg, r.top_speed_err);
        check(r.state == DriveState::Run && r.max_err * kDeg < 40.0, name, r.max_err * kDeg);
        check(std::abs(r.top_speed_err) < 5.0, name, r.top_speed_err);
    };
    Scenario s;
    s.theta0 = 2.0;
    s.speed  = -150.0;
    run("reverse", s);

    s       = {};
    s.noise = 0.0;
    for (double th : {0.0, frame::kPi / 2.0, frame::kPi}) {
        s.theta0 = th;
        run("no noise", s);
    }

    s        = {};
    s.theta0 = 2.0;
    for (double k : {0.9, 1.1}) {
        s.plant.ld = k * s.nominal.ld;
        s.plant.lq = k * s.nominal.lq;
        run(k < 1.0 ? "inductance -10 %" : "inductance +10 %", s);
    }
    s.plant   = s.nominal;
    s.plant.r = 1.3 * s.nominal.r;
    run("resistance +30 %", s);
}

// Ripple of the estimated angle must not leak into the HFI signal through the
// load current. It used to cause a 500 Hz oscillation above about 55 A.
void test_no_oscillation_at_high_load() {
    std::puts("no oscillation when holding a high load");
    Scenario s;
    s.noise                = 0.0;
    s.tload                = 4.0;
    const ScenarioResult r = run_scenario(s);
    check(std::abs(r.final_err) * kDeg < 1.0, "steady angle at 4 Nm", r.final_err * kDeg);
}

void test_refuses_when_unobservable() {
    std::puts("refuses to start without saliency or saturation");
    Scenario s;
    s.span     = 0.3;
    s.plant.lq = s.nominal.lq = s.nominal.ld;
    check(run_scenario(s).state == DriveState::Failed, "SPMSM is refused", 0.0);

    s              = {};
    s.span         = 0.3;
    s.plant.ld_sat = 1.0;
    check(run_scenario(s).state == DriveState::Failed, "unknown polarity is refused", 0.0);
}

} // namespace

int main() {
    test_mirror_matrix();
    test_plant_against_stationary_frame(2.0e-4);
    test_plant_against_stationary_frame(1.0e-4); // Ld = Lq: the SPMSM limit
    test_startup_from_any_angle();
    test_variations();
    test_no_oscillation_at_high_load();
    test_refuses_when_unobservable();
    std::printf("RESULT unit_ipmsm_hfi %s (%d failures)\n", g_failures == 0 ? "PASS" : "FAIL",
                g_failures);
    return g_failures == 0 ? 0 : 1;
}
