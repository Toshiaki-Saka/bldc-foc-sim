// =============================================================================
//  main.cpp  —  simulation entry point
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 10-foc-pwm-ipmsm-field-weakening
//  Drives a salient motor without a position sensor beyond the speed at which its
//  back-EMF uses up the DC link voltage, by weakening the magnet field.
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <numbers>
#include <string>
#include <string_view>
#include "scenario.hpp"

namespace {

constexpr double kDeg = 180.0 / frame::kPi;

void usage() {
    std::puts("Usage: BrushlessDCMotor [options]\n"
              "  --theta0 <deg>     initial electrical angle, unknown to the drive (120)\n"
              "  --speed <rad/s>    top mechanical speed, sign = direction (1000)\n"
              "  --tload <Nm>       load torque from 0.2 s (0.2)\n"
              "  --noise <A>        phase current noise, standard deviation (0.1)\n"
              "  --ld <H> --lq <H>  inductances of motor and controller (1e-4, 2e-4)\n"
              "  --ld_sat <x>       saturated / unsaturated Ld, 1 = no saturation (0.5)\n"
              "  --psi_error <%>    magnet flux of the motor against the controller's value (0)\n"
              "  --vdc <V>          DC link voltage (48)\n"
              "  --span <s>         simulated time (2.0)\n"
              "  --no_fw            switch field weakening off\n"
              "  --csv_out <path> | --no_csv | --quiet");
}

} // namespace

int main(int argc, char* argv[]) {
    Scenario    s;
    std::string csv_out = "data/sim_output.csv";
    bool        no_csv  = false;
    bool        quiet   = false;
    s.theta0            = 120.0 / kDeg;

    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        if (a == "--help") {
            usage();
            return 0;
        }
        if (a == "--no_csv") {
            no_csv = true;
            continue;
        }
        if (a == "--no_fw") {
            s.field_weakening = false;
            continue;
        }
        if (a == "--quiet") {
            quiet = true;
            continue;
        }
        if (i + 1 >= argc) {
            std::fprintf(stderr, "Unknown option or missing value: %s\n", argv[i]);
            return 2;
        }
        const char*  text  = argv[++i];
        const double value = std::atof(text);
        if (a == "--theta0")
            s.theta0 = frame::wrap(value / kDeg);
        else if (a == "--speed")
            s.speed = value;
        else if (a == "--tload")
            s.tload = value;
        else if (a == "--noise")
            s.noise = value;
        else if (a == "--ld")
            s.plant.ld = s.nominal.ld = value;
        else if (a == "--lq")
            s.plant.lq = s.nominal.lq = value;
        else if (a == "--ld_sat")
            s.plant.ld_sat = value;
        else if (a == "--psi_error")
            s.plant.psi = s.nominal.psi * (1.0 + value / 100.0);
        else if (a == "--vdc")
            s.vdc = value;
        else if (a == "--span")
            s.span = value;
        else if (a == "--csv_out")
            csv_out = text;
        else {
            std::fprintf(stderr, "Unknown option: %s\n", argv[i - 1]);
            return 2;
        }
    }

    std::ofstream csv;
    if (!no_csv) {
        const auto dir = std::filesystem::path(csv_out).parent_path();
        if (!dir.empty())
            std::filesystem::create_directories(dir);
        csv.open(csv_out);
        if (!csv) {
            std::fprintf(stderr, "Cannot write %s\n", csv_out.c_str());
            return 1;
        }
        csv << "Time,State,ThetaTrue,ThetaEst,AngleError,SpeedRef,Speed,SpeedEst,"
               "id,iq,U,V,W,Te,Tload,EmfWeight,Injecting,VDemand,VLimit\n";
    }

    const ScenarioResult r = run_scenario(s, [&](const Sample& x) {
        if (no_csv)
            return;
        const auto&           est = x.drive.estimator();
        const Eigen::Vector2d idq = x.motor.current_dq();
        csv << std::format("{:.6f},{},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},"
                           "{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.3f},{},{:.3f},{:.3f}\n",
                           x.t, to_string(x.drive.state()), x.motor.theta() * kDeg,
                           est.theta() * kDeg, x.angle_err * kDeg, x.speed_ref, x.motor.omega(),
                           est.omega() / s.nominal.pole_pairs, idq(0), idq(1), x.i_uvw(0),
                           x.i_uvw(1), x.i_uvw(2), x.motor.torque(), x.load, est.emf_weight(),
                           est.injecting() ? 1 : 0, x.drive.voltage_demand(),
                           x.drive.voltage_limit());
    });

    std::printf("RESULT state=%s omega_ss=%.6f angle_err_start=%.6f angle_err_max=%.6f"
                " angle_err_ss=%.6f polarity_gap=%.6f\n",
                to_string(r.state), r.omega_final, r.start_err * kDeg, r.max_err * kDeg,
                r.final_err * kDeg, r.polarity_gap);
    // Peak line-to-line voltage that the magnet alone induces at this speed.
    const double emf = std::numbers::sqrt3 * s.plant.psi * s.plant.pole_pairs * std::abs(r.speed);
    std::printf("TOP speed=%.2f rpm=%.0f id=%.2f iq=%.2f torque=%.3f v_demand=%.2f i_max=%.1f"
                " emf_line=%.1f vdc=%.1f\n",
                r.speed, r.speed * 30.0 / frame::kPi, r.id, r.iq, r.torque, r.v_demand,
                r.max_current, emf, s.vdc);

    if (!quiet) {
        if (r.state == DriveState::Failed)
            std::puts("Startup refused: saliency or saturation is too small to find the angle.");
        else if (r.state != DriveState::Run)
            std::puts("The simulated time ended before the startup sequence finished.");
        if (!no_csv)
            std::printf("Waveforms: %s  (plot: python scripts/compare_field_weakening.py)\n",
                        csv_out.c_str());
    }
    return r.state == DriveState::Failed ? 1 : 0;
}
