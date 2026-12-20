// =============================================================================
//  eps_main.cpp  —  simulation entry point
// -----------------------------------------------------------------------------
//  Project : bldc-foc-sim / 09-foc-pwm-eps-fault-detection
//  Sensorless electric power steering with fault injection, fault detection and
//  a safe state (assist off, manual steering remains).
//
//  License : Apache-2.0 (see LICENSE at repo root)
// =============================================================================

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <string>
#include <string_view>
#include "eps_scenario.hpp"

namespace {

constexpr double kDeg = 180.0 / frame::kPi;

void usage() {
    std::puts("Usage: EpsGearboxSim [options]\n"
              "  --theta0 <deg>      initial electrical angle, unknown to the drive (120)\n"
              "  --tmax <Nm>         driver torque (5.0)\n"
              "  --ramp <s>          ramp time of the driver torque (1.0)\n"
              "  --steer_start <s>   time at which the driver starts steering (0.2)\n"
              "  --fault <name>      none | angle_flip | angle_jump | frozen | sensor_zero |\n"
              "                      sensor_offset (none)\n"
              "  --fault_time <s>    time of the fault (1.8)\n"
              "  --no_monitor        switch the safety monitor off\n"
              "  --dead_time <us>    inverter dead time (1.0)\n"
              "  --offset <x>        scales the current sensor offsets of +2/-1.5/+1 A (1.0)\n"
              "  --gain_err <x>      scales the current sensor gain errors of +2/-2/+1 % (1.0)\n"
              "  --noise <A>         phase current noise, standard deviation (0.1)\n"
              "  --comp_dead_time <us>  dead time assumed by the controller (as --dead_time)\n"
              "  --no_dead_time_comp | --no_offset_comp\n"
              "  --span <s>          simulated time (5.0)\n"
              "  --csv_out <path> | --no_csv | --quiet");
}

bool parse_fault(std::string_view name, InjectedFault& fault) {
    if (name == "none")
        fault = InjectedFault::None;
    else if (name == "angle_flip")
        fault = InjectedFault::AngleFlip;
    else if (name == "angle_jump")
        fault = InjectedFault::AngleJump;
    else if (name == "frozen")
        fault = InjectedFault::EstimatorFrozen;
    else if (name == "sensor_zero")
        fault = InjectedFault::SensorZero;
    else if (name == "sensor_offset")
        fault = InjectedFault::SensorOffset;
    else
        return false;
    return true;
}

} // namespace

int main(int argc, char* argv[]) {
    EpsScenario s;
    std::string csv_out = "data/eps_output.csv";
    bool        no_csv  = false;
    bool        quiet   = false;
    double      comp_dt = -1.0;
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
        if (a == "--quiet") {
            quiet = true;
            continue;
        }
        if (a == "--no_monitor") {
            s.monitoring = false;
            continue;
        }
        if (a == "--no_dead_time_comp") {
            s.comp.dead_time = false;
            continue;
        }
        if (a == "--no_offset_comp") {
            s.comp.offset = false;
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
        else if (a == "--fault_time")
            s.fault_time = value;
        else if (a == "--fault" && parse_fault(text, s.fault))
            continue;
        else if (a == "--tmax")
            s.tmax = value;
        else if (a == "--ramp" && value > 0.0)
            s.ramp = value;
        else if (a == "--steer_start")
            s.steer_start = value;
        else if (a == "--noise")
            s.errors.noise = value;
        else if (a == "--dead_time")
            s.errors.dead_time = value * 1.0e-6;
        else if (a == "--comp_dead_time")
            comp_dt = value * 1.0e-6;
        else if (a == "--offset")
            s.errors.offset *= value;
        else if (a == "--gain_err")
            s.errors.gain =
                Eigen::Vector3d::Ones() + value * (s.errors.gain - Eigen::Vector3d::Ones());
        else if (a == "--span")
            s.span = value;
        else if (a == "--csv_out")
            csv_out = text;
        else {
            std::fprintf(stderr, "Unknown option or invalid value: %s\n", argv[i - 1]);
            return 2;
        }
    }

    s.comp.dead_time_s = comp_dt >= 0.0 ? comp_dt : s.errors.dead_time;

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
        csv << "time,state,hand_torque,torsion_torque,sensor_filt,torque_ref,motor_torque,"
               "assist_torque,theta_sw,theta_col,rack_disp,rack_force,omega_motor,id,iq,"
               "angle_error,saliency_ratio\n";
    }

    const EpsResult r = run_eps(s, [&](const EpsSample& x) {
        if (no_csv)
            return;
        const Eigen::Vector2d idq = x.motor.current_dq();
        csv << std::format(
            "{:.6f},{},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f},{:.6f},{:.6f},"
            "{:.7f},{:.3f},{:.4f},{:.4f},{:.4f},{:.4f},{:.4f}\n",
            x.t, to_string(x.drive.state()), x.hand_torque, x.gearbox.torsion_torque, x.sensor_filt,
            x.torque_ref, x.motor.torque(), kEpsGearRatio * x.motor.torque(), x.gearbox.theta_sw,
            x.gearbox.theta_col, x.gearbox.rack_disp, x.gearbox.rack_force, x.motor.omega(), idq(0),
            idq(1), x.angle_err * kDeg, x.drive.monitor().ratio());
    });

    std::printf("RESULT state=%s torsion_ss=%.6f assist_ss=%.6f rack_force_ss=%.2f"
                " rack_disp_mm=%.3f angle_err_start=%.4f angle_err_max=%.4f angle_err_ss=%.4f"
                " angle_err_rms=%.4f torque_err_rms=%.4f wrong_assist=%.4f\n",
                to_string(r.state), r.gearbox.torsion_torque, r.gearbox.assist_torque,
                r.gearbox.rack_force, r.gearbox.rack_disp * 1000.0, r.start_err * kDeg,
                r.max_err * kDeg, r.final_err * kDeg, r.rms_err * kDeg, r.torque_rms,
                r.wrong_assist);

    std::printf("SAFETY detected=%s detect_ms=%.2f hazard_ms=%.2f ratio=%.3f..%.3f sum_max=%.2f\n",
                to_string(r.detected), r.detect_time * 1000.0, r.hazard_time * 1000.0, r.ratio_min,
                r.ratio_max, r.sum_max);

    if (!quiet) {
        std::printf("Highest motor speed: %.2f rad/s\n", r.motor_speed);
        if (r.state == DriveState::Safe)
            std::puts("Fault detected: assist switched off, manual steering remains.");
        else if (r.state != DriveState::Run)
            std::puts("The startup sequence did not complete; there was no assist.");
        if (!no_csv)
            std::printf("Waveforms: %s  (plot: python scripts/compare_monitor.py)\n",
                        csv_out.c_str());
    }
    return r.state == DriveState::Failed ? 1 : 0;
}
