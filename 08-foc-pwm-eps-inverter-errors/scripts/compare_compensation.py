"""Compare model 08 with ideal hardware, without and with compensation.

Usage: python scripts/compare_compensation.py [--theta0 DEG] [--save PNG]
"""

import argparse
import csv
import subprocess
import tempfile
from pathlib import Path

import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
CASES = {
    "ideal hardware": ["--dead_time", "0", "--offset", "0", "--gain_err", "0"],
    "errors, no compensation": ["--no_dead_time_comp", "--no_offset_comp"],
    "errors, compensated": [],
}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--theta0", default="90", help="initial rotor angle [deg el.]")
    parser.add_argument("--save", help="write a PNG instead of opening a window")
    args = parser.parse_args()

    exe = next((p for n in ("EpsGearboxSim.exe", "EpsGearboxSim") if (p := ROOT / n).exists()), None)
    if exe is None:
        raise SystemExit("EpsGearboxSim not found: build the model first")

    fig, axes = plt.subplots(2, 3, figsize=(13, 7), sharex=True, sharey="row", layout="constrained")
    with tempfile.TemporaryDirectory() as tmp:
        for column, (name, options) in zip(axes.T, CASES.items()):
            out = Path(tmp) / "run.csv"
            # exit code 1 means that the startup was refused, which is a valid result here
            run = subprocess.run(
                [exe, "--quiet", "--theta0", args.theta0, "--csv_out", out, *options],
                capture_output=True, text=True,
            )
            print(f"{name}: {run.stdout.strip()}")
            with open(out, newline="") as f:
                rows = list(csv.DictReader(f))[::10]
            t = [float(r["time"]) for r in rows]
            column[0].plot(t, [float(r["angle_error"]) for r in rows], lw=0.6)
            column[0].set_title(name)
            column[1].plot(t, [float(r["hand_torque"]) for r in rows], label="driver")
            column[1].plot(t, [float(r["assist_torque"]) for r in rows], lw=0.6, label="assist")
            column[1].set_xlabel("Time [s]")
    axes[0][0].set_ylabel("Angle error [deg el.]")
    axes[1][0].set_ylabel("Torque [Nm]")
    axes[1][0].legend()
    for ax in axes.flat:
        ax.grid(alpha=0.3)

    if args.save:
        fig.savefig(args.save, dpi=100)
    else:
        plt.show()


if __name__ == "__main__":
    main()
