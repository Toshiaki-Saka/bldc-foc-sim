"""Inject a fault into model 09 with the safety monitor off and on.

Usage: python scripts/compare_monitor.py [--fault NAME] [--fault_time S] [--save PNG]
"""

import argparse
import csv
import subprocess
import tempfile
from pathlib import Path

import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
FAULTS = ("angle_flip", "angle_jump", "frozen", "sensor_zero", "sensor_offset")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fault", choices=FAULTS, default="angle_flip")
    parser.add_argument("--fault_time", type=float, default=1.8)
    parser.add_argument("--save", help="write a PNG instead of opening a window")
    args = parser.parse_args()

    exe = next((p for n in ("EpsGearboxSim.exe", "EpsGearboxSim") if (p := ROOT / n).exists()), None)
    if exe is None:
        raise SystemExit("EpsGearboxSim not found: build the model first")

    fig, axes = plt.subplots(2, 2, figsize=(11, 7), sharex=True, sharey="row", layout="constrained")
    with tempfile.TemporaryDirectory() as tmp:
        for column, (name, options) in zip(axes.T, {"monitor off": ["--no_monitor"], "monitor on": []}.items()):
            out = Path(tmp) / "run.csv"
            run = subprocess.run(
                [exe, "--quiet", "--fault", args.fault, "--fault_time", str(args.fault_time),
                 "--csv_out", out, *options],
                capture_output=True, text=True, check=True,
            )
            print(f"{name}: {run.stdout.strip()}")
            with open(out, newline="") as f:
                rows = [r for r in csv.DictReader(f) if abs(float(r["time"]) - args.fault_time) < 0.3]
            t = [float(r["time"]) for r in rows]
            column[0].plot(t, [float(r["torsion_torque"]) for r in rows], label="driver (torsion bar)")
            column[0].plot(t, [float(r["assist_torque"]) for r in rows], lw=0.8, label="assist")
            column[0].set_title(f"{args.fault}, {name}")
            column[1].plot(t, [float(r["angle_error"]) for r in rows], lw=0.8)
            column[1].set_xlabel("Time [s]")
    axes[0][0].set_ylabel("Torque [Nm]")
    axes[1][0].set_ylabel("Angle error [deg el.]")
    axes[0][0].legend()
    for ax in axes.flat:
        ax.axvline(args.fault_time, color="0.5", ls="--", lw=0.8)
        ax.grid(alpha=0.3)

    if args.save:
        fig.savefig(args.save, dpi=100)
    else:
        plt.show()


if __name__ == "__main__":
    main()
