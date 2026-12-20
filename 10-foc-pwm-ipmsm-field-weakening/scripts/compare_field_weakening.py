"""Compare model 10 with and without field weakening.

Usage: python scripts/compare_field_weakening.py [--speed RAD/S] [--tload NM] [--save PNG]
"""

import argparse
import csv
import subprocess
import tempfile
from pathlib import Path

import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--speed", default="1000")
    parser.add_argument("--tload", default="0.2")
    parser.add_argument("--save", help="write a PNG instead of opening a window")
    args = parser.parse_args()

    exe = next((p for n in ("BrushlessDCMotor.exe", "BrushlessDCMotor") if (p := ROOT / n).exists()), None)
    if exe is None:
        raise SystemExit("BrushlessDCMotor not found: build the model first")

    fig, axes = plt.subplots(3, 2, figsize=(11, 9), sharex=True, sharey="row", layout="constrained")
    cases = {"controller of model 06": ["--no_fw"], "field weakening": []}
    with tempfile.TemporaryDirectory() as tmp:
        for column, (name, options) in zip(axes.T, cases.items()):
            out = Path(tmp) / "run.csv"
            run = subprocess.run(
                [exe, "--quiet", "--speed", args.speed, "--tload", args.tload, "--csv_out", out, *options],
                capture_output=True, text=True, check=True,
            )
            print(f"{name}: {run.stdout.strip()}")
            with open(out, newline="") as f:
                rows = list(csv.DictReader(f))[::10]
            t = [float(r["Time"]) for r in rows]

            def plot(ax, key: str, label: str, style: str = "-") -> None:
                ax.plot(t, [float(r[key]) for r in rows], style, lw=0.9, label=label)

            column[0].set_title(name)
            plot(column[0], "SpeedRef", "reference", "--")
            plot(column[0], "Speed", "speed")
            plot(column[1], "id", "id")
            plot(column[1], "iq", "iq")
            plot(column[2], "VLimit", "limit", "--")
            plot(column[2], "VDemand", "demand")
            column[2].set_xlabel("Time [s]")
    for ax, label in zip(axes[:, 0], ("Speed [rad/s]", "Current [A]", "Voltage [V]")):
        ax.set_ylabel(label)
        ax.legend()
    for ax in axes.flat:
        ax.grid(alpha=0.3)

    if args.save:
        fig.savefig(args.save, dpi=100)
    else:
        plt.show()


if __name__ == "__main__":
    main()
