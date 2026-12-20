"""Plot the sensorless startup of model 06 from data/sim_output.csv.

Usage: python scripts/plot_startup.py [--csv PATH] [--save PNG]
"""

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", default=ROOT / "data" / "sim_output.csv")
    parser.add_argument("--save", help="write a PNG instead of opening a window")
    args = parser.parse_args()

    with open(args.csv, newline="") as f:
        rows = list(csv.DictReader(f))

    def col(name: str) -> list[float]:
        return [float(r[name]) for r in rows]

    t = col("Time")
    fig, (speed, angle, start, current) = plt.subplots(4, 1, figsize=(10, 11), layout="constrained")

    speed.plot(t, col("SpeedRef"), "--", color="0.5", label="reference")
    speed.plot(t, col("Speed"), label="true")
    speed.plot(t, col("SpeedEst"), lw=0.8, label="estimated")
    speed.set_ylabel("Speed [rad/s]")

    angle.plot(t, col("AngleError"), lw=0.8, label="true - estimated")
    angle.set_ylim(-20, 20)
    angle.set_ylabel("Angle error [deg el.]")
    weight = angle.twinx()
    weight.fill_between(t, col("EmfWeight"), color="tab:orange", alpha=0.15)
    weight.set_ylim(0, 1)
    weight.set_ylabel("EMF weight (shaded)")

    n = sum(x < 0.16 for x in t)
    start.plot(t[:n], col("ThetaTrue")[:n], label="true angle")
    start.plot(t[:n], col("ThetaEst")[:n], label="estimated angle")
    start.set_ylabel("Startup angle [deg el.]")

    current.plot(t, col("id"), lw=0.6, label="id")
    current.plot(t, col("iq"), lw=0.6, label="iq")
    current.set_ylabel("Current [A]")
    current.set_xlabel("Time [s]")

    for ax in (speed, angle, start, current):
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right")

    if args.save:
        fig.savefig(args.save, dpi=110)
    else:
        plt.show()


if __name__ == "__main__":
    main()
