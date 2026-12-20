"""Plot the sensorless EPS run of model 07 from data/eps_output.csv.

Usage: python scripts/plot_eps.py [--csv PATH] [--save PNG]
"""

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", default=ROOT / "data" / "eps_output.csv")
    parser.add_argument("--save", help="write a PNG instead of opening a window")
    args = parser.parse_args()

    with open(args.csv, newline="") as f:
        rows = list(csv.DictReader(f))

    def col(name: str) -> list[float]:
        return [float(r[name]) for r in rows]

    t = col("time")
    fig, (torque, speed, angle, current) = plt.subplots(
        4, 1, figsize=(10, 11), sharex=True, layout="constrained"
    )

    torque.plot(t, col("hand_torque"), label="driver torque")
    torque.plot(t, col("assist_torque"), lw=0.8, label="assist torque (pinion)")
    torque.set_ylabel("Torque [Nm]")

    speed.plot(t, col("omega_motor"), label="motor speed (true)")
    speed.set_ylabel("Speed [rad/s]")

    run = [(x, e) for x, e, r in zip(t, col("angle_error"), rows) if r["state"] == "RUN"]
    angle.plot(*zip(*run), lw=0.8, label="angle error during RUN")
    angle.set_ylabel("Angle error [deg el.]")

    current.plot(t, col("id"), lw=0.5, label="id")
    current.plot(t, col("iq"), lw=0.5, label="iq")
    current.set_ylabel("Current [A]")
    current.set_xlabel("Time [s]")

    for ax in (torque, speed, angle, current):
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right")

    if args.save:
        fig.savefig(args.save, dpi=110)
    else:
        plt.show()


if __name__ == "__main__":
    main()
