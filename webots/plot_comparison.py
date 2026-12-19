"""Plot the matched Webots push trials from their CSV logs (requires Matplotlib)."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, help="directory containing angle.csv, cascade.csv and cascade-reversed.csv")
    args = parser.parse_args()

    panels = [
        ("true_pitch_deg", "Body pitch (deg)"),
        ("vx_mps", "Forward velocity (m/s)"),
        ("x", "Forward displacement (m)"),
        ("pwm", "PWM control request"),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), sharex=True, layout="constrained")
    cases = [
        ("angle", "Angle PD / cascade with zero feedback", "#c23b22"),
        ("cascade", "Speed P + angle PD (normal)", "#00778b"),
        ("cascade-reversed", "Cascade, both encoder signs reversed", "#7952a3"),
    ]
    for filename, label, color in cases:
        with (args.logs / f"{filename}.csv").open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        active = [row for row in rows if row["stopped"] == "0"]
        cutoff = next((row for row in rows if row["stopped"] == "1"), None)
        for ax, (key, ylabel) in zip(axes.flat, panels):
            samples = active if key == "pwm" else rows
            origin = float(rows[0]["x"]) if key == "x" else 0.0
            ax.plot([float(row["time"]) for row in samples],
                    [float(row[key]) - origin for row in samples],
                    label=label, color=color, linewidth=1.8)
            if cutoff:
                ax.axvline(float(cutoff["time"]), color=color, linestyle=":", alpha=0.75)
            ax.set_ylabel(ylabel)

    for ax in axes.flat:
        ax.axvspan(1.0, 1.2, color="#e2b84f", alpha=0.25)
        ax.axhline(0, color="#888888", linewidth=0.6)
        ax.grid(alpha=0.2)
        ax.set_xlim(0, 6)
    for ax in axes[1]:
        ax.set_xlabel("Simulation time (s), first 6 of 15")
    axes[0, 0].legend(loc="lower right", fontsize=8)
    fig.suptitle("Balancing controller response to a forward push\n"
                 "Ideal IMU  |  shaded: 0.5 N push  |  dotted: simulated motor cutoff", fontsize=13)
    fig.savefig(args.logs / "loop-comparison.png", dpi=160)


if __name__ == "__main__":
    main()
