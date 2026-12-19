"""Plot matched Webots trials with replayed Nucleo control timing."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from replay_experiment import CASES, PUSH_END, PUSH_START, read_csv

COLORS = {"ideal": "#176875", "fused": "#b94a46"}
CASES_LABELS = ("Before\nhealthy", "After\nhealthy", "Before\nI2C faults",
                "After\nI2C faults", "Guard\nSDA hold")
METRICS = (("pitch_rms_deg", "Upright error RMS (deg)", True),
           ("max_pitch_deviation_deg", "Maximum upright deviation (deg)", True),
           ("settling_time_s_after_push", "Settling after push (s)", False),
           ("peak_speed_mps", "Peak linear speed (m/s)", False))


def metric_plot(path):
    results = {mode: json.loads((folder / "comparison.json").read_text())["results"]
               for mode, folder in (("ideal", path / "ideal"), ("fused", path))}
    fig, axes = plt.subplots(2, 2, figsize=(12.6, 7.2), layout="constrained")
    for ax, (metric, label, logarithmic) in zip(axes.flat, METRICS):
        if logarithmic:
            ax.set_yscale("log")
            ax.set_ylim(0.09, 220)
        elif metric.startswith("settling"):
            ax.set_ylim(0, 8.6)
        else:
            ax.set_ylim(0, 1.86)
        ax.set_ylabel(label)
        ax.set_xticks(range(len(CASES)), CASES_LABELS)
        ax.set_xlim(-0.55, 4.55)
        ax.grid(axis="y", alpha=0.22)
        ax.set_axisbelow(True)
        for mode, shift, marker in (("ideal", -0.16, "o"), ("fused", 0.16, "s")):
            for i, key in enumerate(CASES):
                value = results[mode][key][metric]
                if value is None:
                    # Use axis coordinates for absence instead of turning it into a fake time.
                    ax.text(i + shift, 0.04, "N/S", transform=ax.get_xaxis_transform(),
                            ha="center", va="bottom", fontsize=8, color=COLORS[mode])
                    continue
                ax.plot(i + shift, value, marker=marker, linestyle="none", color=COLORS[mode],
                        label=(("True attitude" if mode == "ideal" else "Firmware filter")
                               if i == 0 else None))
                offset = -12 if logarithmic and key == "guard_i2c" and mode == "ideal" else 7
                ax.annotate(f"{value:.2f}", (i + shift, value), xytext=(0, offset),
                            textcoords="offset points", fontsize=8, ha="center", color=COLORS[mode])
    axes[0, 0].legend(loc="upper left", fontsize=8)
    fig.suptitle("Webots response with measured STM32 timing\n"
                 "Same 0.5 N × 0.2 s push · pitch metrics include falls · N/S = did not settle",
                 fontsize=14)
    fig.savefig(path / "performance.png", dpi=150)
    plt.close(fig)


def response_plot(path):
    fig, axes = plt.subplots(2, 3, figsize=(14, 6.8), sharex=True, layout="constrained")
    panels = (("Healthy", ("before_clean", "after_clean")),
              ("NACK and START timeout", ("before_i2c", "after_i2c")),
              ("Repeated NACK and SDA held low", ("guard_i2c",)))
    for column, (title, cases) in enumerate(panels):
        axes[0, column].set_title(title)
        for mode, folder in (("ideal", path / "ideal"), ("fused", path)):
            for case in cases:
                rows = read_csv(folder / f"{case}.csv")
                # Display the first six seconds at 5 ms spacing. Metrics use all 1 ms rows.
                window = rows[:6000:5]
                style = "--" if case.startswith("before") else "-"
                label = ("Before" if style == "--" else ("After" if case != "guard_i2c" else "Guard"))
                label += " · " + ("true attitude" if mode == "ideal" else "filter")
                cutoff = next((float(row["time"]) for row in rows if row["stopped"] == "1"), None)
                for ax, key in zip(axes[:, column], ("true_pitch_deg", "linear_speed_mps")):
                    ax.plot([float(row["time"]) for row in window], [float(row[key]) for row in window],
                            color=COLORS[mode], linestyle=style, linewidth=1.35, label=label)
                    if cutoff is not None and cutoff <= 6:
                        ax.axvline(cutoff, color=COLORS[mode], linestyle=":", alpha=0.55)
        for ax in axes[:, column]:
            ax.axvspan(PUSH_START, PUSH_END, color="#ddad38", alpha=0.27)
            ax.grid(alpha=0.2)
            ax.set_xlim(0, 6)
        axes[0, column].set_ylim(-95, 95 if column == 2 else 12)
        axes[1, column].set_ylim(0, 1.75)
        axes[1, column].set_xlabel("Simulation time (s)")
        axes[1, column].legend(loc="upper right", fontsize=7)
    axes[0, 0].set_ylabel("Body pitch (deg)")
    axes[1, 0].set_ylabel("Linear speed (m/s)")
    fig.suptitle("Matched push response · first 6 seconds\n"
                 "Shaded: push · dotted vertical lines: simulator cutoff", fontsize=14)
    fig.savefig(path / "response.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    metric_plot(args.output)
    response_plot(args.output)
