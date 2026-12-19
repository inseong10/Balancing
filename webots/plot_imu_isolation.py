"""Plot the startup diagnostic and one-factor Webots sweeps."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from replay_experiment import read_csv

BASE, CLEAN, PHASE, HALF = "#b13f37", "#18776b", "#345d9b", "#a57125"


def plot(output):
    info = json.loads((output / "comparison.json").read_text())
    results = info["results"]
    rows = {name: read_csv(output / f"{name}.csv") for name in
            ("reference", "startup_gravity", "gravity_only", "phase_3", "motion_half")}
    fig, axes = plt.subplots(2, 2, figsize=(12, 7.4), layout="constrained")
    raw = [row for row in rows["reference"] if float(row["time"]) <= 0.040]
    time_ms = [1000 * float(row["time"]) for row in raw]
    ax = axes[0, 0]
    ax.plot(time_ms, [float(r["acc_pitch_deg"]) for r in raw], color=BASE, label="Raw accelerometer angle")
    ax.plot(time_ms, [float(r["true_pitch_deg"]) for r in raw], color="#333333", linestyle=":", label="True pitch")
    ax.axvline(12, color=BASE, alpha=.6, linestyle="--", label="First 10 ms update")
    ax.axvline(15, color=PHASE, alpha=.6, linestyle="--", label="First update with +3 ms phase")
    ax.set(xlabel="Time since simulation start (ms)", ylabel="Angle (deg)", title="Startup sample occurs before wheel contact")
    acc_axis = ax.twinx()
    acc_axis.plot(time_ms, [float(r["acc_norm_mps2"]) for r in raw], color="#888888", alpha=.55, label="Acceleration magnitude")
    acc_axis.set_ylabel("Acceleration magnitude (m/s²)", color="#666666")
    ax.legend(loc="upper right", fontsize=7)

    ax = axes[0, 1]
    for key, label, color in [("reference", "Raw acceleration", BASE),
                              ("motion_half", "50% motion component", HALF),
                              ("gravity_only", "Gravity only", CLEAN),
                              ("startup_gravity", "Gravity only for first sample", PHASE)]:
        cutoff = results[key]["cutoff_time_s"] or 3.0
        sample = [r for r in rows[key][::5] if float(r["time"]) < min(cutoff, 3.0)]
        ax.plot([float(r["time"]) for r in sample],
                [float(r["pitch_deg"]) - float(r["true_pitch_deg"]) for r in sample],
                color=color, label=label)
    ax.axvspan(0.6, 0.8, color="#dec374", alpha=0.3, label="Forward push")
    ax.axvline(2.794, linestyle=":", color=BASE)
    ax.set(xlabel="Simulation time (s)", ylabel="Estimated − true pitch (deg)",
           title="Isolating the accelerometer input")
    ax.legend(loc="upper right", fontsize=7)

    def sweep(ax, names, labels, title):
        for index, name in enumerate(names):
            result = results[name]
            value = result["common_window_estimate_rms_deg"]
            failed = result["cutoff_time_s"] is not None
            settled = result["settling_time_s_after_push"] is not None
            color = BASE if failed else CLEAN if settled else HALF
            ax.bar(index, value, color=color, width=.62)
            text = f'{value:.2f}\n' + (f'cut {result["cutoff_time_s"]:.2f}s' if failed
                    else f'settle {result["settling_time_s_after_push"]:.2f}s' if settled else 'unsettled')
            ax.text(index, value + .11, text, ha="center", va="bottom", fontsize=8, color=color)
        ax.set_xticks(range(len(names)), labels, fontsize=8)
        ax.set_ylim(0, 6.9)
        ax.set_ylabel("Estimation RMS (deg)")
        ax.set_title(title)
        ax.grid(axis="y", alpha=.20)
        ax.set_axisbelow(True)

    sweep(axes[1, 0], ("reference", "phase_3", "period_12_75", "period_13_33", "period_15", "period_old_trace"),
          ("10 ms", "10 ms\n+3 ms phase", "12.75 ms", "13.33 ms", "15 ms", "Old\ntrace"),
          "Cadence and initial phase")
    sweep(axes[1, 1], ("reference", "delay_1", "delay_2", "delay_5", "delay_10", "gravity_delay_2"),
          ("0 ms", "1 ms", "2 ms", "5 ms", "10 ms", "2 ms\ngravity only"),
          "Added IMU age at fixed 10 ms")
    begin, end = info["common_window_s"]
    fig.suptitle(f"Webots IMU isolation · unchanged filter and controller gains\n"
                 f"RMS window {begin:.3f}–{end:.3f} s · cutoff time from start · settling time after push", fontsize=13)
    fig.savefig(output / "imu-isolation.png", dpi=155)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    plot(parser.parse_args().output)
