"""Summarize and plot matched fixed-period trials of the startup acceleration gate."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from replay_experiment import PUSH_END, PUSH_START, read_csv, summarize


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    trials = {key: read_csv(args.output / f"{key}.csv") for key in ("before", "after")}
    meta = {key: json.loads((args.output / f"{key}.summary.json").read_text()) for key in trials}
    for key in ("imu", "timing_replay", "push", "model", "sensor_experiment"):
        if meta["before"][key] != meta["after"][key]:
            raise ValueError(f"Trials differ in {key}")
    if meta["before"]["startup_accel_gate"] or not meta["after"]["startup_accel_gate"]:
        raise ValueError("Expected baseline gate off and improved gate on")

    results = {}
    fig, axes = plt.subplots(3, 1, figsize=(10.2, 8), layout="constrained")
    for key, rows in trials.items():
        label, color = ("Before", "#ab3f37") if key == "before" else ("After", "#16786e")
        if sum(float(row["push_force_n"]) != 0 for row in rows) != 200:
            raise ValueError("Expected the matched 200-step push")
        events = [row for row in rows if row["control_event"] == "1"]
        if {int(row["replay_period_us"]) for row in events} != {10000}:
            raise ValueError("Expected 10 ms control schedule")
        result = summarize(rows)
        first = events[0]
        result.update(
            rejected_accel_samples=sum(int(row.get("startup_accel_skipped", "0")) for row in events),
            first_update_s=float(first["time"]),
            first_update_acc_norm_mps2=float(first["acc_norm_mps2"]),
            first_update_estimate_deg=float(first["pitch_deg"]),
            first_update_pwm=float(first["pwm"]),
        )
        results[key] = result
        early = [row for row in rows if float(row["time"]) <= 0.3]
        axes[0].plot([float(row["time"]) for row in early],
                     [float(row["pitch_deg"]) for row in early], color=color, label=label)
        for ax, metric in ((axes[1], "true_pitch_deg"), (axes[2], "linear_speed_mps")):
            ax.plot([float(row["time"]) for row in rows[::5]],
                    [float(row[metric]) for row in rows[::5]], color=color, label=label)
            if result["cutoff_time_s"] is not None:
                ax.axvline(result["cutoff_time_s"], color=color, linestyle=":", alpha=0.75)
    axes[0].set(ylabel="Estimated pitch (deg)", title="First 300 ms")
    axes[1].set_ylabel("True pitch (deg)")
    axes[2].set_ylabel("Linear speed (m/s)")
    axes[2].axhline(0.05, color="#666666", linestyle="--", linewidth=1, label="Settling speed threshold")
    for ax in axes:
        ax.set_xlabel("Simulation time (s)")
        ax.grid(alpha=.2)
        ax.legend(loc="best", fontsize=8)
    for ax in axes[1:]:
        ax.axvspan(PUSH_START, PUSH_END, color="#e2b84f", alpha=0.25)
        ax.set_xlim(0, 15)
    fig.suptitle("Startup acceleration gate at fixed 10 ms\nShaded: matching push · dotted: simulator cutoff")
    fig.savefig(args.output / "comparison.png", dpi=150)
    comparison = {"settings": {"period_ms": 10, "push_start_s": PUSH_START,
                               "push_end_s": PUSH_END, "force_n": 0.5}, "results": results}
    (args.output / "comparison.json").write_text(json.dumps(comparison, indent=2) + "\n")
    print(json.dumps(comparison, indent=2))


if __name__ == "__main__":
    main()
