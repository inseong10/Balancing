"""Prepare and analyze one-factor IMU, cadence and delay sweeps."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

from replay_experiment import DURATION, PUSH_START, read_csv, summarize

# Each tuple defines schedule, fraction of non-gravity acceleration, sensor age.
CASES = {
    "reference": ("after_clean", 1.0, 0),
    "motion_half": ("after_clean", 0.5, 0),
    "gravity_only": ("after_clean", 0.0, 0),
    "period_12_75": ("period_12750", 1.0, 0),
    "period_13_33": ("period_13326", 1.0, 0),
    "period_15": ("period_15000", 1.0, 0),
    "period_old_trace": ("period_old_trace", 1.0, 0),
    "delay_1": ("after_clean", 1.0, 1),
    "delay_2": ("after_clean", 1.0, 2),
    "delay_5": ("after_clean", 1.0, 5),
    "delay_10": ("after_clean", 1.0, 10),
    "gravity_delay_2": ("after_clean", 0.0, 2),
    "startup_gravity": ("after_clean", 1.0, 0),
    "phase_3": ("phase_3", 1.0, 0),
}


def prepare(output):
    output.mkdir(parents=True, exist_ok=True)
    current = output.parent / "timing-replay"
    # Keep the exact original control schedule for the reference and input sweeps.
    (output / "after_clean.schedule.csv").write_bytes((current / "after_clean.schedule.csv").read_bytes())
    with (current / "after_clean.schedule.csv").open(newline="") as source, \
            (output / "phase_3.schedule.csv").open("w", newline="") as target:
        writer = csv.writer(target)
        for due, period, status in csv.reader(source):
            writer.writerow((int(due) + 3000, period, status))
    with (current / "before_clean.schedule.csv").open(newline="") as stream:
        old_periods = [int(row[1]) for row in csv.reader(stream)]
    for name in ("period_12750", "period_13326", "period_15000", "period_old_trace"):
        periods = old_periods if name == "period_old_trace" else [int(name.split("_")[1])]
        time_us = 0
        with (output / f"{name}.schedule.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            index = 0
            while time_us < (DURATION + 0.02) * 1e6:
                period = periods[index % len(periods)]
                time_us += period
                writer.writerow((time_us + 1640, period, 1))
                index += 1


def rms(values):
    return math.sqrt(statistics.fmean(value * value for value in values))


def analyze(output):
    runs = {name: read_csv(output / f"{name}.csv") for name in CASES}
    results = {name: summarize(rows) for name, rows in runs.items()}
    common_end = min(1.5, *(metrics["cutoff_time_s"] or DURATION for metrics in results.values()))
    for name, rows in runs.items():
        metrics = results[name]
        samples = [row for row in rows if row["control_event"] == "1"
                   and PUSH_START <= float(row["time"]) < common_end]
        before_cutoff = [row for row in rows if row["control_event"] == "1"
                         and PUSH_START <= float(row["time"]) < (metrics["cutoff_time_s"] or DURATION)]
        angle_error = lambda row: float(row["pitch_deg"]) - float(row["true_pitch_deg"])
        accel_contamination = lambda row: (
            (float(row["acc_pitch_deg"]) - float(row["gravity_pitch_deg"]) + 180) % 360 - 180
        )
        metrics.update({
            "common_window_estimate_rms_deg": rms([angle_error(row) for row in samples]),
            "common_window_accel_non_gravity_rms_deg": rms([accel_contamination(row) for row in samples]),
            "pre_cutoff_estimate_peak_deg": max(abs(angle_error(row)) for row in before_cutoff),
            "first_estimate_error_over_1deg_s": next(
                (float(row["time"]) for row in before_cutoff if abs(angle_error(row)) >= 1.0), None),
            "first_saturation_s": next(
                (float(row["time"]) for row in before_cutoff if abs(float(row["pwm"])) >= 900), None),
        })
        first = next(row for row in rows if row["control_event"] == "1")
        metrics["first_control_event"] = {
            key: float(first[key]) for key in ("time", "true_pitch_deg", "pitch_deg", "acc_pitch_deg",
                                              "filter_acc_pitch_deg", "acc_norm_mps2", "pwm")
            if key in first
        }
    comparison = {"common_window_s": [PUSH_START, common_end], "results": results}
    if (output / "reference_no_push.csv").is_file():
        comparison["reference_no_push"] = summarize(read_csv(output / "reference_no_push.csv"))
    (output / "comparison.json").write_text(json.dumps(comparison, indent=2) + "\n")
    print(json.dumps(comparison, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "analyze"))
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    (prepare if args.action == "prepare" else analyze)(args.output)
