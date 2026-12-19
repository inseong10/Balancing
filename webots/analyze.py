#!/usr/bin/env python3
"""Summarize Webots telemetry. Stability is assessed from ground truth, not faulty sensors."""
import csv
import json
import math
from pathlib import Path
import statistics
import sys


def summarize(path):
    with Path(path).open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows:
        raise ValueError("No telemetry samples were recorded")
    for row in rows:
        for key, value in row.items():
            if key not in {"fault", "loop"} and not math.isfinite(float(value)):
                raise ValueError(f"Non-finite telemetry at {row['time']}: {key}")
    end = float(rows[-1]["time"])
    tail = [row for row in rows if float(row["time"]) >= end - 3.0]
    tail_speed = sum(float(row["linear_speed_mps"]) for row in tail) / len(tail)
    tail_pitch = max(abs(float(row["true_pitch_deg"])) for row in tail)
    cutoff = any(row["stopped"] == "1" for row in rows)
    active = [row for row in rows if row["stopped"] == "0"]
    first_cutoff = next((row for row in rows if row["stopped"] == "1"), None)
    x0, y0 = float(rows[0]["x"]), float(rows[0]["y"])
    summary = {
        "samples": len(rows), "duration_s": end,
        "faults": sorted({row["fault"] for row in rows}),
        "max_pitch_deg": max(abs(float(row["true_pitch_deg"])) for row in rows),
        "final_pitch_deg": float(rows[-1]["true_pitch_deg"]),
        "max_distance_m": max(math.hypot(float(row["x"]) - x0, float(row["y"]) - y0) for row in rows),
        "tail_mean_speed_mps": tail_speed, "tail_max_pitch_deg": tail_pitch,
        "motor_cutoff": cutoff,
        "cutoff_time_s": float(first_cutoff["time"]) if first_cutoff else None,
        "cutoff_reason": int(first_cutoff.get("cutoff_reason", 0)) if first_cutoff else 0,
        "peak_speed_before_cutoff_mps": max((float(row["linear_speed_mps"]) for row in active), default=0.0),
        "peak_pitch_before_cutoff_deg": max((abs(float(row["true_pitch_deg"])) for row in active), default=0.0),
        "stable": not cutoff and tail_pitch <= 5.0 and tail_speed <= 0.05,
    }
    if "acc_pitch_deg" in rows[0]:
        def rms_error(measured, reference):
            return math.sqrt(statistics.fmean(
                (float(row[measured]) - reference(row)) ** 2 for row in active
            )) if active else None

        summary["active_window"] = {
            "filter_rms_deg": rms_error("pitch_deg", lambda row: float(row["true_pitch_deg"])),
            "accel_rms_deg": rms_error("acc_pitch_deg", lambda row: float(row["true_pitch_deg"])),
            "tracking_rms_deg": rms_error("true_pitch_deg", lambda row: -float(row["target_angle"])),
            "pwm_saturated_samples": sum(abs(float(row["pwm"])) >= 900.0 for row in active),
        }
        periods = [int(row["sim_loop_period_us"]) for row in rows]
        summary["sim_loop_period_us"] = {
            "min": min(periods), "mean": statistics.fmean(periods), "max": max(periods),
            "stdev": statistics.pstdev(periods),
        }
    return summary


if __name__ == "__main__":
    for filename in sys.argv[1:]:
        print(filename)
        print(json.dumps(summarize(filename), indent=2))
