"""Prepare and quantify a Webots comparison driven by Nucleo timing logs."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

DURATION = 15.0
PUSH_START = 0.6
PUSH_END = 0.8
ANGLE_BAND = 1.0
SPEED_BAND = 0.05
MIN_SETTLED_SECONDS = 1.0
CASES = {
    "before_clean": "stm32-profile-1",
    "after_clean": "stm32-profile-periodic-1",
    "before_i2c": "stm32-i2c-fault-1",
    "after_i2c": "stm32-i2c-bounded-1",
    "guard_i2c": "stm32-drive-guard-faults-2",
}


def read_csv(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def prepare(inputs, outputs):
    outputs.mkdir(parents=True, exist_ok=True)
    traces = {key: read_csv(inputs / f"{name}.csv") for key, name in CASES.items()}
    metadata = {}
    for key, rows in traces.items():
        if len(rows) != 600:
            raise ValueError(f"{key}: expected 600 measured cycles")
        tail = traces["before_clean" if key.startswith("before") else "after_clean"]
        time_cycles = 0
        tail_steps = 0
        measured_end = 0
        counts = {"zero_pwm": 0, "inhibited": 0}
        schedule = []
        while time_cycles < (DURATION + 0.02) * 72_000_000:
            index = len(schedule)
            row = rows[index] if index < len(rows) else tail[(index - len(rows)) % len(tail)]
            period, work = int(row["period_cycles"]), int(row["through_pwm_cycles"])
            if period <= 0 or work <= 0:
                raise ValueError(f"{key}: invalid timings at cycle {index}")
            time_cycles += period
            due_us = round((time_cycles + work) / 72)
            if schedule and due_us - schedule[-1][0] < 1000:
                raise ValueError(f"{key}: events too close for 1 ms physics at cycle {index}")
            status = 1 if row["i2c_ok"] == "1" else 0
            if "drive_state" in row and row["drive_state"] != "1":
                status = 2
            schedule.append((due_us, round(period / 72), status))
            if index < len(rows):
                measured_end = due_us
                counts["zero_pwm"] += status == 0
                counts["inhibited"] += status == 2
            else:
                tail_steps += 1
        with (outputs / f"{key}.schedule.csv").open("w", newline="") as stream:
            csv.writer(stream).writerows(schedule)
        metadata[key] = {"source": CASES[key], "measured_end_s": measured_end / 1e6,
                         "zero_pwm_events": counts["zero_pwm"], "inhibited_events": counts["inhibited"],
                         "repeated_healthy_tail_cycles": tail_steps}
    (outputs / "inputs.json").write_text(json.dumps(metadata, indent=2) + "\n")


def summarize(rows):
    window = [row for row in rows if float(row["time"]) >= PUSH_START]
    if len(window) < 2 or float(window[-1]["time"]) < DURATION - 0.001:
        raise ValueError("Incomplete 15-second Webots trial")
    pitch = [float(row["true_pitch_deg"]) for row in window]
    speed = [float(row["linear_speed_mps"]) for row in window]
    cutoff = next((float(row["time"]) for row in rows if row["stopped"] == "1"), None)
    post = [row for row in window if float(row["time"]) >= PUSH_END]
    last_bad = max((i for i, row in enumerate(post)
                    if abs(float(row["true_pitch_deg"])) > ANGLE_BAND
                    or float(row["linear_speed_mps"]) > SPEED_BAND), default=-1)
    settle = None
    if cutoff is None and last_bad + 1 < len(post):
        candidate = float(post[last_bad + 1]["time"])
        if float(post[-1]["time"]) - candidate >= MIN_SETTLED_SECONDS:
            settle = round(candidate - PUSH_END, 3)
    return {
        "pitch_rms_deg": math.sqrt(statistics.fmean(v * v for v in pitch)),
        "max_pitch_deviation_deg": max(map(abs, pitch)),
        "settling_time_s_after_push": settle,
        "peak_speed_mps": max(speed),
        "cutoff_time_s": cutoff,
    }


def analyze(outputs):
    results = {key: summarize(read_csv(outputs / f"{key}.csv")) for key in CASES}
    result = {"push": {"start_s": PUSH_START, "end_s": PUSH_END, "force_n": 0.5},
              "settling": {"pitch_band_deg": ANGLE_BAND, "speed_band_mps": SPEED_BAND,
                           "minimum_remaining_s": MIN_SETTLED_SECONDS},
              "results": results}
    (outputs / "comparison.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("prepare", "analyze"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--inputs", type=Path,
                        default=Path(__file__).resolve().parent / "logs/baseline-before")
    args = parser.parse_args()
    if args.action == "prepare":
        prepare(args.inputs, args.output)
    else:
        analyze(args.output)


if __name__ == "__main__":
    main()
