"""Read the Nucleo profile over its ST-LINK virtual serial port (POSIX)."""
import argparse
import csv
import io
import json
import math
import os
from pathlib import Path
import re
import select
import statistics
import termios
import time
import tty

HEADER = "index,period_cycles,i2c_cycles,through_pwm_cycles,work_cycles,i2c_ok"
METRICS = ("period", "i2c", "through_pwm", "work")


def capture(port, timeout):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    original = termios.tcgetattr(fd)
    config = termios.tcgetattr(fd)
    tty.cfmakeraw(config)
    config[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB |
                   getattr(termios, "CRTSCTS", 0))
    config[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
    config[4] = config[5] = termios.B115200
    data = bytearray()
    try:
        termios.tcsetattr(fd, termios.TCSANOW, config)
        deadline = time.monotonic() + timeout
        next_request = 0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_request and b"PROFILE_BEGIN," not in data:
                os.write(fd, b"p")
                next_request = now + 2
            if select.select([fd], [], [], 0.2)[0]:
                chunk = os.read(fd, 8192)
                if not chunk:
                    break
                data.extend(chunk)
                if b"PROFILE_END\r\n" in data:
                    break
    finally:
        try:
            termios.tcsetattr(fd, termios.TCSANOW, original)
        finally:
            os.close(fd)
    return bytes(data)


def parse(data):
    frame = re.search(rb"PROFILE_BEGIN,(\d+),(\d+)\r?\n(.*?)PROFILE_END\r?\n",
                      data, re.DOTALL)
    if not frame:
        raise ValueError("No complete profile frame. Check boot diagnostics in the raw UART log.")
    clock, count = int(frame[1]), int(frame[2])
    reader = csv.reader(io.StringIO(frame[3].decode("ascii")))
    header = next(reader, None)
    metadata = {}
    if header and header[0] == "PROFILE_META":
        if len(header) != 4 or any(not field.isascii() or not field.isdecimal() for field in header[1:]):
            raise ValueError("Invalid profile metadata")
        metadata = dict(zip(("skipped_releases", "missed_deadlines", "uart_dropped_bytes"),
                            map(int, header[1:])))
        header = next(reader, None)
    events = []
    while header and header[0] == "PROFILE_I2C":
        if len(header) != 9:
            raise ValueError("Invalid I2C event record")
        index, mode = map(int, header[1:3])
        sr1, sr2, detect, recover, resume = map(int, header[4:])
        events.append(dict(index=index, mode=mode, stage=header[3], sr1=sr1, sr2=sr2,
                           detect=detect, recover=recover, resume=resume))
        header = next(reader, None)
    if header and header[0] == "PROFILE_GUARD":
        if len(header) != 3 or any(not field.isascii() or not field.isdecimal() for field in header[1:]):
            raise ValueError("Invalid guard metadata")
        metadata.update(zip(("guard_recovery_requests", "guard_nacks"), map(int, header[1:])))
        header = next(reader, None)
    base = HEADER.split(",")
    guard_header = base + ["guard_word"]
    startup_header = guard_header + ["startup_word"]
    if header not in (base, guard_header, startup_header) or clock <= 0 or count <= 0:
        raise ValueError("Invalid profile header")
    rows = [tuple(map(int, row)) for row in reader]
    if len(rows) != count:
        raise ValueError("Incomplete profile frame")
    for index, row in enumerate(rows):
        if len(row) != len(header):
            raise ValueError(f"Invalid row width at index {index}")
        idx, period, i2c, pwm, work, ok = row[:6]
        if idx != index or period <= 0 or not (0 < i2c <= pwm <= work) or ok not in (0, 1, 2, 3):
            raise ValueError(f"Invalid profile sample at index {index}")
    return clock, rows, metadata, events


def stats(values):
    if not values:
        return None
    ordered = sorted(values)
    return {"min": ordered[0], "mean": statistics.fmean(values),
            "median": statistics.median(values), "p95": ordered[(95 * len(ordered) + 99) // 100 - 1],
            "max": ordered[-1], "stdev": statistics.pstdev(values)}


def export(path, clock, rows, metadata, events):
    scale = 1e6 / clock
    guard = len(rows[0]) >= 7
    startup = len(rows[0]) == 8
    guard_fields = ("pwm_right", "pwm_left", "drive_state", "arm_request", "upright",
                    "sda_low", "stby_high", "upright_samples", "episode_failures")
    def guard_values(row):
        word = row[6]
        return [(word >> shift) & mask for shift, mask in
                ((0, 1023), (10, 1023), (20, 3), (22, 1), (23, 1),
                 (24, 1), (25, 1), (26, 7), (29, 3))]

    startup_fields = ("accel_norm_g", "startup_gate_active", "startup_accel_skipped")

    def startup_values(row):
        word = row[7]
        norm_g = math.sqrt((word & ((1 << 29) - 1)) * 8) / 16384 if row[5] == 1 else None
        return norm_g, (word >> 29) & 1, (word >> 30) & 1

    with path.with_suffix(".csv").open("x", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(HEADER.split(",") + [name + "_us" for name in METRICS]
                        + (list(guard_fields) if guard else [])
                        + (list(startup_fields) if startup else []))
        for row in rows:
            writer.writerow([*row[:6], *(f"{value * scale:.3f}" for value in row[1:5]),
                             *(guard_values(row) if guard else []),
                             *(startup_values(row) if startup else [])])
    ok_rows = [row for row in rows if row[5] == 1]
    failed_rows = [row for row in rows if row[5] == 0]
    periods = [row[1] * scale for row in rows]
    summary = {
        "clock_hz": clock, "samples": len(rows),
        "i2c_successes": len(ok_rows), "i2c_failures": len(failed_rows),
        "i2c_deferred": sum(row[5] == 2 for row in rows),
        "period_us_all": stats(periods),
        "periods_over_10ms": sum(row[1] * 100 > clock for row in rows),
        "periods_over_10_01ms": sum(row[1] * 100000 > clock * 1001 for row in rows),
        "period_peak_to_peak_us": max(periods) - min(periods),
        "successful_iterations": {
            name + "_us": stats([row[i] * scale for row in ok_rows])
            for i, name in enumerate(METRICS[1:], 2)
        },
        "failed_i2c_call_us": stats([row[2] * scale for row in failed_rows]),
    }
    if metadata:
        summary["run_counters_including_warmup"] = metadata
    if startup:
        samples = [startup_values(row) for row in rows]
        active = [(i, mag, skipped) for i, (mag, gate, skipped) in enumerate(samples) if gate]
        summary["startup_accel"] = {
            "threshold_g": 0.5,
            "active_samples": len(active),
            "accel_skipped": sum(item[2] for item in active),
            "first_startup_index": active[0][0] if active else None,
            "startup_norm_g": stats([item[1] for item in active]),
            "all_valid_norm_g": stats([mag for mag, _, _ in samples if mag is not None]),
        }
    if guard:
        guard_samples = [dict(zip(guard_fields, guard_values(row))) for row in rows]
        summary["drive_guard"] = {
            "bus_held_samples": sum(row[5] == 3 for row in rows),
            "nonzero_pwm_while_inhibited": sum(
                row["drive_state"] != 1 and (row["pwm_left"] or row["pwm_right"]) != 0
                for row in guard_samples),
            "stby_high_samples": sum(row["stby_high"] for row in guard_samples),
            "transitions": [
                {"index": i, "state": row["drive_state"]}
                for i, row in enumerate(guard_samples)
                if i == 0 or row["drive_state"] != guard_samples[i - 1]["drive_state"]
            ],
        }
    if events:
        fault_rows = []
        for event in events:
            index = event["index"]
            if not 0 <= index < len(rows) - 1 or event["mode"] not in (1, 2):
                raise ValueError("Invalid I2C event index or mode")
            is_nack = event["mode"] == 1
            expected_stage = "send_addr_w" if is_nack else "start_w"
            flags_match = bool(event["sr1"] & 0x400) if is_nack else not (event["sr1"] & 0xF01)
            fault_rows.append({
                "index": index, "requested": "nack" if is_nack else "start_timeout",
                "stage": event["stage"], "sr1": f"0x{event['sr1']:04x}",
                "sr2": f"0x{event['sr2']:04x}",
                "reproduced": rows[index][5] == 0 and event["stage"] == expected_stage and flags_match,
                "call_to_detection_us": event["detect"] * scale,
                "detection_to_recovery_return_us": event["recover"] * scale if event["recover"] else None,
                "detection_to_next_success_us": event["resume"] * scale if event["resume"] else None,
                "failed_call_us": rows[index][2] * scale,
                "next_loop_interval_us": periods[index + 1],
            })
        event_path = path.with_name(path.name + "-events").with_suffix(".csv")
        with event_path.open("x", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(fault_rows[0]))
            writer.writeheader()
            writer.writerows(fault_rows)
        summary["i2c_faults"] = {
            kind: {
                "reproduced": sum(row["reproduced"] for row in selected),
                "attempted": len(selected),
                **{key: stats([row[key] for row in selected if row[key] is not None])
                   for key in ("call_to_detection_us", "detection_to_recovery_return_us",
                               "detection_to_next_success_us", "failed_call_us", "next_loop_interval_us")},
            }
            for kind in ("nack", "start_timeout")
            if (selected := [row for row in fault_rows if row["requested"] == kind])
        }
    with path.with_suffix(".json").open("x") as stream:
        json.dump(summary, stream, indent=2)
        stream.write("\n")
    print(json.dumps(summary, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("output", type=Path, help="output base path for .log, .csv and .json")
    parser.add_argument("--timeout", type=float, default=30)
    args = parser.parse_args()
    if args.timeout <= 0 or any(args.output.with_suffix(ext).exists() for ext in (".log", ".csv", ".json")):
        parser.error("use a positive timeout and an unused output base path")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    data = capture(args.port, args.timeout)
    with args.output.with_suffix(".log").open("xb") as stream:
        stream.write(data)
    try:
        clock, rows, metadata, events = parse(data)
    except ValueError as error:
        parser.exit(2, f"{error}\n")
    export(args.output, clock, rows, metadata, events)


if __name__ == "__main__":
    main()
