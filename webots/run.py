#!/usr/bin/env python3
"""Build the native controller and launch the local Webots world (no pip packages)."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from analyze import summarize

ROOT = Path(__file__).resolve().parent.parent


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be a finite positive number")
    return number


def nonnegative(value):
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise argparse.ArgumentTypeError("must be a finite nonnegative number")
    return number


def installation(explicit):
    candidates = [explicit, os.environ.get("WEBOTS_HOME"), ROOT / ".tools/Webots.app",
                  "/Applications/Webots.app", "/usr/local/webots", "/usr/share/webots"]
    found = shutil.which("webots")
    if found:
        candidates.append(Path(found).resolve().parent)
    for candidate in candidates:
        if not candidate:
            continue
        home = Path(candidate).expanduser().resolve()
        if home.name == "Contents" and home.parent.suffix == ".app":
            home = home.parent
        executable = home / "Contents/MacOS/webots" if home.suffix == ".app" else home / "webots"
        if executable.is_file():
            return home, executable
    raise SystemExit("Webots not found. Install https://cyberbotics.com/ and pass --webots-home PATH.\n"
                     "macOS example: python3 webots/run.py --webots-home /Applications/Webots.app")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--webots-home", help="Webots installation directory (.app on macOS)")
    parser.add_argument("--build-only", action="store_true")
    parser.add_argument("--batch", action="store_true", help="fast bounded run without rendering")
    parser.add_argument("--duration", type=positive, help="simulation seconds before exit")
    parser.add_argument("--fault", choices=["normal", "zero", "left-reversed", "right-reversed", "both-reversed"], default="normal")
    parser.add_argument("--fault-at", type=nonnegative, default=3.0)
    parser.add_argument("--loop", choices=["angle", "cascade"], default="cascade",
                        help="angle: fixed zero-angle PD; cascade: original speed P + angle PD")
    parser.add_argument("--scenario", choices=["hold", "drive", "push"], default="hold")
    parser.add_argument("--push-at", type=nonnegative, default=1.0)
    parser.add_argument("--push-duration", type=positive, default=0.2)
    parser.add_argument("--push-force", type=nonnegative, default=0.5, help="+X force in N at body center of mass")
    parser.add_argument("--imu", choices=["ideal", "fused"], default="ideal",
                        help="ideal: isolate controller; fused: original accelerometer/gyro filter")
    parser.add_argument("--require-stable", action="store_true", help="fail on cutoff, tail tilt >5 deg or tail mean speed >0.05 m/s")
    parser.add_argument("--cpr", type=positive, default=780.0, help="quadrature counts per wheel revolution, including gearing")
    parser.add_argument("--stall-torque", type=positive, default=0.12, help="Nm per motor at full duty")
    parser.add_argument("--no-load-speed", type=positive, default=35.0, help="wheel rad/s at full duty")
    parser.add_argument("--right-scale", type=positive, default=1.15, help="original firmware right PWM compensation")
    parser.add_argument("--csv", type=Path, help="output path (default webots/logs/latest.csv)")
    parser.add_argument("--timing-replay", type=Path, help="replay PWM completion times, loop periods and IMU status at 1ms physics steps")
    parser.add_argument("--accel-motion-scale", type=float, help="scale the non-gravity X/Z accelerometer component (0 to 1)")
    parser.add_argument("--imu-delay-ms", type=int, help="additional age of accelerometer and gyro samples (0 to 100 ms)")
    parser.add_argument("--gravity-only-until-ms", type=int, default=0,
                        help="use projected gravity for startup samples earlier than this time")
    parser.add_argument("--startup-accel-gate", action="store_true",
                        help="skip weak acceleration correction during the first 10 filter updates")
    args = parser.parse_args()
    if args.require_stable and not (args.batch or args.duration):
        parser.error("--require-stable needs --batch or --duration")
    if args.loop == "angle" and args.scenario == "drive":
        parser.error("angle-only has no speed command; use hold or push for a matched comparison")
    if args.timing_replay and not args.timing_replay.is_file():
        parser.error("timing replay file does not exist")
    sensor_experiment = (args.accel_motion_scale is not None or args.imu_delay_ms is not None
                         or args.gravity_only_until_ms != 0)
    accel_motion_scale = 1.0 if args.accel_motion_scale is None else args.accel_motion_scale
    imu_delay = 0 if args.imu_delay_ms is None else args.imu_delay_ms
    if sensor_experiment and (not args.timing_replay or args.imu != "fused"):
        parser.error("sensor experiments require timing replay and --imu fused")
    if args.startup_accel_gate and args.imu != "fused":
        parser.error("startup acceleration gating requires --imu fused")
    if not 0.0 <= accel_motion_scale <= 1.0 or not 0 <= imu_delay <= 100:
        parser.error("motion scale must be 0–1 and IMU delay 0–100 ms")
    if not 0 <= args.gravity_only_until_ms <= 1000:
        parser.error("startup gravity-only interval must be 0–1000 ms")
    home, executable = installation(args.webots_home)
    env = os.environ.copy()
    env["WEBOTS_HOME"] = str(home)
    subprocess.run(["make", "-C", str(ROOT / "webots/controllers/balancing"), "-j4"], env=env, check=True)
    if args.build_only:
        return 0
    csv = (args.csv or ROOT / "webots/logs/latest.csv").resolve()
    csv.parent.mkdir(parents=True, exist_ok=True)
    options = {"DURATION": args.duration or (15.0 if args.batch else 0.0),
               "FAULT": args.fault, "FAULT_AT": args.fault_at, "SCENARIO": args.scenario,
               "LOOP": args.loop, "PUSH_AT": args.push_at, "PUSH_DURATION": args.push_duration,
               "PUSH_FORCE": args.push_force,
               "SENSOR_EXPERIMENT": int(sensor_experiment), "ACCEL_MOTION_SCALE": accel_motion_scale,
               "IMU_DELAY_MS": imu_delay,
               "GRAVITY_ONLY_UNTIL_MS": args.gravity_only_until_ms,
               "STARTUP_ACCEL_GATE": int(args.startup_accel_gate),
               "IDEAL_IMU": int(args.imu == "ideal"), "REQUIRE_STABLE": int(args.require_stable),
               "CPR": args.cpr, "STALL_TORQUE": args.stall_torque,
               "NO_LOAD_SPEED": args.no_load_speed, "RIGHT_SCALE": args.right_scale, "CSV": csv}
    env.update({"BALANCE_" + key: str(value) for key, value in options.items()})
    env.pop("BALANCE_REPLAY", None)
    command = [str(executable), "--stdout", "--stderr"]
    if args.batch:
        command += ["--batch", "--mode=fast", "--no-rendering"]
    else:
        command += ["--mode=realtime"]
    world = ROOT / "webots/worlds/balancing.wbt"
    print(f"CSV: {csv}", flush=True)
    if args.timing_replay:
        env["BALANCE_REPLAY"] = str(args.timing_replay.resolve())
        with tempfile.NamedTemporaryFile(mode="w", dir=world.parent, prefix="replay-", suffix=".wbt") as temporary:
            temporary.write(re.sub(r"(?m)^(\s*basicTimeStep) \d+", r"\g<1> 1", world.read_text(), count=1))
            temporary.flush()
            result = subprocess.call(command + [temporary.name], env=env, cwd=ROOT)
    else:
        result = subprocess.call(command + [str(world)], env=env, cwd=ROOT)
    if csv.exists():
        try:
            summary = summarize(csv)
        except (ValueError, KeyError) as exc:
            print(f"Invalid simulation telemetry: {exc}", file=sys.stderr)
            return 1
        summary["imu"] = args.imu
        summary["startup_accel_gate"] = args.startup_accel_gate
        summary["scenario"] = args.scenario
        summary["loop"] = args.loop
        if args.timing_replay:
            summary["timing_replay"] = str(args.timing_replay.resolve())
        if sensor_experiment:
            summary["sensor_experiment"] = {"accel_motion_scale": accel_motion_scale, "imu_delay_ms": imu_delay,
                                            "gravity_only_until_ms": args.gravity_only_until_ms}
        summary["push"] = {"at_s": args.push_at, "duration_s": args.push_duration,
                           "force_n": args.push_force if args.scenario == "push" else 0.0}
        summary["model"] = {"cpr": args.cpr, "stall_torque": args.stall_torque,
                            "no_load_speed": args.no_load_speed, "right_scale": args.right_scale}
        csv.with_suffix(".summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        print(json.dumps(summary, indent=2), flush=True)
        if options["DURATION"] and summary["duration_s"] < options["DURATION"] - 0.02:
            return 1
        if args.require_stable and not summary["stable"]:
            return 1
    elif options["DURATION"]:
        print("No CSV was produced by the controller", file=sys.stderr)
        return 1
    return result


if __name__ == "__main__":
    try:
        sys.exit(main())
    except subprocess.CalledProcessError as exc:
        sys.exit(exc.returncode)
