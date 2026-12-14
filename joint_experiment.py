"""Stage 1: timestamped SO101 reads and an opt-in, single-elbow step test."""

import argparse
import csv
import math
import statistics
import time
from contextlib import ExitStack
from pathlib import Path

from read_joints import check_calibration, make_bus

ELBOW = "elbow_flex"
CAMERAS = (Path("/dev/camera-top"), Path("/dev/camera-wrist"))


def elbow_bounds(calibration, resolution):
    half_range = (calibration.range_max - calibration.range_min) * 180 / (resolution - 1)
    return -half_range, half_range


def next_goal(goal, end, max_step):
    return goal + max(-max_step, min(max_step, end - goal))


def validate_move(start, delta, bounds):
    if not (math.isfinite(delta) and 0 < abs(delta) <= 5):
        raise ValueError("Elbow delta must be finite and between 0 and 5 degrees in magnitude")
    low, high = bounds
    end = start + delta
    if not (low + 2 <= start <= high - 2 and low + 2 <= end <= high - 2):
        raise ValueError("Start and goal must both be at least 2 degrees inside calibrated limits")
    return end


def hold_elbow(bus, *, confirmed):
    mode = bus.read("Operating_Mode", ELBOW, normalize=False)
    torque = bus.read("Torque_Enable", ELBOW, normalize=False)
    initial = bus.read("Present_Position", ELBOW, normalize=False)
    time.sleep(0.1)
    position = bus.read("Present_Position", ELBOW, normalize=False)
    cal = bus.calibration[ELBOW]
    steps_per_degree = (bus.resolution("sts3215") - 1) / 360
    margin = math.ceil(2 * steps_per_degree)
    tolerance = math.floor(0.5 * steps_per_degree)
    print(f"{ELBOW}: mode={mode}, torque={torque}, position={position}, "
          f"allowed hold range=[{cal.range_min + margin}, {cal.range_max - margin}] (raw)")
    if not confirmed:
        print("Read-only: no goal or torque was written")
        return
    if mode != 0 or torque not in (0, 1):
        raise RuntimeError("Expected elbow in position mode with a valid torque state")
    if not cal.range_min + margin <= position <= cal.range_max - margin:
        raise RuntimeError("Elbow is too close to or outside its calibrated limits; no settings written")
    if abs(position - initial) > tolerance:
        raise RuntimeError("Elbow is moving; no settings written")
    if torque == 1:
        print("Elbow torque was already on; no settings written")
        return

    # Treat the first goal write as potentially energizing the servo.
    bus.write("Goal_Position", ELBOW, position, normalize=False)
    if bus.read("Goal_Position", ELBOW, normalize=False) != position:
        raise RuntimeError("Hold goal could not be verified; check the arm locally")
    torque = bus.read("Torque_Enable", ELBOW, normalize=False)
    if torque == 0:
        bus.enable_torque(ELBOW)
    if bus.read("Torque_Enable", ELBOW, normalize=False) != 1:
        raise RuntimeError("Elbow torque could not be verified; check the arm locally")
    observed = bus.read("Present_Position", ELBOW, normalize=False)
    if abs(observed - position) > tolerance:
        raise RuntimeError("Elbow moved away from the hold goal; torque may remain on")
    print(f"Elbow torque verified on; holding raw position {position} (readback {observed})")


def record(bus, output, seconds, hz, camera_paths=()):
    with ExitStack() as stack:
        cameras = []
        if camera_paths:
            from lerobot.cameras.opencv import OpenCVCamera, OpenCVCameraConfig

            for path in camera_paths:
                cam = OpenCVCamera(OpenCVCameraConfig(index_or_path=path, width=320,
                                                      height=240, fps=30, fourcc="MJPG"))
                cam.connect()
                stack.callback(cam.disconnect)
                cameras.append(cam)
        file = stack.enter_context(output.open("x", newline="", encoding="utf-8"))
        start = time.perf_counter()
        intervals, elapsed_loop, elapsed_bus = [], [], []
        previous = None
        writer = None
        while (t := time.perf_counter()) - start < seconds:
            if previous is not None:
                intervals.append((t - previous) * 1000)
            previous = t
            angles = bus.sync_read("Present_Position", normalize=True)
            bus_time = (time.perf_counter() - t) * 1000
            for cam in cameras:
                cam.read_latest()
            work = (time.perf_counter() - t) * 1000
            elapsed_bus.append(bus_time)
            elapsed_loop.append(work)
            row = {"t_s": t - start, "bus_ms": bus_time, "work_ms": work,
                   **{f"{name}_{'pct' if name == 'gripper' else 'deg'}": val
                      for name, val in angles.items()}}
            if writer is None:
                writer = csv.DictWriter(file, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            time.sleep(max(0.0, t + 1 / hz - time.perf_counter()))
    print(f"{output}: {len(elapsed_loop)} samples, {len(cameras)} cameras")
    for label, values in (("bus_ms", elapsed_bus), ("work_ms", elapsed_loop), ("period_ms", intervals)):
        if values:
            p95 = sorted(values)[math.ceil(0.95 * len(values)) - 1]
            print(f"  {label}: median={statistics.median(values):.3f}, p95={p95:.3f}")


def move_elbow(bus, output, delta):
    # Do not change torque, operating mode, or calibration. Only the elbow receives commands.
    if bus.read("Operating_Mode", ELBOW, normalize=False) != 0:
        raise RuntimeError("STS3215 elbow must already be in position mode (0)")
    if bus.read("Torque_Enable", ELBOW, normalize=False) != 1:
        raise RuntimeError("Elbow torque is off; prepare the arm locally before running this test")
    bounds = elbow_bounds(bus.calibration[ELBOW], bus.resolution("sts3215"))
    initial = bus.read("Present_Position", ELBOW, normalize=True)
    end = validate_move(initial, delta, bounds)
    goal = initial
    settled = 0
    with output.open("x", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(("t_s", "target_deg", "actual_deg", "command_t_s"))
        start = time.perf_counter()
        writer.writerow((0.0, initial, initial, ""))
        while (t := time.perf_counter()) - start < 6:
            actual = bus.read("Present_Position", ELBOW, normalize=True)
            observed = time.perf_counter() - start
            if not bounds[0] <= actual <= bounds[1] or abs(actual - goal) > 2:
                writer.writerow((observed, goal, actual, ""))
                raise RuntimeError("Elbow left its limits or tracking error exceeded 2 degrees; stopped sending goals")
            if time.perf_counter() - start >= 6:
                break
            command_t = ""
            if goal != end:
                goal = next_goal(goal, end, 0.2)  # 0.2 degree every 100 ms: a 2 deg/s target ramp
                command_t = time.perf_counter() - start
                bus.sync_write("Goal_Position", {ELBOW: goal}, normalize=True)
            writer.writerow((observed, goal, actual, command_t))
            file.flush()
            settled = settled + 1 if goal == end and abs(actual - end) <= 0.5 else 0
            if settled >= 3:
                print(f"Reached {end:.2f} deg; actual {actual:.2f} deg. CSV: {output}")
                return
            time.sleep(max(0.0, t + 0.1 - time.perf_counter()))
    raise RuntimeError("Timed out; stopped sending goals (torque unchanged)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode", required=True)
    read = sub.add_parser("record")
    read.add_argument("output", type=Path)
    read.add_argument("--seconds", type=float, default=10)
    read.add_argument("--hz", type=float, default=30)
    read.add_argument("--cameras", action="store_true")
    hold = sub.add_parser("hold-elbow", help="Inspect or enable only elbow torque to hold position")
    hold.add_argument("--confirm-clear", action="store_true", help="Allow hardware writes after a local safety check")
    move = sub.add_parser("move-elbow")
    move.add_argument("output", type=Path)
    move.add_argument("--delta-deg", type=float, required=True)
    move.add_argument("--confirm-clear", action="store_true", help="Confirm the arm is supported and the workspace is clear and supervised")
    args = parser.parse_args()
    if args.mode == "record":
        if not (math.isfinite(args.seconds) and args.seconds > 0 and 0 < args.hz <= 100):
            parser.error("require finite --seconds > 0 and 0 < --hz <= 100")
    elif args.mode == "move-elbow" and not args.confirm_clear:
        parser.error("inspect the arm and workspace in person, then supply --confirm-clear")
    elif args.mode == "move-elbow" and not (math.isfinite(args.delta_deg) and 0 < abs(args.delta_deg) <= 5):
        parser.error("require 0 < abs(--delta-deg) <= 5")
    bus = make_bus()
    bus.connect()
    try:
        check_calibration(bus)
        if args.mode == "record":
            record(bus, args.output, args.seconds, args.hz, CAMERAS if args.cameras else ())
        elif args.mode == "hold-elbow":
            hold_elbow(bus, confirmed=args.confirm_clear)
        else:
            move_elbow(bus, args.output, args.delta_deg)
    finally:
        bus.disconnect(disable_torque=False)


if __name__ == "__main__":
    main()
