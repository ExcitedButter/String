"""Run a complete reduced task through its original MPM entry point on one GPU."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import runpy
import statistics
import subprocess
import sys
import time

import numpy as np

from String_World.harness.measurements.cup import Cup
from String_World.harness.mpm import trajectory

TASKS = trajectory.ROOT / "tasks/daily_life"
INPUTS = {"bread": "bread/tear.json", "snowball": "snowball/scene.json",
          "water_pour": "cell_culture/pour/configs/pour.json"}
# Grid side, steps per frame and number of outputs including warm-up.
PROFILES = {"bread": (40, 70, 335), "snowball": (84, 184, 1977)}


def water_costs(run):
    data = json.loads((run / "run.json").read_text())
    with (run / "log.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    if ([int(r["source_frame"]) for r in rows] != list(range(1830, 2490))
            or sum(int(r["steps"]) for r in rows) != data["summary"]["steps"] or data["summary"]["steps"] != 352000
            or data["n_particles"] != 736 or data["dims"] != [54, 37, 48]
            or data["dx"] != .0075 or data["dt"] != 6.25e-5
            or any(int(r["live"]) != 736 or int(r["removed"]) for r in rows)):
        raise ValueError("Incomplete or unexpected water trajectory")
    # The coarse run uses its own wall thickness and integration clock.
    with np.load(run / "shells.npz", allow_pickle=False) as shells:
        if not np.array_equal(shells["frames"], np.arange(1829, 2490)):
            raise ValueError("Missing water shell poses")
        poses = shells["poses"]
        cups = {}
        for name in ("large_tube", "beaker"):
            j = list(shells["names"]).index(name)
            cups[name] = j, Cup(data["n_particles"], *shells["dims"][j, :2], shells["thickness"][j])
    for index, frame in enumerate(range(1829, 2490)):
        points = np.load(run / "particles" / f"{frame:04d}.npy", allow_pickle=False)
        if points.shape != (736, 3) or not np.isfinite(points).all():
            raise ValueError(f"Invalid water output at source frame {frame}")
        for j, cup in cups.values():
            pose = poses[index, j]
            cup.observe(4 * frame, (points - pose[:3]) @ pose[3:].reshape(3, 3))
    containment = {name: cup.report() for name, (_, cup) in cups.items()}
    costs = [int(row["steps"]) * float(row["ms_per_step"]) for row in rows[1:]]
    return costs, dict(clock="synchronized log.csv", particles=data["n_particles"],
                       domain=data["dims"], grid=max(data["dims"]), dx_m=data["dx"],
                       dt_s=data["dt"], summary=data["summary"], cups=containment,
                       checks_ok=all(c["exits_below_rim"] == 0 for c in containment.values()))


def tear_times(command, run):
    """Observe PLY write boundaries in this one-shot process without replacing any solver calls."""
    prefix = str(run / "sim_")
    stamps = []

    def observe(event, args):
        if (event == "open" and isinstance(args[0], str) and args[0].startswith(prefix)
                and args[0].endswith(".ply") and args[1] == "w"):
            stamps.append((int(args[0][len(prefix):-4]), time.perf_counter_ns()))

    os.chdir(trajectory.MPM)
    sys.path.insert(0, str(trajectory.MPM))
    sys.argv = command
    sys.addaudithook(observe)
    passed = True
    try:
        runpy.run_path(str(trajectory.MPM / command[0]), run_name="__main__")
    except SystemExit as exc:
        if exc.code not in (None, 0, 1):
            raise
        passed = not exc.code
    if [index for index, _ in stamps] != list(range(PROFILES["bread"][2])):
        raise ValueError("Missing or duplicate PLY write")
    return [stamp for _, stamp in stamps], passed


def snow_motion(run):
    """Follow the originally picked particles, including crumbs that separate later."""
    with np.load(run / "log.npz", allow_pickle=False) as log:
        mask = log["ball"]
        phase = log["phase"]
    if mask.dtype != bool or not mask.any():
        return {"picked": 0}
    medians = []
    for name in ("hold_x2", "lift_p", "carry_p"):
        frame = int(np.flatnonzero(phase == name)[-1])
        points = trajectory.read_ply(run / f"sim_{frame:010d}.ply")[mask]
        medians.append(np.median(points.astype(float), axis=0) * 1000)
    start, lifted, carried = medians
    return dict(picked=int(mask.sum()), lift_mm=lifted[2] - start[2], carry_y_mm=carried[1] - lifted[1])


def solid_costs(task, run, passed, stamps=None):
    grid, steps, count = PROFILES[task]
    checks = trajectory.check_result(run, "snow" if task == "snowball" else "tear")
    if checks["frames"] != count:
        raise ValueError("Incomplete trajectory")
    if task == "snowball":
        stamps = [(run / f"sim_{i:010d}.ply").stat().st_mtime_ns for i in range(count)]
        clock = "PLY modification time"
        checks.update(snow_motion(run))
    else:
        clock = "PLY open (perf_counter_ns)"
    if stamps is None or len(stamps) != count:
        raise ValueError("Incomplete solver clock")
    costs = [(b - a) / 1e6 for a, b in zip(stamps, stamps[1:])]
    return costs, dict(checks, clock=clock, grid=grid, substeps=steps, checks_ok=passed)


def solids(task, spec, run):
    grid, steps, _ = PROFILES[task]
    if task == "snowball":
        spec = trajectory.sampling(spec, 2)
    flags = spec["args"]
    flags[flags.index("--n-grid") + 1] = str(grid)
    flags.extend(["--dt", str(1 / (30 * steps))])
    inputs = trajectory.check_inputs(spec)
    command = [inputs["program"], *flags, "--out", str(run)]
    (run.parent / "inputs.json").write_text(json.dumps(dict(inputs, command=command), indent=2) + "\n")
    if task == "bread":
        stamps, passed = tear_times(command, run)
        return solid_costs(task, run, passed, stamps)
    # A completed trajectory may fail the original motion checks. Keep its
    # timing and the failed verdict together, even on that exit path.
    result = subprocess.run([sys.executable, "-B", *command], cwd=trajectory.MPM)
    if result.returncode not in (0, 1):
        result.check_returncode()
    return solid_costs(task, run, result.returncode == 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=INPUTS)
    parser.add_argument("out", type=Path, help="Fresh directory outside the checkout")
    args = parser.parse_args()
    out = args.out.expanduser().resolve()
    if out.is_relative_to(trajectory.ROOT):
        parser.error("Choose an output directory outside the checkout")
    out.mkdir(mode=0o700, parents=True, exist_ok=False)
    run = out / "run"
    run.mkdir(mode=0o700)
    spec = json.loads((TASKS / INPUTS[args.task]).read_text())
    if args.task == "water_pour":
        recipe = spec["run"]
        command = [recipe["script"], *recipe["args"], "--dx", "0.0075", "--per-cell", "2",
                   "--substeps", "1", "--out", str(run)]
        (out / "inputs.json").write_text(json.dumps(dict(command=command), indent=2) + "\n")
        subprocess.run([sys.executable, "-B", *command], cwd=trajectory.ROOT, check=True)
        costs, info = water_costs(run)
    else:
        costs, info = solids(args.task, spec, run)
    if not all(math.isfinite(ms) and ms > 0 for ms in costs):
        raise ValueError("Invalid interval. Check filesystem timestamp precision.")
    late = sum(ms > 1000 / 30 for ms in costs)
    passed = info["checks_ok"] and not late
    report = dict(task=args.task, intervals=len(costs), late=late, mean_ms=statistics.mean(costs),
                  worst_ms=max(costs), passed=passed, **info)
    print(json.dumps(report, indent=2, allow_nan=False))
    (out / "timing.json").write_text(json.dumps(dict(report, frame_ms=costs), indent=2, allow_nan=False) + "\n")
    return int(not passed)


if __name__ == "__main__":
    sys.exit(main())
