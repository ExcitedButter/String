"""Check the prescribed pose sequence or a complete 61–83 second liquid solve."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[3]))
from tasks.daily_life.cell_culture.pour.containment import inspect_run

FIXTURE = json.loads((HERE / "configs/pour.json").read_text())
REFERENCE = json.loads((HERE / "out/run/run.json").read_text())
FIRST, LAST = map(int, FIXTURE["run"]["recorded"]["saved_source_frames"].split("-"))


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def inspect_inputs():
    source = Path(os.environ.get("SW_CELL_CULTURE_REPLAY", HERE.parent / "replay"))
    native = source / "native_sources"
    names = json.loads((native / "scene.json").read_text())["bodies"]
    require({"beaker", "large_tube", "tip"} <= set(names), "Missing prescribed collider")
    with np.load(native / "scene.npz", allow_pickle=False) as scene:
        times = scene["time_s"]
        poses = scene["body_poses"]
        require(poses.shape == (len(times), len(names), 4, 4) and np.isfinite(poses).all(),
                "Incomplete body poses")
        require(np.all(np.diff(times) > 0), "Nonmonotonic clock")
        for instant, k in ((61, FIRST), (83, LAST)):
            require(times[k] <= instant < times[k + 1], "Source time mapping changed")
    event = HERE.parents[3] / FIXTURE["inputs"]["aspiration_event"].split()[0]
    physics = json.loads(event.read_text())["physics"]
    volumes = physics["channels"]["liquid__mpm_source_region_m3"]["values"]
    require(len(physics["state_time_s"]) == len(volumes) and np.isfinite(volumes).all(),
            "Invalid aspiration record")
    return dict(poses=len(times), bodies=names, source_frames=[FIRST, LAST], observations=len(volumes))


def timing(run, summary, dt, particles):
    """Measure synchronized batches. log.csv records one average for each source interval."""
    with (run / "log.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    require([int(r["source_frame"]) for r in rows] == list(range(FIRST+1, LAST+1)), "Missing pour intervals")
    steps = np.array([int(r["steps"]) for r in rows])
    ms = np.array([float(r["ms_per_step"]) for r in rows])
    require((steps > 0).all() and np.isfinite(ms).all() and (ms > 0).all(), "Invalid pour timings")
    require(all(int(r["live"]) + int(r["removed"]) == particles for r in rows), "Particle imbalance")
    require(steps.sum() == summary["steps"], "Pour interval step count changed")
    seconds = summary["wall_s"]
    require(seconds > 0 and math.isclose(steps @ ms / 1000, seconds, rel_tol=0,
            abs_tol=steps.sum() * .000051 / 1000), "Pour summary differs from the rounded step timings")
    elapsed = dt * summary["steps"]
    return dict(simulated_s=elapsed, synchronized_compute_s=seconds, rtf=elapsed / seconds,
                mean_ms=seconds * 1000 / summary["steps"], source_intervals=len(rows),
                p99_interval_mean_ms=float(np.quantile(ms, .99, method="inverted_cdf")),
                max_interval_mean_ms=float(ms.max()), intervals_over_budget=int((ms > 1000*dt).sum()))


def check_sampling(data, per_cell):
    """Check the original stratified sampler and the physical surface tension separately."""
    require(type(per_cell) is int and per_cell in (1, 2), "Invalid water sampling")
    spacing = REFERENCE["dx"] / per_cell
    radius = REFERENCE["tube"]["r"]
    extent = math.ceil(radius / spacing) + 1
    axis = [(i + .5) * spacing for i in range(-extent, extent)]
    columns = sum(math.hypot(x, y) < radius for x in axis for y in axis)
    argv = FIXTURE["run"]["args"]
    target = float(argv[argv.index("--volume")+1])
    count = columns * round(target / (columns * spacing**3))
    require(data["spacing"] == spacing and data["n_particles"] == count
            and math.isclose(data["volume_ml"], count * spacing**3 * 1e6, rel_tol=1e-10),
            "Wrong particle count, spacing or initial volume")
    if per_cell == 2:
        require(count == REFERENCE["n_particles"], "Changed reference sampling")
    # The solver recalibrates its grid stress factor from the sampling density.
    # The SI coefficient, contact angles and wall parameters must stay fixed.
    tension = data["surface_tension"]
    require(isinstance(tension, dict), "Missing surface tension")
    for key, value in REFERENCE["surface_tension"].items():
        if key not in ("flat_energy_factor", "gamma_eff"):
            require(tension[key] == value, f"Changed surface tension input {key}")
    factor = tension["flat_energy_factor"]
    require(math.isfinite(factor) and factor > 0
            and math.isclose(tension["gamma_eff"] * factor, tension["gamma"], rel_tol=1e-10),
            "Inconsistent surface tension calibration")


def inspect_result(per_cell=2):
    run = Path(os.environ["RUN"])
    data = json.loads((run / "run.json").read_text())
    summary = data["summary"]
    reference = REFERENCE["summary"]
    for key in ("dx", "dt", "t_start", "t_end", "saved", "dims", "water", "flip_from",
                "tube", "beaker", "wall", "tip", "hold_floor", "origin"):
        require(data[key] == REFERENCE[key], f"Changed solver input {key}")
    check_sampling(data, per_cell)
    require(summary["steps"] == reference["steps"], "Incomplete simulation")
    require(summary["live"] + summary["removed_particles"] == data["n_particles"], "Particle count mismatch")
    masses = ("in_beaker_ml", "in_tube_ml", "elsewhere_ml", "removed_ml")
    require(all(math.isfinite(summary[k]) and summary[k] >= 0 for k in masses)
            and math.isclose(sum(summary[k] for k in masses), data["volume_ml"], abs_tol=1e-7),
            "Liquid volume mismatch")
    source = Path(os.environ.get("SW_CELL_CULTURE_REPLAY", HERE.parent / "replay"))
    boundaries = inspect_run(source / "native_sources", run, FIRST, LAST, particles=data["n_particles"])
    return dict(steps=summary["steps"], saved_frames=LAST - FIRST + 1, particles=data["n_particles"],
                timing=timing(run, summary, data["dt"], data["n_particles"]), boundaries=boundaries,
                per_cell=per_cell, initial_ml=data["volume_ml"],
                measured_ml={k: summary[k] for k in masses},
                difference_from_reference_ml={k: summary[k] - reference[k] for k in masses})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("inputs", "result"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--per-cell", type=int, choices=(1, 2), default=2)
    args = parser.parse_args()
    if args.output.resolve().is_relative_to(HERE.parents[3]):
        parser.error("Choose an external output")
    result = inspect_inputs() if args.stage == "inputs" else inspect_result(args.per_cell)
    with args.output.open("x") as output:
        json.dump(result, output, allow_nan=False, indent=2)
        output.write("\n")
    print(result)
