"""Measure the motions saved by native water or snow runs at different particle counts.

Use the MPM environment and the printed run directories. The first water run
is the baseline. This offline diagnostic leaves all solver verdicts intact.
"""
import argparse
import json
import os
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from String_World.harness.measurements.cup import Cup
from String_World.harness.mpm.trajectory import read_ply
from tasks.daily_life.cell_culture.pour import check, containment
from tasks.runtime import external
from tasks.daily_life.snowball import carry


class FillCurve(Cup):
    def __init__(self, *args):
        super().__init__(*args)
        self.counts = []

    def observe(self, tick, local):
        super().observe(tick, local)
        self.counts.append((tick, int(self.inside_last.sum())))

    def report(self):
        return dict(super().report(), counts=self.counts)


def water(source, folders):
    """One particle represents a different volume in each run."""
    ticks = sorted([4*k for k in range(check.FIRST, check.LAST + 1)]
                   + [k for k in range(8521, 8866) if k % 4])
    with np.load(source / "scene.npz", allow_pickle=False) as scene:
        times = containment.instants(scene["time_s"].astype(float), ticks)
    results = []
    for folder in folders:
        run = folder / "cell_culture/pour/run"
        config = json.loads((run / "run.json").read_text())
        density = round(config["dx"] / config["spacing"])
        check.check_sampling(config, density)
        variable = {"spacing", "n_particles", "volume_ml", "surface_tension", "summary"}
        if (any(config[k] != check.REFERENCE[k] for k in check.REFERENCE.keys() - variable)
                or config["summary"]["steps"] != check.REFERENCE["summary"]["steps"]):
            raise ValueError("Incomplete water run or changed solver inputs")
        n = config["n_particles"]
        observed = containment.inspect_run(source, run, check.FIRST, check.LAST, observer=FillCurve, particles=n)
        cup = observed["containers"]["beaker"]
        if [tick for tick, _ in cup["counts"]] != ticks:
            raise ValueError("Water observations must have the same 920 native and quarter-frame times")
        fraction = np.array([count for _, count in cup["counts"]]) / n
        reached = np.flatnonzero(fraction >= .5)
        if not results:
            baseline = fraction
        delta = np.abs(fraction - baseline)
        results.append(dict(directory=str(folder), particles=n, per_cell=density,
                            initial_ml=config["volume_ml"], final_beaker_fraction=float(fraction[-1]),
                            exits_below_rim=cup["exits_below_rim"], observations=len(ticks),
                            half_initial_volume_s=float(times[reached[0]]) if len(reached) else None,
                            max_gap_percentage_points=float(delta.max()) * 100))
    return results


def displacement(centres, lift_end):
    """Track a group's median through the final lift, then the negative-y carry."""
    xyz = np.asarray(centres, dtype=float) * 1000
    if (xyz.ndim != 2 or xyz.shape[1] != 3 or not np.isfinite(xyz).all()
            or not 0 < lift_end < len(xyz) - 1):
        raise ValueError("Missing or invalid lift and carry trajectory")
    lift = xyz[:lift_end + 1, 2] - xyz[0, 2]
    transfer = xyz[lift_end:, 1] - xyz[lift_end, 1]
    return dict(peak_lift_mm=float(lift.max()), net_lift_mm=float(lift[-1]),
                carry_y_mm=float(transfer[-1]), max_abs_carry_y_mm=float(np.abs(transfer).max()))


def snow(folders):
    """Use the original pick mask within each run. IDs do not match across densities."""
    results = []
    for folder in folders:
        run = folder / "run"
        motion = carry.report(run)
        start, mid, end = (motion["phases"][p]["frame"] for p in ("hold_x2", "lift_p", "carry_p"))
        if results and (motion["motion_sha256"] != results[0]["motion_sha256"]
                        or [start, mid, end] != results[0]["phase_ends"]):
            raise ValueError("The runs use different hand motions or phase times")
        with np.load(run / "log.npz", allow_pickle=False) as log:
            mask, phases = log["ball"], log["phase"]
        if not (np.all(phases[start+1:mid+1] == "lift_p") and np.all(phases[mid+1:end+1] == "carry_p")):
            raise ValueError("Discontinuous lift and carry")
        particles, hands = [], []
        for k in range(start, end + 1):
            points = read_ply(run / f"sim_{k:010d}.ply")
            with np.load(run / f"hand_{k:06d}.npz", allow_pickle=False) as hand:
                centres = hand["centers"]
            if (len(points) != len(mask) or centres.ndim != 2 or centres.shape[1] != 3
                    or not len(centres) or not np.isfinite(centres).all()):
                raise ValueError(f"Invalid snow or hand data at frame {k}")
            particles.append(np.median(points[mask].astype(float), axis=0))
            hands.append(np.median(centres.astype(float), axis=0))
        results.append(dict(directory=str(folder), particles=motion["particles"], tracked=motion["tracked"],
                            motion_sha256=motion["motion_sha256"], phase_ends=[start, mid, end],
                            snow=displacement(particles, mid-start), hands=displacement(hands, mid-start)))
    return results


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", choices=("water_pour", "snowball"))
    parser.add_argument("runs", type=external, nargs="+", help="Run directories printed by the launcher")
    parser.add_argument("--source", type=Path, help="Override the cell_culture replay's native_sources directory")
    parser.add_argument("--out", type=external, help="Fresh external JSON file")
    args = parser.parse_args(argv)
    if args.task == "water_pour":
        source = args.source
        if source is None:
            if not os.environ.get("SW_OUT"):
                parser.error("Set SW_OUT or pass --source for the water observations")
            source = Path(os.environ["SW_OUT"]) / "replays/cell_culture/replay/native_sources"
        results = water(source, args.runs)
    else:
        if args.source:
            parser.error("--source applies only to water_pour")
        results = snow(args.runs)
    text = json.dumps(dict(task=args.task, runs=results), indent=2, allow_nan=False)
    if args.out:
        with args.out.open("x") as stream:
            stream.write(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
