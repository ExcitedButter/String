"""Inspect local particle chords between water samples without changing either endpoint."""
import argparse
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from String_World.harness.measurements.cup_path import CupPath
from tasks.daily_life.cell_culture.pour.containment import compare, inspect_run
from tasks.runtime import external
from tasks.daily_life.water_pour.measure import Beaker, TICKS
from tasks.daily_life.water_pour.trajectory import read_states, sample_data


def inspect(source, records, run, whole):
    beaker = Beaker(source/"scene.npz", source/"scene.json")
    if whole:
        if run is None:
            raise ValueError("Full interval requires an independent solver run")
        from tasks.daily_life.cell_culture.pour.check import FIRST, LAST
        metrics = inspect_run(source, run, FIRST, LAST, observer=CupPath)
    else:
        meta, ids, positions = sample_data()
        root = run or records/"仿真记录/pipette_pour2"
        archived = run is None
        points = read_states(root, archived, beaker, meta, ids, positions)
        metrics = compare(source, TICKS, lambda i, _: points[i], recorded=archived, observer=CupPath)
    return dict(solver_steps=0, recorded=run is None, interpolation="linear_in_each_cup_frame", **metrics)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--records-root", type=Path, help="Original W2 records including the water samples")
    mode.add_argument("--run", type=Path, help="Computed cell_culture/pour/run directory")
    parser.add_argument("--source", type=Path, help="cell_culture/replay/native_sources directory")
    parser.add_argument("--whole", action="store_true", help="Use every save in the computed run")
    parser.add_argument("--out", required=True, type=external)
    args = parser.parse_args()
    if args.out.exists():
        parser.error("Choose an unused report path")
    if args.run and not args.source:
        parser.error("Specify --source when using --run")
    source = args.source or args.records_root/"scenes/cell_culture/replay/native_sources"
    report = inspect(source, args.records_root, args.run, args.whole)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    for name, info in report["containers"].items():
        print(name, info["local_linear_chords"], "chords", info["hidden_particles"],
              "particles with hidden overlap", info["peaks"])
