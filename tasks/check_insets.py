"""Recompute the six W2 scientific insets from the original numerical records."""

import argparse
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tasks.daily_life.bread import inset as bread
from tasks.daily_life.harp import inset as harp
from tasks.daily_life.paper_plane import inset as paper_plane
from tasks.daily_life.shuffle import inset as shuffle
from tasks.daily_life.snowball import inset as snowball
from tasks.daily_life.water_pour import inset as water_pour

MODULES = {
    "bread": bread,
    "water_pour": water_pour,
    "paper_plane": paper_plane,
    "shuffle": shuffle,
    "snowball": snowball,
    "harp": harp,
}


def run(key, records, output, water_run=None, comparison=()):
    options = {}
    if key == "water_pour":
        options = {
            "run": water_run / "cell_culture/pour/run" if water_run else None,
            "compare": comparison,
        }
    result, arrays = MODULES[key].recover(records, **options)
    shot = json.loads((ROOT / "tasks/daily_life" / key / "shot.json").read_text())
    if result["readouts"] != len(shot["panel_frames"]) or result["solver_steps"] != 0:
        raise ValueError(f"{key} clock mismatch")
    target = output / key
    target.mkdir()
    result["task"] = key
    if arrays:
        path = target / "samples.npz"
        np.savez(path, **arrays)
        with path.open("rb") as f:
            result["samples_sha256"] = hashlib.file_digest(f, "sha256").hexdigest()
    with (target / "inset.json").open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")
    return {
        k: result[k]
        for k in ("readouts", "solver_steps", "samples_sha256", "matches_archive")
        if k in result
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=MODULES, help="Limit the check to one task")
    parser.add_argument(
        "--records-root",
        type=Path,
        required=True,
        help="Directory containing world and 仿真记录",
    )
    parser.add_argument(
        "--out", type=Path, required=True, help="New external output directory"
    )
    parser.add_argument(
        "--water-run",
        type=Path,
        help="Use an independent water_pour robot run for the beaker",
    )
    parser.add_argument(
        "--compare-water",
        type=Path,
        nargs="+",
        help="Compare additional samples.npz curl fields",
    )
    parser.add_argument(
        "--strict",
        action="store_true",
        help="Also require the production water field digest",
    )
    args = parser.parse_args(argv)
    if (args.water_run or args.compare_water) and args.task not in (None, "water_pour"):
        parser.error("Water comparisons require water_pour")
    if (
        args.out.is_symlink()
        or args.out.exists()
        or args.out.resolve().is_relative_to(ROOT)
    ):
        parser.error("Choose a new output directory outside the checkout")
    args.out.mkdir(mode=0o700, parents=True)
    reports = {}
    for key in [args.task] if args.task else MODULES:
        item = run(
            key, args.records_root, args.out, args.water_run, args.compare_water or ()
        )
        reports[key] = item
        print(key, item["readouts"], "frames", flush=True)
    report = {
        "tasks": reports,
        "total_readouts": sum(t["readouts"] for t in reports.values()),
        "solver_steps": 0,
    }
    (args.out / "report.json").write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n"
    )
    return int(
        args.strict and reports.get("water_pour", {}).get("matches_archive") is False
    )


if __name__ == "__main__":
    raise SystemExit(main())
