"""Read a W2 performance or shuffle without launching a physics or rendering process."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("task", choices=["harp", "shuffle"])
    p.add_argument("--source", type=Path)
    p.add_argument("--records-root", type=Path)
    p.add_argument("--prepare", action="store_true")
    p.add_argument("--out", required=True, type=Path)
    args = p.parse_args()
    out = args.out.resolve()
    if out.is_relative_to(ROOT) or (out / "trajectory.json").exists() or (out / "trajectory.npz").exists():
        p.error("Use a new external run directory")
    if (args.source is not None) != (args.task == "shuffle"):
        p.error("Only shuffle requires --source pointing to its verified native_sources folder")
    if args.task == "shuffle":
        from tasks.daily_life.shuffle.motion import recover
        values, report = recover(args.source, args.records_root, args.prepare)
    else:
        from tasks.daily_life.harp.motion import recover
        values, report = recover(args.records_root, args.prepare)
    for key, value in values.items():
        a = np.asarray(value)
        if a.size == 0 or (a.dtype.kind != "U" and not np.isfinite(a).all()):
            raise ValueError(f"Invalid recovered field {key}")
    out.mkdir(parents=True, exist_ok=True)
    if not args.prepare:
        with (out / "trajectory.npz").open("xb") as stream:
            np.savez(stream, **values)
    report.update(task=args.task, prepared_only=args.prepare, solver_steps=0, rendered=False)
    with (out / "trajectory.json").open("x") as stream:
        json.dump(report, stream, allow_nan=False, indent=2)
        stream.write("\n")
    print(report)


if __name__ == "__main__":
    main()
