"""Compare saved harp and string-probe maps with the recorded sensor arrays."""
import argparse
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent


def compare(name, source):
    reference = HERE / "out" / f"{name}_tacmap.npz"
    if source.samefile(reference):
        raise ValueError("Supply an independently generated tacmap")
    changed = []
    with np.load(source, allow_pickle=False) as run, np.load(reference, allow_pickle=False) as old:
        if set(run.files) != set(old.files):
            raise ValueError(f"{name}: sensor fields differ")
        nodes = run["nodes_in_contact"] > 0
        ray = run["depth_mm"] > 0
        if (not np.all(np.diff(run["time_s"]) > 0) or
                not np.array_equal(nodes, run["force_normal_N"] > 0)):
            raise ValueError(f"{name}: invalid sampling times or force during no contact")
        for key in run.files:
            a, b = run[key], old[key]
            if a.shape != b.shape or a.dtype != b.dtype:
                raise ValueError(f"{name}: {key} shape or dtype mismatch")
            floating = a.dtype.kind == "f"
            if key == "force_point_m":
                # A centre of pressure exists only while a node touches the pad.
                valid = np.isfinite(a[nodes]).all() and np.isnan(a[~nodes]).all()
            else:
                valid = not floating or np.isfinite(a).all()
            if not valid:
                raise ValueError(f"{name}: non-finite or misplaced {key}")
            if not np.array_equal(a, b, equal_nan=floating):
                changed.append(key)
            del a, b
        return dict(frames=len(ray), sensors=ray.shape[1], fields=len(run.files),
                    changed=changed, depth=int(ray.sum()), force=int(nodes.sum()),
                    depth_only=int((ray & ~nodes).sum()), force_only=int((nodes & ~ray).sum()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probes", type=Path, help="Root of the seven-probe run")
    parser.add_argument("--full", type=Path, help="Full performance tacmap NPZ")
    parser.add_argument("--fine", type=Path, help="Three-second tacmap NPZ")
    parser.add_argument("--out", type=Path, help="New report path outside the checkout")
    parser.add_argument("--exact", action="store_true", help="Fail if any measured value differs")
    args = parser.parse_args()
    if not any((args.full, args.fine, args.probes)):
        parser.error("Supply --probes, --full or --fine")
    if args.out and args.out.resolve().is_relative_to(HERE.parents[3]):
        parser.error("Keep new reports outside the checkout")
    files = {"harp_play": args.full, "harp_fine": args.fine}
    if args.probes:
        folder = args.probes / "harp/tactile/out"
        for name in ("count", "loudness", "slip_off", "tension", "thickness", "two_strings", "vibration"):
            files[f"task_{name}"] = folder / f"task_{name}_tacmap.npz"
    report = {name: compare(name, path) for name, path in files.items() if path is not None}
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("x") as dst:
            json.dump(report, dst, indent=2, allow_nan=False)
            dst.write("\n")
    for name, trial in report.items():
        print(name, trial["frames"], "frames, changed arrays", trial["changed"])
    if args.exact and any(row["changed"] for row in report.values()):
        raise SystemExit("Measured tactile arrays differ")


if __name__ == "__main__":
    main()
