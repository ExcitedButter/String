"""Check fresh numeric sensor records against the original task arrays."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tasks.tactile_paths import OWNER, output_folder


def require(ok, message):
    if not ok:
        raise ValueError(message)


def compare(scene):
    folder = output_folder(scene)
    original = output_folder(scene, archived=True)
    require(folder.resolve() != original.resolve(), "Choose a fresh run outside the archive")
    summary = json.loads((folder / "summary.json").read_text())
    archived = json.loads((original / "summary.json").read_text())
    require(summary["scene"] == scene and summary["frames"] == archived["frames"],
            f"Unexpected recording length or name in {folder}")
    differences = {}
    with (np.load(folder / "tacmap.npz", allow_pickle=False) as actual,
          np.load(original / "tacmap.npz", allow_pickle=False) as reference,
          np.load(folder / "states.npz", allow_pickle=False) as states):
        require(set(actual.files) == set(reference.files), f"Unexpected fields in {scene}")
        time = actual["time_s"]
        require(len(time) == summary["frames"] and np.all(np.diff(time) > 0)
                and time[-1] == summary["duration_s"] and np.array_equal(time, states["time_s"]),
                f"Invalid sensor clock in {scene}")
        for name in ("qpos", "mocap_pos", "mocap_quat"):
            value = states[name]
            require(len(value) == len(time) and np.isfinite(value).all(), f"Invalid states in {name}")
        for name in sorted(actual.files):
            data, target = actual[name], reference[name]
            require(data.shape == target.shape and data.dtype == target.dtype,
                    f"{scene}/{name} shape or dtype changed")
            if name in ("time_s", "valid", "sensors"):
                require(np.array_equal(data, target), f"{scene}/{name} changed")
                continue
            require(np.isfinite(data).all(), f"{scene}/{name} contains nonfinite samples")
            if name in ("force_normal_N", "n_contacts", "deform"):
                require(data.min() >= 0 and data.max() > 0, f"{scene}/{name} missing contact")
            if not np.array_equal(data, target):
                # Process image stacks in small blocks to limit peak memory.
                differences[name] = {
                    "changed_samples": int(np.count_nonzero(data != target)),
                    "max_abs_error": max(float(np.abs(a.astype(float) - b).max())
                                         for a, b in zip(data, target)),
                }
        for tip in archived["fingertips"]:
            require(tip in summary["fingertips"], f"{scene} lost contact on {tip}")
    return dict(scene=scene, frames=len(time), arrays_equal=not differences,
                differences=differences, peaks_N={tip: {
                    "actual": row["peak_normal_N"],
                    "archive": archived["fingertips"].get(tip, {}).get("peak_normal_N"),
                } for tip, row in summary["fingertips"].items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenes", nargs="+", choices=OWNER)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--exact", action="store_true", help="Fail if any historical sample differs")
    args = parser.parse_args()
    if args.out.resolve().is_relative_to(Path(__file__).resolve().parents[1]):
        parser.error("Choose an output outside this checkout")
    results = [compare(scene) for scene in args.scenes]
    with args.out.open("x") as stream:
        json.dump(results, stream, allow_nan=False, indent=2)
        stream.write("\n")
    for row in results:
        print(row["scene"], row["frames"], "frames, changed arrays", sorted(row["differences"]))
    if args.exact and any(not row["arrays_equal"] for row in results):
        raise SystemExit("Historical tactile arrays differ")


if __name__ == "__main__":
    main()
