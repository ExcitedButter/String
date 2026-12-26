"""Check all cross-card triangle pairs via bounding volume hierarchies on each saved state."""
import argparse
from importlib.metadata import version
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from String_World.harness.measurements.mesh_clearance import component_gaps
from tasks.fem_shots import CARD_STEPS, DECK
from tasks.runtime import external
from tasks.daily_life.shuffle.motion import LABELS

KEYS = {"original": ("position_m", 362), "release": ("release_position_m", 210),
        "edit": ("shot_position_m", 360)}


def read(folder, mode):
    if mode == "contact":
        run = folder / "run"
        faces = np.load(run / "surface_faces.npy", allow_pickle=False)
        faces = faces[(faces < DECK).all(1)]
        states = np.stack([np.load(run / f"observations/x_{step}.npy", allow_pickle=False)[:DECK]
                           for step in CARD_STEPS])
        expected = len(CARD_STEPS)
    else:
        if mode == "review":
            mode = "edit"
        name, expected = KEYS[mode]
        with np.load(folder / "trajectory.npz", allow_pickle=False) as source:
            states, faces = source[name], source["triangles"]
    if states.shape != (expected, DECK, 3) or faces.shape != (9072, 3):
        raise ValueError("Incomplete deck or recording")
    return states, faces


def nearest_states(folder):
    """Use one clock for the whole deck. Choosing times separately per card can create overlaps."""
    with np.load(folder / "trajectory.npz", allow_pickle=False) as z:
        if "position_m" in z:
            key, clock = "position_m", "solver_step"
        else:
            key, clock = "release_position_m", "release_step"
        times, target, states = .002*z[clock], z["shot_time_s"], z[key]
    if (times.shape != (len(states),) or states.shape[1:] != (DECK, 3) or target.shape != (360,)
            or not np.all(np.diff(times) > 0) or not np.isfinite(target).all()
            or target.min() < times[0] or target.max() > times[-1]):
        raise ValueError("Invalid review clock")
    nearest = np.abs(target[:, None] - times[None, :]).argmin(axis=1)
    return key, states, nearest, times[nearest] - target


def measure(folder, mode):
    steps, faces = read(folder, mode)
    scene = json.loads((ROOT / "String_World/solvers/FEM/app/config/hand_shuffle_phys.json").read_text())
    radius = [b["thickness"] for b in scene["bodies"] if b["material"] == "card"]
    if radius != [.00005]*54:
        raise ValueError("Card contact thickness changed")
    threshold = 2*radius[0]
    results = []
    replacements = []
    if mode == "review":
        key, states, nearest, offsets = nearest_states(folder)
    for i, x in enumerate(steps):
        row = component_gaps(x, faces, LABELS, threshold)
        if mode == "review" and (row["below_clearance"] or row["intersections"]):
            index = int(nearest[i])
            replacements.append(dict(frame=i, key=key, index=index, time_offset_ms=offsets[i]*1000,
                                     previous_gap_mm=1000*row["min_gap"], intersections=row["intersections"]))
            row = component_gaps(states[index], faces, LABELS, threshold)
        row["min_gap_mm"] = row.pop("min_gap")*1000
        row["index"] = i
        if mode in ("original", "contact"):
            row["step"] = CARD_STEPS[i]
        results.append(row)
        if (i+1) % 50 == 0:
            print(f"{i+1}/{len(steps)}", flush=True)
    return dict(mode=mode, python_fcl=version("python-fcl"), threshold_mm=threshold*1000,
                states=len(results), nearest=min(results, key=lambda r: r["min_gap_mm"]),
                pair_tests=sum(x["tested_pairs"] for x in results),
                pairs_below_threshold=sum(x["below_clearance"] for x in results),
                states_below_threshold=sum(bool(x["below_clearance"]) for x in results),
                intersecting_pairs=sum(x["intersections"] for x in results),
                intersecting_states=sum(bool(x["intersections"]) for x in results),
                replacements=replacements, results=results)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path, help="Completed trajectory or contact run directory")
    p.add_argument("--mode", choices=[*KEYS, "contact", "review"], required=True,
                   help="Review selects a separate nearest saved state only for unsafe interpolations")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--strict", action="store_true", help="Exit unsuccessfully on any deficit or intersection")
    args = p.parse_args()
    path = external(args.out)
    if path.exists():
        p.error("Use a fresh report")
    report = measure(args.folder, args.mode)
    with path.open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print({k: v for k, v in report.items() if k != "results"})
    sys.exit(int(args.strict and bool(report["intersecting_pairs"] or report["pairs_below_threshold"])))
