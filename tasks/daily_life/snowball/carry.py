"""Track the picked snow through the second grasp, even if the final solver gate fails."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from String_World.harness.mpm.trajectory import read_ply

# Markers refer to the 1,977-frame hold plan. We need no pickled hand or mesh objects.
MARKERS = ("lift", "settle2", "lower", "tip", "part", "rise_y", "corner_x", "near_x",
           "hold_x", "rise_y2", "corner_x2", "near_x2", "hold_x2", "lift_p", "carry_p", "set_p",
           "open_p", "up_p", "end")


def track(phases, selected, positions):
    if selected.ndim != 1 or selected.dtype != bool or not selected.any():
        raise ValueError("Missing picked particle identifiers")
    if phases.shape != (1977,):
        raise ValueError("Expected the 1,977-frame snow hold motion")
    records, medians = {}, {}
    last = -1
    for phase in MARKERS:
        indices = np.flatnonzero(phases == phase)
        if (not len(indices) or indices[0] <= last or not np.all(np.diff(indices) == 1)
                or phase == "end" and indices[-1] != len(phases) - 1):
            raise ValueError(f"Missing, disordered or broken phase {phase}")
        last = int(indices[-1])
        points = positions(last)
        if points.shape != (len(selected), 3) or not np.isfinite(points).all():
            raise ValueError(f"Wrong or nonfinite particles at {last}")
        lo, centre, hi = np.percentile(points[selected], (2, 50, 98), axis=0)
        records[phase] = dict(frame=last, median_m=centre.tolist(), extent_2_to_98_m=(hi-lo).tolist())
        medians[phase] = centre

    def displacement(a, b):
        return (medians[b] - medians[a]) * 1e3

    return dict(particles=int(len(selected)), tracked=int(selected.sum()), phases=records,
                change_of_grasp_mm=displacement("rise_y2", "near_x2").tolist(),
                lift_mm=float(displacement("hold_x2", "lift_p")[2]),
                transfer_mm=displacement("lift_p", "carry_p").tolist(),
                final_displacement_mm=displacement("lift", "end").tolist())


def report(folder):
    with np.load(folder / "log.npz", allow_pickle=False) as log:
        selected, phases = log["ball"], log["phase"]
        if len(selected) != int(log["n_drift"]):
            raise ValueError("Particle mask and initialization disagree")
    with np.load(folder / "motion.npz", allow_pickle=False) as motion:
        q = motion["joint_q"]
        if (not np.array_equal(phases, motion["phase"]) or float(motion["fps"]) != 30
                or q.shape != (1977, 56) or not np.isfinite(q).all()):
            raise ValueError("Motion and simulation clocks disagree")
    data = track(phases, selected, lambda frame: read_ply(folder / f"sim_{frame:010d}.ply"))
    data.update(motion_sha256=hashlib.sha256(q.astype("<f8").tobytes()).hexdigest(),
                selection_sha256=hashlib.sha256(selected.tobytes()).hexdigest())
    return data


def drift(phases, common, load, count):
    """Compare particle IDs, including the intersection of the two pick masks."""
    if common.ndim != 1 or common.dtype != bool or not common.any() or count != len(common):
        raise ValueError("The two runs have no matching picked IDs")
    rows = []
    for frame, phase in enumerate(phases):
        a, b = load(frame)
        if a.shape != b.shape or a.shape != (count, 3) or not np.isfinite(a).all() or not np.isfinite(b).all():
            raise ValueError(f"Particle count or data mismatch at {frame}")
        delta = (a.astype(float)-b)*1000
        d2 = np.einsum("ij,ij->i", delta, delta)
        rows.append(dict(frame=frame, phase=str(phase), rms_mm=float(np.sqrt(d2.mean())),
                         max_mm=float(np.sqrt(d2.max())), common_mm=float(np.sqrt(d2[common].mean())),
                         count_over_1mm=int((d2 > 1).sum()),
                         common_centroid_offset_mm=delta[common].mean(axis=0).tolist()))
    peaks = {k: max(rows, key=lambda row: row[k])["frame"]
             for k in ("rms_mm", "max_mm", "common_mm", "count_over_1mm")}
    limits = (0, .0001, .001, .01, .1, 1, 10, 50, 100)
    first = {k: {str(q): next((v["frame"] for v in rows if v[k] > q), None) for q in limits}
             for k in ("rms_mm", "max_mm", "common_mm")}
    return dict(peaks=peaks, first=first, rows=rows)


def compare(folder, other):
    summaries = [report(f) for f in (folder, other)]
    if summaries[0]["motion_sha256"] != summaries[1]["motion_sha256"]:
        raise ValueError("Different joint commands")
    with np.load(folder/"log.npz", allow_pickle=False) as a, np.load(other/"log.npz", allow_pickle=False) as b:
        if not np.array_equal(a["phase"], b["phase"]) or a["ball"].shape != b["ball"].shape:
            raise ValueError("Different motions or particle counts")
        phases = a["phase"]
        left, right = a["ball"], b["ball"]
        contacts = [int(log["contact_frame"]) for log in (a, b)]
    common = left & right
    ids = dict(first=int(left.sum()), second=int(right.sum()), both=int(common.sum()),
               only_first=int((left & ~right).sum()), only_second=int((right & ~left).sum()))

    def load(i):
        return (read_ply(f/f"sim_{i:010d}.ply") for f in (folder, other))

    return dict(contacts=contacts, ids=ids, runs=summaries, **drift(phases, common, load, len(left)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="The run/ directory containing log.npz")
    parser.add_argument("--compare", type=Path, help="Another complete run with the same particle indexing")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.out.resolve().is_relative_to(ROOT) or args.out.suffix != ".json" or args.out.exists():
        parser.error("Choose a new JSON file outside the checkout")
    results = compare(args.run, args.compare) if args.compare else report(args.run)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x") as stream:
        json.dump(results, stream, allow_nan=False, indent=2)
        stream.write("\n")
    print({k: v for k, v in results.items() if k not in {"phases", "rows", "runs"}})
