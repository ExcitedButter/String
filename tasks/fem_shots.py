"""Measure the specific STRING World G2 shuffle and two-hand harp trajectories."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

TASKS = Path(__file__).resolve().parent / "daily_life"
sys.path.insert(0, str(TASKS.parents[1]))
CARD_STEPS = range(11, 3622, 10)
HARP_STEPS = range(0, 11271, 10)
DECK = 54 * 105


def sample(v, n):
    if v.shape != (n, 3) or not np.isfinite(v).all():
        raise ValueError(f"Expected {n} finite 3D samples")
    return v.astype(np.float64)


def displacement(v, ref):
    return np.sqrt(np.sum((v - ref)**2, axis=1))


def harp_row(step, points, rest):
    d = displacement(sample(points, 7401), rest) * 1000
    return [step, round(float(d.max()), 6), round(float(np.sqrt(np.mean(d**2))), 6)]


def card_row(step, points, forces=None):
    cards = sample(points, 19353)[:DECK]
    center = np.mean(cards, axis=0) * 1000
    row = [step, *np.round(center, 6).tolist()]
    if forces is not None:
        values = sample(forces, 19353)
        if np.any(values[DECK:]):
            raise ValueError("The comparison uses free card nodes only")
        loads = np.linalg.norm(values[:DECK], axis=1)
        row += [int((loads > .02).sum()), round(float(loads.max()), 7), round(float(loads.sum()), 6)]
    return row


def reference(task):
    table = json.loads((TASKS / task / "observations.json").read_text())
    steps = HARP_STEPS if task == "harp" else CARD_STEPS
    values = np.asarray(table["samples"], dtype=np.float64)
    if (values.shape != (len(steps), 3 if task == "harp" else 7) or not np.isfinite(values).all()
            or not np.array_equal(values[:, 0], steps)):
        raise ValueError("Invalid FEM reference clock or data")
    return values


def load(p):
    return np.load(p, allow_pickle=False)


def errors(values):
    return dict(rms=float(np.sqrt(np.mean(values**2))), maximum=float(np.abs(values).max()))


def harp(run, original):
    from tasks.daily_life.harp.motion import clock, layout as instrument, selected_strings, transverse

    expected = reference("harp")
    meta = json.loads((run / "strings_meta.json").read_text())
    layout = meta["strings"]
    if meta["n_nodes"] != 7401 or len(layout) != 47:
        raise ValueError("Unexpected instrument layout")
    endpoints = [i for string in layout for i in (string["first"], string["first"] + string["n"] - 1)]
    rest = sample(load(run / "strings_0.npy"), 7401)
    raw = None
    if original:
        raw = np.load(original / "fields/harp/strings/positions.npy", allow_pickle=False, mmap_mode="r")
        if raw.shape != (1128, 7401, 3):
            raise ValueError("Unexpected harp production record")
    actual, delta, snapshots = [], [], []
    for k, step in enumerate(HARP_STEPS):
        points = load(run / f"strings_{step}.npy")
        snapshots.append(points)
        if not np.array_equal(points[endpoints], rest[endpoints]):
            raise ValueError(f"Endpoint moved in sample {k}")
        actual.append(harp_row(step, points, rest))
        if raw is not None:
            target = raw[k] * .01
            if not np.array_equal(harp_row(step, target, raw[0] * .01), expected[k]):
                raise ValueError(f"Incorrect source record at {k}")
            delta.append(displacement(points.astype(float), target) * 1000)
    diff = np.array(actual) - expected
    out = dict(states=len(actual), nodes=len(rest), samples=len(actual)*len(rest), end_drift_m=0.,
               endpoint_count=len(endpoints), reference_peak_mm=float(expected[:, 1].max()),
               peak_mm=float(np.max(np.array(actual)[:, 1])), peak_difference_mm=errors(diff[:, 1]),
               rms_displacement_difference_mm=errors(diff[:, 2]), measurements=actual)
    if delta:
        out["node_distance_mm"] = errors(np.array(delta))
    ref = json.loads((TASKS / "harp/observations.json").read_text())
    strings, starts, counts = instrument()
    selected = selected_strings(strings, ref["active"])
    profiles, peaks = transverse(np.stack(snapshots), starts, counts, selected, clock()["sound_state"][14:])
    out["active_string_frames"] = len(peaks)
    out["transverse_peak_difference_mm"] = errors((peaks - np.array(ref["peak_100nm"])) * .0001)
    out["profile_magnitude_difference_mm"] = errors((abs(profiles) - np.abs(ref["profiles_100nm"])) * .0001)
    return out


def cards(run, original, contact):
    expected = reference("shuffle")
    actual, pos_error, force_error = [], [], []
    snapshots, loads = [], []
    for i, step in enumerate(CARD_STEPS):
        forces = None
        if contact:
            points = load(run / f"observations/x_{step}.npy")
            forces = load(run / f"observations/fr_{step}.npy")
            snapshots.append(points[:DECK])
            loads.append(forces[:DECK])
        else:
            # The stock build exports every tenth step at 0, 10, 20, ...
            left = sample(load(run / f"x_{step-1}.npy"), 19353)
            right = sample(load(run / f"x_{step+9}.npy"), 19353)
            points = .9 * left + .1 * right
        actual.append(card_row(step, points, forces))
        if original:
            folder = original / "G2/delivered_20261128"
            x, f = load(folder / f"x_{step}.npy"), load(folder / f"fr_{step}.npy")
            if not np.array_equal(card_row(step, x, f), expected[i]):
                raise ValueError(f"Incorrect G2 reference at step {step}")
            pos_error.append(displacement(points[:DECK].astype(float), x[:DECK]) * 1000)
            if contact:
                force_error.append(displacement(forces[:DECK].astype(float), f[:DECK]))
    values = np.asarray(actual)
    out = dict(states=len(actual), card_nodes=DECK, position_samples=len(actual)*DECK, measured_forces=contact,
               interpolated_positions=not contact, measurements=actual,
               deck_centroid_difference_mm=errors(displacement(values[:, 1:4], expected[:, 1:4])))
    if contact:
        from tasks.daily_life.shuffle.motion import field, readouts

        if not values[:, 5].max() > 0:
            raise ValueError("No observed card load")
        ref = json.loads((TASKS / "shuffle/observations.json").read_text())
        expected_rows = json.loads((TASKS / "shuffle/shot.json").read_text())["panel_frames"]
        topo = load(run / "surface_faces.npy")
        x, f = np.stack(snapshots), np.stack(loads)
        measures = field(x, f, topo[(topo < DECK).all(axis=1)])
        measured_rows = readouts(measures)
        out.update(original_position_bytes=hashlib.sha256(x.tobytes()).hexdigest() == ref["position_sha256"],
                   original_force_bytes=hashlib.sha256(f.tobytes()).hexdigest() == ref["force_sha256"],
                   sampled_min_gap_mm=float(measures[:, 1].min()),
                   sampled_exclusion_deficit_mm=max(0., .1-float(measures[:, 1].min())),
                   sampled_max_edge_strain=float(measures[:, 2].max()),
                   sampled_gap_states=len(measures), panel_frames=len(measured_rows),
                   panel_mismatches=[a[0] for a, b in zip(measured_rows, expected_rows, strict=True) if a != b])
        row = CARD_STEPS.index(701)
        out.update(nodes_above_20mN_at_701=int(values[row, 4]), peak_N_at_701=float(values[row, 5]),
                   reference_nodes_at_701=int(expected[row, 4]), reference_peak_N_at_701=float(expected[row, 5]),
                   peak_load_difference_N=errors(values[:, 5] - expected[:, 5]),
                   total_load_difference_N=errors(values[:, 6] - expected[:, 6]))
    if pos_error:
        out["node_distance_mm"] = errors(np.array(pos_error))
    if force_error:
        out["node_force_difference_N"] = errors(np.array(force_error))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("task", choices=("harp", "shuffle"))
    p.add_argument("run", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--records-root", type=Path)
    p.add_argument("--contact", action="store_true")
    p.add_argument("--sound", type=Path, help="Newly synthesized mono performance WAV")
    args = p.parse_args()
    if args.out.resolve().is_relative_to(TASKS.parents[1]) or args.out.suffix != ".json":
        p.error("Use a fresh external report")
    folder = args.records_root / "仿真记录" if args.records_root else None
    result = harp(args.run, folder) if args.task == "harp" else cards(args.run, folder, args.contact)
    if args.sound:
        if args.task != "harp":
            p.error("--sound requires harp")
        from tasks.daily_life.harp.motion import analyze_audio
        result["sound"] = analyze_audio(args.sound)
    with args.out.open("x") as stream:
        json.dump(result, stream, allow_nan=False, indent=2)
        stream.write("\n")
    print({k: v for k, v in result.items() if k not in {"measurements", "sound"}})


if __name__ == "__main__":
    main()
