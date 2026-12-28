"""Independently check the saved card triangles and the hand and grip clocks."""
import argparse
import json
from pathlib import Path

import numpy as np

from String_World.harness.measurements.mesh_clearance import component_gaps
from String_World.harness.realtime.prepare import faces


def centers_of(x):
    # The inner columns are unevenly spaced. The four corners have equal weight.
    return x[:540].reshape(54, 10, 3)[:, [0, 4, 5, 9]].mean(axis=1, dtype=float)


def stack(x, tri, cards):
    """Trace a vertical line through the median card center at the last save."""
    center = centers_of(x)
    probe = np.median(center[:, :2], axis=0)
    a, b, c = x[tri].astype(float).transpose(1, 0, 2)

    def det(p, q):
        return p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]

    den = det(b-a, c-a)
    q = probe - a[:, :2]
    valid = abs(den) > 1e-15
    den = np.where(valid, den, 1.)
    u, v = det(q, c-a)/den, det(b-a, q)/den
    hits = valid & (u >= -1e-10) & (v >= -1e-10) & (u+v <= 1+1e-10)
    z = (1-u-v)*a[:, 2] + u*b[:, 2] + v*c[:, 2]
    # A ray on a shared edge can hit two triangles of the same layer.
    heights = {}
    for index in np.flatnonzero(hits):
        k = int(tri[index, 0]) // 10
        if abs(heights.setdefault(k, z[index]) - z[index]) > 1e-7:
            raise ValueError(f"Multiple layers of {cards[k]['name']} at the deck probe")
    ordered = [cards[k]["name"] for k in sorted(heights, key=heights.get)]
    sides = [name.split("_")[-1][0] for name in ordered]
    changes = sum(a != b for a, b in zip(sides, sides[1:]))
    return dict(probe_xy_m=probe.tolist(), layers=len(ordered), side_changes=changes,
                center_span_m=np.ptp(center, axis=0).tolist(), bottom_to_top=ordered,
                interleaved=len(ordered) == 54 and changes > 1)


def comparison(folder, centers, cards):
    """Compare the corner means at matching physical times on the ten-node mesh."""
    cfg = json.loads((folder / "resolved_config.json").read_text())
    sim = cfg["simulation"]
    stride = sim["save_every"]
    if (sim["frames"] != 363 * stride or not np.isclose(sim["dt"] * stride, .02, atol=1e-12, rtol=0)
            or [b["name"] for b in cfg["bodies"]] != [b["name"] for b in cards]):
        raise ValueError("Unmatched deck or reference clock")
    reference = np.empty_like(centers)
    for k in range(len(centers)):
        x = np.load(folder / f"x_{stride*k}.npy", allow_pickle=False)
        reference[k] = centers_of(x)
    if not np.isfinite(reference).all() or not np.allclose(centers[0], reference[0], rtol=0, atol=1e-7):
        raise ValueError("Invalid reference or different initial layout")
    distance = np.linalg.norm(centers - reference, axis=2)
    return dict(mean_distance_m=float(distance.mean()), peak_distance_m=float(distance.max()),
                final_mean_distance_m=float(distance[-1].mean()),
                final_span_m=np.ptp(centers[-1], axis=0).tolist(),
                reference_final_span_m=np.ptp(reference[-1], axis=0).tolist())


def check(folder, reference=None):
    cfg = json.loads((folder / "resolved_config.json").read_text())
    cards = cfg["bodies"]
    sim = cfg["simulation"]
    stride = sim["save_every"]
    if (len(cards) != 54 or len(cfg["colliders"]) != 4 or sim["frames"] != 363 * stride
            or not np.isclose(sim["dt"] * stride, .02, atol=1e-12, rtol=0)):
        raise ValueError("Expected 54 cards, four hand meshes and 364 saved states at 50 Hz")
    if ({c["name"] for c in cards} != {f"card_{s}{i:02}" for s in "LR" for i in range(27)}
            or {h["name"] for h in cfg["colliders"]} != {f"{k}_{s}" for s in ("left", "right")
                                                          for k in ("hand", "thumb")}):
        raise ValueError("Unexpected card or hand identity")
    floor, = cfg["planes"]
    if floor["normal"] != [0, 0, 1] or floor["point"][2] != .005:
        raise ValueError("Unexpected support plane")
    labels = np.repeat(np.arange(54), 10)
    n = len(labels)
    stored = np.load(folder / "surface_faces.npy", allow_pickle=False)
    mask = stored < n
    tri = stored[mask.all(axis=1)]
    base = np.array(list(faces(5, 2))) - 1
    expected = np.concatenate([base + 10 * i for i in range(54)])

    def canonical(mesh):
        return sorted(map(tuple, np.sort(mesh, axis=1)))

    if np.any(mask.any(axis=1) != mask.all(axis=1)) or canonical(tri) != canonical(expected):
        raise ValueError("Unexpected card connectivity")
    motions = []
    for i, card in enumerate(cards):
        if card["thickness"] != .00005 or len(card["dirichlet"]) != 2:
            raise ValueError("Unexpected thickness or number of grips")
        for j, grip in enumerate(card["dirichlet"]):
            ids = [j, j+5]
            motion = grip["motion"]
            release = (55, 45)[j]
            if (grip["select"] != ids or grip["release_frame"] != release * stride
                    or motion["substeps"] != stride):
                raise ValueError("Unexpected held column or release time")
            keys = np.load(motion["file"], allow_pickle=False, mmap_mode="r")
            if len(keys) <= release:
                raise ValueError("Incomplete grip motion")
            motions.append((np.array(ids) + 10 * i, keys, release))
    end = n
    hand_faces = []
    for hand in cfg["colliders"]:
        motion = hand["motion"]
        keys = np.load(motion["file"], allow_pickle=False, mmap_mode="r")
        if (len(keys) != 364 or motion["substeps"] != stride or hand["thickness"] != 0
                or keys.ndim != 3 or keys.shape[2] != 3):
            raise ValueError("Unexpected hand motion clock")
        mesh = Path(hand["file"]).read_text().splitlines()
        local = np.array([list(map(int, line.split()[1:])) for line in mesh if line.startswith("f ")])
        if local.shape[1:] != (3,) or local.min() < 1 or local.max() > keys.shape[1]:
            raise ValueError("Invalid hand mesh")
        hand_faces.append(local + end - 1)
        motions.append((slice(end, end + keys.shape[1]), keys, 363))
        end += keys.shape[1]
    if canonical(stored[~mask.any(axis=1)]) != canonical(np.concatenate(hand_faces)):
        raise ValueError("Unexpected hand connectivity")
    # One BVH for the deck and another for the four hand meshes. Their
    # minimum distance bounds every hand-card pair at this save.
    card_hand = (np.arange(end) >= n).astype(int)
    hand_min = floor_min = np.inf
    stretch = 0.
    centers = np.empty((364, 54, 3))
    tested = overlaps = short = 0
    closest = None
    error = 0.
    for k in range(364):
        x = np.load(folder / f"x_{stride*k}.npy", allow_pickle=False)
        if x.shape != (end, 3) or not np.isfinite(x).all():
            raise ValueError(f"Invalid coordinates at save {k}")
        for vertices, keys, last in motions:
            if k <= last:
                distance = np.linalg.norm(x[vertices] - keys[k], axis=1)
                if not np.isfinite(distance).all():
                    raise ValueError("Nonfinite grip or hand coordinates")
                error = max(error, float(distance.max()))
        centers[k] = centers_of(x)
        hand = component_gaps(x, stored, card_hand, .00005)
        hand_min = min(hand_min, hand["min_gap"])
        floor_min = min(floor_min, float(x[:n, 2].min()) - floor["point"][2])
        # Principal stretches relative to the initial saved triangles.
        a, b, c = x[tri].astype(float).transpose(1, 0, 2)
        edges = np.stack((b - a, c - a), axis=-1)
        if k == 0:
            gram = edges.transpose(0, 2, 1) @ edges
            rest_inv = np.linalg.inv(np.linalg.cholesky(gram).transpose(0, 2, 1))
        sigma = np.linalg.svd(edges @ rest_inv, compute_uv=False)
        stretch = max(stretch, float(np.abs(sigma - 1).max()))
        row = component_gaps(x[:n], tri, labels, .0001)
        tested += row["tested_pairs"]
        overlaps += row["intersections"]
        short += row["below_clearance"]
        if closest is None or row["min_gap"] < closest["min_gap_m"]:
            closest = dict(save=k, step=stride*k, min_gap_m=row["min_gap"],
                           pair=[cards[i]["name"] for i in row["closest_pair"]])
    # Compare the float32 caches at a tolerance of two single precision ulps at one metre.
    passed = (tested == 364 * 1431 and not overlaps and not short and min(hand_min, floor_min) >= .00005
              and error <= 2 * np.finfo(np.float32).eps)
    final = stack(x[:n], tri, cards)
    final["max_center_motion_last_100ms_m"] = float(np.linalg.norm(centers[-1]-centers[-6], axis=1).max())
    report = dict(cards=len(cards), card_vertices=n, vertices_per_card=n // len(cards), card_triangles=len(tri),
                  saves=364, card_pairs=tested, intersections=overlaps, below_clearance=short, closest=closest,
                  min_hand_gap_m=hand_min, min_floor_gap_m=floor_min, peak_stretch_change=stretch,
                  max_prescribed_error_m=error, final_stack=final, passed=bool(passed and final["interleaved"]))
    if reference:
        report["center_comparison"] = comparison(reference, centers, cards)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--reference", type=Path, help="Compare with a completed 10-node deck at 50 Hz")
    args = parser.parse_args()
    result = check(args.run, args.reference)
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(0 if result["passed"] else 1)
