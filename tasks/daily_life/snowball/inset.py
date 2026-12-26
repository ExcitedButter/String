"""Recompute the held snow, contact samples and force estimate of both W2 insets."""

import json
from pathlib import Path

import numpy as np
from scipy.ndimage import uniform_filter1d
from scipy.spatial import cKDTree

from tasks.daily_life.snowball.trajectory import checksum, require

HERE = Path(__file__).resolve().parent


STATES = np.arange(118, 209)
SPACING = 0.003341  # Rounded inset calibration, distinct from the packing panel.


def acceleration(centres, time):
    """Second divided difference for unequal recorded time intervals."""
    h = np.diff(time)
    require(
        len(centres) == len(time)
        and len(h) >= 2
        and np.isfinite(centres).all()
        and np.isfinite(time).all()
        and np.all(h > 0),
        "Invalid centre track",
    )
    velocity = np.diff(centres, axis=0) / h[:, None]
    a = np.full_like(centres, np.nan, dtype=float)
    a[1:-1] = 2 * np.diff(velocity, axis=0) / (h[:-1] + h[1:])[:, None]
    return a


def held_snow(p, robot, times):
    bottom = float(np.percentile(p[0, :, 2].astype(float), 1))
    ids = np.flatnonzero(
        np.all(p[125:202, :, 2].astype(float) > bottom + 0.012, axis=0)
    )
    require(len(ids) >= 2400, "Held set missing")
    centres = np.array([p[i, ids].astype(float).mean(axis=0) for i in STATES])
    a = acceleration(centres, times[STATES])
    # Use the horizontal hand axis at the middle state, with a fixed sign.
    middle = len(STATES) // 2
    k = STATES[middle]
    hands = robot[k].astype(float)
    close = cKDTree(p[k, ids]).query(hands)[0] < 0.020
    xy = hands[close, :2]
    axis = np.r_[np.linalg.svd(xy - xy.mean(axis=0), full_matrices=False)[2][0], 0.0]
    if axis[0] < 0:
        axis *= -1
    origin = centres[middle].copy()
    origin[2] = bottom
    rng = np.random.default_rng(10)
    chosen = rng.choice(ids, 2400, replace=False)

    def project(points):
        return (
            np.stack([(points - origin) @ axis, points[:, 2] - bottom], axis=1) * 1000
        )

    snow = np.empty((len(STATES), len(chosen), 2), dtype="<f4")
    hand = np.full((len(STATES), 900, 2), np.nan, dtype="<f4")
    for i, k in enumerate(STATES):
        snow[i] = project(p[k, chosen].astype(float))
        distances = cKDTree(p[k, ids]).query(robot[k])[0]
        visible = robot[k, distances < 0.008].astype(float)
        if len(visible) > 900:
            visible = rng.choice(visible, 900, replace=False)
        hand[i, : len(visible)] = project(visible)
    return {
        "state": STATES,
        "held_id": ids,
        "axis": axis,
        "centre_m": centres,
        "acceleration_m_s2": a,
        "centre_view_mm": project(centres),
        "force_z_over_weight": 1 + a[:, 2] / 9.8,
        "carried_mm": snow,
        "hands_mm": hand,
    }


def contact(p, r, v, w, spacing, centre, axis, across, seed):
    # Relative normal speed and slip refer to the nearest sampled hand
    # point. A close pair is not evidence of a nonzero normal force.
    d, j = cKDTree(r).query(p)
    near = np.flatnonzero(d < 0.004)
    require(near.size and d.min() > 0, "Missing or coincident near-hand samples")
    normal = (p[near] - r[j[near]]) / d[near, None]
    relative = v[near] - w[j[near]]
    vn = (relative * normal).sum(axis=1)
    slip = np.linalg.norm(relative - vn[:, None] * normal, axis=1)
    offset = p[near] - centre
    in_cut = (
        (np.abs(offset @ across) < 0.004)
        & (np.abs(offset @ axis) < 0.092)
        & (np.abs(offset[:, 2]) < 0.082)
    )
    selected = near[in_cut]
    if len(selected) > 260:
        selected = np.random.default_rng(seed).choice(selected, 260, replace=False)
    uv = np.full((260, 2), np.nan, dtype="<f4")
    speeds = np.full((260, 4), np.nan, dtype="<f4")
    q = p[selected] - centre
    uv[: len(q)] = np.stack([q @ axis, q[:, 2]], axis=1) * 1000
    a, b = v[selected], w[j[selected]]
    speeds[: len(q)] = np.stack([a @ axis, a[:, 2], b @ axis, b[:, 2]], axis=1) * 1000
    return {
        "vh": np.median(np.linalg.norm(w[j[near]], axis=1)),
        "gn": np.median(vn),
        "slip": np.median(slip),
        "n": len(near),
        "dmin": d.min(),
        "jc": np.median((spacing[near] / SPACING) ** 3),
        "cp": uv,
        "cv": speeds,
    }


def measure(records):
    raw = records / "仿真记录/fields/snow.npz"
    cfg = json.loads((HERE / "observations.json").read_text())
    require(checksum(raw) == cfg["archive_sha256"], "Snow source changed")
    with np.load(raw, allow_pickle=False) as src:
        p, r, t, d8 = src["pos"], src["robot"], src["time"].astype(float), src["d8"]
    result = held_snow(p, r, t)
    axis = result["axis"]
    across = np.cross([0.0, 0.0, 1.0], axis)
    across /= np.linalg.norm(across)
    centre = uniform_filter1d(result["centre_m"], 3, axis=0, mode="nearest")
    samples, cloud = [], []
    for i, k in enumerate(STATES):
        dt = t[k + 1] - t[k - 1]
        v, w = [(x[k + 1].astype(float) - x[k - 1]) / dt for x in (p, r)]
        points = p[k].astype(float)
        distance = d8[k].astype(float)
        samples.append(
            contact(
                points, r[k].astype(float), v, w, distance, centre[i], axis, across, i
            )
        )
        offset = points - centre[i]
        u, z = offset @ axis, offset[:, 2]
        choose = np.flatnonzero(
            (np.abs(offset @ across) < 0.004) & (np.abs(u) < 0.115) & (np.abs(z) < 0.08)
        )
        # Nine entries include the sample itself and eight neighbours.
        neighbours = cKDTree(points).query(points[choose], 9)[1]
        pack = (SPACING / np.maximum(distance[neighbours], 1e-6)) ** 3
        cloud.append(
            (
                choose,
                np.column_stack([u[choose], z[choose]]) * 1000,
                1 / pack.mean(axis=1),
            )
        )
    result.update({k: np.stack([s[k] for s in samples]) for k in samples[0]})
    ids, uv, ratio = map(np.concatenate, zip(*cloud))
    result.update(
        slice_id=ids,
        slice_mm=uv.astype("<f4"),
        volume_ratio=ratio.astype("<f4"),
        offsets=np.r_[0, np.cumsum([len(c[0]) for c in cloud])],
    )
    return result


def check(records, arrays):
    world = records / "world/snow"
    with np.load(world / "data12.npz", allow_pickle=False) as source:
        require(np.array_equal(source["states"], STATES), "Wrong snow section clock")
        for key in ("vh", "gn", "slip", "n", "dmin", "jc", "cp", "cv"):
            a, b = arrays[key], source[key]
            require(
                a.shape == b.shape
                and np.allclose(a, b, rtol=0, atol=1e-8, equal_nan=True),
                f"Inconsistent sampled contact data {key}",
            )
    cards = json.loads((world / "hud12.json").read_text())["cards"]
    (carry,) = [c for c in cards if c["kind"] == "carry"]
    rows = []

    def value(key, index, weight):
        a, b = arrays[key][index : index + 2]
        return (1 - weight) * a + weight * b

    for f in range(212, 341):
        i, blend = carry["pick"][f]
        require(0 <= blend <= 1 and 0 < i < len(STATES) - 2, "Invalid carry sample")
        speed = float(np.linalg.norm(value("acceleration_m_s2", i, blend))) * 1000
        label = f"{speed:.1f} mm/s²" if speed >= 100 else f"{speed:.2f} mm/s²"
        require(label == carry["texts"][1][2][f], f"F{f} acceleration differs")
        rows.append(
            {
                "frame": f,
                "acceleration_mm_s2": speed,
                "force_z_over_weight": float(value("force_z_over_weight", i, blend)),
                "height_mm": float(value("centre_view_mm", i, blend)[1]),
            }
        )
    return {
        "solver_steps": 0,
        "states": len(STATES),
        "held": len(arrays["held_id"]),
        "readouts": len(rows),
        "near_samples": int(arrays["n"].sum()),
        "slice_samples": len(arrays["slice_id"]),
        "contact_vectors": int(np.isfinite(arrays["cp"][:, :, 0]).sum()),
        "median_slip_mm_s": float(np.median(arrays["slip"]) * 1000),
        "rows": rows,
    }


def recover(records):
    arrays = measure(records)
    return check(records, arrays), arrays
