"""Recover the 6 mm bread section and check all three inset readings on the W2 knife clock."""

import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from String_World.harness.measurements.bonds import bond_strain
from tasks.daily_life.bread.knife import clocks, require

HERE = Path(__file__).resolve().parent


def interpolate(times, query, values):
    """Section samples are linear, unlike the separate display mesh."""
    j = np.searchsorted(times, query)
    require(0 < j < len(times), "Section clock out of range")
    w = (query - times[j - 1]) / (times[j] - times[j - 1])
    return (1 - w) * values[j - 1].astype(float) + w * values[j].astype(float)


def rigid(times, t, poses):
    pose = interpolate(times, t, poses)
    u, _, vt = np.linalg.svd(pose[:3, :3])
    pose[:3, :3] = u @ vt
    require(np.linalg.det(pose[:3, :3]) > 0, "Reflected knife")
    return pose


def planar(points, centre, across, bottom):
    return 1000 * np.stack([(points - centre) @ across, points[:, 2] - bottom], axis=1)


def cross_section(rails, origin, along):
    """Intersect the five longitudinal lines of the blade mesh with the slice."""
    dist = (rails - origin) @ along
    polygon = np.full((5, 3), np.nan)
    for j in range(5):
        edges = np.flatnonzero(np.diff(dist[:, j] <= 0))
        if edges.size:
            k = edges[0]
            f = dist[k, j] / (dist[k, j] - dist[k + 1, j])
            polygon[j] = rails[k, j] * (1 - f) + rails[k + 1, j] * f
    return polygon


def proximity(points, polygon, tolerance_mm):
    """Flag points inside the section or closer than the tolerance to its boundary."""
    if not np.isfinite(polygon).all():
        return np.zeros(len(points), bool)
    near = np.zeros(len(points), bool)
    inside = np.zeros(len(points), bool)
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        v, p = b - a, points - a
        require(v @ v > 0, "Degenerate blade edge")
        offset = p - np.clip((p @ v) / (v @ v), 0, 1)[:, None] * v
        near |= np.sum(offset**2, axis=1) < tolerance_mm**2
        if v[1] != 0:
            spans = (a[1] > points[:, 1]) != (b[1] > points[:, 1])
            inside ^= spans & (p[:, 0] < p[:, 1] * v[0] / v[1])
    return near | inside


def reconstruct(root):
    spec = json.loads((HERE / "knife.json").read_text())
    calibration = spec["section"]
    for name, checksum in [
        ("data/v7/run.npz", spec["display_inputs_sha256"]["v7/run.npz"]),
        ("data/v6/poses.npz", calibration["poses_sha256"]),
        ("data12.npz", calibration["reference_sha256"]),
        ("hud12.json", calibration["readouts_sha256"]),
    ]:
        with (root / name).open("rb") as f:
            require(
                hashlib.file_digest(f, "sha256").hexdigest() == checksum,
                f"Changed W2 input {name}",
            )
    with np.load(root / "data/v7/run.npz", allow_pickle=False) as data:
        xyz, rest = data["pos"], data["x0"].astype(float)
        times, loose = data["T"].astype(float), data["loose"]
    with np.load(root / "data/v6/poses.npz", allow_pickle=False) as data:
        require(np.array_equal(data["T"], times), "Tool and material clocks differ")
        poses = data["knife_M"].astype(float)
    frame, layer, query = clocks(spec)
    # The production section uses the decimal values in the source timing table.
    frame, query = frame[layer == 1], np.round(query[layer == 1], 5)
    middle = rigid(times, (query[0] + query[-1]) / 2, poses)
    origin = xyz[0].astype(float).mean(axis=0)
    # Pin percentile interpolation precision across NumPy versions.
    origin[2] = np.percentile(xyz[0, :, 2].astype(float), 0.5)
    centre = middle[:3, :3] @ calibration["centre_m"] + middle[:3, 3]
    along = middle[:3, :3] @ calibration["along"]
    along[2] = 0.0
    along /= np.linalg.norm(along)
    across = np.cross(along, [0.0, 0.0, 1.0])
    across /= np.linalg.norm(across)
    slab = (np.abs((rest - origin) @ along) < 0.003) & (
        np.abs((rest - centre) @ across) < 0.080
    )
    ids = np.flatnonzero(slab & ~loose)
    require(len(ids) == 7261, "Wrong section membership")
    neighbours = cKDTree(rest).query(rest[ids], 13)[1][:, 1:]
    reference = interpolate(times, query[0], xyz)
    initial = reference[neighbours] - reference[ids, None]
    rails = np.asarray(spec["blade_sections_m"]).reshape(26, 5, 3)
    rows = []
    for t in query:
        points = interpolate(times, t, xyz)
        offsets = points[neighbours] - points[ids, None]
        estimate = bond_strain(
            initial, offsets, break_ratio=1.5, min_bonds=5, ridge_m2=1e-12
        )
        tool = rigid(times, t, poses)
        path = rails @ tool[:3, :3].T + tool[:3, 3]
        polygon = cross_section(path, origin, along)
        tool_centre = tool[:3, :3] @ calibration["centre_m"] + tool[:3, 3]
        rows.append(
            dict(
                points_mm=planar(points[ids], centre, across, origin[2]).astype("<f4"),
                blade_mm=planar(polygon, centre, across, origin[2]),
                blade_centre_mm=(tool_centre - centre) @ across * 1000,
                **estimate,
            )
        )
    arrays = {k: np.stack([r[k] for r in rows]) for k in rows[0]}
    for k in ("min_stretch", "max_stretch", "jacobian", "fraction_separated"):
        arrays[k] = arrays[k].astype("<f4")
    history = np.maximum.accumulate(arrays["fraction_separated"], axis=0)
    arrays.update(
        frame=frame,
        source_time_s=query,
        particle_id=ids,
        neighbours=neighbours,
        maximum_separated=history,
    )
    return arrays


def check(root, arrays):
    panel = json.loads((root / "hud12.json").read_text())["layers"][1]["cards"][2]
    require(
        panel["kind"] == "crumb12"
        and (panel["from"], panel["to"]) == (252, 360)
        and panel["touch_mm"] == 1.2
        and panel["torn_share"] == 0.25,
        "Unexpected section thresholds",
    )
    polygons = arrays["blade_mm"]
    full = np.isfinite(polygons).all(axis=(1, 2))
    with np.load(root / "data12.npz", allow_pickle=False) as data:
        require(
            full.sum() == 88
            and np.allclose(polygons, data["poly"], atol=1e-8, rtol=0, equal_nan=True),
            "Blade cross sections disagree with the production mesh",
        )
    touched = np.array(
        [
            proximity(p.astype(float), q, 1.2)
            for p, q in zip(arrays["points_mm"], polygons)
        ]
    )
    torn = arrays["maximum_separated"] >= 0.25
    stretch = arrays["max_stretch"]
    near = (
        np.abs(
            arrays["points_mm"][:, :, 0].astype(float)
            - arrays["blade_centre_mm"][:, None]
        )
        < 15
    )
    measure = near & ~torn & arrays["valid"]
    rows = []
    for i, f in enumerate(arrays["frame"]):
        if f < panel["from"]:
            continue
        value = (
            np.percentile(stretch[i, measure[i]], 99.5) if measure[i].any() else None
        )
        actual = [
            f"{touched[i].sum()} grains",
            "–" if value is None else f"{value:.4f} ×",
            f"{torn[i].sum():,} torn",
        ]
        expected = [text[-1][f] for text in panel["texts"]]
        require(
            panel["index"][f] == i and actual == expected,
            f"F{f} section mismatch {actual} vs {expected}",
        )
        rows.append(
            {
                "frame": int(f),
                "proximity": int(touched[i].sum()),
                "torn": int(torn[i].sum()),
                "stretch_p995": float(value) if value is not None else None,
            }
        )
    require(len(rows) == 109, "Missing inset rows")
    arrays.update(proximity=touched, torn=torn, stretch_selection=measure)
    J = arrays["jacobian"]
    negative = J < 0
    return {
        "solver_steps": 0,
        "frames": len(polygons),
        "blade_sections": int(full.sum()),
        "particles": J.shape[1],
        "particle_samples": J.size,
        "readouts": len(rows),
        "invalid": int((~arrays["valid"]).sum()),
        "negative_jacobian": int(negative.sum()),
        "negative_before_torn": int((negative & ~torn).sum()),
        "negative_in_stretch_selection": int((negative & measure).sum()),
        "negative_frames": arrays["frame"][negative.any(axis=1)].tolist(),
        "negative_particles": int(negative.any(axis=0).sum()),
        "min_jacobian": float(np.nanmin(J)),
        "max_jacobian": float(np.nanmax(J)),
        "rows": rows,
    }


def recover(records):
    root = records / "world/bread"
    arrays = reconstruct(root)
    return check(root, arrays), arrays
