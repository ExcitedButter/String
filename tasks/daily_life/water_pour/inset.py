"""Reconstruct the W2 beaker cross section and vorticity from particle clocks."""

import hashlib
import json
from pathlib import Path

import numpy as np

from String_World.harness.measurements.cup import Cup
from String_World.harness.measurements.vorticity import section_curl
from tasks.daily_life.cell_culture.pour.containment import frames, instants
from tasks.daily_life.water_pour.measure import TICKS, Beaker, require
from tasks.daily_life.water_pour.trajectory import FIRST_FILM_FRAME, read_states, sample_data

HERE = Path(__file__).resolve().parent


def display_geometry(raw, beaker):
    """Measure the 16 visible wall meshes on the nominal frame clock."""
    desc = json.loads((raw / "scene.json").read_text())
    parts = {p["id"]: i for i, p in enumerate(desc["parts"])}
    walls = [
        p for p in desc["beaker_native_parts"] if p["name"].startswith("beaker_wall")
    ]
    require(len(walls) == 16, "Missing pieces of glass")
    with np.load(raw / "scene.npz", allow_pickle=False) as data:
        poses = data["poses"]
        pieces = [(poses[:, parts[p["id"]]], data[f"verts_{p['mesh']}"]) for p in walls]
    result = {}
    for k in sorted({round(t / 4) for t in TICKS}):
        body = beaker.body[k]
        radii = []
        for track, mesh in pieces:
            table = mesh @ track[k, :3, :3].T + track[k, :3, 3]
            local = (table - body[:3, 3]) @ body[:3, :3]
            r = np.hypot(local[:, 0], local[:, 1])
            radii.append([r.min(), r.max(), local[:, 2].max()])
        inner, outer, top = np.asarray(radii).T
        # Round the mesh transform as stored. Add the thickness in double precision.
        floor = (
            float(((beaker.bottom[k] - body[:3, 3]) @ body[:3, :3])[2])
            + beaker.thickness
        )
        result[k] = float(inner.min()), float(np.median(outer)), float(top.min()), floor
    return result


def sample(rng, mask, data, limit, *, shuffle_short=False):
    take = np.flatnonzero(mask)
    if shuffle_short or len(take) > limit:
        take = rng.choice(take, min(len(take), limit), replace=False)
    values = np.full((limit, data.shape[1]), np.nan, dtype="<f4")
    values[: len(take)] = data[take]
    return values


def glass(points, limits, thickness, rng):
    # The closest markers use the whole beaker. The slice only controls
    # the set of example points. Compare against solver walls separately.
    inner, outer, top, floor = limits
    x, y, z = points.T
    r = np.hypot(x, y)
    candidates = np.flatnonzero((r < inner + 0.002) & (z > floor - 0.01) & (z < top))
    require(len(candidates) > 0, "No water to compare with the beaker")
    b = candidates[np.argmin(z[candidates])]
    s = candidates[np.argmax(r[candidates])]
    cut = (
        (np.abs(y) < 0.0025)
        & (np.abs(x) < outer + 0.004)
        & (z > floor - 0.005)
        & (z < floor + 0.075)
    )
    xz = np.column_stack([x, z - floor]) * 1000
    marker = np.array([np.copysign(r[s], x[s]), z[s] - floor]) * 1000
    return {
        "glass_points_mm": sample(rng, cut, np.round(xz, 2), 1600),
        "glass_mm": np.array([inner, outer, top - floor, 2 * thickness]) * 1000,
        "base_point_mm": xz[b],
        "wall_point_mm": marker,
        "base_mm": xz[b, 1],
        "wall_mm": (inner - r[s]) * 1000,
        "base_id": b,
        "wall_id": s,
    }


def swirl(points, velocity, floor, rng):
    x, y, z = points.T
    xy = np.column_stack([x, z - floor]) * 1000
    keep = (np.abs(y) < 0.0025) & np.all(
        (xy > [-36.0, -2.0]) & (xy < [36.0, 62.0]), axis=1
    )
    cells = np.floor((xy[keep] + [36.0, 2.0]) / 2).astype(int)
    uxz = velocity[:, [0, 2]]
    count, u, w = section_curl(
        cells, uxz[keep], (36, 32), 0.002, min_count=20, sigma_cells=0.7
    )
    require(count.max() < 32768, "Cell count exceeds int16")
    examples = sample(rng, keep, np.column_stack([xy, uxz]), 2500, shuffle_short=True)
    return {
        "count": count.astype("<i2"),
        "field_m_s": u.astype("<f4"),
        "curl_s": w.astype("<f4"),
        "points_mm": examples[:, :2],
        "velocity_m_s": examples[:, 2:],
    }


def field_digest(arrays):
    """Hash little-endian counts and samples with a single NaN representation."""
    h = hashlib.sha256()
    for key in (
        "glass_points_mm",
        "count",
        "points_mm",
        "velocity_m_s",
        "field_m_s",
        "curl_s",
    ):
        x = np.array(arrays[key], order="C", copy=True)
        if x.dtype.kind == "f":
            x[np.isnan(x)] = np.nan
        h.update(x.tobytes())
    return h.hexdigest()


def marker_history(markers, ticks, local, cup):
    """Relate display extrema to collision history on the recorded solver clock."""
    for tick, sample in zip(ticks, local, strict=True):
        cup.observe(tick, sample)
    results = []
    for j, (particle, labels) in enumerate(markers.items()):
        rows = []
        for tick, label, distance in labels:
            x, y, z = local[ticks.index(tick), j]
            rows.append(dict(quarter_tick=tick, marker=label, display_mm=distance,
                             radius_mm=float(np.hypot(x, y) * 1000), height_mm=float(z * 1000),
                             below_outer_base=bool(z < -cup.thickness)))
        results.append(dict(particle=particle, states=cup.samples,
                            ever_inside=bool(cup.seen[j]), touched_material=bool(cup.wall[j]),
                            exited_below_rim=bool(cup.below[j]), negative_readouts=rows))
    return results


def negative_markers(arrays, raw, points, shift):
    # The label search extends 10 mm below the display floor. A speck
    # outside the vessel can win both extrema without ever entering it.
    markers = {}
    for i in range(2, 125):
        for label in ("base", "wall"):
            distance = float(arrays[label + "_mm"][i])
            if distance < 0:
                particle = int(arrays[label + "_id"][i])
                markers.setdefault(particle, []).append(
                    (int(arrays["quarter_tick"][i]), label, distance)
                )
    if not markers:
        return []
    with np.load(raw / "scene.npz", allow_pickle=False) as scene:
        times = scene["time_s"].astype(float)
        body = scene["body_poses"].astype(float)
    cups, centres, rotations = frames(
        raw, times, body, instants(times, TICKS),
        lambda n, r, h, t: Cup(len(markers), r, h, t),
    )
    xyz = points[:, list(markers)].astype(float) - shift
    local = (xyz - centres["beaker"][:, None]) @ rotations["beaker"]
    return marker_history(markers, TICKS, local, cups["beaker"])


def measure(records, run):
    raw = records / "仿真记录/pipette_pour2"
    beaker = Beaker(raw / "scene.npz", raw / "scene.json")
    meta, ids, subset = sample_data()
    points = read_states(run or raw, run is None, beaker, meta, ids, subset)
    limits = display_geometry(raw, beaker)
    rng_glass, rng_flow = np.random.default_rng(10), np.random.default_rng(11)
    rows = []
    for f in range(520, 649):
        i = f - FIRST_FILM_FRAME
        k = round(TICKS[i] / 4)
        dt = (TICKS[i + 1] - TICKS[i - 1]) / 120
        require(dt == 1 / 60, "Missing quarter-frame neighbour")
        body = beaker.body[k]
        xyz = points[i].astype(float)
        if run is None:
            xyz -= beaker.shift
        # Use the original velocity convention. Rotate the world velocity
        # into the beaker axes without subtracting container velocity.
        local = (xyz - body[:3, 3]) @ body[:3, :3]
        velocity = ((points[i + 1].astype(float) - points[i - 1]) / dt) @ body[:3, :3]
        rows.append(
            dict(
                source_frame=f,
                quarter_tick=TICKS[i],
                **glass(local, limits[k], beaker.thickness, rng_glass),
                **swirl(local, velocity, limits[k][-1], rng_flow),
            )
        )
    arrays = {k: np.stack([row[k] for row in rows]) for k in rows[0]}
    shift = beaker.shift if run is None else 0.0
    return arrays, negative_markers(arrays, raw, points, shift)


def report(arrays, archived):
    w = arrays["curl_s"]
    wet = arrays["count"] >= 20
    visible = slice(2, 125)
    peak = np.max(np.where(np.isfinite(w), abs(w), 0.0), axis=(1, 2))
    checks = []
    for i in range(2, 125):
        checks.append(
            {
                "frame": i + 210,
                "base_mm": float(arrays["base_mm"][i]),
                "wall_mm": float(arrays["wall_mm"][i]),
                "selected": int(arrays["count"][i].sum()),
                "cells": int(wet[i].sum()),
                "stencil_cells": int(np.isfinite(w[i]).sum()),
                "peak_per_s": float(peak[i]),
            }
        )
    sha = field_digest(arrays)
    original = json.loads((HERE / "observations.json").read_text())["section_sha256"]
    return {
        "source": "recorded" if archived else "resimulated",
        "solver_steps": 0,
        "states": len(w),
        "field_sha256": sha,
        "matches_archive": sha == original,
        "readouts": len(checks),
        "rows": checks,
        "min_wall_mm": min(r["wall_mm"] for r in checks),
        "min_base_mm": min(r["base_mm"] for r in checks),
        "max_curl_per_s": max(r["peak_per_s"] for r in checks),
        "valid_stencils": int(np.isfinite(w[visible]).sum()),
        "dry_centre": int((np.isfinite(w[visible]) & ~wet[visible]).sum()),
    }


def compare_curl(reference, other):
    """Compare on the common stencil while retaining both coverage counts."""
    if any(
        not np.array_equal(other[k], reference[k])
        for k in ("source_frame", "quarter_tick")
    ):
        raise ValueError("The beaker sections use different source clocks")
    a, b = (np.asarray(source["curl_s"], dtype=float) for source in (reference, other))
    if (
        a.shape != b.shape
        or a.shape != (129, 36, 32)
        or np.isinf(a).any()
        or np.isinf(b).any()
    ):
        raise ValueError("Unexpected curl field")
    # The section includes two lead-in and four trailing source frames.
    a, b = a[2:125], b[2:125]
    valid_a, valid_b = np.isfinite(a), np.isfinite(b)
    common = valid_a & valid_b
    require(common.any(), "No joint curl samples")
    error = a[common] - b[common]
    return {
        "frames": len(a),
        "reference_samples": int(valid_a.sum()),
        "other_samples": int(valid_b.sum()),
        "common": int(common.sum()),
        "union": int((valid_a | valid_b).sum()),
        "rms_per_s": float(np.sqrt(np.mean(error**2))),
        "max_error_per_s": float(np.abs(error).max()),
        "other_peak_per_s": float(np.nanmax(abs(b))),
        "other_peak_268_per_s": float(np.nanmax(abs(b[56])))
        if valid_b[56].any()
        else None,
    }


def recover(records, *, run=None, compare=()):
    arrays, markers = measure(records, run)
    result = report(arrays, run is None)
    result["negative_markers"] = markers
    if compare:
        result["comparisons"] = []
        for path in compare:
            with np.load(path, allow_pickle=False) as other:
                comparison = compare_curl(arrays, other)
            with path.open("rb") as stream:
                comparison.update(
                    sha256=hashlib.file_digest(stream, "sha256").hexdigest()
                )
            result["comparisons"].append(comparison)
    return result, arrays
