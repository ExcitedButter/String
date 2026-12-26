"""Check the W2 blade against both hands and the z=0 worktop on two pose clocks."""
import argparse
import hashlib
from importlib.metadata import version
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from Rendering.harness.film.sampling import evaluate_poses, pose_curves
from String_World.harness.measurements.rigid_clearance import (
    bounds, bvh, clearance_grid, motion_limits, paired_gap,
)
from tasks.daily_life.bread.knife import clocks, require
from tasks.daily_life.bread.playback import blade_faces
from tasks.runtime import external


def source(folder, spec):
    files = {row["path"]: row for row in json.loads((HERE / "replay/files.json").read_text())["files"]}
    for name in ("scene.json", "scene.npz"):
        with (folder / name).open("rb") as f:
            digest = hashlib.file_digest(f, "sha256").hexdigest()
        require(digest == files["native_sources/" + name]["sha256"], "Unexpected " + name)
    geoms = json.loads((folder / "scene.json").read_text())["geoms"]
    blade = next(i for i, g in enumerate(geoms) if g["name"] == "knife_blade")
    basis = np.asarray(spec["display_link_local_basis"]).reshape(72, 4, 4)
    vertices, faces, names = [], [], []
    with np.load(folder / "scene.npz", allow_pickle=False) as scene:
        t = scene["times"].astype(float)
        transforms = scene["transforms"].astype(float)
        for i, (geom, change) in enumerate(zip(geoms[:72], np.linalg.inv(basis), strict=True)):
            name = f"mesh_{geom['mesh']}"
            # Interpolate in the local frames of the shot, keeping the full native triangles.
            vertices.append(scene[name + "_verts"] @ change[:3, :3].T + change[:3, 3])
            faces.append(scene[name + "_faces"])
            names.append(f"{i}-{geom['name']}")
    vertices.append(np.asarray(spec["blade_sections_m"], float).reshape(130, 3))
    faces.append(blade_faces())
    names.append("blade")
    poses = transforms[:, [*range(72), blade]]
    poses[:, :72] = poses[:, :72] @ basis
    poses[:, -1] = poses[:, -1] @ np.linalg.inv(poses[0, -1])
    require(len(t) == 2691 and poses.shape == (len(t), 73, 4, 4), "Incomplete source")
    return t, poses, vertices, faces, names


def blade_z(poses, blade):
    return (poses[:, 2, :3] @ blade.T).min(axis=1) + poses[:, 2, 3]


def minimum_height(times, poses, blade, interval, tolerance=5e-7):
    """Bracket the minimum across the continuous edit interval, with lengths in metres."""
    curves = pose_curves(times, poses)
    radius = np.linalg.norm(blade, axis=1).max()
    start, stop = interval
    t = np.r_[start, times[(times > start) & (times < stop)], stop]
    while len(t) <= 131072:
        z = blade_z(evaluate_poses(curves, t), blade)
        motion = motion_limits(curves, t, radius)
        lower = np.maximum(z[:-1], z[1:]) - motion
        best = int(z.argmin())
        split = lower < z[best] - tolerance
        if not split.any():
            return dict(lower_mm=float(1000*lower.min()), measured_mm=float(1000*z[best]),
                        sample_time_s=float(t[best]), samples=len(t))
        t = np.sort(np.r_[t, ((t[:-1]+t[1:])/2)[split]])
    raise ValueError("Blade height bound did not converge")


def hand_gaps(poses, names, vertices, objects):
    r, p = poses[:, :, :3, :3], poses[:, :, :3, 3]*100
    boxes = [bounds(v*100, r[:, j], p[:, j]) for j, v in enumerate(vertices)]
    lo, hi = (np.stack(group, axis=1) for group in zip(*boxes))
    return {name: paired_gap(objects, names, np.arange(i, i+36), np.array([72]), r, p, lo, hi)
            for name, i in (("left", 0), ("right", 36))}


def on_track(t, poses, names, vertices, objects, requested):
    interval = (requested.min(), requested.max())
    curves = pose_curves(t, poses)
    cuts = evaluate_poses(curves, requested)
    heights = blade_z(cuts[:, -1], vertices[-1])*1000
    radii = [np.linalg.norm(v, axis=1).max() for v in vertices]
    # The two largest point travel limits cover any pair of links, including the knife.
    grid, uncertainty = clearance_grid(curves, radii, *interval, tolerance=.008)
    dense = hand_gaps(evaluate_poses(curves, grid), names, vertices, objects)
    for group in dense.values():
        nearest = group["closest"]
        nearest["source_time_s"] = float(grid[nearest["frame"]])
        group["lower_bound_mm"] = max(0., nearest["gap_mm"]-uncertainty*1000)
    result = dict(keys=len(t), cut_samples=len(cuts), cut_hand_gaps=hand_gaps(cuts, names, vertices, objects),
                  lowest_cut_mm=float(heights.min()), negative_cut_rows=np.flatnonzero(heights < 0).tolist(),
                  continuous_height=minimum_height(t, poses[:, -1], vertices[-1], interval),
                  grid_samples=len(grid), max_closure_mm=uncertainty*1000, grid_hand_gaps=dense)
    return result, cuts


def run(native, trajectory):
    spec = json.loads((HERE / "knife.json").read_text())
    t, poses, vertices, faces, names = source(native, spec)
    objects = [bvh(v*100, f) for v, f in zip(vertices, faces, strict=True)]
    frame, layer, query = clocks(spec)
    keys = np.asarray(spec["key_indices"])
    original, shot = on_track(t[keys], poses[keys], names, vertices, objects, query)
    with np.load(trajectory, allow_pickle=False) as track:
        for field, array in (("shot_frame", frame), ("layer", layer), ("source_time_s", query),
                             ("shot_blade", shot[:, -1]), ("shot_links", shot[:, :72])):
            require(np.allclose(track[field], array, atol=1e-11, rtol=0), f"Unexpected {field} in trajectory")
    review, dense = on_track(t, poses, names, vertices, objects, query)
    points = vertices[-1]
    delta = dense[:, -1] - shot[:, -1]
    change = np.linalg.norm(delta[:, :3, :3] @ points.T + delta[:, :3, 3:], axis=1)*1000
    raw = blade_z(poses[:, -1], points)*1000
    shown = (t >= query.min()) & (t <= query.max())
    report = dict(solver_steps=0, python_fcl=version("python-fcl"), shot=original, dense_review=review,
                  min_time_s=float(query.min()), max_time_s=float(query.max()),
                  recorded=dict(poses=len(t), minimum_mm=float(raw.min()), below_zero=int((raw < 0).sum()),
                                lowest_time_s=float(t[raw.argmin()]), in_edit=int(shown.sum()),
                                minimum_in_edit_mm=float(raw[shown].min()),
                                hand_gaps=hand_gaps(poses, names, vertices, objects)),
                  vertex_rms_change_mm=float(np.sqrt(np.mean(change**2))),
                  vertex_max_change_mm=float(change.max()),
                  below_table=[dict(frame=int(frame[i]), layer=int(layer[i]), source_time_s=float(query[i]))
                               for i in original["negative_cut_rows"]])
    arrays = dict(shot_frame=frame, layer=layer, source_time_s=query, blade_sections_m=points,
                  shot_height_mm=blade_z(shot[:, -1], points)*1000,
                  dense_height_mm=blade_z(dense[:, -1], points)*1000,
                  dense_links=dense[:, :-1], dense_blade=dense[:, -1])
    return report, arrays


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trajectory", type=Path, help="Completed knife.npz")
    p.add_argument("--native", type=Path, required=True, help="Bread native_sources directory")
    p.add_argument("--out", type=external, required=True)
    p.add_argument("--strict", action="store_true", help="Require positive continuous lower bounds on the shot")
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=False)
    report, arrays = run(a.native, a.trajectory)
    np.savez(a.out / "poses.npz", **arrays)
    (a.out / "clearance.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    for key in ("shot", "dense_review"):
        print(key, report[key]["continuous_height"], flush=True)
    shot = report["shot"]
    if a.strict and (shot["continuous_height"]["lower_mm"] <= 0 or
                     any(g["lower_bound_mm"] <= 0 for g in shot["grid_hand_gaps"].values())):
        raise SystemExit("Positive blade clearance could not be established for the original shot")


if __name__ == "__main__":
    main()
