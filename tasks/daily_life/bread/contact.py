"""Compare the knife surface to bread material points at saved and edited times."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import brentq

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from Rendering.harness.film.sampling import Samples, evaluate_poses, pose_curves
from tasks.daily_life.bread.knife import digest
from tasks.daily_life.bread.playback import blade_faces
from tasks.runtime import external


class Blade:
    """Intersect a ray normal to the broad faces with the two triangulated sides."""

    def __init__(self, sections):
        if sections.shape != (26, 5, 3) or not np.isfinite(sections).all():
            raise ValueError("Expected 26 five-point blade sections")
        self.origin = sections[0, 0]
        h = sections[-1, 3] - sections[-1, 2]
        w = sections[-1, 1] - sections[-1, 2]
        h, w = h/np.linalg.norm(h), w/np.linalg.norm(w)
        self.basis = np.column_stack([np.cross(w, h), w, h])
        vertices = (sections-self.origin) @ self.basis
        if (not np.allclose(self.basis.T @ self.basis, np.eye(3), atol=1e-7)
                or np.max(np.abs(vertices[:, 0, 2])) > 1e-7
                or np.max(np.ptp(vertices[:, :, 0], axis=1)) > 1e-7
                or (np.diff(vertices[:, 0, 0]) <= 0).any()
                or (vertices[:, 1:3, 2] >= 0).any() or (vertices[:, 3:, 2] <= 0).any()):
            raise ValueError("Invalid edge or blade section order")
        self.low = vertices.min(axis=(0, 1))
        self.high = vertices.max(axis=(0, 1))
        self.triangles = []
        # Exclude the back edge at 2–3 and the two end caps. Their projected area is zero.
        for i, face in enumerate(blade_faces()[:250]):
            strip = (i % 10) // 2
            if strip == 2:
                continue
            v = vertices.reshape(-1, 3)[face]
            p, a, b = v
            transform = np.linalg.inv(np.array([a[:2]-p[:2], b[:2]-p[:2]]))
            self.triangles.append((strip >= 3, v.min(axis=0), v.max(axis=0), p,
                                   transform, v[1:, 2]-p[2]))

    def probe(self, points, pose):
        if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
            raise ValueError("Expected finite material point positions")
        if pose.shape != (4, 4) or not np.isfinite(pose).all():
            raise ValueError("Invalid blade transform")
        # Restrict the side-change diagnostic to a 5 mm window on each side.
        rot = pose[:3, :3] @ self.basis
        center = pose[:3, :3] @ self.origin + pose[:3, 3]
        h = points @ rot[:, 2] - center @ rot[:, 2]
        near = np.flatnonzero(np.abs(h) < .005)
        xy = (points[near] - center) @ rot[:, :2]
        candidate = np.all((xy >= self.low[:2]) & (xy <= self.high[:2]), axis=1)
        xy, ids = xy[candidate], near[candidate]
        lower, upper = np.full(len(xy), np.inf), np.full(len(xy), -np.inf)
        u, v = xy.T
        for top, lo, hi, start, matrix, dz in self.triangles:
            pick = np.flatnonzero((u >= lo[0]) & (u <= hi[0]) & (v >= lo[1]) & (v <= hi[1]))
            if not len(pick):
                continue
            weights = (xy[pick]-start[:2]) @ matrix
            within = (weights >= -1e-10).all(axis=1) & (weights.sum(axis=1) <= 1+1e-10)
            match = pick[within]
            heights = start[2] + weights[within] @ dz
            if top:
                upper[match] = np.maximum(upper[match], heights)
            else:
                lower[match] = np.minimum(lower[match], heights)
        visible = lower <= upper
        distance = np.minimum(upper - h[ids], h[ids] - lower)
        depth = np.zeros(len(points))
        depth[ids] = np.maximum(distance, 0.)
        side = np.zeros(len(points), dtype=np.int8)
        side[ids[visible]] = np.sign(h[ids[visible]]).astype(np.int8)
        return depth, side


def examine(blade, loose, times, transforms, positions):
    """Track the same material IDs and distinguish a sign change from traversing both faces."""
    rows = []
    before = None
    ever = np.zeros(len(loose), bool)
    for t, pose in zip(times, transforms, strict=True):
        depth, side = blade.probe(positions(t), pose)
        if depth.shape != loose.shape:
            raise ValueError("Particle IDs changed")
        hit = depth > 0
        ever |= hit
        changed = np.zeros(len(loose), bool)
        through = changed.copy()
        if before is not None:
            previous, was_inside = before
            changed = previous*side < 0
            through = changed & ~was_inside & ~hit
        index = int(depth.argmax())
        rows.append(dict(time_s=float(t), overlap=int(hit.sum()), loose_overlap=int((hit & loose).sum()),
                         peak_mm=float(depth[index]*1000), particle=index if hit[index] else None,
                         side_changes=np.flatnonzero(changed).tolist(),
                         opposite_outside=np.flatnonzero(through).tolist()))
        before = side, hit
    return dict(samples=len(rows), particles_ever_inside=int(ever.sum()), samples_with_overlap=sum(
        r["overlap"] > 0 for r in rows), max_inside=max(r["overlap"] for r in rows),
        peak=max(rows, key=lambda r: r["peak_mm"]), side_changes=sum(len(r["side_changes"]) for r in rows),
        opposite_outside=sum(len(r["opposite_outside"]) for r in rows), rows=rows)


def inspect_crossings(data, blade, particles, transforms, loose):
    """Find a mid-plane crossing for each pair of exterior endpoints on opposite sides."""
    events = []
    for prev, row in zip(data["rows"], data["rows"][1:]):
        for index in row["opposite_outside"]:
            curve = Samples(particles.t, particles.y[:, index])

            def distance(u):
                pose = evaluate_poses(transforms, [u])[0]
                local = (curve.at(u) - pose[:3, 3]) @ pose[:3, :3]
                return (local - blade.origin) @ blade.basis[:, 2]

            left, right = prev["time_s"], row["time_s"]
            t = brentq(distance, left, right)
            depth, _ = blade.probe(curve.at(t)[None], evaluate_poses(transforms, [t])[0])
            events.append(dict(particle=index, loose=bool(loose[index]), interval_s=[left, right],
                               crossing_time_s=t, midplane_depth_mm=float(depth[0]*1000)))
    data["interpolated_crossings"] = events


def check(archive):
    spec = json.loads((HERE/"knife.json").read_text())
    with np.load(archive, allow_pickle=False) as d:
        blade = Blade(d["blade_sections_m"])
        t = d["time_s"]
        pts = d["particles"]
        shot_t, first, inverse = np.unique(d["source_time_s"], return_index=True, return_inverse=True)
        shot = d["shot_blade"][first]
        if (t.shape != (157,) or pts.shape != (157, 72915, 3) or shot_t.shape != (254,)
                or digest(t) != spec["time_s_sha256"] or digest(pts) != spec["particles_sha256"]
                or not np.array_equal(d["blade_sections_m"], np.reshape(spec["blade_sections_m"], (26, 5, 3)))
                or not np.allclose(d["shot_blade"], shot[inverse], rtol=0, atol=1e-10)):
            raise ValueError("Unexpected recording or edit clock")
        path = Samples(t, pts)
        poses = pose_curves(t, d["blade_relative_to_start"])
        if not np.allclose(evaluate_poses(poses, shot_t), shot, atol=1e-10, rtol=0):
            raise ValueError("Edit transforms disagree with the source motion")
        loose = np.zeros(pts.shape[1], bool)
        loose[spec["loose"]] = True
        original = examine(blade, loose, t, d["blade_relative_to_start"], lambda u: pts[t.searchsorted(u)])
        cut = examine(blade, loose, shot_t, shot, path.at)
        frames = d["shot_frame"]
        for i, row in enumerate(cut["rows"]):
            row["frames"] = frames[inverse == i].tolist()
        for data in (original, cut):
            inspect_crossings(data, blade, path, poses, loose)
    return dict(solver_steps=0, normal_window_mm=5, saved=original, edit=cut)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trajectory", type=Path, help="Completed knife.npz")
    p.add_argument("--out", type=external, required=True)
    p.add_argument("--strict", action="store_true", help="Reject any sampled centre inside the blade")
    a = p.parse_args()
    if a.out.exists():
        p.error("Choose a new output path")
    result = check(a.trajectory)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with a.out.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    for key in ("saved", "edit"):
        print(key, {k: v for k, v in result[key].items() if k not in {"rows", "interpolated_crossings"}})
    if a.strict and any(result[k]["max_inside"] for k in ("saved", "edit")):
        sys.exit(1)
