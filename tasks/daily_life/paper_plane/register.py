"""Measure how far a rigid pose correction can align a solved sheet with the edit."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from Rendering.harness.film.camera import project
from Rendering.harness.film.registration import rigid_pose
from tasks.daily_life.paper_plane.flight import at_shot_time, saved_clock, simulation_reader


def rms(delta):
    return float(np.sqrt(np.mean(np.sum(delta**2, axis=-1))))


def measure(vertices, rotation, translation, camera, physical):
    """Measure raw and registered discrepancies against the same fixed cameras."""
    fits, shifts, rows, visible = [], [], [], []
    for i, source in enumerate(physical):
        target = vertices @ rotation[i].T + translation[i]
        fit, shift = rigid_pose(source, target)
        aligned = source @ fit.T + shift
        ref = project(camera[i], target)
        x, y = ref.T
        visible.append(np.any((x > 31) & (x < 1248) & (y > 31) & (y < 688)))
        before = project(camera[i], source) - ref
        after = project(camera[i], aligned) - ref
        fits.append(fit)
        shifts.append(shift)
        rows.append([rms(source-target)*1000, rms(aligned-target)*1000,
                     rms(before), rms(after), float(np.linalg.norm(after, axis=1).max())])
    return np.asarray(fits), np.asarray(shifts), np.asarray(rows), np.asarray(visible)


def load_samples(path, frame, times, triangles, n):
    """Read the unadjusted geometry. Never trust a stored pose as a measurement."""
    with np.load(path, allow_pickle=False) as old:
        if (not np.array_equal(old["frame"], frame) or not np.array_equal(old["time_s"], times)
                or not np.array_equal(old["triangles"], triangles)):
            raise ValueError("Solver samples differ in timing or topology")
        points = old["solver_m"]
    if points.shape != (len(frame), n, 3) or not np.isfinite(points).all():
        raise ValueError("Invalid solver positions")
    return points


def compare(track, output, run=None, sampled=None):
    with np.load(track, allow_pickle=False) as data:
        frame, times = data["frame"], data["time_s"]
        vertices, triangles = data["vertices_m"], data["triangles"]
        camera, rotation, translation = data["camera_projection"], data["rotation"], data["translation_m"]
    if (not np.array_equal(frame, np.arange(393)) or
            not np.array_equal(times, np.where(frame < 234, frame/120, 1.06 + (frame-234)/360)) or
            vertices.shape != (2963, 3) or triangles.shape != (5718, 3)):
        raise ValueError("Expected the original sheet topology and 393-frame clock")
    if run is not None:
        dt, steps = saved_clock(run)
        if times.max() > steps * dt:
            raise ValueError("Incomplete sheet motion for the edit")
        sample = simulation_reader(run, vertices @ rotation[0].T + translation[0], triangles)
        physical = np.stack([at_shot_time(sample, t, dt) for t in times])
    else:
        physical = load_samples(sampled, frame, times, triangles, len(vertices))
    if physical.shape != (len(frame), len(vertices), 3):
        raise ValueError("Missing solver positions")
    fits, shifts, rows, visible = measure(vertices, rotation, translation, camera, physical)
    names = ["raw_mm", "registered_mm", "raw_px", "registered_px", "largest_vertex_px"]
    released = (frame < 234) & (times > 1.05)
    groups = {}
    for label, mask in (("held", (frame < 234) & ~released), ("released", released & visible),
                        ("outside_probe_area", released & ~visible), ("close", frame >= 234)):
        values = rows[mask]
        groups[label] = {"frames": len(values),
                         **{k: float(np.sqrt(np.mean(v*v))) for k, v in zip(names[:4], values.T[:4])},
                         "largest_vertex_px": float(values[:, 4].max())}
    summary = dict(purpose="Postprocessing only. Pose comes from the edit. No feedback to AERO.",
                   groups=groups, frame_315=dict(zip(names, rows[315].tolist())),
                   columns=names, samples=rows.tolist(),
                   solver_sha256=hashlib.sha256(np.ascontiguousarray(physical).tobytes()).hexdigest())
    output.mkdir(parents=True, exist_ok=False)
    # Keep both the raw geometry and a separate proper rotation and translation.
    np.savez(output/"registration.npz", frame=frame, time_s=times, solver_m=physical,
             triangles=triangles, rotation=fits, translation_m=shifts)
    (output/"registration.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")
    return groups


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("track", type=Path, help="The recovered flight.npz")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--run", type=Path, help="Native AERO run directory or exported sheet.npz")
    source.add_argument("--sampled", type=Path, help="Previously exported registration.npz")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.out.resolve().is_relative_to(ROOT):
        parser.error("Use a new directory outside the checkout")
    for name, stats in compare(args.track, args.out, args.run, args.sampled).items():
        print(name, stats["frames"], round(stats["raw_px"], 3), "->", round(stats["registered_px"], 3), "px")
