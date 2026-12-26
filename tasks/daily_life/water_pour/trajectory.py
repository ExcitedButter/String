"""Compare W2 water motion and speed on the two original edit clocks. No rendering."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation, RotationSpline

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from Rendering.harness.film.camera import matrices
from tasks.daily_life.cell_culture.pour.containment import compare, instants
from tasks.daily_life.water_pour.measure import Beaker, COUNT, PARTICLE_ML, TICKS, observations, require

FIELD_START = 520
FIRST_FILM_FRAME = 381


def clock():
    # The wide shot holds its final pose for 12 frames as the field begins.
    frames = np.r_[np.arange(222), np.arange(210, 335)]
    layers = np.r_[np.zeros(222, dtype=int), np.ones(125, dtype=int)]
    source = np.r_[430 + np.minimum(np.arange(222), 209), 520 + np.arange(125)] - FIRST_FILM_FRAME
    require(np.array_equal(np.unique(frames), np.arange(335)) and np.all(source < len(TICKS)),
            "Missing water shot frames")
    return frames, layers, source


def fitted_camera(source):
    """The same source frame has the same estimated view on both edit layers."""
    spec = json.loads((HERE / "camera.json").read_text())
    clip = json.loads((HERE / "shot.json").read_text())
    data = np.asarray(spec["samples"], float)
    require(spec["clip_sha256"] == clip["sha256"] and spec["space"] == "table"
            and spec["nominal_sensor_mm"] == 36 and spec["size"] == [1280, 720] and spec["fps"] == 30
            and data.shape == (215, 8) and np.array_equal(data[:, 0], np.arange(430, 645))
            and np.isfinite(data).all() and (data[:, 7] > 0).all()
            and np.allclose(np.linalg.norm(data[:, 4:7], axis=1), 1, rtol=0, atol=1e-9),
            "Invalid estimated W2 liquid camera")
    frame = np.asarray(source) + FIRST_FILM_FRAME
    require(np.array_equal(np.unique(frame), data[:, 0]), "Water camera and layer clocks disagree")
    pose = data[frame - 430]
    eye, forward, lens = pose[:, 1:4], pose[:, 4:7], pose[:, 7]
    cameras = dict(eye=eye, target=eye + forward, lens=lens, shift=np.zeros((len(frame), 2)))
    return dict(camera_source_frame=frame, camera_eye_m=eye, camera_forward=forward, camera_lens_mm=lens,
                camera_projection=matrices(cameras))


def body_tracks(scene):
    """Evaluate the native spline at the matching integration samples."""
    with np.load(scene / "scene.npz", allow_pickle=False) as source:
        time, bodies = source["time_s"].astype(float), source["body_poses"].astype(float)
    names = json.loads((scene / "scene.json").read_text())["bodies"]
    at = instants(time, TICKS)
    poses = np.zeros((len(at), len(names), 4, 4))
    poses[:, :, 3, 3] = 1
    poses[:, :, :3, 3] = CubicSpline(time, bodies[:, :, :3, 3])(at)
    for i in range(len(names)):
        r = RotationSpline(time, Rotation.from_matrix(bodies[:, i, :3, :3]))
        poses[:, i, :3, :3] = r(at).as_matrix()
    require(np.isfinite(poses).all(), "Incomplete recorded body tracks")
    return at, names, poses


def speeds(points):
    lo = np.maximum(np.arange(len(TICKS)) - 1, 0)
    hi = np.minimum(np.arange(len(TICKS)) + 1, len(TICKS)-1)
    result = np.empty(points.shape[:2], dtype="<f4")
    for i, (a, b) in enumerate(zip(lo, hi)):
        result[i] = np.linalg.norm(points[b].astype(float) - points[a], axis=1) * (120 / (TICKS[b] - TICKS[a]))
    return result


def readouts(rows):
    """Reapply the edition-12 five-sample window and original rounding."""
    field = []
    for frame in range(212, 335):
        i = frame - 210
        az = [row[3] for row in rows[i-2:i+3] if row[2] >= 800 and row[3] is not None]
        rate = [(rows[j+1][6] - rows[j-1][6]) / (2 / 120.) for j in range(i-2, i+3) if 0 < j < len(rows)-1]
        row = rows[i]
        field.append([frame, row[1], abs(float(np.mean(az))) if len(az) >= 2 else None,
                      row[5] if row[4] >= 20 and row[10] else None, float(np.mean(rate))])
    return field


def assert_panel(rows):
    panel = json.loads((HERE / "shot.json").read_text())["panel_frames"]
    for (i, count, g, u, q), expected in zip(readouts(rows), panel, strict=True):
        actual = [i, f"0 of {count:,}", f"{g:.2f} m/s²" if g is not None else "–",
                  f"{u:.3f} m/s" if u is not None else "–", f"{q:.1f} ml/s"]
        require(actual == expected, f"Water panel changed at {i}. {actual} vs {expected}")


def sample_data():
    meta = json.loads((HERE / "flow.json").read_text())
    trace = np.asarray(meta["traces"])
    ids = np.asarray(meta["point_ids"])
    require(trace.shape == (386, 193) and np.array_equal(trace[:, 0], TICKS)
            and len(ids) == 64 and np.all(np.diff(ids) > 0) and ids[0] == 0 and ids[-1] == COUNT-1,
            "Invalid water sample clock or particle selection")
    rows = meta["field"]
    require([r[0] for r in rows] == list(range(520, 649)), "Invalid flow timeline")
    require([r[1] for r in rows] == [v[1] for v in observations()[139:268]], "Mismatched water measurements")
    assert_panel(rows)
    selected = trace[:, 1:].astype("<f4").reshape(len(TICKS), 64, 3)
    require(hashlib.sha256(selected.tobytes()).hexdigest() == meta["sample_sha256"], "Water traces changed")
    return meta, ids, selected


def read_states(root, recorded, beaker, meta, ids, selected):
    points = np.empty((len(TICKS), COUNT, 3), dtype="<f4")
    hasher = hashlib.sha256()
    for i, tick in enumerate(TICKS):
        k, q = divmod(tick, 4)
        if recorded:
            path = root / "frames" / (f"x_{k}_{q}.npy" if q else f"x_{k}.npy")
        else:
            path = root / (f"subframes/{k:04d}_{q}.npy" if q else f"particles/{k:04d}.npy")
        sample = np.load(path, allow_pickle=False)
        require(sample.shape == (COUNT, 3) and np.isfinite(sample).all(), f"Invalid state at {tick}")
        if recorded:
            hasher.update(sample.tobytes())
            require(np.array_equal(sample[ids], selected[i]), "Selected particles differ from source")
        points[i] = sample
    if recorded:
        require(hasher.hexdigest() == meta["world_positions_sha256"], "Recorded water trajectory changed")
    else:
        require(json.loads((root / "samples.json").read_text()) == beaker.clock(), "Incorrect sample clock")
    return points


def measurements(points, speed, beaker, recorded):
    # Use the same nominal 120 Hz sampling as the published readout. The raw
    # integrator deadline and subframe quantization are tracked separately.
    rows = []
    shift = beaker.shift if recorded else np.zeros(3)
    for f in range(FIELD_START, 649):
        i = f - FIRST_FILM_FRAME
        x = points[i-2:i+3].astype(float) - shift
        k = round(TICKS[i] / 4)
        transform = beaker.body[k]
        center, rot = transform[:3, 3], transform[:3, :3]
        base = float(((beaker.bottom[k] - center) @ rot)[2] + beaker.thickness)
        local = (x - center) @ rot
        r, z = np.hypot(local[:, :, 0], local[:, :, 1]), local[:, :, 2] - base
        stay = ((r < .033) & (z > .035) & (z < .088)).all(axis=0)
        falling = int(stay.sum())
        accel = None
        if falling > 100:
            t = np.arange(-2, 3) / 120
            fit = np.linalg.lstsq(np.stack((np.ones(5), t, t*t), axis=1), x[:, stay, 2], rcond=None)[0]
            accel = float(np.median(2 * fit[2]))
        count = int(((r[2] < beaker.radius) & (z[2] > 0) & (z[2] < beaker.rim-base)).sum())
        # The display used the nominal 33.5 mm radius. Its station is 55–75 mm
        # above the beaker origin. Keep that convention separate from the wall test.
        j, q = divmod(TICKS[i], 4)
        pose = beaker.body[j] * (1-q/4) + beaker.body[j+1] * (q/4)
        rel = (x[2] - pose[:3, 3]) @ pose[:3, :3]
        rr = np.hypot(rel[:, 0], rel[:, 1])
        volume = ((rr < .0335) & (rel[:, 2] > .0035) & (rel[:, 2] < .095)).sum() * PARTICLE_ML
        station = (rr < .033) & (rel[:, 2] > .055) & (rel[:, 2] < .075)
        n = int(station.sum())
        u = float(speed[i, station].astype(float).mean()) if n >= 20 else 0.
        upper = int((rel[station, 2] > .065).sum())
        axis = n >= 20 and min(upper, n - upper) >= 5
        # Preserve the full-precision finite difference for the percentile calculation.
        v = np.linalg.norm(x[3] - x[1], axis=1) * 60
        rows.append([f, count, falling, accel, n, round(u, 4), round(float(volume), 3),
                     *[round(float(p), 4) for p in np.percentile(v, [50, 99, 99.9])], int(axis)])
    return rows


def comparison(rows, expected, recorded):
    metrics = {}
    a, b = readouts(rows), readouts(expected)
    for j, name in enumerate(("occupancy_particles", "fall_m_s2", "stream_speed_m_s", "flow_ml_s"), 1):
        pairs = [(p[j], q[j]) for p, q in zip(a, b) if p[j] is not None and q[j] is not None]
        require(pairs, f"No comparable samples of {name}")
        error = np.array([x-y for x, y in pairs])
        metrics[name] = dict(samples=len(pairs), mean_absolute=float(np.abs(error).mean()),
                             rms=float(np.sqrt(np.mean(error**2))), peak=float(np.abs(error).max()))
    if recorded:
        actual, target = np.asarray(rows, dtype=float), np.asarray(expected, dtype=float)
        if not np.allclose(actual, target, equal_nan=True, rtol=0, atol=1e-7):
            i, j = np.argwhere(~np.isclose(actual, target, equal_nan=True, rtol=0, atol=1e-7))[0]
            raise ValueError(f"Reference flow mismatch at {i}, column {j}. {actual[i,j]} vs {target[i,j]}")
        assert_panel(rows)
    return dict(errors=metrics, frame_268=a[56], reference_frame_268=b[56], measurements=rows)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--source", type=Path, required=True)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--run", type=Path, help="Compare a fresh solution with the original fields")
    mode.add_argument("--records-root", type=Path, help="Use all original particles")
    p.add_argument("--prepare", action="store_true")
    args = p.parse_args()
    folder = args.out.resolve()
    out = folder / ("flow_comparison.json" if args.run else "trajectory.json")
    archive = folder / "trajectory.npz"
    if folder.is_relative_to(HERE.parents[2]) or out.exists() or (not args.run and archive.exists()):
        p.error("Choose fresh external result paths")
    folder.mkdir(parents=True, exist_ok=True)
    beaker = Beaker(args.source / "scene.npz", args.source / "scene.json")
    meta, ids, positions = sample_data()
    frames, layers, source = clock()
    at, names, poses = body_tracks(args.source)
    report = dict(states=386, shot_frames=335, layer_samples=len(source), crossfade_frames=12,
                  measured_field_frames=129, readouts=123, mode="solve_comparison" if args.run else "reconstruction")
    if not args.run:
        report["solver_steps"] = 0
        camera = fitted_camera(source)
        report.update(camera_source="estimated_from_clip", camera_source_frames=215, camera_layers=len(source))
    if not args.prepare:
        if args.run or args.records_root:
            raw = args.run or args.records_root / "仿真记录/pipette_pour2"
            positions = read_states(raw, bool(args.records_root), beaker, meta, ids, positions)
            ids = np.arange(COUNT)
        speed = speeds(positions)
        if len(ids) == COUNT:
            recorded = bool(args.records_root)
            rows = measurements(positions, speed, beaker, recorded)
            report.update(comparison(rows, meta["field"], recorded))
            report["boundaries"] = compare(args.source, TICKS, lambda i, _: positions[i], recorded=recorded)
        report.update(tracked_particles=len(ids), samples=len(TICKS)*len(ids))
        if not args.run:
            for x in positions:
                x[:] = x.astype(float) - beaker.shift
            np.savez(archive, shot_frame=frames, layer=layers, sample=source, quarter_ticks=TICKS,
                     integration_time_s=at, point_ids=ids, positions_m=positions, body_poses=poses,
                     body_names=names, speed_m_s=speed, **camera)
    with out.open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
        f.write("\n")


if __name__ == "__main__":
    main()
