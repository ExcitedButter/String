"""Compare 3D probes on saved W2 trajectories with the luminance of existing, verified clips."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import ConvexHull, cKDTree

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from Rendering.harness.film.camera import matrices, project
from Rendering.harness.film.contours import Outline, gray_frames, line_samples, summary, support
from Rendering.harness.film.sampling import Samples
from tasks.daily_life.bread.playback import blade_faces
from tasks.daily_life.water_pour.check_camera import verify as verify_water

TASKS = ("bread", "water_pour", "paper_plane", "shuffle", "snowball", "harp")


def plane_samples(track, simulation):
    """Evaluate either native output clock at the film times, or use pre-sampled vertices."""
    from tasks.daily_life.paper_plane.flight import at_shot_time, saved_clock, simulation_reader
    from tasks.daily_life.paper_plane.register import load_samples

    vertices, triangles, times = track["vertices_m"], track["triangles"], track["time_s"]
    if simulation.is_file():
        with np.load(simulation, allow_pickle=False) as data:
            sampled = "solver_m" in data
        if sampled:
            return load_samples(simulation, track["frame"], times, triangles, len(vertices))
    dt, steps = saved_clock(simulation)
    if times.max() > steps * dt:
        raise ValueError("The saved sheet ends before the last requested physical time")
    first = vertices @ track["key_rotation"][0].T + track["key_position_m"][0]
    sample = simulation_reader(simulation, first, triangles)
    return np.stack([at_shot_time(sample, t, dt) for t in times])


def plane(d, _, simulation=None):
    mesh = Outline(d["triangles"])
    x = d["vertices_m"]
    collider = Outline(d["dryer_triangles"])
    proxy = d["dryer_vertices_m"]
    if "housing_triangles" in d:
        shell = d
    else:
        from tasks.daily_life.paper_plane.dryer import housing
        shell = housing()
    dryer = Outline(shell["housing_triangles"])
    body = shell["housing_vertices_m"]
    if simulation is not None:
        from Rendering.harness.film.registration import rigid_pose
        sampled = plane_samples(d, simulation)
    track = zip(d["time_s"], d["rotation"], d["translation_m"], d["camera_projection"], strict=True)
    for f, (t, r, b, c) in enumerate(track):
        group = "close" if f >= 234 else "held" if t <= 1.05 else "released"
        target = x @ r.T + b
        reference = mesh.sample(*probe(c, target))
        groups = {group: reference, "dryer": dryer.sample(*probe(c, body)),
                  "dryer_collider": collider.sample(*probe(c, proxy))}
        if simulation is not None and len(reference):
            points = sampled[f]
            fit, shift = rigid_pose(points, target)
            groups["simulation_" + group] = mesh.sample(*probe(c, points))
            groups["registered_" + group] = mesh.sample(*probe(c, points @ fit.T + shift))
        yield groups


def cards(d, _):
    mesh = Outline(d["triangles"])
    for f, (p, c) in enumerate(zip(d["shot_position_m"], d["camera_projection"])):
        yield {"wide" if f < 192 else "close": mesh.sample(*probe(c, p))}


def probe(c, xyz):
    """Pixel centres are indexed from zero."""
    return project(c, xyz) - .5, xyz @ c[2, :3] + c[2, 3]


def blocked(points, particles, c, radius=.0015):
    """Approximate loaf occlusion by one initial median particle spacing in front of the edge."""
    uv, z = probe(c, particles)
    focal = np.linalg.norm(c[0, :3] - (c[0, :3] @ c[2, :3])*c[2, :3])
    r = radius*focal
    matches = cKDTree(uv).query_ball_point(points[:, :2], r/z.min())
    result = np.zeros(len(points), bool)
    for j, idx in enumerate(matches):
        if idx:
            dist = np.linalg.norm(uv[idx] - points[j, :2], axis=1)
            result[j] = np.any((z[idx] < points[j, 4]) & (dist*z[idx] < r))
    return result


def knife(d, _):
    mesh = Outline(blade_faces())
    x = d["blade_sections_m"].reshape(130, 3)
    poses, t, z = d["shot_blade"], d["source_time_s"], d["shot_camera"]
    cam = matrices(dict(eye=z[:, :3], target=z[:, 3:6], lens=z[:, 6], shift=np.zeros((len(z), 2))))
    cloud = Samples(d["time_s"], d["particles"])
    frames = d["shot_frame"]
    for f in range(361):
        indices = np.flatnonzero(frames == f)
        if 250 <= f < 262:
            yield {}
            continue
        i, = indices
        p = poses[i]
        contour = mesh.sample(*probe(cam[i], x @ p[:3, :3].T + p[:3, 3]), spacing=2.)
        mask = blocked(contour, cloud.at(t[i]), cam[i])
        key = "wide" if f < 134 else "close" if f < 250 else "field"
        yield {key: contour[~mask], key + "_behind_loaf": contour[mask]}


def strings(d, _):
    # Test projected centre lines. This does not model occlusion by the hands or the harp frame.
    if "position_m" not in d:
        raise ValueError("Harp requires a full trajectory with node positions")
    start, count = d["string_first"], d["string_count"]
    xyz = d["position_m"]
    a = np.concatenate([np.arange(k, k+n-1) for k, n in zip(start, count)])
    edges = np.column_stack((a, a+1))
    for state, c in zip(d["room_state"][:330], d["camera_projection"][:330]):
        uv, depth = probe(c, xyz[state])
        yield {"room_strings": line_samples(uv, edges, depth)}
    # The room fades out over frames 330–344. The insert has no calibrated camera.
    for _frame in range(330, 552):
        yield {}


def hands(d, records):
    if records is None:
        raise ValueError("Snowball requires --records-root for the original hand geometry")
    path = records / "world/harp/data/harp_scene.npz"
    if hashlib.sha256(path.read_bytes()).hexdigest() != "cd68300a4a1bda4d9c3ab652f566a56b9353b2073164d9d2c276f612b87a5b8d":
        raise ValueError("Unexpected robot mesh archive")
    # The snow and harp shots use the same hand meshes in link-local coordinates.
    with np.load(path, allow_pickle=False) as scene:
        if not np.array_equal(scene["link_name"], d["names"]):
            raise ValueError("Hand link order differs")
        links = {}
        for i, kind in enumerate(scene["link_group"]):
            if kind != "arm":
                v = scene[f"lv_{i}"].astype(float)
                links[i] = v[ConvexHull(v).vertices]
    for f, (poses, c) in enumerate(zip(d["link_world"], d["camera_projection"])):
        # The union of projected link hulls approximates the hand. Snow can hide the fingertips.
        polygons, faces, offset = [], [], 0
        for j, v in links.items():
            p = poses[j]
            uv = project(c, v @ p[:3, :3].T + p[:3, 3]) - .5
            polygon = uv[ConvexHull(uv).vertices]
            polygons.append(polygon)
            faces.extend([offset, offset+k, offset+k+1] for k in range(1, len(polygon)-1))
            offset += len(polygon)
        contour = Outline(faces).sample(np.vstack(polygons), np.ones(offset))
        yield {"hands" if f < 210 else "field_hands": contour}


def verify(task, archive, clip, records=None, simulation=None):
    if simulation is not None and task != "paper_plane":
        raise ValueError("Simulation comparison requires the paper_plane task")
    if task == "water_pour":
        return verify_water(archive, clip)
    source = dict(paper_plane=plane, bread=knife, shuffle=cards, snowball=hands, harp=strings)[task]
    spec = json.loads((ROOT / "tasks/daily_life" / task / "shot.json").read_text())
    counts, lengths, frames, covered = {}, {}, {}, 0
    with np.load(archive, allow_pickle=False) as d:
        probes = source(d, records) if simulation is None else plane(d, records, simulation)
        for img, groups in zip(gray_frames(clip, spec), probes, strict=True):
            used = False
            for k, samples in groups.items():
                if len(samples):
                    hits, arcs = support(img, samples, lengths=True)
                    counts[k] = counts.get(k, 0) + hits
                    lengths[k] = lengths.get(k, 0) + arcs
                    frames[k] = frames.get(k, 0) + 1
                    used = True
            covered += int(used)
    if not covered:
        raise ValueError("No visible samples")
    return dict(clip_sha256=spec["sha256"], inspected_frames=covered, frames_per_group=frames,
                skipped=spec["frames"]-covered, **summary(counts, lengths))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("task", choices=TASKS)
    p.add_argument("run", type=Path, help="Completed trajectory directory with a receipt")
    p.add_argument("--film-root", required=True, type=Path)
    p.add_argument("--records-root", type=Path, help="Required for snowball")
    p.add_argument("--simulation", type=Path, help="AERO run directory, sheet.npz or registration.npz for paper_plane")
    p.add_argument("--out", type=Path, required=True)
    a = p.parse_args()
    if a.out.resolve().is_relative_to(ROOT) or a.out.exists() or a.out.is_symlink():
        p.error("Choose a fresh external report path")
    spec = json.loads((ROOT / "tasks/daily_life" / a.task / "shot.json").read_text())
    clip = a.film_root / (spec["clip"] + ".mp4")
    receipt = json.loads((a.run / "receipt.json").read_text())
    name = {"paper_plane": "flight.npz", "bread": "knife.npz"}.get(a.task, "trajectory.npz")
    archive = a.run / name
    with archive.open("rb") as f:
        digest = hashlib.file_digest(f, "sha256").hexdigest()
    if (receipt["task"] != a.task or receipt["variant"] != "trajectory" or receipt["status"] != "completed"
            or receipt["outputs"][name]["sha256"] != digest):
        p.error("The stored trajectory does not match a completed receipt")
    result = verify(a.task, archive, clip, a.records_root, a.simulation)
    result.update(task=a.task, trajectory_sha256=digest)
    a.out.parent.mkdir(exist_ok=True, parents=True)
    with a.out.open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")
    print(a.task, result["inspected_frames"], "frames with samples")


if __name__ == "__main__":
    main()
