"""Recover the 393-frame plane pose track and compare it to an independent AERO run."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
from xml.etree import ElementTree

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
AERO = ROOT / "String_World/solvers/AERO"
ASSETS = AERO / "asset/aero"
sys.path.insert(0, str(ROOT))
from Rendering.harness.film.camera import matrices, project
from tasks.daily_life.paper_plane import loads
from tasks.daily_life.paper_plane.dryer import housing


def digest(array):
    return hashlib.sha256(np.ascontiguousarray(array, dtype="<f8").tobytes()).hexdigest()


def keys(spec):
    # Use the input motion for the attached interval only. Airflow and gravity
    # determine the actual free flight in a solve. These targets stay in the reader.
    rows = spec["observed_or_fitted"]
    if [row[0] for row in rows] != list(range(53, 109)):
        raise ValueError("Missing free-flight observation")
    with np.load(ASSETS / "throw_motion_rig_h100.npz", allow_pickle=False) as motion:
        if not motion["attached"][:53].all() or motion["attached"][53:].any():
            raise ValueError("Throw release time changed")
        p = np.vstack([motion["plane_p"][:53], [row[2:5] for row in rows]])
        rotation = np.concatenate([motion["plane_R"][:53], np.array([r[5:] for r in rows]).reshape(-1, 3, 3)])
    source = np.array(["saved"] * 53 + [row[1] for row in rows])
    if digest(p) != spec["position_sha256"] or digest(rotation) != spec["rotation_sha256"]:
        raise ValueError("Positions or orientations differ from the W2 track")
    if not (np.allclose(rotation.transpose(0, 2, 1) @ rotation, np.eye(3), atol=1e-8)
            and np.allclose(np.linalg.det(rotation), 1.)):
        raise ValueError("Invalid orientation")
    return p, rotation, source


def mesh(name="plane_a4"):
    positions, faces = [], []
    for line in (ASSETS / (name + ".obj")).read_text().splitlines():
        fields = line.split()
        if fields[:1] == ["v"]:
            positions.append([float(v) for v in fields[1:4]])
        elif fields[:1] == ["f"]:
            faces.append([int(v.split("/")[0]) - 1 for v in fields[1:]])
    counts = {"plane_a4": (2963, 5718), "dryer_rig": (264, 480), "hand_left_rig": (3075, 6973)}
    if (len(positions), len(faces)) != counts[name]:
        raise ValueError(f"Incomplete {name} geometry")
    return np.array(positions), np.array(faces, dtype=np.int32)


def robot():
    """Compose the two input kinematic chains and fixed URDF mesh offsets."""
    from scipy.spatial.transform import Rotation

    names, files, tracks = [], [], []
    for side, file in (("right", "throw_motion_rig_h100.npz"), ("left", "dryer_arm_pose_rig.npz")):
        with np.load(ASSETS / file, allow_pickle=False) as source:
            ids = source["link_names"].tolist()
            p, r = source["link_p"], source["link_R"]
        selected = np.minimum(np.arange(109), len(p) - 1)
        model = ElementTree.parse(ASSETS / "robot" / f"yam_sharpa_{side}.urdf")
        for link in model.findall("link"):
            for visual in link.findall("visual"):
                name = link.get("name")
                idx = ids.index(name)
                geom = visual.find("geometry/mesh")
                path = geom.get("filename")
                if not (ASSETS / "robot" / path).is_file():
                    raise ValueError(f"Missing robot mesh {path}")
                origin = visual.find("origin")
                attributes = {} if origin is None else origin.attrib
                offset = np.eye(4)
                angles = np.fromstring(attributes.get("rpy", "0 0 0"), sep=" ")
                scale = np.fromstring(geom.get("scale", "1 1 1"), sep=" ")
                offset[:3, :3] = Rotation.from_euler("xyz", angles).as_matrix() * scale
                offset[:3, 3] = np.fromstring(attributes.get("xyz", "0 0 0"), sep=" ")
                pose = np.broadcast_to(np.eye(4), (109, 4, 4)).copy()
                pose[:, :3, :3] = r[selected, idx]
                pose[:, :3, 3] = p[selected, idx]
                names.append(name)
                files.append(path)
                tracks.append(pose @ offset)
    if len(tracks) != 72 or not np.isfinite(tracks).all():
        raise ValueError("Incomplete robot assembly")
    return dict(robot_links=names, robot_mesh_files=files, robot_mesh_transforms=np.array(tracks))


def check_shot(original, data, rig, dryer, camera):
    root = original / "world/air"
    for path, checksum in data["files"].items():
        with (root / path).open("rb") as stream:
            if hashlib.file_digest(stream, "sha256").hexdigest() != checksum:
                raise ValueError(f"Different W2 record {path}")
    with np.load(root / "data/robot.npz", allow_pickle=False) as model:
        delta = np.abs(model["T"] - rig["robot_mesh_transforms"])
        if (model["names"].tolist() != rig["robot_links"] or model["files"].tolist() != rig["robot_mesh_files"]
                or not delta.max() < 1e-10):
            raise ValueError(f"Robot pose difference {delta.max()}")
    with np.load(root / "data/scene.npz", allow_pickle=False) as world:
        if not all(np.array_equal(a, world[name]) for a, name in zip(dryer, ("dryer_V", "dryer_F"))):
            raise ValueError("Saved dryer collider differs from the AERO rig")
    with np.load(root / "data/dye5_measured.npz", allow_pickle=False) as dye:
        tau = dye["tau"]
        totals = [[i, int(np.count_nonzero(x)), float(x.max()), float(x.sum(dtype=float))] for i, x in enumerate(tau)]
        if totals != data["dye"]:
            raise ValueError("Incorrect tracer projection")
    tracking = json.loads((root / "timeline9.json").read_text())
    for index, item in enumerate(tracking["frames"]):
        cam = item["camera"]
        row = [index, *cam["eye"], *cam["tgt"], cam["lens_mm"], cam["swing_deg"]]
        if not np.array_equal(camera[index], row):
            raise ValueError(f"Camera changed at {index}")
    return tau, float(delta.max()), tracking


def check_projection(tracking, vertices, origins, orientations, projection):
    """Compare recovered 3D motion with the production team's original 2D annotations."""
    nozzle = np.asarray(tracking["constants"]["jet"]["nozzle_centre_m"])
    errors = []
    for item, b, r, c in zip(tracking["frames"], origins, orientations, projection, strict=True):
        ref = item["px"]
        xy = project(c, vertices @ r.T + b)
        centre = project(c, vertices.mean(axis=0) @ r.T + b)
        box = np.r_[xy.min(axis=0), xy.max(axis=0)]
        errors.append([np.abs(project(c, nozzle) - ref["nozzle"]).max(),
                       np.abs(centre - ref["centroid"]).max(), np.abs(box - ref["plane_box"]).max()])
    # Source positions are tabulated to 0.1 px, boxes to integers, poses and lenses rounded too.
    largest = np.max(errors, axis=0)
    if not np.all(largest <= [.2, .2, 4.]):
        raise ValueError(f"Dryer, plane or bounding-box projection differs in pixels: {largest}")
    return dict(frames=len(errors), max_nozzle_px=float(largest[0]), max_centroid_px=float(largest[1]),
                max_box_edge_px=float(largest[2]))


def display_clock(pos, rotation):
    from scipy.spatial.transform import Rotation, Slerp

    times = np.arange(109) / 50
    frames = np.arange(393)
    requested = np.where(frames < 234, frames / 120, 1.06 + (frames - 234) / 360)
    if not np.isclose(requested[315], 1.285) or requested.max() > times[-1]:
        raise ValueError("Camera and simulation times are inconsistent")
    origins = np.column_stack([np.interp(requested, times, x) for x in pos.T])
    orientations = Slerp(times, Rotation.from_matrix(rotation))(requested).as_matrix()
    data = json.loads((HERE / "observations.json").read_text())
    camera = np.asarray(data["camera"], dtype=float)
    if camera.shape != (393, 9) or digest(camera) != data["camera_sha256"]:
        raise ValueError("Invalid camera sample table")
    # Swing is already included in the recorded eye and target. The source
    # camera uses horizontal sensor fit, vertical world Z and no lens shift.
    projection = matrices(dict(eye=camera[:, 1:4], target=camera[:, 4:7], lens=camera[:, 7],
                               shift=np.zeros((len(frames), 2))))
    return data, times, frames, requested, origins, orientations, camera, projection


def display_track(spec, output, original=None):
    pos, rotation, source = keys(spec)
    vertices, triangles = mesh()
    data, times, frames, requested, origins, orientations, camera, projection = display_clock(pos, rotation)
    values = loads.reference(vertices, triangles, pos, rotation)
    rig = robot()
    dryer = mesh("dryer_rig")
    shell = housing()
    extra = {}
    if original:
        extra["optical_depth"], max_error, tracking = check_shot(original, data, rig, dryer, camera)
        pixel_error = check_projection(tracking, vertices, origins, orientations, projection)
    np.savez(output / "flight.npz", frame=frames, time_s=requested, translation_m=origins,
             rotation=orientations, vertices_m=vertices, triangles=triangles, key_time_s=times,
             key_position_m=pos, key_rotation=rotation, key_source=source,
             dryer_vertices_m=dryer[0], dryer_triangles=dryer[1], camera=camera, camera_projection=projection,
             load_estimates=values, dye_summary=data["dye"], **rig, **shell, **extra)
    names, count = np.unique(source, return_counts=True)
    report = dict(solver_steps=0, frames=len(frames), keys=len(times), vertices=len(vertices),
                  housing_vertices=len(shell["housing_vertices_m"]), collider_vertices=len(dryer[0]),
                  triangles=len(triangles), sources=dict(zip(names, map(int, count))),
                  field_time_s=float(requested[315]), rendered=False, camera_frames=len(camera),
                  robot_parts=len(rig["robot_links"]), load_columns=loads.COLUMNS,
                  estimated_load_frames=len(values), estimate_at_315=values[79].tolist())
    if original:
        report.update(robot_max_component_error=max_error, tracer_samples=int(extra["optical_depth"].size),
                      projection_error=pixel_error)
    return report


def saved_clock(run):
    """The two prescribed controls store meshes at different rates and end times."""
    if run.is_file():
        with np.load(run, allow_pickle=False) as saved:
            clock = saved["time_s"]
        for dt, frames in ((.005, 480), (.001, 2000)):
            if np.array_equal(clock, np.arange(frames + 1) * dt):
                return dt, frames
        raise ValueError("Incomplete or altered paper mesh clock")
    sim = json.loads((run / "resolved_config.json").read_text())["simulation"]
    dt, frames = sim["dt"], sim["frames"]
    if (not sim["save_bgeo"] or sim["save_every"] != 1
            or (dt, frames) not in ((.005, 480), (.001, 2000))):
        raise ValueError("Expected the 200 Hz coupled or 1000 Hz shell-only output schedule")
    return dt, frames


def at_shot_time(sample, time_s, dt):
    """Interpolate saved geometry at a physical time, without advancing the solver."""
    if not (np.isfinite(time_s) and np.isfinite(dt) and dt > 0 and time_s >= 0):
        raise ValueError("Invalid sheet clock")
    step = float(time_s * (1 / dt))
    left, right = int(np.floor(step)), int(np.ceil(step))
    points = sample(left)
    if left == right:
        return points
    return points + (step-left) * (sample(right)-points)


def compare_view(sample, vertices, pos, rotation, dt):
    """Sample physical states at the shot times and compare corresponding vertices."""
    _, _, frames, requested, origins, orientations, _, projection = display_clock(pos, rotation)
    results = []
    visible = []
    for i, t in enumerate(requested):
        points = at_shot_time(sample, t, dt)
        target = vertices @ orientations[i].T + origins[i]
        reference = project(projection[i], target)
        x, y = reference.T
        visible.append(np.any((x > 31) & (x < 1248) & (y > 31) & (y < 688)))
        error = project(projection[i], points) - reference
        results.append([float(np.linalg.norm(error.mean(axis=0))),
                        float(np.sqrt(np.mean(np.sum(error**2, axis=1))))])
    errors = np.asarray(results)
    groups = {}
    released = (frames < 234) & (requested > 1.05)
    visible = np.asarray(visible)
    for label, mask in (("held", (frames < 234) & ~released), ("released", released & visible),
                        ("outside_probe_area", released & ~visible), ("close", frames >= 234)):
        if not mask.any():
            continue
        delta = errors[mask]
        groups[label] = dict(frames=len(delta), centroid_rms_px=float(np.sqrt(np.mean(delta[:, 0]**2))),
                             vertex_rms_px=float(np.sqrt(np.mean(delta[:, 1]**2))),
                             peak_frame_rms_px=float(delta[:, 1].max()))
    return dict(resolution=[1280, 720], frames=len(frames), vertex_samples=len(vertices)*len(frames),
                groups=groups, columns=["centroid_distance_px", "vertex_rms_px"], samples=results)


def native_reader(run, vertices, triangles):
    """Validate every sampled AERO mesh, including the paper topology."""
    from functools import lru_cache

    sys.path.insert(0, str(AERO / "tool/plane"))
    from bgeo import read_frame

    @lru_cache(maxsize=8)
    def sample(frame):
        points, faces = read_frame(run, frame)
        actual = points[:len(vertices)]
        if (actual.shape != vertices.shape or not np.array_equal(faces[:len(triangles)], triangles)
                or not np.isfinite(actual).all()):
            raise ValueError(f"Invalid paper mesh at frame {frame}")
        return actual

    return sample


def simulation_reader(run, vertices, triangles):
    """Read the same unrepositioned vertices from BGEO or a portable sheet."""
    if run.is_file():
        _, frames = saved_clock(run)
        with np.load(run, allow_pickle=False) as saved:
            if not np.array_equal(saved["triangles"], triangles):
                raise ValueError("Paper topology differs from the source sheet")
            points = saved["sheet_m"]
        if (points.shape != (frames + 1, *vertices.shape)
                or points.dtype != np.dtype("<f4") or not np.isfinite(points).all()):
            raise ValueError("Invalid saved paper mesh")

        def sample(frame):
            return points[frame].astype(float)
    else:
        sample = native_reader(run, vertices, triangles)
    first = sample(0)
    if np.sqrt(np.mean(np.sum((first - vertices)**2, axis=1))) > 1e-6:
        raise ValueError("AERO and display geometry are in different frames")
    return sample


def export_sheet(path, sample, triangles, dt, frames):
    """Keep every solver output time, omitting collider and air geometry."""
    sheet = np.empty((frames + 1, *sample(0).shape), dtype="<f4")
    for i in range(frames + 1):
        actual = sample(i)
        sheet[i] = actual
        if not np.array_equal(sheet[i], actual):
            raise ValueError(f"Export would lose position precision at frame {i}")
    with path.open("xb") as stream:
        np.savez_compressed(stream, time_s=np.arange(frames + 1) * dt,
                            triangles=triangles, sheet_m=sheet)


def compare(run, spec, export=None):
    vertices, triangles = mesh()
    pos, rotation, source = keys(spec)
    dt, frames = saved_clock(run)
    sample = simulation_reader(run, vertices @ rotation[0].T + pos[0], triangles)
    if export is not None:
        export_sheet(export, sample, triangles, dt, frames)
    errors, meshes = [], []
    times = np.arange(len(pos)) / 50
    inside = times <= frames * dt
    steps_per_key = round(.02 / dt)  # Exact for both supported schedules.
    for key in np.flatnonzero(inside):
        actual = sample(int(key) * steps_per_key)
        target = vertices @ rotation[key].T + pos[key]
        delta = actual - target
        center = float(np.linalg.norm(delta.mean(axis=0)))
        rms = float(np.sqrt(np.mean(np.sum(delta**2, axis=1))))
        errors.append((center, rms))
        meshes.append(actual)
    delta = np.array(errors) * 1000
    groups = {}
    for label, select in (("held", source == "saved"), ("tracked_or_fitted", (source != "saved") &
                                                      (source != "continued")), ("continued", source == "continued")):
        values = delta[select[inside]]
        groups[label] = dict(keys=len(values), centroid_rms_mm=float(np.sqrt(np.mean(values[:, 0]**2))),
                             centroid_peak_mm=float(values[:, 0].max()), mesh_rms_mm=float(np.sqrt(np.mean(values[:, 1]**2))))
    return dict(comparison="deformable sheet versus the recorded rigid display pose", groups=groups,
                output_dt_s=dt, last_saved_s=frames * dt, key_times_s=times[inside].tolist(),
                unavailable_key_times_s=times[~inside].tolist(),
                load_comparison=loads.compare(vertices, triangles, pos, rotation, meshes),
                view_comparison=compare_view(sample, vertices, pos, rotation, dt),
                columns=["centroid_distance_mm", "mesh_rms_mm"], samples=delta.tolist())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("spec", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--run", type=Path, help="Native AERO run directory or exported sheet.npz")
    parser.add_argument("--export-sheet", action="store_true",
                        help="Also write lossless sheet.npz at every native output time")
    parser.add_argument("--records-root", type=Path)
    args = parser.parse_args()
    if args.export_sheet and (not args.run or not args.run.is_dir()):
        parser.error("--export-sheet requires a native --run directory")
    report_name = "flight_comparison.json" if args.run else "flight.json"
    if args.out.resolve().is_relative_to(ROOT) or (args.out / report_name).exists() or (
            not args.run and (args.out / "flight.npz").exists()):
        parser.error("Use a fresh external destination")
    args.out.mkdir(parents=True, exist_ok=True)
    spec = json.loads(args.spec.read_text())
    export = args.out / "sheet.npz" if args.export_sheet else None
    report = compare(args.run, spec, export) if args.run else display_track(spec, args.out, args.records_root)
    with (args.out / report_name).open("x") as f:
        json.dump(report, f, allow_nan=False, indent=2)
        f.write("\n")
    print(report.get("groups", report))
