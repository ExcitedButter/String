"""Normalize the robot tracks only. Keep edited footage and object clocks separate."""
import numpy as np
from scipy.spatial.transform import Rotation

from ..io import file_record, read_json
from ..robot_arm.utra550 import _numeric, _rigid, forward_kinematics, utra550_motion
from . import HARP, PLANE, ROOT, inputs


def strict_time(values):
    t = _numeric(values, (len(values),), "time_s")
    if len(t) < 2 or not np.all(np.diff(t) > 0):
        raise ValueError("Require at least two strictly increasing source timestamps")
    return t


def load(source, task, frames):
    current, files = inputs(source)
    if task != current:
        raise ValueError("Source changed during submission")
    if task == "utra550":
        record = read_json(source)
        args = record["arguments"]
        if not record.get("provenance"):
            raise ValueError("Supply UTRA provenance")
        if args.get("cut_before"):
            raise ValueError("Split edited takes into continuous intervals before review")
        meta = dict(task=task, sha256=file_record(source)["sha256"], clock="time_s",
                    provenance=record["provenance"])
        time = strict_time(args["time_s"])
        q = _numeric(args["joints_rad"], (len(time), 6), "joints_rad")
        pose = forward_kinematics(q, args["world_from_base"])[:, -1]
        mount = _rigid(args["flange_from_gripper"], (), "flange_from_gripper")
        tracks = dict(link_names=np.array(["gripper"]), world_from_link=(pose @ mount)[:, None],
                      joints_rad=q, joint_names=np.array([f"A{i}" for i in range(1, 7)]))
        if args.get("jaw_rad") is not None:
            tracks["jaw_rad"] = _numeric(args["jaw_rad"], (len(time),), "jaw_rad")
        if args.get("reference_gripper") is not None and len(args["reference_gripper"]) != len(time):
            raise ValueError("Incomplete UTRA reference")
    else:
        receipt, report, archive = files[:3]
        run = read_json(receipt)
        for path in (report, archive):
            actual = file_record(path)
            expected = run["outputs"][path.name]
            if any(actual[k] != expected[k] for k in ("bytes", "sha256")):
                raise ValueError(f"W2 output changed after recording: {path.name}")
        if read_json(report)["solver_steps"] != 0:
            raise ValueError("Unexpected W2 reader semantics")
        meta = dict(task=task, sha256=actual["sha256"], solver_steps=0,
                    base_revision=run.get("base_revision"), provenance="W2 trajectory replay")
        with np.load(archive, allow_pickle=False) as data:
            time, tracks = w2(data, meta, run)
    start, stop = frames or (0, len(time))
    if not (0 <= start < stop <= len(time) and stop - start >= 2):
        raise ValueError(f"Invalid half-open range [{start},{stop}) for {len(time)} samples")
    window = slice(start, stop)
    names = tracks["link_names"]
    if (names.ndim != 1 or names.dtype.kind != "U" or not len(names)
            or any(not name.strip() for name in names) or len(set(names)) != len(names)):
        raise ValueError("Missing or ambiguous link labels")
    tracks["world_from_link"] = _rigid(tracks["world_from_link"], (len(time), len(names)), "world_from_link")
    out = {k: v if k.endswith("_names") else v[window] for k, v in tracks.items()}
    out.update(time_s=time[window], source_index=np.arange(start, stop))
    if task == "utra550":
        ref = args.get("reference_gripper")
        meta["motion"] = utra550_motion(out["time_s"], out["joints_rad"], args["world_from_base"],
                                        mount, out.get("jaw_rad"), None if ref is None else ref[window])
    meta["source_samples"] = len(time)
    return meta, out


def plane_tracks(meta, run):
    # The flight archive is an edited object trajectory. Take the arm clock
    # and the unscaled flange transforms from the receipt-bound AERO rig.
    poses = {}
    for side, path in zip(("right", "left"), PLANE):
        if file_record(path)["sha256"] != run["sources"][str(path.relative_to(ROOT))]:
            raise ValueError("Paper-plane arm data do not match the flight run")
        with np.load(path, allow_pickle=False) as rig:
            label = side + "_hand_flange"
            index = rig["link_names"].tolist().index(label)
            n = 76 if side == "right" else 1
            if not np.allclose(_numeric(rig["t"], (n,), "t"), np.arange(n)/50, rtol=0, atol=1e-7):
                raise ValueError("Unexpected AERO arm clock")
            if side == "right":
                time = strict_time(rig["t"])
            pose = np.broadcast_to(np.eye(4), (76, 4, 4)).copy()
            pose[:, :3, :3] = _numeric(rig["link_R"][:, index], (n, 3, 3), "link_R")
            pose[:, :3, 3] = _numeric(rig["link_p"][:, index], (n, 3), "link_p")
            poses[label] = pose
    labels = sorted(poses)
    meta.update(clock="throw_motion_rig_h100.t", static_side="left",
                arm_sources={p.name: run["sources"][str(p.relative_to(ROOT))] for p in PLANE})
    return time, dict(link_names=np.array(labels), world_from_link=np.stack([poses[k] for k in labels], axis=1))


def w2(data, meta, run):
    task = meta["task"]
    if task == "paper_plane":
        return plane_tracks(meta, run)
    # Use the clocks belonging to these specific matrices, never the 30 fps display.
    clock, matrix, labels = {
        "snowball": ("shot_time_s", "link_world", "names"),
        "harp": ("time_s", "link_matrices", "link_name"),
        "water_pour": ("integration_time_s", "body_poses", "body_names"),
        "bread": ("time_s", "link_world", None),
        "shuffle": ("release_step", "release_links", None),
    }[task]
    time = strict_time(data[clock])
    if task == "shuffle":
        time = time * .002
        clock = "release_step * 0.002"
    meta["clock"] = clock
    poses = data[matrix]
    if labels:
        names = data[labels]
    else:
        # Mesh transforms in these two recordings have no verified semantic labels.
        names = np.array([f"source_{i}" for i in range(poses.shape[1])])
        meta["unnamed_geometry"] = True
    tracks = dict(link_names=names, world_from_link=poses)
    if task == "harp":
        key = "String_World/solvers/FEM/asset/harp/motion.npz"
        if file_record(HARP)["sha256"] != run["sources"][key]:
            raise ValueError("The joint dictionary differs from this run's source")
        with np.load(HARP, allow_pickle=False) as rig:
            q = _numeric(data["joint_q"], (len(time), 56), "joint_q")
            names = rig["joint_names"]
            if (not np.array_equal(q, rig["joint_q"]) or names.shape != (56,)
                    or len(set(names)) != 56 or names.dtype.kind != "U"
                    or not np.allclose(time, np.arange(len(q))/float(rig["fps"]), rtol=0, atol=1e-9)):
                raise ValueError("Joint identity or timing mismatch")
            # motion.py intentionally preserves the original float32 quaternion
            # error. Reconstruct SO(3) from the bound quaternions, keeping the
            # archive untouched. This path never repairs measured station poses.
            bodies = [s.split("/")[-1] for s in rig["body_names"]]
            visible = [bodies.index(name) for name in tracks["link_names"]]
            body = rig["body_q"][:, visible, :].astype(float)
            quat = body[:, :, 3:]
            if np.max(np.abs(np.linalg.norm(quat, axis=-1) - 1)) > 1.e-6:
                raise ValueError("Outside the source reader's unit-quaternion tolerance")
            fixed = poses.astype(float, copy=True)
            fixed[..., :3, :3] = Rotation.from_quat(quat.reshape(-1, 4)).as_matrix().reshape(
                *quat.shape[:2], 3, 3)
            correction = float(np.max(np.abs(fixed - poses)))
            if correction > 5.e-6 or not np.allclose(body[..., :3]*.01, poses[..., :3, 3], atol=1e-7, rtol=0):
                raise ValueError("Harp link poses disagree with the original rig")
            meta["normalized_quaternions_max_matrix_delta"] = correction
            tracks.update(joints_rad=q, joint_names=names, world_from_link=fixed)
    return time, tracks
