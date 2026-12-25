"""Check the saved bimanual joint plans against the shared bench, using CPU mesh queries."""
import argparse
import hashlib
from importlib.metadata import version
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from String_World.harness.measurements.arm_clearance import nonadjacent_pairs, self_contacts, triangle_fixture
from String_World.harness.measurements.rigid_clearance import bounds, bvh, paired_gap
from tasks.run import HANDS


def joint_report(q, dt, lower, upper):
    if (not np.isfinite(dt) or dt <= 0 or q.ndim != 2 or len(q) < 2 or
            lower.shape != upper.shape or lower.shape != (q.shape[1],) or
            not np.isfinite(q).all() or not np.all(lower <= upper)):
        raise ValueError("Invalid joint plan, bounds or timestep")
    gap = np.minimum(q - lower, upper - q)
    row, col = np.unravel_index(gap.argmin(), gap.shape)
    speed = np.abs(np.diff(q, axis=0))/dt
    f, j = np.unravel_index(speed.argmax(), speed.shape)
    return dict(min_margin_rad=float(gap.min()), tightest_dof=int(col), tightest_frame=int(row),
                out_of_bounds_frames=int(np.count_nonzero((gap < -1e-6).any(axis=1))),
                max_rate_rad_s=float(speed.max()), fastest_dof=int(j), fastest_interval_start=int(f))


def card_surface(scene):
    """cpt_build.py puts a shorter support beyond the base rail so the fingers fit under the edge."""
    args = json.loads(str(scene))["args"]
    near, far = float(args["ye"]), 68.1
    top = float(args["dz"])
    if not np.isfinite([near, top]).all() or near >= far:
        raise ValueError("Invalid card support geometry")
    return (0., (near+far)/2), (63.5, (far-near)/2), top


def pose_errors(poses, expected):
    """Compare cm positions and unit quaternion orientations, allowing either quaternion sign."""
    if poses.shape != expected.shape or poses.ndim != 3 or poses.shape[-1] != 7:
        raise ValueError("Incompatible pose arrays")
    if not np.isfinite(expected).all() or not np.isfinite(poses).all():
        raise ValueError("Non-finite link poses")
    observed = poses.astype(float).reshape(-1, 7)
    predicted = expected.astype(float).reshape(-1, 7)
    translation = np.linalg.norm(observed[:, :3] - predicted[:, :3], axis=1)
    orientation = Rotation.from_quat(predicted[:, 3:]).inv() * Rotation.from_quat(observed[:, 3:])
    rotation = orientation.magnitude()
    return dict(max_position_mm=float(10 * translation.max()), max_rotation_rad=float(rotation.max()),
                position_frame=int(translation.argmax() // poses.shape[1]),
                rotation_frame=int(rotation.argmax() // poses.shape[1]))


class Bench:
    def __init__(self):
        # The shared mesh reader selects the Newton CPU backend and resolves the bundled robot model.
        from Rendering.harness.bimanual.common import pen
        from robot_scene import YamSharpaBench
        from newton import JointType

        bench = self.robot = YamSharpaBench(device="cpu", with_table=True)
        geometry = pen.RobotGeom(bench)
        self.body_names = geometry.body_label
        self.lower = bench.model.joint_limit_lower.numpy().astype(float)
        self.upper = bench.model.joint_limit_upper.numpy().astype(float)
        # Omit the two fixed bases bolted to the raised plate. Include moving arm and finger meshes.
        links = [obj for obj in geometry.links if obj["name"].startswith(("left_", "right_"))
                 and obj["name"] not in {"left_base", "right_base"}]
        self.ids = [obj["body"] for obj in links]
        self.names = [obj["name"] for obj in links]
        self.vertices = [obj["V"] for obj in links]
        self.faces = [obj["F"] for obj in links]
        self.left = np.flatnonzero([n.startswith("left_") for n in self.names])
        self.right = np.flatnonzero([n.startswith("right_") for n in self.names])
        self.objects = [bvh(obj["V"], obj["F"]) for obj in links]
        self.pairs = nonadjacent_pairs(
            self.ids, [label.split("_")[0] for label in self.names],
            bench.model.joint_parent.numpy(), bench.model.joint_child.numpy(),
            bench.model.joint_type.numpy() != JointType.FIXED,
        )
        self.reference = self.measure_meshes(bench._fk().copy()[None, ...])[0]
        self.reference_pairs = {tuple(x["links"]) for x in self.reference["contacts"]}

    def measure_meshes(self, poses, reference_pairs=None):
        used = poses[:, self.ids].astype(float)
        origins = used[:, :, :3]
        rotations = Rotation.from_quat(used[:, :, 3:].reshape(-1, 4)).as_matrix().reshape(len(poses), -1, 3, 3)
        low, high = np.empty_like(origins), np.empty_like(origins)
        for i, vertices in enumerate(self.vertices):
            low[:, i], high[:, i] = bounds(vertices, rotations[:, i], origins[:, i])
        same_arm = self_contacts(self.objects, self.names, self.pairs, rotations, origins, low, high,
                                 reference_pairs)
        return same_arm, rotations, origins, low, high

    def measure(self, q, poses, names, fps, model_table=None):
        if ([str(x).split("/")[-1] for x in names] != self.body_names or
                poses.shape != (len(q), len(names), 7) or not np.isfinite(poses).all() or
                not np.allclose(np.linalg.norm(poses[:, :, 3:], axis=2), 1, atol=1e-5, rtol=0)):
            raise ValueError("Unexpected link order, motion or quaternion norm")
        if not np.isfinite(fps) or fps <= 0:
            raise ValueError("Invalid frame rate")
        joints = joint_report(q, 1/fps, self.lower, self.upper)
        expected = np.empty(poses.shape, dtype=float)
        for frame, angles in enumerate(q):
            self.robot.joint_q[:] = angles
            expected[frame] = self.robot._fk()
        fk = pose_errors(poses, expected)
        same_arm, rotations, origins, low, high = self.measure_meshes(poses, self.reference_pairs)
        left_right = paired_gap(self.objects, self.names, self.left, self.right, rotations, origins, low, high)
        fixture_args = (self.vertices, self.faces, self.names, rotations, origins, low, high)
        table = triangle_fixture(*fixture_args, (0., 30.), (63.5, 38.1), 0.)
        rail = triangle_fixture(*fixture_args, (0., 0.), (45.5, 13.), 2.54)
        surface = triangle_fixture(*fixture_args, *model_table) if model_table is not None else None
        bench_passed = not (joints["out_of_bounds_frames"] or left_right["contact_frames"]
                            or table["frames_below"] or rail["frames_below"]
                            or fk["max_position_mm"] > 0.001 or fk["max_rotation_rad"] > 1e-5)
        return dict(frames=len(q), fps=fps, joints=joints, left_right=left_right, standard_table=table,
                    standard_rail=rail, card_table=surface, same_arm=same_arm,
                    forward_kinematics=fk, bench_passed=bench_passed,
                    passed=bench_passed and not same_arm["contact_frames"])


def examine(task, work, bench):
    receipt = json.loads((work / "receipt.json").read_text())
    if (receipt["task"] != task or receipt["variant"] != "simulation" or
            receipt["status"] not in {"prepared", "completed"}):
        raise ValueError(f"Expected a completed simulation or prepared input for {task}")
    traces = {}
    for p in sorted(work.rglob("motion.npz")):
        if not p.resolve().is_relative_to(work.resolve()):
            raise ValueError("Unexpected external motion file")
        with np.load(p, allow_pickle=False) as z:
            q, poses, names, fps = z["joint_q"], z["body_q"], z["body_names"], float(z["fps"])
            surface = card_surface(z["scene"]) if task == "cardtable" else None
            joint_names = z["joint_names"].tolist() if "joint_names" in z else None
        key = hashlib.sha256()
        for x in (q, poses, names, np.float64(fps)):
            key.update(x.tobytes())
        key.update(json.dumps([surface, joint_names], allow_nan=False).encode())
        digest = key.hexdigest()
        if digest not in traces:
            report = bench.measure(q, poses, names, fps, surface)
            if joint_names:
                j = report["joints"]
                j.update(fastest=joint_names[j["fastest_dof"]], tightest=joint_names[j["tightest_dof"]])
            traces[digest] = dict(motion_sha256=digest, files=[], **report)
        traces[digest]["files"].append(str(p.relative_to(work)))
    if not traces:
        raise ValueError(f"No saved motion for {task}")
    return dict(status=receipt["status"], plans=list(traces.values()),
                passed=all(row["passed"] for row in traces.values()))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("runs", type=Path, help="Output from tasks/suite.py cpu, or one trial with --task")
    p.add_argument("--task", choices=sorted(HANDS))
    p.add_argument("--strict", action="store_true",
                   help="Exit 1 on joint, forward kinematics, standard fixture or arm contact findings")
    p.add_argument("--out", required=True, type=Path)
    args = p.parse_args()
    if args.out.resolve().is_relative_to(ROOT) or args.out.exists() or args.out.is_symlink():
        p.error("Choose a new report path outside the checkout")
    if not args.runs.is_dir():
        p.error("No run directory")
    bench = Bench()
    targets = ({args.task: args.runs} if args.task else
               {k: args.runs / k / "simulation" for k in sorted(HANDS)})
    reports = {}
    for task, work in targets.items():
        r = reports[task] = examine(task, work, bench)
        print(task, len(r["plans"]), "pass" if r["passed"] else "review", flush=True)
    all_plans = [entry for report in reports.values() for entry in report["plans"]]
    result = dict(fcl=version("python-fcl"), newton=version("newton"), moving_meshes=len(bench.names), tasks=reports,
                  default_pose_same_arm=bench.reference,
                  scope="Standard full bench on saved kinematic poses. Task objects and compliance excluded.",
                  plans=len(all_plans), frames=sum(x["frames"] for x in all_plans),
                  passed=all(x["passed"] for x in all_plans))
    args.out.parent.mkdir(exist_ok=True, parents=True)
    with args.out.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    return int(args.strict and not result["passed"])


if __name__ == "__main__":
    raise SystemExit(main())
