"""Measure an existing trusted G1 trial under alternative MuJoCo integrators.

Keep the original 2 ms command clock. There are no writes to the input trial.
The performance study is deliberately separate from scoring and verification.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import statistics
import time

PROFILES = {
    "original": (8, "Newton", 35),
    "1ms": (2, "Newton", 35),
    "1ms-cg": (2, "CG", 34),
}


def aperture(ball):
    """Same nominal rim circle as shot/check.py. This only tests the crossing."""
    import numpy as np

    z = ball[:, 2]
    drops = np.flatnonzero((z[:-1] >= 3.041) & (z[1:] < 3.041))
    if not len(drops):
        return {"downward_crossing": False, "inside_aperture": False}
    i = int(drops[0])
    f = (z[i]-3.041)/(z[i]-z[i+1])
    centre = ball[i, :2]+f*(ball[i+1, :2]-ball[i, :2])
    error = float(np.linalg.norm(centre-[2.4, 0]))
    return dict(downward_crossing=True, centre_error_m=error,
                inside_aperture=bool(error < .105 and z[i:].min() < 3.041-.129))


def measure(model, targets, reference, profile):
    import mujoco as mj
    import numpy as np

    stride, solver, iterations = PROFILES[profile]
    model.opt.solver = mj.mjtSolver.mjSOL_CG if solver == "CG" else mj.mjtSolver.mjSOL_NEWTON
    model.opt.iterations = iterations
    model.opt.timestep = .002 / stride
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, 0)
    mj.mj_forward(model, data)
    q = np.empty_like(reference)
    q[0] = data.qpos
    stamps = np.empty(len(targets)+1)
    stamps[0] = time.perf_counter()
    for k, row in enumerate(targets, 1):
        data.ctrl[:] = row
        mj.mj_step(model, data, nstep=stride)
        q[k] = data.qpos
        stamps[k] = time.perf_counter()
    if (data.warning.number.any() or not np.isfinite(q).all()
            or abs(data.time-len(targets)*.002) > 1e-7):
        raise RuntimeError(f"Invalid integration in {profile}")
    costs_ms = np.diff(stamps)*1000
    wall = float(stamps[-1]-stamps[0])
    start = int(model.jnt_qposadr[model.joint("ball").id])
    ball = q[:, start:start+3]
    ball_ref = reference[:, start:start+3]
    joints = model.jnt_qposadr[model.actuator_trnid[:, 0]]
    root = int(model.jnt_qposadr[model.joint("floating_base_joint").id])
    pos = slice(root, root+3)
    return dict(
        simulated_s=data.time, wall_s=wall, rtf=data.time/wall,
        p99_ms=float(np.quantile(costs_ms, .99, method="higher")),
        max_ms=float(costs_ms.max()), over_2ms=int((costs_ms > 2).sum()),
        min_root_height_m=float(q[:, root+2].min()),
        max_root_error_m=float(np.linalg.norm(q[:, pos]-reference[:, pos], axis=1).max()),
        max_joint_angle_error_rad=float(abs(q[:, joints]-reference[:, joints]).max()),
        max_ball_error_m=float(np.linalg.norm(ball-ball_ref, axis=1).max()),
        **(aperture(ball) if ball_ref[:, 2].max() >= 3.041 else {}))


def main():
    import mujoco as mj
    import numpy as np

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trial", type=Path)
    p.add_argument("--profile", choices=(*PROFILES, "all"), default="all")
    p.add_argument("--repeat", type=int, default=3)
    p.add_argument("--out", type=Path)
    args = p.parse_args()
    root = args.trial.resolve()
    if not 1 <= args.repeat <= 50:
        p.error("Choose 1 to 50 repetitions")
    if args.out and (args.out.resolve().is_relative_to(root)
                     or args.out.resolve().is_relative_to(Path(__file__).resolve().parents[2])):
        p.error("Use a new report path outside the trial and checkout")
    meta = json.loads((root/"model.json").read_text())
    scene = root/"scene.xml"
    model = mj.MjModel.from_xml_path(str(scene))
    raw = (root/"targets.bin").read_bytes()
    targets = np.frombuffer(raw, "<f8").reshape(-1, model.nu)
    with np.load(root/"trajectory.npz", allow_pickle=False) as record:
        reference = record["qpos"]
        if (not np.array_equal(record["targets_rad"], targets)
                or not np.allclose(record["time_s"], .002*np.arange(len(targets)+1), atol=1.e-8, rtol=0)):
            raise ValueError("Control rows or timestamps differ from the reference")
    if (model.nu != 71 or meta["stride"] != 8 or meta["dt_control_s"] != .002
            or model.opt.timestep != .00025 or model.opt.iterations != 35
            or model.opt.solver != mj.mjtSolver.mjSOL_NEWTON
            or meta["backend_version"] != mj.__version__ or model.nkey < 1
            or reference.shape != (len(targets)+1, model.nq)
            or not np.isfinite(reference).all() or not np.isfinite(targets).all()):
        raise ValueError("Expected a finite native 71-axis trial with a matching MuJoCo version")
    results = dict(mujoco=mj.__version__, target_sha256=sha256(raw).hexdigest(),
                   scene_sha256=sha256(scene.read_bytes()).hexdigest(),
                   control_hz=500, command_count=len(targets), profiles={})
    for profile in (list(PROFILES) if args.profile == "all" else [args.profile]):
        stride, solver, iterations = PROFILES[profile]
        rows = [measure(model, targets, reference, profile) for _ in range(args.repeat)]
        summary = dict(dt_s=.002/stride, solver=solver, iterations=iterations,
                       median_rtf=statistics.median(r["rtf"] for r in rows),
                       worst_p99_ms=max(r["p99_ms"] for r in rows),
                       over_2ms=sum(r["over_2ms"] for r in rows),
                       trajectories=rows)
        results["profiles"][profile] = summary
        print(profile, json.dumps({k: v for k, v in summary.items() if k != "trajectories"}),
              json.dumps(rows[0]), flush=True)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("x") as stream:
            json.dump(results, stream, indent=2, allow_nan=False)
            stream.write("\n")


if __name__ == "__main__":
    main()
