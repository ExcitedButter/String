"""Reintegrate named actions independently and retain measured whole-body signals."""

import os
import shutil
import subprocess
import sys
from pathlib import Path

import mujoco as mj
import numpy as np

from harness.io import atomic_json, file_record, read_json
from .job import HERE, authorize_short
from .model import inspect_task
from .program import load_task


def native(m, info, u, states, root):
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, 0)
    mj.mj_forward(m, d)
    stride = info["stride"]
    base = m.joint(info["root_joint"]).id
    body = int(m.jnt_bodyid[base])
    feet = info["feet"]
    sites = {m.geom(name).id: j for j, side in enumerate(("left", "right")) for name in feet[side]}
    steps = len(u) * stride
    normals = np.zeros((steps, 2))
    centres = np.empty((steps, 3))
    soles = np.empty((steps, len(sites), 3))
    support_ids = list(sites)
    support_slot = {geom: i for i, geom in enumerate(support_ids)}
    site_normals = np.zeros((steps, len(sites)))
    ids = m.actuator_trnid[:, 0]
    qadr, vadr = m.jnt_qposadr[ids], m.jnt_dofadr[ids]
    actual = np.zeros((steps, m.nu))
    velocity = np.zeros_like(actual)
    applied = np.zeros_like(actual)
    wrench = np.zeros(6)
    records = []
    geo_names = [m.geom(i).name or ("geom-%d" % i) for i in range(m.ngeom)]
    errors = np.zeros(4)

    def check(k):
        time, pos, vel, force = np.split(states[k], [1, 1 + m.nq, 1 + m.nq + m.nv])
        return np.array(
            [
                abs(time[0] - d.time),
                abs(d.qpos - pos).max(),
                abs(d.qvel - vel).max(),
                abs(d.actuator_force - force).max(),
            ]
        )

    errors[:] = check(0)
    k = 0
    pd_gap = 0.0
    effort_lo, effort_hi = m.actuator_forcerange.T
    kp, kd = np.asarray(info["kp"]), np.asarray(info["kd"])
    for index, cmd in enumerate(u, 1):
        d.ctrl[:] = cmd
        for _ in range(stride):
            actual[k] = d.qpos[qadr]
            velocity[k] = d.qvel[vadr]
            request = kp * (cmd - actual[k]) - kd * velocity[k]
            mj.mj_step(m, d)
            # d.contact, geom_xpos and actuator_force refer to the beginning
            # of the substep. qpos and qvel now contain its end state.
            if d.xfrc_applied.any() or d.qfrc_applied.any() or not np.isfinite(d.qpos).all():
                raise ValueError("Unexpected force or nonfinite state")
            applied[k] = d.actuator_force
            pd_gap = max(pd_gap, float(abs(applied[k] - np.clip(request, effort_lo, effort_hi)).max()))
            centres[k] = d.subtree_com[body]
            soles[k] = d.geom_xpos[support_ids]
            for i, (a, b) in enumerate(d.contact.geom):
                mj.mj_contactForce(m, d, i, wrench)
                if wrench[0] <= 0:
                    continue
                j = sites.get(a)
                other = b
                if j is None:
                    j, other = sites.get(b), a
                if j is not None and m.body_weldid[m.geom_bodyid[other]] == 0:
                    normals[k, j] += wrench[0]
                    site_normals[k, support_slot[a if a in sites else b]] += wrench[0]
                else:
                    records.append(
                        [k, geo_names[a], geo_names[b], float(wrench[0]), float(d.contact.dist[i])]
                    )
            k += 1
        mj.mj_forward(m, d)
        errors[:] = np.maximum(errors, check(index))
    if k != steps or not np.isfinite(errors).all() or d.warning.number.any():
        raise ValueError("Incomplete or unstable integration")
    np.savez_compressed(
        root / "support.npz",
        time_s=np.arange(steps) * m.opt.timestep,
        normal_N=normals,
        normal_per_site_N=site_normals,
        com_m=centres,
        foot_geom_m=soles,
        foot_geom=[geo_names[i] for i in support_ids],
        angle_rad=actual,
        velocity_rad_s=velocity,
        applied_Nm=applied,
        joints=info["joints"],
    )
    atomic_json(
        root / "contacts.json",
        dict(
            fields=["tick", "geom_a", "geom_b", "normal_N", "gap_m"],
            scope="Positive native loads except foot contacts with the fixed world, recorded in support.npz",
            records=records,
            dt_s=float(m.opt.timestep),
        ),
        compact=True,
    )
    index = {name: i for i, name in enumerate(info["joints"])}
    speeds = np.max(np.abs(velocity), axis=0)
    peaks = {
        label: float(max(speeds[index[name]] for name in names)) for label, names in info["groups"].items()
    }
    span = np.ptp(np.vstack([actual, d.qpos[qadr]]), axis=0)
    excursions = {
        label: float(max(span[index[name]] for name in names)) for label, names in info["groups"].items()
    }
    qa = int(m.jnt_qposadr[base])
    xyz = states[:, 1 + qa : 4 + qa]
    motion = dict(
        root_displacement_m=(xyz[-1] - xyz[0]).tolist(),
        root_min_z_m=float(xyz[:, 2].min()),
        joint_excursion_rad=excursions,
        joint_group_speed_rad_s=peaks,
        max_abs_torque_Nm=float(abs(applied).max()),
        peak_speed_rad_s=float(abs(velocity).max()),
        support_impulse_Ns=(normals.sum(0) * m.opt.timestep).tolist(),
        zero_support_ms=float((normals.sum(1) == 0.0).sum() * m.opt.timestep * 1000),
    )
    metrics = dict(
        steps=k,
        time_error_s=errors[0].item(),
        qpos_error=errors[1].item(),
        qvel_error=errors[2].item(),
        boundary_torque_error_Nm=errors[3].item(),
        pd_error_Nm=pd_gap,
    )
    passed = bool(
        errors[0] < 1.0e-8 and errors[1] < 0.002 and errors[2] < 0.1 and errors[3] < 1.0 and pd_gap < 1.0e-6
    )
    return metrics, motion, passed


def main(path):
    root = Path(os.environ["H4D_RUN_DIR"])
    specification = read_json(root / "spec.json")
    gate = authorize_short(specification)
    if str(Path(path).resolve()) != gate["manifest"]:
        raise ValueError("Unexpected manifest")
    task, records = load_task(path)
    m, info, u = inspect_task(records)
    runtime = gate["runtime"]
    scene = next(r for r in records if r["role"] == "scene")
    shutil.copyfile(scene["path"], root / "scene.xml")
    if file_record(root / "scene.xml")["sha256"] != scene["sha256"]:
        raise ValueError("Bound scene changed")
    atomic_json(root / "model.json", info)
    u.tofile(root / "targets.bin")
    subprocess.run([runtime["node"], str(HERE / "session.mjs")], cwd=root, check=True)
    backend = read_json(root / "backend.json")
    if backend["target_sha256"] != file_record(root / "targets.bin")["sha256"]:
        raise ValueError("Unexpected control stream")
    states = np.fromfile(root / "states.bin", "<f8").reshape(len(u) + 1, 1 + m.nq + m.nv + m.nu)
    if not np.isfinite(states).all() or not np.allclose(
        states[:, 0], np.arange(len(u) + 1) * info["dt_control_s"], atol=1.0e-8, rtol=0.0
    ):
        raise ValueError("Bad state or clock")
    time, q, v, torque = np.split(states, [1, 1 + m.nq, 1 + m.nq + m.nv], axis=1)
    np.savez_compressed(
        root / "trajectory.npz",
        time_s=time[:, 0],
        qpos=q,
        qvel=v,
        boundary_torque_Nm=torque,
        targets_rad=u,
        joints=info["joints"],
    )
    metrics, motion, passed = native(m, info, u, states, root)
    result = dict(
        task_id=task["task_id"],
        controller=task["controller"],
        model=info["model"],
        numerically_verified=passed,
        axes=m.nu,
        duration_s=info["duration_s"],
        numerics=metrics,
        motion=motion,
        scope="simulation only, task grade separate",
    )
    atomic_json(root / "result.json", result)
    if not passed:
        raise ValueError("The independent native integration failed to reproduce the command run")


if __name__ == "__main__":
    main(sys.argv[1])
