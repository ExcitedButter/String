"""Check a rolling lift against the head and wrist meshes before committing it.

The forecast is private. The body positions and distances queried here are from
candidate futures integrated from a delayed ball observation and the controller's
own history. No distances are read from the running scene.
"""

import time
import numpy as np
import mujoco as mj
from mujoco.rollout import rollout
from pose_control import project
from drive_predictor import ARM

A, B, E = 3250, 3317, 3327


def pulses(rows):
    curve = np.zeros((B - A, 7))
    t = np.arange(A, B)

    def smooth(z):
        z = np.clip(z, 0.0, 1.0)
        return z * z * (3.0 - 2.0 * z)

    for axis, a, b, c, amplitude in rows:
        if not (
            0 <= axis < 7 and A <= a < b < c < B and np.isfinite(amplitude) and abs(amplitude) <= 0.04
        ):
            raise ValueError("Invalid lift candidate")
        curve[:, axis] += amplitude * smooth((t - a) / (b - a)) * smooth((c - t) / (c - b))
    return curve


def assess(m, d, y):
    head = m.geom("head_link_surface").id
    wrist = m.geom("right_wrist_yaw_link_surface").id
    ball = m.geom("leather").id
    minimal = np.full(2, 0.1)
    for state in y[(3270 - A) * 8 - 1 :: 2]:
        d.qpos[:] = state[1:158]
        mj.mj_fwdPosition(m, d)
        gaps = [mj.mj_geomDistance(m, d, ball, g, 0.1, None) for g in (head, wrist)]
        minimal = np.minimum(minimal, gaps)
    peak = float(abs(y[:, 207:214]).max())
    if not np.isfinite(minimal).all() or not np.isfinite(peak):
        raise ValueError("Nonfinite clearance forecast")
    return minimal, peak


def choose(p, bank, observed):
    clock = time.monotonic()
    pose = np.asarray(observed, dtype=float)
    if (
        pose.shape != (4, 7)
        or not np.isfinite(pose).all()
        or not np.allclose(np.linalg.norm(pose[:, 3:], axis=1), 1.0, rtol=0.0, atol=1.0e-6)
    ):
        raise ValueError("Expected four ball poses")
    frames = list(range(A - 8, A - 4))
    residual = p.predict(A, pose, dict(start=A, frames=frames))
    start = np.r_[p.d.time, p.d.qpos, p.d.qvel]
    warm = p.d.qacc_warmstart.copy()
    bounds = p.m.actuator_ctrlrange[ARM].T
    ref = p.u[A:B, ARM].copy()
    if not bank or bank[0]:
        raise ValueError("The first option must preserve the lift")
    rows = []
    best = None
    winner = None
    d = mj.MjData(p.m)
    for k, option in enumerate(bank):
        candidate = p.u[A:E].copy()
        if k:
            candidate[: B - A, ARM] = project(ref, pulses(option), *bounds, 0.01978)
        y, _ = rollout(p.m, p.scratch, start, np.repeat(candidate, 8, axis=0), initial_warmstart=warm)
        gap, speed = assess(p.m, d, y[0])
        height = float(abs(candidate[: B - A, ARM] - ref).max())
        clearance = float(min(gap))
        cost = (
            (max(0.0, 0.001 - clearance) / 0.00052) ** 2
            + (max(0.0, speed - 9.88) / 0.09) ** 2
            + 0.08 * (height / 0.018) ** 2
        )
        cost += 100 * float(clearance <= 0.00012) + 15 * float(speed > 9.985)
        rows.append(
            dict(
                head_m=float(gap[0]), wrist_m=float(gap[1]), peak_rad_s=speed, change_rad=height, cost=cost
            )
        )
        if best is None or cost < rows[best]["cost"]:
            best = k
            winner = candidate[: B - A, ARM].copy()
        if k == 0 and clearance >= 0.00030 and speed <= 9.985:
            break
    p.u[A:B, ARM] = winner
    return winner, dict(
        window=10,
        at=A,
        innovation_m=residual,
        selected=best,
        forecast=rows,
        peak_correction_rad=rows[best]["change_rad"],
        elapsed_s=time.monotonic() - clock,
    )
