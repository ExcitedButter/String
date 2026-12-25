"""Optional helpers for designing a plan offline. No solver-state updates at runtime.

The preview uses a translating base with a fixed orientation and a flat floor.
Other free bodies and passive joints are left out of the drive map.
"""

import numpy as np


def rate_project(values, base, max_step):
    """Project batches of joint pulses between fixed endpoint position cones."""
    x = np.asarray(values, dtype=float).copy()
    base = np.asarray(base, dtype=float)
    if x.ndim != 3 or x.shape[1:] != base.shape or x.shape[1] < 2:
        raise ValueError("Expected [batch, time, joints] and matching base")
    if not (np.all(np.isfinite(x)) and np.all(np.isfinite(base)) and 0 < max_step < np.inf):
        raise ValueError("Expected finite pulses and a positive position increment")
    if np.any(abs(base[-1] - base[0]) > (len(base) - 1) * max_step + 1e-10):
        raise ValueError("Unreachable terminal command under rate constraint")
    x[:, 0] = base[0]
    x[:, -1] = base[-1]
    a = np.arange(x.shape[1])[None, :, None] * max_step
    x = np.minimum(x, base[0] + a)
    x = np.maximum(x, base[0] - a)
    x = np.minimum(x, base[-1] + a[:, ::-1])
    x = np.maximum(x, base[-1] - a[:, ::-1])
    top = np.minimum.accumulate(x - a, axis=1) + a
    top = np.minimum.accumulate((top + a)[:, ::-1], axis=1)[:, ::-1] - a
    bot = np.maximum.accumulate(x + a, axis=1) - a
    bot = np.maximum.accumulate((bot - a)[:, ::-1], axis=1)[:, ::-1] + a
    return (top + bot) / 2.0


def kinematics(model, data, q):
    import mujoco as mj

    data.qpos[:] = q
    mj.mj_kinematics(model, data)
    mj.mj_comPos(model, data)


def inverse_dynamics(model, data, refs, dt):
    """Required generalized forces of the free-base design before support allocation."""
    import mujoco as mj

    joints = model.actuator_trnid[:, 0]
    if (
        model.jnt_type[0] != mj.mjtJoint.mjJNT_FREE
        or np.any(model.jnt_type[joints] != mj.mjtJoint.mjJNT_HINGE)
        or np.any(model.actuator_trntype != mj.mjtTrn.mjTRN_JOINT)
        or np.any(refs[:, 3:7] != np.array([1.0, 0.0, 0.0, 0.0]))
    ):
        raise ValueError("Preview needs a leading free base with identity orientation and driven hinges")
    qa, va = model.jnt_qposadr[joints], model.jnt_dofadr[joints]
    velocity = np.gradient(refs, dt, axis=0, edge_order=2)
    acceleration = np.gradient(velocity, dt, axis=0, edge_order=2)
    effort = np.empty((len(refs), model.nv))
    data.qvel[:] = 0.0
    data.qacc[:] = 0.0
    for k, q in enumerate(refs):
        kinematics(model, data, q)
        data.qvel[:3] = velocity[k, :3]
        data.qvel[va] = velocity[k, qa]
        data.qacc[:3] = acceleration[k, :3]
        data.qacc[va] = acceleration[k, qa]
        mj.mj_comVel(model, data)
        mj.mj_rne(model, data, 1, effort[k])
    return effort


def pressure_correction(positions, efforts, target_xy, mass, dt, height, gravity=9.81):
    """Solve the tridiagonal pressure preview without dividing by vertical flight force."""
    from scipy.linalg import solve_banded

    if min(mass, dt, height, gravity) <= 0.0:
        raise ValueError("Preview parameters must be positive")
    x, y, z = positions[:, :3].T
    fx, fy, fz, mx, my = efforts[:, :5].T
    numerator = np.column_stack([x * fz - z * fx - my, y * fz - z * fy + mx])
    error = (numerator - target_xy * efforts[:, 2:3]) / (mass * gravity)
    scale = height / (gravity * dt**2)
    n = len(positions)
    bands = np.vstack([np.full(n, -scale), np.full(n, 1 + 2 * scale), np.full(n, -scale)])
    bands[1, [0, -1]] -= scale
    return solve_banded((1, 1), bands, error), error


def position_targets(model, refs, efforts, dt, control_dt):
    """Interpolate design poses with velocity damping and inverse dynamics compensation."""
    from scipy.interpolate import CubicSpline

    grid = np.arange(len(refs)) * dt
    count = round(grid[-1] / control_dt)
    if not np.isclose(count * control_dt, grid[-1], rtol=0.0, atol=1.0e-9):
        raise ValueError("Motion must end on the control grid")
    t = (np.arange(count) + 0.5) * control_dt
    columns = model.jnt_qposadr[model.actuator_trnid[:, 0]]
    angles = CubicSpline(grid, np.ascontiguousarray(refs[:, columns]), bc_type="clamped")
    kp = model.actuator_gainprm[:, 0]
    kd = -model.actuator_biasprm[:, 2]
    force = CubicSpline(grid, efforts, bc_type="natural")(t)
    desired = angles(t) + (force + kd * angles(t, 1)) / kp
    return np.clip(desired, *model.actuator_ctrlrange.T)
