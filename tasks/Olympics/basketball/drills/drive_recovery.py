"""Design a two-foot recovery using centroidal pressure preview.
Only a nominal simulation and the G1 model enter this offline planner.
"""

import numpy as np
import mujoco as mj
from scipy.linalg import solve_banded
from scipy.ndimage import gaussian_filter1d
from scipy.interpolate import CubicSpline, PchipInterpolator
from scipy.spatial.transform import Rotation
from kinematics import legs, fk

SIDES = ("left", "right")
POLICY_START = 3500


class Feet:
    def __init__(self, p):
        self.pos = np.asarray(p.get("feet", [[0.100, 0.136], [0.235, -0.150]]))
        self.yaw = np.deg2rad(p.get("heading", [17.5, 10.5]))
        self.xyz = np.c_[self.pos, np.repeat(0.03531, 2)]
        self.rot = Rotation.from_euler("z", self.yaw[:, None]).as_matrix()

    def foot(self, side):
        j = SIDES.index(side)
        return self.xyz[j], self.rot[j]


def curve(t, reference):
    a = np.asarray(reference)
    return PchipInterpolator(a[:, 0], a[:, 1:], axis=0)(np.clip(t, a[0, 0], a[-1, 0])).reshape(len(t), -1)


def nominal(m, x, feet, p):
    t = np.arange(672, 927) * 0.01
    ref = x[np.minimum(np.arange(672, 927) * 5, 4450), 1 : 1 + m.nq].copy()
    ref[:, 7:78] = gaussian_filter1d(ref[:, 7:78], p.get("smooth", 3), axis=0)
    ref[:, 0] = p.get("x", 0.117)
    ref[:, 1] = p.get("y", -0.018)
    ref[:, 2] = curve(
        t,
        p.get(
            "z",
            [
                [6.7, 0.719],
                [7.08, 0.704],
                [7.22, 0.707],
                [7.46, 0.722],
                [7.88, 0.733],
                [8.40, 0.757],
                [8.95, 0.757],
            ],
        ),
    )[:, 0]
    rotation = curve(
        t,
        p.get(
            "rotation",
            [
                [6.7, 0.0, -2.0, 15.0],
                [7.16, 1.0, -2.0, 14.5],
                [7.6, 0.0, 1.5, 14.0],
                [8.4, 0.0, 0.0, 14.0],
            ],
        ),
    )
    ref[:, 3:7] = Rotation.from_euler("xyz", rotation, degrees=True).as_quat()[:, [3, 0, 1, 2]]
    if "waist" in p:
        ref[:, 19:22] = np.deg2rad(curve(t, p["waist"]))
    profile = curve(
        t,
        p.get(
            "cop",
            [
                [6.7, 0.30, 0.086],
                [7.15, 0.33, 0.096],
                [7.27, 0.46, 0.091],
                [7.45, 0.52, 0.073],
                [7.85, 0.5, 0.030],
                [8.38, 0.50, 0.025],
            ],
        ),
    )
    share, distance = profile.T
    feet_cop = feet.pos[None, :, :] + feet.rot[None, :, :2, 0] * distance[:, None, None]
    weights = np.c_[share, 1 - share]
    goal = np.sum(weights[:, :, None] * feet_cop, axis=1)
    return t, ref, goal, weights


def rne(m, d, refs, h):
    n = len(refs)
    rate = np.empty((n - 1, m.nv))
    for i in range(n - 1):
        mj.mj_differentiatePos(m, rate[i], h, refs[i], refs[i + 1])
    v = np.vstack([rate[0], (rate[:-1] + rate[1:]) / 2, rate[-1]])
    a = np.zeros_like(v)
    a[1:-1] = np.diff(rate, axis=0) / h
    result = np.empty_like(v)
    for i, q in enumerate(refs):
        fk(m, d, q)
        d.qvel[:] = v[i]
        d.qacc[:] = a[i]
        mj.mj_comVel(m, d)
        mj.mj_rne(m, d, 1, result[i])
        result[i, :3] += d.qacc[:3] * m.dof_armature[:3]
        result[i, 3:6] = d.xmat[1].reshape(3, 3) @ result[i, 3:6]
        result[i, 6:] += d.qacc[6:] * m.dof_armature[6:] + m.dof_damping[6:] * d.qvel[6:]
    return result, v


def pressure(ref, raw):
    x, y, z = ref[:, :3].T
    fx, fy, fz, mx, my, _ = raw[:, :6].T
    return np.c_[x * fz - z * fx - my, y * fz - z * fy + mx]


def preview(m, d, ref, feet, h, goal, p):
    n = len(ref)
    c = 0.68 / (9.81 * h * h)
    diag = np.vstack([np.full(n, -c), np.full(n, 1.0 + 2 * c), np.full(n, -c)])
    diag[1, [0, -1]] -= c
    trace = []
    for iteration in range(p.get("iterations", 7) + 1):
        for j, q in enumerate(ref):
            if iteration == 0 and j > 0:
                q[7:19] = ref[j - 1, 7:19]
            legs(m, d, q, feet, steps=6 if iteration == 0 else 4)
        raw, v = rne(m, d, ref, h)
        err = pressure(ref, raw) - goal * raw[:, 2, None]
        correction = solve_banded((1, 1), diag, err / (m.body_subtreemass[1] * 9.81))
        trace.append([abs(correction).max(), abs(err[35:-20]).max(), raw[35:-20, 2].min()])
        if iteration == p.get("iterations", 7):
            break
        ref[:, :2] -= np.clip(correction, -0.095, 0.095) * p.get("gain", 1.0)
    return raw, v, trace


def allocate(m, d, feet, ref, raw, weight):
    # Resolve free pelvis wrench with two resultant contact forces. Residual
    # yaw is a pair of opposed tangential forces at the pressure points.
    cop = pressure(ref, raw) / np.clip(raw[:, 2:3], 80, 900)
    efforts = raw[:, 6:21].copy()
    jac = np.empty((3, m.nv))
    bodies = [m.body(s + "_ankle_roll_link").id for s in SIDES]
    point = np.empty((len(ref), 2, 3))
    for k, q in enumerate(ref):
        fk(m, d, q)
        total = raw[k, :3]
        start = feet.pos
        offset = cop[k] - weight[k] @ start
        # Keep the two feet aligned with their individual forward axes.
        common = weight[k] @ feet.rot[:, :2, 0]
        forward = offset @ common / (common @ common)
        positions = start + feet.rot[:, :2, 0] * forward
        positions += cop[k] - weight[k] @ positions
        point[k] = np.c_[positions, [0.0, 0.0]]
        sep = positions[0] - positions[1]
        tau = raw[k, 5] - (cop[k, 0] - q[0]) * total[1] + (cop[k, 1] - q[1]) * total[0]
        split = np.r_[-sep[1], sep[0], 0.0] * (tau / (sep @ sep))
        for idx, b in enumerate(bodies):
            force = total * weight[k, idx] + split * (1 - 2 * idx)
            mj.mj_jac(m, d, jac, None, point[k, idx], b)
            efforts[k] -= force @ jac[:, 6:21]
    return efforts, point


def build(m, x, p):
    feet = Feet(p)
    t, ref, goal, weights = nominal(m, x, feet, p)
    d = mj.MjData(m)
    raw, v, trace = preview(m, d, ref, feet, 0.01, goal, p)
    torque, point = allocate(m, d, feet, ref, raw, weights)
    s = (np.arange(POLICY_START, 4450) + 0.5) * 0.002
    pos = CubicSpline(t, ref[:, 7:22])
    kp = m.actuator_gainprm[:15, 0]
    kd = -m.actuator_biasprm[:15, 2]
    u = pos(s) + (kd * pos(s, 1) + CubicSpline(t, torque)(s)) / kp
    return dict(
        t=t,
        q=ref[:, :78],
        v=v[:, :77],
        raw=raw[:, :21],
        offset=point,
        goal=goal,
        effort=torque,
        trace=np.array(trace),
        u=u,
    )
