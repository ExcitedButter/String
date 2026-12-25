"""G1 whole-body pose synthesis and link-local W02 grasp frames."""

import mujoco as mj
import numpy as np
from harness.humanoid.planning import kinematics as fk
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

SIDES = ("left", "right")

LEFT_ARM = slice(22, 29)
RIGHT_ARM = slice(50, 57)
LEFT_HAND = slice(29, 50)
RIGHT_HAND = slice(57, 78)
ARM_MIRROR = np.array([1, -1, -1, 1, -1, 1, -1])
SYMMETRIC_LEG = np.array([1, -1, -1, 1, 1, -1])
PALM_POINT = np.array([0.016, 0, 0.057])
HAND_NAMES = ("thumb", "index", "middle", "ring", "pinky")


def unit(v):
    return np.asarray(v) / np.linalg.norm(v)


def fingers(curl=1.0, thumb=0.65, spread=1.0):
    # 5 thumb axes and 4 axes per remaining finger. Positive flexion closes both hands.
    result = [thumb, 0.05 + thumb * 0.12, 0.16 + 0.30 * curl, 0.065, 0.08 + 0.19 * curl]
    for i, opening in enumerate([-0.047, -0.012, 0.015, 0.045]):
        factor = (1.03, 1, 1.02, 1.06)[i]
        result.extend([0.36 * curl * factor, opening * spread, 0.37 * curl * factor, 0.245 * curl])
    return np.array(result)


def base(m, hip=(0, 0, 0.715), waist=(0, 0, 0)):
    q = m.qpos0.copy()
    q[:3] = hip
    q[7:13] = [-0.45, 0.10, 0.08, 0.88, -0.43, -0.10]
    q[13:19] = q[7:13] * SYMMETRIC_LEG
    q[19:22] = waist
    q[RIGHT_ARM] = [-0.45, -0.25, 0.12, -0.22, 0.5, 0, 0]
    q[LEFT_ARM] = q[RIGHT_ARM] * ARM_MIRROR
    q[LEFT_HAND] = q[RIGHT_HAND] = fingers()
    return q


def legs(m, d, q, stance, steps=9):
    """Solve both 6-axis leg chains for a pair of sole frames."""
    jac = np.zeros((6, m.nv))
    for side, j in zip(SIDES, (7, 13)):
        link = m.body(side + "_ankle_roll_link").id
        p, rot = stance.foot(side)
        for _ in range(steps):
            fk(m, d, q)
            omega = Rotation.from_matrix(rot @ d.xmat[link].reshape(3, 3).T).as_rotvec()
            delta = np.r_[p - d.xpos[link], omega]
            if np.linalg.norm(delta) < 2e-7:
                break
            mj.mj_jacBody(m, d, jac[:3], jac[3:], link)
            dq = np.linalg.solve(jac[:, j - 1 : j + 5], delta)
            q[j : j + 6] += dq / max(1, np.max(np.abs(dq)) / 0.32)
    return q


def palm(d, side):
    b = d.body(side + "_hand_C_MC")
    rot = b.xmat.reshape(3, 3)
    return b.xpos + rot @ PALM_POINT, rot[:, 0].copy(), rot[:, 2].copy()


def palm_ik(
    m,
    d,
    q,
    side,
    point,
    normal,
    direction,
    guess=None,
    orientation_weight=0.075,
    roll=None,
    finger_weight=0.04,
):
    """Seven-axis arm IK with a weak posture prior to resolve the redundant axis."""
    arm = LEFT_ARM if side == "left" else RIGHT_ARM
    b = m.body(side + "_hand_C_MC").id
    prior = np.array([-0.62, -0.42, 0.15, -0.05, 0.38, 0.07, 0.09])
    if side == "left":
        prior *= ARM_MIRROR
    normal = unit(normal)
    direction = unit(direction - np.dot(direction, normal) * normal)
    guess = prior if guess is None else np.array(guess)
    bounds = m.jnt_range[arm.start - 6 : arm.stop - 6].T.copy()
    if roll is not None:
        assert bounds[0, 1] < roll < bounds[1, 1]
        bounds[:, 1] = [roll - 1.0e-7, roll + 1.0e-7]
    jac = np.empty((6, m.nv))

    def value(z):
        q[arm] = z
        fk(m, d, q)
        p, n, forward = palm(d, side)
        return np.r_[
            p - point,
            orientation_weight * (n - normal),
            finger_weight * (forward - direction),
            0.002 * (z - guess),
            0.001 * (z - prior),
        ]

    def gradient(z):
        q[arm] = z
        fk(m, d, q)
        p, n, forward = palm(d, side)
        mj.mj_jac(m, d, jac[:3], jac[3:], p, b)
        dp = jac[:3, arm.start - 1 : arm.stop - 1]
        dw = jac[3:, arm.start - 1 : arm.stop - 1].T
        return np.vstack(
            (
                dp,
                orientation_weight * np.cross(dw, n).T,
                finger_weight * np.cross(dw, forward).T,
                0.002 * np.eye(7),
                0.001 * np.eye(7),
            )
        )

    res = least_squares(
        value, np.clip(guess, *bounds), jac=gradient, bounds=bounds, max_nfev=70, ftol=1e-10, gtol=1e-9
    )
    q[arm] = res.x
    return res.x


def smooth(t):
    x = np.clip(t, 0.0, 1.0)
    return x**3 * (10 + x * (-15 + x * 6))
