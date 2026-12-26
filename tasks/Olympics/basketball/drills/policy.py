"""O01 B policy. Whole-body design and deterministic reconstruction of contact pulses."""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from harness.humanoid.planning import position_targets, rate_project
from numpy import pi
from scipy.interpolate import CubicSpline

from gait import Config, Plan
from kinematics import (
    LEFT_ARM,
    LEFT_HAND,
    RIGHT_ARM,
    RIGHT_HAND,
    fingers,
    fk,
    palm,
    palm_ik,
    smooth,
    unit,
)


@dataclass
class Pattern:
    interval: float = 0.50
    first: float = 0.118
    strokes: int = 9
    fwd: float = 0.362
    away: float = 0.34
    high: float = 0.703
    depth: float = 0.121
    ahead: float = 0.029
    tilt: float = 0.031
    side: float = -0.01
    angle: float = -0.32
    speed: float = 1.52
    firstspeed: float = 1.76
    reach: float = 0.035
    curl: float = 0.31
    lag: float = 0.0
    rotation: float = 1.0
    elbow_penalty: float = 0.072
    lock: float = 0.080
    follow: float = 0.095
    body_x: float = 0.028
    ecc: float = 0.0
    harmonic: float = 0.0
    cap: float = 9.15
    mod: float = 0.021
    torque: float = 0.032
    joint_cap: float = 0.0

    def strikes(self):
        return np.around(self.first + self.interval * np.arange(self.strokes), 6)


def basic_arm(p):
    # Non-dribbling arm protects the ball while countering pelvis rotation.
    phase = p.phase
    r = p.refs
    r[:, LEFT_ARM] = np.array([-0.305, 0.42, -0.13, -0.305, 0.54, 0.035, 0.08])
    r[:, 22] += p.c.arm * phase
    r[:, 23] -= 0.078 * phase
    r[:, 24] += 0.055 * phase
    r[:, 25] -= 0.145 * phase
    r[:, LEFT_HAND] = np.stack(
        [fingers(0.51 + 0.174 * e, 0.30 + 0.106 * e, 1.14 + 0.18 * e) for e in phase]
    )
    r[:, RIGHT_ARM] = [-0.22, -0.64, -0.16, 0.44, -0.91, 0.11, -0.34]
    r[:, RIGHT_HAND] = fingers(0.31, 0.12, 1.36)
    r[:, 20] -= 0.036
    r[:, 21] += 0.032


def hand_keys(p, b):
    r = p.refs
    t = p.t
    m = p.m
    sample = CubicSpline(t, r)
    ts = b.strikes()
    x = sample(ts)[:, 0] + b.fwd
    x += b.body_x * sample(ts)[:, 19] / 0.091
    xdot = np.gradient(x, ts)
    goal = np.stack([x, -b.away + b.follow * sample(ts)[:, 1], np.full(len(ts), b.high)], axis=1)
    keys = []
    speeds = []
    err = []
    d = mj.MjData(m)
    J = np.zeros((6, m.nv))
    body = m.body("right_hand_C_MC").id
    for k, (tau, centre) in enumerate(zip(ts, goal)):
        q = sample(tau)
        q[RIGHT_HAND] = fingers(b.curl, 0.12, 1.4)
        normal = unit([b.tilt, b.side, -1.0])
        f = unit([1.0, b.angle, 0.0])
        point = centre + np.array([-b.ahead, 0.0, b.depth])
        angles = palm_ik(
            m,
            d,
            q,
            "right",
            point,
            normal,
            f,
            guess=np.array([-0.39, -0.62, -0.16, 0.52, -0.86, -0.05, -0.16]),
            orientation_weight=0.185,
            finger_weight=0.09,
        )
        fk(m, d, q)
        pos, axis, tangent = palm(d, "right")
        mj.mj_jac(m, d, J[:3], J[3:], pos, body)
        fixed = np.r_[sample(tau, 1)[:3], [0.0] * 3, sample(tau, 1)[7:-7], [0.0] * 6]
        fixed[49:56] = 0
        desire = np.array([xdot[k] + b.reach, 0.0, -b.speed if k else -b.firstspeed, 0.0, b.rotation, 0.0])
        mat = J[:, 49:56].copy()
        y = desire - J @ fixed
        mat[3:] *= b.lock
        y[3:] *= b.lock
        prior = np.diag([0.032, 0.033, 0.041, b.elbow_penalty, 0.036, 0.033, 0.038])
        vel = np.linalg.lstsq(np.vstack([mat, prior]), np.r_[y, np.zeros(7)], rcond=None)[0]
        keys.append(angles)
        speeds.append(vel)
        err.append(np.r_[pos - point, axis - normal])
    omega = 2 * pi / b.interval
    shape = CubicSpline(ts, np.stack(keys), bc_type="clamped")
    swing = CubicSpline(ts, np.stack(speeds), bc_type="clamped")
    f = np.clip(t, ts[0], ts[-1])
    phase = (t - ts[0] - b.lag) * omega
    # Finish with wrist return after the last stroke.
    gate = 1 - smooth((t - ts[-1] - 0.17) / 0.22)
    r[:, RIGHT_ARM] = shape(f) + (
        (np.sin(phase) * (1 - b.harmonic + b.harmonic * np.cos(phase)) + b.ecc * (np.cos(phase) - 1))
        / omega
        * gate
    )[:, None] * swing(f)
    amount = b.curl + 0.115 * np.sin(phase) - 0.044 * np.sin(2 * phase)
    r[:, RIGHT_HAND] = np.stack(
        [fingers(j, 0.09 + 0.11 * j, 1.34 + 0.13 * h) for j, h in zip(amount, np.cos(phase))]
    )
    r[:, -7:-4] = goal[0] + np.array([0.0, 0.0, 4.9 * b.first**2])
    return dict(ts=ts, goal=goal, v=xdot, angles=np.array(keys), dq=np.array(speeds), ikerr=np.array(err))


def design(m, c, b):
    initial = c.iters

    def upper(p):
        basic_arm(p)
        p.refs[:, 21] += b.torque * np.cos((p.t - b.first - 0.043) * 2 * pi / b.interval)
        p.refs[:, 20] -= b.mod * np.cos((p.t - b.first + 0.07) * 2 * pi / b.interval)

    c.iters = 4
    p = Plan(m, c, upper)
    for stage in range(2):
        keys = hand_keys(p, b)
        c.iters = 4
        p.preview()
    c.iters = initial
    p.ff = p.efforts()
    p.u = position_targets(m, p.refs, p.ff, c.H, 0.002)
    if b.cap > 0:
        xy = p.u[:, 43:50]
        p.u[:, 43:50] = rate_project(xy[None], xy, b.cap * 0.002)[0]
    if c.sm:
        from scipy.ndimage import gaussian_filter1d

        p.u[:, :15] = gaussian_filter1d(p.u[:, :15], sigma=c.sm / 0.002, axis=0)
    if b.joint_cap > 0:
        xy = p.u[:, :22]
        p.u[:, :22] = rate_project(xy[None], xy, b.joint_cap * 0.002)[0]
    p.u = p.u.astype("<f4").astype(float)
    p.bind = keys
    return p


ARM = slice(43, 50)


def clipped(m, u):
    return np.clip(u, *m.actuator_ctrlrange[ARM].T).astype("<f4").astype(float)


def synthesize(m, settings):
    """Regenerate every joint command from geometry and sparse controller parameters."""
    cfg = Config(**settings["steps"])
    pattern = Pattern(**settings["pattern"])
    plan = design(m, cfg, pattern)
    u = plan.u
    for pulse in settings["pulses"]:
        a, t, b = [pulse[k] for k in ("start", "impact", "end")]
        basis = CubicSpline([a, t - 12, t + 18, b - 1], np.eye(4)[:, 1:-1], bc_type="clamped")(
            np.arange(a, b)
        )
        raw = u[a:b, ARM]
        perturbed = raw + basis @ np.asarray(pulse["parameters"]).reshape(2, 7)
        u[a:b, ARM] = clipped(m, rate_project(perturbed[None], raw, settings["pulse_rate"] * 0.002)[0])
    if "recovery" in settings:
        # Restore after the running strike without exceeding the wrist speed budget.
        rec = settings["recovery"]
        a, b = rec["start"], rec["end"]
        raw = u[a:b, ARM]
        basis = CubicSpline(
            [0, 0.048, 0.123, 0.204, (b - a - 1) * 0.002], np.eye(5)[:, 1:-1], bc_type="clamped"
        )(np.arange(b - a) * 0.002)
        bend = raw + basis @ np.asarray(rec["correction"])
        u[a:b, ARM] = rate_project(bend[None], raw, 9.8 * 0.002)[0].astype("<f4").astype(float)
        last = settings["final_tap"]
        a = last["start"]
        w = len(u) - a
        basis = CubicSpline([0, 0.096, 0.184, (w - 1) * 0.002], np.eye(4)[:, 1:], bc_type="clamped")(
            np.arange(w) * 0.002
        )
        values = u[a:, ARM] + basis @ np.asarray(last["delta"])
        dx = np.arange(w)[:, None] * 9.56 * 0.002
        values = np.minimum.accumulate(values - dx, axis=0) + dx
        values = np.maximum.accumulate(values + dx, axis=0) - dx
        u[a:, ARM] = clipped(m, values)
    return plan.refs[0].copy(), u
