"""Whole-body synthesis for a running crossover, a through-the-legs transfer, and a pull-up.

All splines below parameterize desired joint angles. Free coordinates are used
only in design-time kinematics and for the single initial condition.
"""

from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np
import mujoco as mj
from scipy.ndimage import gaussian_filter1d
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation

from kinematics import (
    base,
    fingers,
    fk,
    LEFT_ARM,
    RIGHT_ARM,
    LEFT_HAND,
    RIGHT_HAND,
    palm_ik,
    unit,
    SIDES,
    palm,
    smooth,
)
from gait import Footframe, Config, Plan
from advance import pulse, Transition
from harness.humanoid import planning
from harness.humanoid.planning import rate_project

DT = 0.002
G1 = np.r_[0:22, 43:50]


def project(m, u, rate=9.74, cols=G1):
    x = u[:, cols]
    lo, hi = m.actuator_ctrlrange[cols].T
    x = np.clip(x, lo + 1e-6, hi - 1e-6)
    u[:, cols] = rate_project(x[None], x, DT * rate)[0]
    return u


def key(t, seq):
    x, y = zip(*seq)
    return CubicSpline(x, y, bc_type="clamped")(np.clip(t, x[0], x[-1]))


def schedule(c):
    # swing side, start, land, foot position and yaw, clearance, kick
    p = []
    toe = c.toe0
    start = 0.484
    for i in range(6):
        a = start + 0.296 * i
        j = i % 2
        sign = 1 - 2 * j
        p.append((j, a, a + 0.343, 0.236 * (i + 1), 0.0705 * sign, sign * toe, 0.061, 0.155))
    x = 1.416 + c.rear
    w = c.split / 2
    c1 = 2.326
    end = c.plant
    tail = c.wind
    p.extend(
        [
            (0, c1, 2.702 - c.early, x, w + c.middle, c.back, 0.053, 0.068),
            (1, 2.788 - c.early, end, x + c.front, -w + c.middle, -c.flare, c.frontup, 0.07),
            (0, end + c.stance, 4.144, x + c.front + 0.164, c.after, toe, 0.061, 0.098),
            (1, 4.238, tail + 2.834, x + c.front + 0.376, -c.attack - 0.0705, -toe, 0.058, 0.092),
        ]
    )
    xx = x + c.front + 0.376
    for i in range(4):
        a = tail + 2.914 + i * 0.30
        j = i % 2
        sg = 1 - 2 * j
        p.append(
            (j, a, a + 0.351, xx + min(3, i + 1) * 0.221, sg * 0.0705 - c.attack, sg * toe, 0.065, 0.152)
        )
    return p


def foot_path(plan, h):
    """Find a load transfer across staggered footfalls with a ball-sized passage."""
    t = plan.t
    c = plan.c
    action = plan.act = schedule(h)
    p = plan.p = np.tile([[h.x0, h.y0 + 0.0705, h.heel], [h.x0, h.y0 - 0.0705, h.heel]], (len(t), 1, 1))
    angle = np.tile([h.toe0, -h.toe0], (len(t), 1))
    pitch = np.zeros_like(angle)
    lift = plan.lift = np.zeros(len(t))
    wl = np.full(len(t), 0.5)
    accel = []
    for i, (j, a, b, x, y, yaw, z, kick) in enumerate(action):
        prev = 1 - j if i else 0.5
        begin = action[i - 1][2] if i else a * 0.22
        if begin > a:
            accel.append((a + begin) / 2)
        start = min(begin, a)
        duration = abs(a - begin)
        if i == 6:
            start -= 0.012
            duration += 0.022
        if i == 8:
            f = (t - start) / duration
            f = (1 - h.share) * smooth(f) + h.share * np.clip(f, 0, 1)
            f += h.advance * 4 * f * (1 - f)
        else:
            f = smooth((t - start) / duration)
        wl += (j - prev) * f
        phase = np.clip((t - a) / (b - a), 0, 1)
        wave = np.sin(np.pi * phase) ** 2
        lift += wave
        mix = 0.24 if i < 6 or i >= 10 else 0.18
        s = (1 - mix) * smooth(phase) + mix * (0.5 - 0.5 * np.cos(np.pi * phase))
        dest = np.array([x + h.x0, y + h.y0])
        p[:, j, :2] += (dest - p[-1, j, :2]) * s[:, None]
        p[:, j, 2] += z * wave
        angle[:, j] += (yaw - angle[-1, j]) * s
        pitch[:, j] += kick * wave * (1 + 1.13 * np.cos(np.pi * phase))
        if i == 7:
            pitch[:, j] -= h.tip * wave
            angle[:, j] -= h.spread * wave
    wl += (0.5 - j) * smooth((t - b) / (0.698 * 0.57))
    plan.weight = wl
    plan.shares = np.column_stack([wl, 1 - wl])
    plan.pt = pt = p[:, :, :2].copy()
    pt[:, :, 0] += c.cop_x
    pt[:, 0, 1] -= c.cop_y
    pt[:, 1, 1] += c.cop_y
    pt[:, 0, 0] += h.shift * smooth((t - 2.745) / 0.32) * (1 - smooth((t - 3.476) / 0.25))
    pt[:, 1, 1] += h.over * 0.25 * smooth((t - 3.224) / 0.29) * (1 - smooth((t - 4.055) / 0.23))
    plan.target = (pt * plan.shares[:, :, None]).sum(1)
    plan.R = R = (
        Rotation.from_euler("ZY", np.c_[angle.ravel(), pitch.ravel()]).as_matrix().reshape(-1, 2, 3, 3)
    )
    plan.stance = [Footframe(*pair) for pair in zip(p, R)]
    plan.phase = (p[:, 0, 0] - p[:, 1, 0]) / 0.236
    c1 = Transition(tempo=0.296, airborne=0.047, blend=0.32)
    c2 = Transition(tempo=0.300, airborne=0.051, blend=0.32)
    dz1, f1 = pulse(t, np.array(accel[:5]), c1)
    dz2, f2 = pulse(t, np.array(accel[5:]), c2)
    dz = dz1 + 1.02 * dz2
    plan.force = f1 * f2
    hbase = key(
        t,
        [
            (2.05, 0.680),
            (2.33, 0.68),
            (2.61, h.low),
            (2.84, h.low + 0.005),
            (h.plant - 0.136, h.lift + 0.003),
            (h.plant, h.lift),
            (h.plant + 0.173 + h.drill, h.block),
            (3.622 + h.later, h.block + 0.006),
            (3.85, h.block + 0.001),
            (4.14, h.lift - 0.006),
            (4.42, 0.691),
            (4.692, 0.686),
            (4.867, 0.686),
        ],
    )
    hbase += h.bump * np.exp(-(((t - h.at) / 0.112) ** 2)) - h.lower * np.exp(
        -(((t - 3.684 - h.later) / 0.107) ** 2)
    )
    plan.zdes = hbase + dz - 0.06
    r = plan.refs
    r[:, :2] = p.mean(1)[:, :2]
    r[:, 0] -= 0.029
    r[:, 1] = 0.60 * r[:, 1] + 0.40 * plan.target[:, 1]
    r[:, 2] = plan.zdes + 0.06
    return r


def body(plan, h):
    """Phase trunk rotation and guard arm with the two transfer steps."""
    t, r = plan.t, plan.refs
    offset = plan.phase
    wl = plan.weight
    entry = smooth((t - 1.81) / 0.64)
    resume = smooth((t - 3.80) / 0.75)
    gate = entry * (1 - resume)
    phase = (t - 0.124) * np.pi * 2 / 0.51
    last = (t - h.wind - 0.294) * 2 * np.pi / 0.498
    roll = gaussian_filter1d(0.026 * (1 - 2 * wl), 0.074 / h.H)
    turn = h.yaw
    c = h.hit
    l = c + h.toL
    b = l + h.toR
    yaw = key(
        t,
        [
            (1.90, 0.0),
            (2.20, -0.025),
            (c - 0.13, turn * 0.6),
            (c + 0.095, turn),
            (l - 0.114, -h.approach),
            (l + 0.065, -h.approach),
            (b + 0.024, -h.turn),
            (b + 0.245, -h.turn * 0.63),
            (4.14, 0.044),
            (4.58, 0.0),
        ],
    )
    lean = key(
        t,
        [
            (2.0, 0.17),
            (c - 0.1, h.lean + 0.018),
            (c + 0.063, h.lean + 0.064),
            (l - 0.152, 0.167),
            (l + 0.052, 0.170),
            (b, 0.128),
            (b + 0.23, 0.154),
            (4.13, 0.229),
            (4.44, 0.17),
        ],
    )
    sway = key(
        t,
        [
            (2.0, 0.0),
            (c - 0.06, 0.071),
            (c + 0.14, 0.006),
            (l - 0.075, -0.108),
            (l + 0.046, -0.074),
            (b - 0.063, 0.082),
            (b + 0.195, 0.056),
            (4.18, 0.026),
            (4.51, 0.0),
        ],
    )
    r[:, 19] = (
        (0.062 - 0.012 * resume) * offset * (1 - gate) + yaw * gate + 0.008 * resume * np.sin(last - 0.35)
    )
    r[:, 20] = (
        (roll - 0.036 - 0.011 * np.cos(phase + 0.87)) * (1 - entry)
        + sway * gate
        + (0.017 / 0.026 * roll - 0.036 - 0.013 * np.cos(last + 0.784)) * resume
    )
    r[:, 21] = (
        (0.212 + 0.025 * (1 - plan.lift) + 0.021 * np.cos(phase - 0.53)) * (1 - entry)
        + lean * gate
        + (0.202 + 0.022 * (1.0 - plan.lift) + 0.027 * np.cos(last - 1.01)) * resume
    )
    r[:, LEFT_ARM] = [-0.305, 0.42, -0.13, -0.305, 0.54, 0.035, 0.08]
    r[:, 22] += offset * 0.300
    r[:, 23] -= offset * 0.078
    r[:, 24] += offset * 0.055
    r[:, 25] -= offset * 0.145
    r[:, 22] += resume * (0.039 - 0.015 * offset)
    r[:, 23] += resume * (-0.07 + 0.002 * offset)
    r[:, 24] += resume * (0.166 - 0.010 * offset)
    r[:, 25] += resume * (-0.023 + 0.044 * np.sin(last + 0.423) - 0.007 * offset)
    r[:, 26] += resume * (-0.068 + 0.094 * offset)
    r[:, RIGHT_ARM] = [-0.31, -0.63, -0.15, 0.41, -0.81, 0.03, -0.24]
    r[:, LEFT_HAND] = np.stack(
        [fingers(0.51 + 0.174 * e, 0.30 + 0.106 * e, 1.14 + 0.18 * e) for e in offset]
    )
    r[:, RIGHT_HAND] = fingers(0.31, 0.12, 1.36)
    # Ball is outside the design workspace during inverse dynamics.
    r[:, -7:-4] = [h.x0 - 1, -2.0, 0.120]
    plan.guard = r[:, LEFT_ARM].copy()


class Walk(Plan):
    def __init__(self, m, h, iters=5):
        self.m = m
        self.h = h
        self.d = mj.MjData(m)
        self.ids = [m.body(s + "_ankle_roll_link").id for s in SIDES]
        self.c = Config(H=h.H, iters=iters, friction=0.65, vert_bias=-0.06)
        self.t = np.arange(0.0, h.wind + 4.814, h.H)
        self.refs = np.tile(base(m), (len(self.t), 1))
        foot_path(self, h)
        body(self, h)

    def controls(self):
        self.ff = self.efforts()
        u = planning.position_targets(self.m, self.refs, self.ff, self.c.H, 0.002)
        u[:, :15] = gaussian_filter1d(u[:, :15], 0.014 / 0.002, axis=0)
        u[:, [4, 10]] = np.maximum(u[:, [4, 10]], -self.h.dorsum)
        self.u = project(self.m, u, rate=self.h.clip).astype("<f4").astype(float)
        return self.u


@dataclass
class Hit:
    time: float
    side: str
    xyz: list
    normal: list
    tangent: list
    speed: list
    prior: list
    bias: list
    curl: float = 0.31
    spin: float = 1.80
    duration: float = 0.50
    reg: float = 0.095


def strikes(plan, h):
    sample = CubicSpline(plan.t, plan.refs)

    def fn(t):
        return sample(t)[0] - 0.010 * sample(t)[19] / 0.091 + 0.362

    goal = []
    for i in range(5):
        a = 0.124 + 0.510 * i
        q = sample(a)
        y = h.y0 - 0.313 + 0.15 * (q[1] - h.y0)
        goal.append(
            Hit(
                a,
                "right",
                [fn(a), y, 0.697],
                [0.15, 0.06, -1.0],
                [1.0, -0.294, 0.0],
                [sample(a, 1)[0] + 0.164, 0.0, -2.52],
                [-0.39, -0.62, -0.16, 0.52, -0.86, -0.05, -0.16],
                [-0.026, 0, 0.121],
            )
        )
    # Lift the forearm earlier while the next foot crosses the floor.
    t = h.hit
    a = t + h.toL
    b = a + h.toR
    x1 = sample(t)[0] + 0.435
    xc = h.x0 + 1.416 + h.rear + h.front * 0.5
    yc = h.y0 + h.middle
    goal.append(
        Hit(
            t,
            "right",
            [x1, h.y0 - 0.245, 0.589],
            [-0.03, 0.395, -1.0],
            [1.0, -0.32, 0.0],
            [0.325, 1.32, -1.90],
            [-0.85, -0.52, -0.16, 1.2, -0.96, -0.11, -0.31],
            [-0.031, -0.043, 0.115],
            0.33,
            1.38,
            0.48,
        )
    )
    goal.append(
        Hit(
            a,
            "left",
            [xc + h.impact, yc + h.tapY, h.lowball],
            [h.corner, h.face, -1.0],
            [1.0, 0.45, 0.0],
            [-0.65 - h.coat, -h.shove, -h.down],
            [-0.81, 0.51, 0.20, 1.37, 0.98, -0.03, 0.16],
            [h.xp + 0.01, 0.050 + h.trace, 0.100 + h.under],
            0.33,
            1.09,
            0.48,
        )
    )
    goal.append(
        Hit(
            b,
            "right",
            [xc + h.outX, yc - h.outY, h.hyper],
            [0.407, 0.315, -1.0],
            [-0.36, -0.94, 0.0],
            [1.32, 0.68, -1.93],
            [0.32, -0.48, -0.58, 1.42, -0.51, -0.53, -0.88],
            [-0.048, -0.018, 0.117],
            0.305,
            1.32,
            0.48,
            0.066,
        )
    )
    for i in range(5):
        a = h.wind + 2.286 + 0.498 * i
        q = sample(a)
        y = h.y0 - h.attack - 0.316 + 0.22 * (q[1] - (h.y0 - h.attack))
        if i == 0:
            goal.append(
                Hit(
                    a,
                    "right",
                    [q[0] + 0.31, h.y0 - 0.480, 0.632],
                    [0.1, 0.08, -1.0],
                    [1.0, -0.55, 0.0],
                    [0.81, 0.03, -2.24],
                    [-0.25, -0.7, -0.145, 0.55, -0.71, -0.05, -0.27],
                    [-0.027, -0.008, 0.121],
                    0.31,
                    1.61,
                    0.505,
                )
            )
        else:
            goal.append(
                Hit(
                    a,
                    "right",
                    [fn(a), y, 0.701],
                    [0.117, 0.06, -1.0],
                    [1.0, -0.317, 0.0],
                    [sample(a, 1)[0] + 0.156, 0.0, -2.49],
                    [-0.39, -0.62, -0.16, 0.52, -0.86, -0.05, -0.16],
                    [-0.026, 0, 0.121],
                    0.31,
                    2.22,
                    0.498,
                    0.111,
                )
            )
    return goal


def impact(m, d, sample, h):
    """Match palm position, normal and velocity in a moving torso frame."""
    q = sample(h.time)
    vel = sample(h.time, 1)
    col = RIGHT_ARM if h.side == "right" else LEFT_ARM
    v = slice(col.start - 1, col.stop - 1)
    aim = np.array(h.xyz) + np.array(h.bias)
    n = unit(h.normal)
    angles = palm_ik(
        m,
        d,
        q,
        h.side,
        aim,
        n,
        np.asarray(h.tangent),
        guess=h.prior,
        orientation_weight=0.147,
        finger_weight=0.076,
    )
    fk(m, d, q)
    p, _, _ = palm(d, h.side)
    J = np.zeros((6, m.nv))
    mj.mj_jac(m, d, J[:3], J[3:], p, d.body(h.side + "_hand_C_MC").id)
    fixed = np.r_[vel[:3], np.zeros(3), vel[7:78], np.zeros(6)]
    fixed[v] = 0
    target = np.r_[h.speed, [0.0, h.spin, 0.0]]
    reg = np.diag([0.032, 0.033, 0.041, h.reg, 0.036, 0.033, 0.038])
    A = J[:, v].copy()
    y = target - J @ fixed
    lock = 0.068
    A[3:] *= lock
    y[3:] *= lock
    speed = np.linalg.lstsq(np.vstack([A, reg]), np.r_[y, np.zeros(7)], rcond=None)[0]
    return angles, speed


def arms(plan, h):
    d, m, t, r = plan.d, plan.m, plan.t, plan.refs
    sample = CubicSpline(t, r)
    hs = strikes(plan, h)
    plan.ts = np.array([hit.time for hit in hs])
    rows = []
    for hit in hs:
        angles, speed = impact(m, d, sample, hit)
        rows.append((angles, speed))
    index = np.array([i for i, hit in enumerate(hs) if hit.side == "right"])
    a = plan.ts[index]
    q, w = map(np.stack, zip(*(rows[i] for i in index)))
    # Move the idle hand back around the ball, covering the bounce with the other arm.
    mid = hs[6].time
    tt = np.insert(a, 6, mid)
    qq = np.insert(q, 6, [0.17, -0.73, -0.16, 0.196, -0.78, -0.165, -0.553], axis=0)
    ww = np.insert(w, 6, np.zeros(7), axis=0)
    centre = key(t, list(zip(tt, qq)))
    speed = key(t, list(zip(tt, ww)))
    period = np.interp(t, tt, np.r_[[0.510] * 5, 0.48, 0.471, 0.49, [0.498] * 5])
    phase = np.interp(t, tt, np.arange(len(tt)))
    phase = np.where(t > tt[-1], (t - tt[-1]) / period + len(tt) - 1, phase)
    phase = np.where(t < tt[0], (t - tt[0]) / period, phase)
    a = phase * 2 * np.pi
    wave = np.sin(a) * (0.82 + 0.18 * np.cos(a)) * period / (2 * np.pi)
    wave *= 1.0 - smooth((t - tt[-1] - 0.14) / 0.22)
    # Unwind from a transfer before accelerating the next forward tap.
    r[:, RIGHT_ARM] = centre + wave[:, None] * speed
    joint = rows[6]
    trigger = t - mid
    f = smooth((trigger + 0.55) / 0.385) * (1 - smooth((trigger - 0.135) / 0.428))
    a1 = trigger / 0.476 * 2 * np.pi
    pulse = np.sin(a1) * (0.85 + 0.15 * np.cos(a1)) * 0.476 / (2 * np.pi)
    hand = joint[0][None] + pulse[:, None] * joint[1]
    r[:, LEFT_ARM] = plan.guard + f[:, None] * (hand - plan.guard)
    r[:, LEFT_HAND] = np.stack([fingers(0.45 - 0.17 * e, 0.287 - 0.16 * e, 1.22 + 0.14 * e) for e in f])
    r[:, RIGHT_HAND] = np.stack(
        [
            fingers(0.31 + 0.115 * np.sin(x) - 0.044 * np.sin(2 * x), 0.124, 1.34 + 0.13 * np.cos(x))
            for x in a
        ]
    )
    for k in (RIGHT_ARM, LEFT_ARM):
        lo, hi = m.jnt_range[k.start - 6 : k.stop - 6].T
        r[:, k] = np.clip(r[:, k], lo + 0.016, hi - 0.016)


def guard(u, margin=0.010, maxroll=0.252, power=0.28, sigma=3.5, first=1120, last=2050):
    """Clip plantar/dorsiflexion and roll jointly to the fitted ankle work envelope."""
    out = u.copy()
    for col in [4, 10]:
        pair = out[first:last, col : col + 2]
        p = pair[:, 0]
        r = pair[:, 1]
        f = pair.copy()
        r[:] = np.clip(r, -maxroll, maxroll)
        side = abs(r)
        back = -0.22846 / 0.2618 + 0.14967 / 0.2618 * side + 1.16 * margin
        delta = np.maximum(0.0, back - p)
        r[:] -= np.sign(r) * np.minimum(np.abs(r), 0.14967 / 0.2618 * delta * power)
        p[:] = np.maximum(p, -0.22846 / 0.2618 + 0.14967 / 0.2618 * abs(r) + 1.16 * margin)
        p[:] = np.minimum(p, 0.13708 / 0.2618 - abs(r) - 1.42 * margin)
        pair[:] = f + gaussian_filter1d(pair - f, sigma, axis=0)
    return out.astype("<f4").astype(float)


def commands(times, kn):
    return CubicSpline(kn, np.eye(len(kn))[:, 1:-1], bc_type="clamped")(times)


def set_pulse(base, ix, basis, x, bounds, rate):
    ref = base[:, ix]
    cand = ref + basis @ np.asarray(x).reshape(-1, basis.shape[1], len(ix))
    output = rate_project(cand, ref, rate * 0.002)
    return np.clip(output, bounds[0] + 1.0e-6, bounds[1] - 1.0e-6).astype("<f4").astype(float)


def apply(m, u, r):
    a, b = r["a"], r["b"]
    ix = np.array(r["axes"], int)
    B = commands(np.arange(a, b), r["knots"])
    u[a:b, ix] = set_pulse(u[a:b], ix, B, r["params"], m.actuator_ctrlrange[ix].T, r["rate"])[0]


def retract(m, u, t0, pr, rate=9.66):
    # Outboard recovery creates the lane from the last floor contact to the gather.
    side, yaw, swing, delay, late = pr
    a = t0 + 31
    b = t0 + 279
    tt = np.arange(a, b)
    tau = (tt - t0) * 0.002
    edge = smooth((tau - 0.062) / (0.156 + delay))
    blend = edge * (1.0 - smooth((tau - 0.267 - delay) / (0.232 + late)))
    x = np.array([swing, side, yaw, 0.0, 0.0, 0.0, 0.0])[None] * blend[:, None]
    seed = u[a:b, 43:50]
    yy = rate_project((seed + x)[None], seed, rate * 0.002)[0]
    out = u.copy()
    lo, hi = m.actuator_ctrlrange[43:50].T
    out[a:b, 43:50] = np.clip(yy, lo, hi).astype("<f4").astype(float)
    return out


def approach(m, h, run, drive):
    """Couple each step to its impact frame before switching to the running stop."""
    p = Walk(m, h, iters=4)
    p.preview()
    for _ in range(2):
        arms(p, h)
        p.preview()
    p.controls()
    u = np.vstack([p.u[: round(h.wind / DT)], drive])
    stamp = DT * np.arange(len(u))
    w = smooth((stamp[: len(p.u)] - h.mixstart) / h.mixlen)
    u[: len(p.u)] = p.u + w[:, None] * (u[: len(p.u)] - p.u)
    w = smooth((stamp[: len(run)] - 1.45) / 0.535)
    u[: len(run)] = run + w[:, None] * (u[: len(run)] - run)
    project(m, u[715 : round((h.mixstart + h.mixlen + 0.01) * 500)], 9.83)
    return u.astype("<f4").astype(float)


def receive(m, raw, drive, c):
    """Start raising the off hand one bounce earlier than in the straight drive."""
    u = raw.copy()
    start = c.at - c.template_at
    times = np.arange(len(u) - start) * DT
    ref = drive[: len(times)]
    ref = np.vstack([ref, np.tile(ref[-1], (len(times) - len(ref), 1))])
    for i, j, t0, span in c.transition:
        w = smooth((times - t0) / span)
        k = np.flatnonzero(w > 0)
        u[start + k, i:j] += w[k, None] * (ref[k, i:j] - u[start + k, i:j])
    a, b = c.bound
    lo, hi = m.actuator_ctrlrange.T
    ix = np.arange(12, 71)
    x = np.clip(u[a:b, ix], lo[ix] + 1.0e-6, hi[ix] - 1.0e-6)
    u[a:b, ix] = rate_project(x[None], x, DT * c.speed)[0]
    return u.astype("<f4").astype(float)


def launch(m, raw, stop, j, ref):
    """Blend the brake into a shorter two-foot load while preserving the release clock."""
    start = stop + j.delay
    count = j.end - j.begin - j.short
    knot = j.begin + np.arange(count) + j.short * smooth(np.arange(count) / count)
    arc = CubicSpline(np.arange(len(ref)), ref, axis=0)(knot)
    cmd = np.concatenate([raw[:start], arc, ref[j.end :]])
    ti = np.arange(start, start + j.blend)
    mix = smooth((ti - ti[0]) / len(ti))
    cmd[ti, :12] += (1 - mix[:, None]) * (raw[ti, :12] - ref[j.begin, :12])
    project(m, cmd[start - 4 : start + count + 33], j.rate, np.arange(71))
    return cmd.astype("<f4").astype(float)


def place_pair(q, route):
    shifted = q.copy()
    for k in [0, -7]:
        shifted[k : k + 2] += [route["x0"], route["y0"]]
    return shifted


def compile_chain(m, run, drive, doc):
    """Rebuild every motor target. The fitted input file contains no simulated states."""
    h = SimpleNamespace(**doc["route"])
    u = guard(approach(m, h, run, drive), **doc["ankle"])
    for pulse_cfg in doc["bounces"]:
        apply(m, u, pulse_cfg)
    receive_cfg = SimpleNamespace(**doc["receive"])
    u = receive(m, u, drive, receive_cfg)
    apply(m, u, doc["high_bounce"])
    u = retract(m, u, receive_cfg.at, doc["recovery"])
    u = launch(m, u, receive_cfg.catch, SimpleNamespace(**doc["jump"]), drive)
    # Each fit was made after the previous fit and its range and slew projection.
    for pulse_cfg in doc["adjustments"]:
        apply(m, u, pulse_cfg)
    pad = (-len(u)) % 10
    return np.vstack([u, np.tile(u[-1], (pad, 1))])
