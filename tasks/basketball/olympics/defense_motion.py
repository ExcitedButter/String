"""Open-loop support planning for an original second G1 with two W02 hands.

The defender uses individual ankle references, a turning free base and a
time-based arm contest. There is no observation of the ball and no opponent AI.
"""

from dataclasses import dataclass
from xml.etree import ElementTree as ET

import numpy as np
import mujoco as mj
from scipy.ndimage import gaussian_filter1d
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation

from kinematics import (
    base,
    legs,
    fingers,
    fk,
    smooth,
    SIDES,
    ARM_MIRROR,
    LEFT_ARM,
    RIGHT_ARM,
    LEFT_HAND,
    RIGHT_HAND,
)
from gait import Footframe
from harness.humanoid import planning
from olympic_motion import project, guard


def skeleton(xml):
    doc = ET.fromstring(xml)
    w = doc.find("worldbody")
    w.remove(w.find('body[@name="basketball"]'))
    doc.remove(doc.find("contact"))
    if doc.find("keyframe") is not None:
        doc.remove(doc.find("keyframe"))
    doc.set("model", "O01 / original on-ball defender")
    return ET.tostring(doc, encoding="unicode")


@dataclass(frozen=True)
class Spec:
    start: float = -1.0
    dx: float = 0.045
    dy: float = 0.148
    height: float = 0.683
    step: float = 0.039
    ankle: float = 0.03532
    travel: float = 0.87
    rise: float = 0.008
    bias: float = 0.012
    load: float = 0.026
    yaw: float = 1.0
    brace: float = 0.83
    turn: float = 1.0
    down: float = 0.022
    wind: float = 1.0
    tip: float = 0.0
    time: float = 0.0
    H: float = 0.016
    duration: float = 9.52
    iters: int = 11
    rate: float = 9.62
    margin: float = 0.018
    support: float = 0.8
    damp: float = 0.93
    toe: float = 0.14
    begin: float = 0.39


def kcurve(t, rows):
    x, y = zip(*rows)
    q = PchipInterpolator(x, y, axis=0)
    return q(np.clip(t, x[0], x[-1]))


def turn(t):
    return Rotation.from_euler("z", (np.pi + t)[:, None]).as_matrix()


def sequence(c):
    # begin, plant, ankle x, ankle y, heading about the inbound line
    return [
        (c.begin, 0.79, -0.818, -0.029, -0.081),
        (0.895, 1.274, -0.625, -0.325, 0.113),
        (1.377, 1.762, -0.428, -0.050, -0.086),
        (1.87, 2.264, -0.255, -0.295, 0.073),
        (2.396, 2.764, -0.102, 0.068, -0.143),
        (2.897, 3.240, 0.028, -0.104, 0.034),
        (3.317, 3.694, 0.054, 0.279, -0.251),
        (3.781, 4.112, -0.014, 0.143, -0.078),
        (4.195, 4.574, -0.036, 0.515, -0.181),
        (4.640, 5.056, -0.14, 0.371, 0.248),
        (5.211, 5.657, -0.313, 0.717, 0.417),
        (5.80, 6.299, -0.18, 0.599, 1.006),
        (6.446, 6.89, -0.476, 0.734, 1.064),
        (7.065, 7.493, -0.248, 0.483, 1.601),
        (7.65, 8.09, -0.495, 0.467, 1.551),
        (8.26, 8.757, -0.271, 0.328, 1.95),
    ]


def postures(c):
    return [
        (0, [0.0, 0.0, 0.0, 0.287, 0.0]),
        (0.66, [0.016, -0.05, 0.053, 0.277, 0.007]),
        (1.18, [-0.031, 0.04, -0.021, 0.336, 0.007]),
        (1.61, [0.036, 0.0, 0.042, 0.294, 0.013]),
        (2.19, [-0.056, 0.13, 0.082, 0.352, -0.004]),
        (2.535, [0.036, 0.018, 0.012, 0.313, 0.005]),
        (2.854, [-0.057, 0.04, 0.02, 0.382, -0.019]),
        (3.18, [-0.076, -0.158, -0.067, 0.368, 0.004]),
        (3.616, [-0.127, -0.197, -0.132, 0.31, 0.026]),
        (3.962, [-0.176, -0.126, -0.213, 0.363, 0.001]),
        (4.251, [-0.163, 0.121, -0.251, 0.284, 0.025]),
        (4.685, [-0.136, 0.314, -0.233, 0.34, 0.004]),
        (5.017, [0.022, 0.57, -0.229, 0.447, -c.down]),
        (5.469, [0.23, 0.72, -0.094, 0.332, -0.029]),
        (5.87, [0.514, 0.721, 0.088, 0.319, -0.021]),
        (6.367, [0.753, 0.608, 0.123, 0.227, 0.005]),
        (6.893, [1.03, 0.334, 0.059, 0.092, 0.024]),
        (7.26, [1.25, 0.206, 0.034, -0.117, 0.032]),
        (7.62, [1.454, 0.138, -0.041, -0.047, -0.012]),
        (8.11, [1.654, 0.53, -0.068, -0.126, -0.009]),
        (8.74, [1.757, 0.752, -0.082, -0.041, 0.023]),
        (9.35, [1.762, 0.723, -0.034, 0.167, 0.035]),
    ]


def posture(t, c):
    z = kcurve(t, postures(c))
    return z


def guards(t, c):
    wide = [-0.51, -1.01, -0.54, 0.78, 0.51, -0.02, -0.10]
    step = [-0.32, -0.827, -0.42, 0.71, 0.325, 0.08, -0.19]
    low = [-0.058, -0.654, -0.63, 0.91, 0.021, 0.123, 0.081]
    check = [-0.977, -0.716, -0.71, 0.936, 0.012, 0.078, -0.07]
    pressure = [-0.18, -0.615, -0.288, 0.84, -0.574, 0.21, -0.323]
    shake = [-0.36, -1.32, -0.75, 1.28, 0.686, -0.215, -0.32]
    drop = [0.232, -0.753, -0.804, 1.075, 0.21, -0.038, 0.024]
    lag = [0.186, -0.375, -0.513, 1.221, -0.36, 0.06, -0.165]
    reach = [-0.77, -0.88, -0.25, 0.55, 0.147, 0.08, -0.031]
    sweep = [-0.99, -1.43, -0.82, 1.29, 0.704, 0.061, 0.06]
    balance = [-0.40, -1.518, -0.71, 1.328, 0.35, 0.18, -0.220]
    contest = [-1.93, -0.702, -0.355, 0.824, 0.742, 0.104, -0.104]
    sky = [-2.14, -0.709, -0.45, 1.26, 1.01, -0.162, -0.074]
    rest = [0.106, -0.245, -0.122, 1.112, -0.19, 0.12, -0.04]
    tuck = [0.12, -0.335, -0.531, 0.51, -0.90, 0.14, -0.19]
    left = [
        (0, pressure),
        (0.56, step),
        (1.17, low),
        (1.78, step),
        (2.12, pressure),
        (2.61, check),
        (2.996, step),
        (3.368, drop),
        (3.808, lag),
        (4.235, tuck),
        (4.592, wide),
        (5.018, shake),
        (5.522, drop),
        (6.012, tuck),
        (6.476, reach),
        (6.961, contest),
        (7.345, sky),
        (7.701, contest),
        (8.285, check),
        (8.823, step),
        (9.42, rest),
    ]
    right = [
        (0, wide),
        (0.63, low),
        (1.258, check),
        (1.89, wide),
        (2.32, wide),
        (2.79, step),
        (3.20, pressure),
        (3.566, reach),
        (3.964, shake),
        (4.37, sweep),
        (4.815, balance),
        (5.223, drop),
        (5.712, lag),
        (6.285, step),
        (6.791, wide),
        (7.294, drop),
        (7.836, step),
        (8.227, wide),
        (8.942, low),
        (9.42, rest),
    ]
    return kcurve(t, left) * ARM_MIRROR, kcurve(t, right)


def inverse(m, d, q, dt):
    # Root angular velocities and generalized moments are in the pelvis frame.
    vel = np.zeros((len(q), m.nv))
    for k, i in enumerate(q):
        a = max(0, k - 1)
        b = min(len(q) - 1, k + 1)
        mj.mj_differentiatePos(m, vel[k], dt * (b - a), q[a], q[b])
    acc = np.gradient(vel, dt, axis=0, edge_order=2)
    tau = np.empty((len(q), m.nv))
    for k, p in enumerate(q):
        fk(m, d, p)
        d.qvel[:] = vel[k]
        d.qacc[:] = acc[k]
        mj.mj_comVel(m, d)
        mj.mj_rne(m, d, 1, tau[k])
    R = Rotation.from_quat(q[:, [4, 5, 6, 3]]).as_matrix()
    tau[:, 3:6] = np.einsum("tij,tj->ti", R, tau[:, 3:6])
    return tau


class Defender:
    def __init__(self, m, c):
        self.m = m
        self.d = mj.MjData(m)
        self.ids = [m.body(s + "_ankle_roll_link").id for s in SIDES]
        self.c = c
        self.t = t = np.arange(round(c.duration / c.H) + 1) * c.H
        p = self.feet = np.tile(
            [[c.start + 0.027, -0.295, c.ankle], [c.start - 0.027, -0.015, c.ankle]], (len(t), 1, 1)
        )
        heading = np.tile([c.toe, -c.toe], (len(t), 1))
        w = np.full(len(t), 0.5)
        pitch = np.zeros_like(heading)
        arc = np.zeros(len(t))
        prev = 0.5
        last = c.begin * 0.18
        for i, (a, b, x, y, yaw0) in enumerate(sequence(c)):
            j = 1 - i % 2
            a += c.time
            b += c.time
            r = np.clip((t - a) / (b - a), 0.0, 1.0)
            beta = 0.74 * smooth(r) + 0.26 * (0.5 - 0.5 * np.cos(np.pi * r))
            lift = np.sin(np.pi * r) ** 2
            pitch[:, j] += c.tip * lift * (2 * r - 1)
            arc += lift
            p[:, j, :2] += beta[:, None] * (np.r_[x, y] - p[-1, j, :2])
            p[:, j, 2] += lift * c.step
            heading[:, j] += beta * (yaw0 - heading[-1, j])
            w += (j - prev) * smooth((t - last) / (a - last))
            prev = j
            last = b
        w += (0.5 - prev) * smooth((t - last) / 0.372)
        self.shares = np.column_stack([w, 1 - w])
        p[:, :, 0] += c.dx
        p[:, :, 1] = -0.16 + (p[:, :, 1] + 0.16) * c.travel + c.dy
        R = (
            Rotation.from_euler("ZY", np.c_[(heading + np.pi).ravel(), pitch.ravel()])
            .as_matrix()
            .reshape(-1, 2, 3, 3)
        )
        self.stance = [Footframe(*pair) for pair in zip(p, R)]
        self.pt = p[:, :, :2].copy()
        self.pt += R[:, :, :2, 0] * c.load
        self.pt += R[:, :, :2, 1] * np.array([[-c.bias], [c.bias]])[None]
        self.target = (self.pt * self.shares[:, :, None]).sum(1)
        r = self.refs = np.tile(base(m), (len(t), 1))
        posture_t = posture(t, c)
        z = posture_t[:, 0] * c.turn
        r[:, 3:7] = Rotation.from_euler("z", (np.pi + z)[:, None]).as_quat()[:, [3, 0, 1, 2]]
        # First estimate, followed by pressure preview over the complete movement.
        heading = turn(z)
        r[:, :2] = p.mean(1)[:, :2] - 0.036 * heading[:, :2, 0]
        r[:, 2] = c.height + posture_t[:, 4] + c.rise * arc
        r[:, 19:22] = posture_t[:, 1:4] * [c.yaw, c.brace, c.wind]
        r[:, 20] += gaussian_filter1d(0.025 * (1 - 2 * w), 0.074 / c.H)
        r[:, LEFT_ARM], r[:, RIGHT_ARM] = guards(t, c)
        r[:, LEFT_HAND] = np.stack(
            [
                fingers(0.314 + 0.084 * np.sin(a * 4.7), 0.252 + q * 0.09, 1.65 + 0.24 * np.sin(a * 3.47))
                for a, q in zip(t, w)
            ]
        )
        r[:, RIGHT_HAND] = np.stack(
            [
                fingers(0.307 + 0.068 * np.sin(a * 5.26), 0.301 - q * 0.09, 1.65 - 0.22 * np.sin(a * 3.32))
                for a, q in zip(t, w)
            ]
        )
        self.err = []

    def track(self, first):
        for i, (q, stance) in enumerate(zip(self.refs, self.stance)):
            if first and i:
                q[7:19] = self.refs[i - 1, 7:19]
            legs(self.m, self.d, q, stance, steps=9 if first else 4)

    def preview(self):
        c = self.c
        m = self.m
        r = self.refs
        for i in range(c.iters):
            self.track(i == 0)
            forces = inverse(m, self.d, r, c.H)
            delta, err = planning.pressure_correction(
                r, forces, self.target, m.body_subtreemass[1], c.H, c.height
            )
            self.err.append(abs(err).max(0))
            r[:, :2] -= c.support * np.clip(delta, -0.08, 0.08)
        self.track(False)

    def control(self):
        m = self.m
        c = self.c
        d = self.d
        r = self.refs
        force = inverse(m, d, r, c.H)
        self.free = force[:, :6].copy()
        J = np.zeros((3, m.nv))
        for k, q in enumerate(r):
            fk(m, d, q)
            for j in range(2):
                a = self.shares[k, j]
                if a <= 1.0e-9:
                    continue
                mj.mj_jac(m, d, J, None, np.r_[self.pt[k, j], 0.0], self.ids[j])
                force[k, 6:18] -= (a * force[k, :3]) @ J[:, 6:18]
        dq = np.gradient(r[:, 7:78], c.H, axis=0)
        tau = force[:, 6:77] + c.damp * (
            m.dof_frictionloss[6:77] * np.tanh(dq / 0.14) + m.dof_damping[6:77] * dq
        )
        U = planning.position_targets(m, r, tau, c.H, 0.002)
        U[:, :15] = gaussian_filter1d(U[:, :15], 0.013 / 0.002, axis=0)
        project(m, U, c.rate, np.arange(71))
        self.u = guard(U, margin=c.margin, maxroll=0.248, first=0, last=len(U))
        return self.u


def generate(xml):
    """Build a defender at rest and 4,760 independent motor commands."""
    scene = skeleton(xml)
    m = mj.MjModel.from_xml_string(scene)
    plan = Defender(m, Spec())
    plan.preview()
    ctrl = plan.control()
    reset = plan.refs[0].copy()
    # This one-time shift is relative to the inbounds line used by the foot planner.
    reset[:2] += [0.056, 0.025]
    doc = ET.fromstring(scene)
    key = ET.SubElement(ET.SubElement(doc, "keyframe"), "key", name="home")
    for name, x in (("qpos", reset), ("qvel", np.zeros(m.nv)), ("ctrl", ctrl[0])):
        key.set(name, " ".join(format(y, ".17g") for y in x))
    return ET.tostring(doc, encoding="unicode"), reset, ctrl
