"""Biped gait design from sole coordinates, support schedule, and whole-body inertia.
All task-space paths here are references used to design joint targets offline.
The physical model contains no tracking constraints or moving bases.
"""

from dataclasses import dataclass

import mujoco as mj
import numpy as np
from harness.humanoid.planning import (
    inverse_dynamics,
    pressure_correction,
)

from kinematics import (
    ARM_MIRROR,
    LEFT_ARM,
    LEFT_HAND,
    RIGHT_ARM,
    RIGHT_HAND,
    SIDES,
    base,
    fingers,
    fk,
    legs,
    smooth,
)


@dataclass
class Config:
    pace: float = 0.5
    stance: float = 0.15
    width: float = 0.168
    step: float = 0.177
    height: float = 0.741
    rise: float = 0.010
    clearance: float = 0.043
    count: int = 7
    start: float = 0.46
    stop: float = 0.70
    lead: int = 0
    toe: float = 0.048
    cop_x: float = 0.031
    cop_y: float = 0.004
    lean: float = 0.18
    yaw: float = 0.091
    roll: float = 0.05
    arm: float = 0.245
    H: float = 0.01
    iters: int = 7
    friction: float = 0.65
    vert: float = 1.0
    vert_bias: float = -0.058
    vert_iter: float = 0.78
    preload: float = 1.0
    blend: float = 0.50
    shift: float = 0.0
    kick: float = 0.0
    ease: float = 0.0
    sm: float = 0.0
    glide: float = 0.0

    @property
    def swing(self):
        return self.pace - self.stance

    @property
    def duration(self):
        return round((self.start + self.count * self.pace + self.stop) / self.H) * self.H


def rot2(alpha):
    c, s = np.cos(alpha), np.sin(alpha)
    return np.array([[c, -s, 0.0], [s, c, 0], [0.0, 0.0, 1.0]])


class Footframe:
    def __init__(self, p, rot):
        self.p = p
        self.rot = rot

    def foot(self, side):
        j = int(side == "right")
        return self.p[j], self.rot[j]


class Plan:
    def __init__(self, m, c, upper=None):
        self.m = m
        self.d = mj.MjData(m)
        self.c = c
        self.t = t = np.arange(round(c.duration / c.H) + 1) * c.H
        self.refs = r = np.tile(base(m), (len(t), 1))
        self.ids = [m.body(s + "_ankle_roll_link").id for s in SIDES]
        self.p = p = np.tile([[0.0, c.width / 2, 0.03532], [0.0, -c.width / 2, 0.03532]], (len(t), 1, 1))
        self.R = R = np.tile([rot2(c.toe), rot2(-c.toe)], (len(t), 1, 1, 1))
        self.weight = wl = np.full(len(t), 0.5)
        self.lift = np.zeros(len(t))
        self.air = np.zeros((len(t), 2))
        self.act = []
        for i in range(c.count):
            j = (i + c.lead) % 2
            a = c.start + i * c.pace
            b = a + c.swing
            sx = p[-1, j, 0]
            ex = c.step * min(i + 1, c.count - 1)
            f = np.clip((t - a) / c.swing, 0, 1)
            p[:, j, 0] += (ex - sx) * (
                (1 - c.glide) * smooth(f) + c.glide * (0.5 - 0.5 * np.cos(np.pi * f))
            )
            wave = np.sin(np.pi * f) ** 2
            p[:, j, 2] += wave * c.clearance
            if c.kick:
                from scipy.spatial.transform import Rotation

                R[:, j] = (
                    R[:, j]
                    @ Rotation.from_euler(
                        "y", (c.kick * wave * (1 + 1.15 * np.cos(np.pi * f)))[:, None]
                    ).as_matrix()
                )
            self.lift += wave
            self.air[:, j] += wave
            prev = 0.5 if i == 0 else 1 - j
            ds = c.stance if i else c.start * 0.78
            if ds >= 0:
                wl += (j - prev) * smooth((t - a + ds) / max(1e-8, ds))
            else:
                wl += (j - prev) * smooth((t - a) / (-ds))
            self.act.append([j, a, b, sx, ex])
        wl += (0.5 - j) * smooth((t - b) / (c.stop * 0.56))
        self.shares = shares = np.array([wl, 1 - wl]).T
        self.zdes = None
        if c.stance < 0:
            # Peak COM height is at mid-flight. Transitions from loaded to ballistic
            # motion are designed using the net vertical acceleration, not ankle z.
            T = c.pace
            fly = -c.stance
            self.flight = c.start + np.arange(1, c.count) * T + fly * 0.5 + c.shift
            self.phase_time = dist = np.abs(t[:, None] - self.flight[None, :]).min(1)
            x = np.clip((dist - 0.5 * fly) / (0.5 * (T - fly)), 0.0, 1.0)
            # smooth shoulder from zero force through peak in mid support
            force = 0.5 - 0.5 * np.cos(np.pi * np.minimum(1.0, x / c.blend))
            factor = T / ((T - fly) * (1 - 0.5 * c.blend))
            self.force = np.where(dist < 0.5 * T, factor * force, 1.0)
            # integrate the symmetric, zero net impulse analytic pulse exactly
            r0 = np.clip(dist, 0, T / 2)
            d0 = fly / 2
            tr = c.blend * (T - fly) / 2

            def displacement(tau):
                h = np.clip(tau - d0, 0, tr)
                s = np.maximum(tau - d0 - tr, 0)
                f = 0.25 * h * h + 0.5 * (np.cos(np.pi * h / tr) - 1) * (tr / np.pi) ** 2
                return 9.81 * (factor * (f + 0.5 * s * (tr + s)) - 0.5 * tau * tau)

            self.zdes = c.height + c.vert_bias + c.vert * (displacement(r0) - displacement(T / 2))
        pts = p[:, :, :2].copy()
        pts[:, :, 0] += c.cop_x
        pts[:, 0, 1] -= c.cop_y
        pts[:, 1, 1] += c.cop_y
        self.pt = pts
        self.target = z = (pts * shares[:, :, None]).sum(1)
        self.stance = [Footframe(*pair) for pair in zip(p, R)]
        self.phase = phase = (p[:, 0, 0] - p[:, 1, 0]) / c.step
        r[:, 0] = np.mean(p[:, :, 0], axis=1) - 0.029
        r[:, 1] = 0.3 * z[:, 1]
        r[:, 2] = c.height + c.rise * self.lift if self.zdes is None else self.zdes - c.vert_bias
        r[:, 19] = phase * c.yaw
        r[:, 20] = (1 - 2 * wl) * c.roll
        if c.ease:
            from scipy.ndimage import gaussian_filter1d

            r[:, 20] = gaussian_filter1d(r[:, 20], sigma=c.ease / c.H)
        r[:, 21] = c.lean + 0.025 * (1 - self.lift)
        rest = np.array([-0.15, -0.27, -0.07, 0.34, -0.54, 0.14, 0.16])
        r[:, RIGHT_ARM] = rest
        r[:, LEFT_ARM] = rest * ARM_MIRROR
        r[:, 22] += phase * c.arm
        r[:, 50] -= phase * c.arm
        r[:, 25] -= phase * 0.07
        r[:, 53] += phase * 0.07
        r[:, LEFT_HAND] = r[:, RIGHT_HAND] = fingers(0.58, 0.24, 1.03)
        r[:, -7:-4] = np.array([-2.0, -2.0, 0.120])
        if upper is not None:
            upper(self)
        self.preview()

    def track(self, first):
        r = self.refs
        for i, (q, st) in enumerate(zip(r, self.stance)):
            if first and i:
                q[7:19] = r[i - 1, 7:19]
            legs(self.m, self.d, q, st, steps=9 if first else 4)

    def preview(self):
        m = self.m
        c = self.c
        r = self.refs
        self.err = []
        for i in range(c.iters):
            self.track(i == 0)
            if self.zdes is not None:
                offsets = []
                for q in r:
                    fk(m, self.d, q)
                    offsets.append(self.d.subtree_com[1, 2])
                diff = self.zdes - offsets
                r[:, 2] += c.vert_iter * np.clip(diff, -0.025, 0.025)
                self.track(False)
            e = inverse_dynamics(m, self.d, r, c.H)
            delta, err = pressure_correction(r, e, self.target, m.body_subtreemass[1], c.H, 0.68)
            self.err.append(abs(err).max(0))
            r[:, :2] -= 0.80 * np.clip(delta, -0.07, 0.07)
        self.track(False)

    def efforts(self):
        m = self.m
        d = self.d
        c = self.c
        r = self.refs
        effort = inverse_dynamics(m, d, r, c.H)
        self.rne = effort.copy()
        jac = np.zeros((3, m.nv))
        for i, q in enumerate(r):
            fk(m, d, q)
            F = effort[i, :3].copy()
            if self.zdes is not None:
                ratio = np.clip(self.force[i] * 3.0, 0.0, 1.0)
                F *= ratio
                F[2] = max(0.0, F[2]) * c.preload
            weights = self.shares[i]
            for j in [0, 1]:
                if weights[j] < 1.0e-9:
                    continue
                mj.mj_jac(m, d, jac, None, np.r_[self.pt[i, j], 0.0], self.ids[j])
                effort[i, 6:18] -= (F * weights[j]) @ jac[:, 6:18]
        values = effort[:, 6:-6]
        dq = np.gradient(r[:, 7:-7], c.H, axis=0)
        values += c.friction * (m.dof_frictionloss[6:-6] * np.tanh(dq / 0.14) + m.dof_damping[6:-6] * dq)
        return values
