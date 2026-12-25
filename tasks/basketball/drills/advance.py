"""Walk, accelerate, then jog while dribbling. One start state and one integration."""

import argparse
import hashlib
import json
import os
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

from build import AGENT, MODEL_SHA256, RIG, ROOT

if __name__ == "__main__":
    for var in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ[var] = "1"
sys.path.insert(0, str(AGENT))

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation
from harness.humanoid import bind_task, planning, write_targets
from harness.humanoid.model import inspect_scene
from gait import Config, Footframe, Plan, rot2
from kinematics import SIDES, base, smooth
from policy import ARM, Pattern, basic_arm, clipped, hand_keys


@dataclass
class Transition(Config):
    start: float = 0.424
    stop: float = 0.698
    step: float = 0.227
    stance: float = 0.104
    width: float = 0.147
    lean: float = 0.21
    roll: float = 0.036
    yaw: float = 0.071
    arm: float = 0.282
    ease: float = 0.064
    H: float = 0.008
    height: float = 0.735
    rise: float = 0.013
    stride: float = 0.237
    pace: float = 0.466
    tempo: float = 0.300
    airborne: float = 0.047
    count: int = 14
    walk: int = 4
    kick: float = 0.144
    blend: float = 0.32
    clearance: float = 0.052
    high: float = 0.060
    sm: float = 0.014
    glide: float = 0.26
    startX: float = -2.95
    startY: float = 0.0
    runheight: float = 0.681
    vert_bias: float = -0.06
    elbow: float = -0.022
    rush: float = 0.054
    swing_arm: float = 0.106
    recovery: float = 0.085

    @property
    def periods(self):
        return np.r_[[self.pace] * self.walk, [0.402, 0.344], [self.tempo] * (self.count - self.walk - 2)]

    @property
    def duration(self):
        return round((self.start + self.periods.sum() + self.stop) / self.H) * self.H


def pulse(t, centres, c):
    # Vertical motion under a non-negative GRF pulse with a free-fall plateau.
    P = c.tempo
    f = c.airborne
    d = np.abs(t[:, None] - centres[None, :]).min(1)
    h = np.minimum(d, P / 2)
    a = f / 2
    tr = c.blend * (P - f) / 2
    x = np.clip(h - a, 0, tr)
    y = np.maximum(0.0, h - a - tr)
    gain = P / ((P - f) * (1 - 0.5 * c.blend))
    fx = 0.25 * x * x + 0.5 * (np.cos(np.pi * x / tr) - 1) * (tr / np.pi) ** 2
    delta = 9.81 * (gain * (fx + 0.5 * y * (y + x)) - 0.5 * h * h)
    level = 9.81 * (
        gain * (0.25 * tr**2 - (tr / np.pi) ** 2 + 0.5 * (P / 2 - a - tr) * (P / 2 - a)) - 0.5 * (P / 2) ** 2
    )
    force = np.where(d < P / 2, gain * (0.5 - 0.5 * np.cos(np.pi * x / tr)), 1.0)
    return delta - level, force


class Advance(Plan):
    def __init__(self, m, c, b):
        self.m = m
        self.c = c
        self.d = mj.MjData(m)
        self.ids = [m.body(s + "_ankle_roll_link").id for s in SIDES]
        self.t = t = np.arange(round(c.duration / c.H) + 1) * c.H
        self.refs = r = np.tile(base(m), (len(t), 1))
        self.p = p = np.tile(
            [[c.startX, c.startY + c.width / 2, 0.03532], [c.startX, c.startY - c.width / 2, 0.03532]],
            (len(t), 1, 1),
        )
        self.R = R = np.tile([rot2(c.toe), rot2(-c.toe)], (len(t), 1, 1, 1))
        wl = np.full(len(t), 0.5)
        self.lift = np.zeros(len(t))
        self.act = []
        # Transitions between successive swing feet. Positive values mean double support.
        start = c.start + np.r_[0, np.cumsum(c.periods)]
        split = c.walk + 2
        overlap = np.r_[
            0.78 * c.start,
            np.full(c.walk, c.stance),
            0.063,
            0.021,
            np.full(c.count - split, -c.airborne),
            0.0,
        ]
        self.flight = start[split + 1 : c.count] + c.airborne / 2
        self.sprint = phase = smooth((t - start[c.walk] + 0.204) / (start[split] - start[c.walk] + 0.44))
        dest = c.startX
        for i in range(c.count):
            j = (i + c.lead) % 2
            a = start[i]
            end = start[i + 1] - overlap[i + 1]
            prev = 0.5 if i == 0 else 1 - j
            if overlap[i] >= 0:
                wl += (j - prev) * smooth((t - a + overlap[i]) / overlap[i])
            else:
                wl += (j - prev) * smooth((t - a) / (-overlap[i]))
            w = float(smooth((i - c.walk + 0.68) / 2.35))
            if i < c.count - 1:
                dest += (1.0 - w) * c.step + w * c.stride
            sx = p[-1, j, 0]
            f = np.clip((t - a) / (end - a), 0.0, 1.0)
            wave = np.sin(np.pi * f) ** 2
            blend = w * c.glide
            advance = (1 - blend) * smooth(f) + blend * (0.5 - 0.5 * np.cos(np.pi * f))
            p[:, j, 0] += (dest - sx) * advance
            p[:, j, 2] += wave * (c.clearance + w * (c.high - c.clearance))
            roll = (0.32 + 0.68 * w) * c.kick * wave * (1.0 + 1.13 * np.cos(np.pi * f))
            R[:, j] = R[:, j] @ Rotation.from_euler("y", roll[:, None]).as_matrix()
            self.lift += wave
            self.act.append([j, a, end, sx, dest])
        wl += (0.5 - j) * smooth((t - end) / (c.stop * 0.57))
        self.shares = shares = np.column_stack([wl, 1 - wl])
        self.weight = wl
        self.pt = p[:, :, :2].copy()
        self.pt[:, :, 0] += c.cop_x
        self.pt[:, 0, 1] -= c.cop_y
        self.pt[:, 1, 1] += c.cop_y
        self.target = (self.pt * shares[:, :, None]).sum(1)
        self.stance = [Footframe(*pair) for pair in zip(p, R)]
        self.phase = offset = (p[:, 0, 0] - p[:, 1, 0]) / (c.step + (c.stride - c.step) * phase)
        dz, self.force = pulse(t, self.flight, c)
        self.zdes = (
            (1.0 - phase) * (c.height + c.rise * self.lift)
            + phase * (c.runheight + c.vert * dz)
            + c.vert_bias
        )
        r[:, 0] = np.mean(p[:, :, 0], axis=1) - 0.029
        r[:, 1] = c.startY + 0.28 * (self.target[:, 1] - c.startY)
        r[:, 2] = self.zdes - c.vert_bias
        r[:, 19] = offset * (c.yaw - 0.012 * phase)
        r[:, 20] = gaussian_filter1d((1.0 - 2 * wl) * (c.roll - 0.009 * phase), c.ease / c.H)
        r[:, 21] = c.lean + c.rush * phase + 0.022 * (1.0 - self.lift)
        basic_arm(self)
        # Guard hand lowers slightly as the cadence builds. Elbow counter-swings on the opposite step.
        r[:, 22] = -0.214 + c.arm * offset - 0.052 * phase
        r[:, 23] = 0.35 - 0.076 * offset
        r[:, 24] = 0.036 + 0.045 * offset
        r[:, 25] = c.elbow - 0.152 * offset - phase * c.swing_arm
        r[:, 26] = 0.472 + 0.094 * offset
        stroke = (t - b.first) * 2 * np.pi / b.interval
        taper = 1 - smooth((t - b.strikes()[-1] - 0.140) / 0.279)
        r[:, 21] += b.torque * np.cos(stroke - 1.01) * taper
        r[:, 20] -= b.mod * np.cos(stroke + 0.784) * taper
        r[:, 19] += c.recovery * 0.24 * np.sin(stroke - 0.35) * taper
        r[:, 25] += 0.044 * np.sin(stroke + 0.423) * taper
        r[:, -7:-4] = [c.startX - 1.0, -2.0, 0.120]
        n = c.iters
        c.iters = 4
        self.preview()
        for _ in range(2):
            self.bind = hand_keys(self, b)
            self.preview()
        c.iters = n
        self.ff = self.efforts()
        self.u = planning.position_targets(m, r, self.ff, c.H, 0.002)
        if c.sm:
            self.u[:, :15] = gaussian_filter1d(self.u[:, :15], c.sm / 0.002, axis=0)
        for idx, cap in [(slice(43, 50), b.cap), (slice(0, 22), b.joint_cap)]:
            xy = self.u[:, idx]
            self.u[:, idx] = planning.rate_project(xy[None], xy, cap * 0.002)[0]
        self.u = self.u.astype("<f4").astype(float)


def synthesize(m, settings):
    """Plan the support, pelvis, torso and both arms, then apply sparse contact corrections."""
    plan = Advance(m, Transition(**settings["steps"]), Pattern(**settings["pattern"]))
    u = plan.u
    u[:, [4, 10]] = np.maximum(u[:, [4, 10]], np.float32(settings["clip_ankle"]))
    for impulse in settings["pulses"]:
        start, peak, end = [impulse[key] for key in ("start", "impact", "end")]
        knots = [start, peak - 12, peak + 18, end - 1]
        basis = CubicSpline(knots, np.eye(4)[:, 1:3], bc_type="clamped")(np.arange(start, end))
        ref = u[start:end, ARM]
        correction = basis @ np.asarray(impulse["parameters"]).reshape(2, 7)
        targets = planning.rate_project((ref + correction)[None], ref, settings["pulse_rate"] * 0.002)[0]
        u[start:end, ARM] = clipped(m, targets)
    # Limit numerical sensitivity of the penultimate right-to-left exchange.
    landing = settings["landing"]
    t = np.arange(len(u)) * 0.002
    phase = (t[:, None] - landing["centres_s"]) / landing["half_width_s"]
    shape = 0.5 + 0.5 * np.cos(np.pi * np.clip(phase, -1, 1))
    idx = [10, 11, 4, 5]
    u[:, idx] = (u[:, idx] + shape @ np.array(landing["offsets_rad"])).astype("<f4").astype(float)
    return plan.refs[0].copy(), u


def build_advance(model, out):
    xml = model.read_bytes()
    if hashlib.sha256(xml).hexdigest() != MODEL_SHA256:
        raise ValueError("Expected the O01 B model used to fit the contact corrections")
    config = ROOT / "advance.json"
    m = mj.MjModel.from_xml_string(xml.decode())
    names = [m.joint(i).name for i in m.actuator_trnid[:, 0]]
    if names != sum(json.loads(RIG.read_text())["groups"].values(), []):
        raise ValueError("Unexpected O01 joint order")
    q0, u = synthesize(m, json.loads(config.read_text()))

    def values(row):
        return " ".join(format(x, ".17g") for x in row)

    scene = ET.fromstring(xml)
    ET.SubElement(ET.SubElement(scene, "keyframe"), "key", name="home", qpos=values(q0), ctrl=values(u[0]))
    out.mkdir(exist_ok=False, parents=True)
    path = out / "scene.xml"
    path.write_text(ET.tostring(scene, encoding="unicode"))
    inspect_scene(RIG, path)
    targets = write_targets(out / "actions.npz", names, u, 0.002)
    files = [ROOT / f for f in ("advance.py", "build.py", "gait.py", "kinematics.py", "policy.py")]
    task = bind_task(
        out / "task.json",
        task_id="O01.advance",
        rig=RIG,
        scene=path,
        targets=targets,
        controller="G1 variable support schedule, whole-body inverse dynamics and contact pulses",
        sources=files + [Path(planning.__file__), model, config],
    )
    print(
        json.dumps(
            dict(
                manifest=str(task),
                samples=len(u),
                duration_s=0.002 * len(u),
                axes=m.nu,
                target_sha256=hashlib.sha256(u.astype("<f8").tobytes()).hexdigest(),
            )
        )
    )
    return task


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    build_advance(args.model, args.out)
