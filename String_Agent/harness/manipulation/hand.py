"""Shared position commands and inverse kinematics for Sharpa Wave experiments."""
import mujoco
import numpy as np
from String_World.sensors.tactile.backends.mujoco import tm
from . import pinch

CURL = dict(MCP_FE=1.35, PIP=1.5, DIP=0.9)


def pose(fingers_out=("index",), thumb="tuck", **over):
    """Joint targets: the listed fingers straight, the others curled into the palm."""
    q = {n: 0.0 for n in tm.ACT[6:]}
    for f in ("index", "middle", "ring", "pinky"):
        if f not in fingers_out:
            for j, v in CURL.items(): q["%s_%s" % (f, j)] = v
    if thumb == "tuck": q.update(thumb_CMC_FE=0.2, thumb_MCP_FE=0.3, thumb_IP=0.3)
    q.update(over); return q


def minjerk(a):
    a = np.clip(a, 0.0, 1.0); return a * a * a * (10 - 15 * a + 6 * a * a)


class Script:
    """Keyframes (time, {actuator: target}); targets are interpolated with a minimum-jerk profile between keyframes."""

    def __init__(self, hand, d, keys):
        self.hand, self.d = hand, d; self.keys = sorted(keys, key=lambda k: k[0]); self.names = sorted({n for _, k in keys for n in k})
        self.tab = {}
        for n in self.names:
            ts = [t for t, k in self.keys if n in k]; vs = [k[n] for t, k in self.keys if n in k]; self.tab[n] = (np.array(ts), np.array(vs))

    def at(self, t, n):
        ts, vs = self.tab[n]
        if t <= ts[0]: return vs[0]
        if t >= ts[-1]: return vs[-1]
        i = np.searchsorted(ts, t) - 1; return vs[i] + (vs[i + 1] - vs[i]) * minjerk((t - ts[i]) / (ts[i + 1] - ts[i]))

    def __call__(self, t):
        for n in self.names: self.d.ctrl[self.hand.act[n]] = self.at(t, n)

    def start(self, m):
        """Put the hand at the first keyframe, at rest."""
        for n in self.names:
            v = self.at(0.0, n); self.d.qpos[self.hand.qadr[n]] = v; self.d.ctrl[self.hand.act[n]] = v
        self.d.qvel[:] = 0; mujoco.mj_forward(m, self.d)


def base_for(m, hand, finger, target, rpy, q):
    """Base x, y, z that put the centre of a fingertip pad at `target` for the given base angles and finger joints."""
    d = mujoco.MjData(m)
    for n, v in dict(q, roll=rpy[0], pitch=rpy[1], yaw=rpy[2], x=0, y=0, z=0).items(): d.qpos[hand.qadr[n]] = v
    mujoco.mj_forward(m, d); O, U = hand.rays(d, tm.FINGERS.index(finger)); c = O[np.argmin(np.linalg.norm(O - O.mean(0), axis=1))]
    return np.asarray(target) - c, -U.mean(0) / np.linalg.norm(U.mean(0))


# pad of an extended index finger facing +X with the finger pointing forward and down: base yaw pi, pitch 2.52
POKE = (0.0, 2.52, np.pi)
TABLE = '<geom name="table" type="box" size="0.35 0.35 0.01" pos="0.1 0 -0.01" rgba="0.80 0.74 0.66 1" friction="0.5 0.005 0.0001"/>'


# ------------------------------------------------------------------------------------------------ helpers for the other scenes
OPEN = {n: 0.0 for n in tm.ACT[6:]}
OPEN.update({"%s_MCP_FE" % f: -0.15 for f in ("middle", "ring", "pinky")})          # the three unused fingers held back, clear of the pinch


def lerp(A, B, a):
    return {k: A[k] + (B[k] - A[k]) * a for k in A}


def apply(hand, d, T):
    for k, v in T.items(): d.ctrl[hand.act[k]] = v


def start(m, hand, d, T):
    for k, v in T.items(): d.qpos[hand.qadr[k]] = v; d.ctrl[hand.act[k]] = v
    d.qvel[:] = 0; mujoco.mj_forward(m, d)


def press_pose(m, hand, finger, q, down=(0, 0, -1), toward=(1, 0, 0)):
    """Base rotation that points a pad's normal along `down` (the pad then presses that way), the hand reaching in along `toward`."""
    d = mujoco.MjData(m)
    for k, v in q.items(): d.qpos[hand.qadr[k]] = v
    mujoco.mj_kinematics(m, d); O, U = hand.rays(d, tm.FINGERS.index(finger)); n = -U.mean(0); n /= np.linalg.norm(n); c = O[np.argmin(np.linalg.norm(O - O.mean(0), axis=1))]
    R = pinch.frame(c, n, axis_world=down, approach_world=toward); return R


def press_targets(m, hand, finger, q, R, target):
    r, p, y = pinch.rpy(R); off, _ = base_for(m, hand, finger, target, (r, p, y), q)
    return dict(q, x=off[0], y=off[1], z=off[2], roll=r, pitch=p, yaw=y)


def jq(m, d, name):
    return float(d.qpos[m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)]])


def jdof(m, name):
    return m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)]


CAM_NEAR = 'pos="0.10 -0.30 0.22" xyaxes="1 0 0 0 0.42 0.91"'


def chain(prefix, n, seg, r, rgba, mass, bob=""):
    """A rope as n capsule links hanging along -z, joined by ball joints. Returns the nested bodies (first link's top at the parent's origin).
    MuJoCo's soft contact scales with the effective mass of the bodies in contact, so a half-gram link would sink straight through
    a pad tuned for hand-sized objects; the links therefore carry their own, stiffer contact setting (and take priority over the pad's)."""
    s = ""
    for k in range(n):
        s += ('<body name="%s%d" pos="0 0 %g"><joint name="%s%d" type="ball" damping="0.0006" stiffness="0.0008" armature="0.000002"/>'
              '<geom name="obj_%s%d" class="obj" type="capsule" fromto="0 0 0 0 0 %g" size="%g" rgba="%s" mass="%g" priority="1" solref="0.012 1" friction="1 0.005 0.0002"/>') % (prefix, k, 0 if k == 0 else -seg, prefix, k, prefix, k, -seg, r, rgba, mass)
    s += '<body pos="0 0 %g">%s</body>' % (-seg, bob) if bob else ""
    return s + "</body>" * n
