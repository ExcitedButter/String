"""Shared controls for the task-specific Sharpa tactile scenes."""
import argparse
from importlib import import_module
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tasks.tactile_paths import OWNER, output_folder

def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("names", nargs="+", choices=[*OWNER, "all"])
    args = parser.parse_args()
    if "all" in args.names and len(args.names) != 1:
        parser.error("choose all or individual scenes")
    for name in (OWNER if args.names == ["all"] else args.names):
        scene = import_module(f"tasks.{OWNER[name]}.tactile.scene")
        scene.SCENES[name]()


if __name__ == "__main__":
    run()
    raise SystemExit(0)

import mujoco
import numpy as np
from String_World.Tactile.mujoco import tm, pinch

CURL = dict(MCP_FE=1.35, PIP=1.5, DIP=0.9)
NAMES = [f.title() for f in tm.FINGERS]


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


def finish(name, title, subtitle, m, xml, rec, extra_label=None, tips=None, fps=50, notes=""):
    from Rendering.tactile import viz
    od = str(output_folder(name))
    os.makedirs(od, exist_ok=True)
    open(os.path.join(od, name + ".xml"), "w").write(xml)
    rec.save(os.path.join(od, "tacmap.npz"))
    t = np.array(rec.t); dep = np.array(rec.depth); F = np.array(rec.force); fn = F[:, :, 0]; ft = F[:, :, 1]; deform = np.array(rec.deform)
    ex = np.array(rec.extra) if extra_label else None
    viz.compose(os.path.join(od, name + ".mp4"), title, subtitle, rec.frames, t, deform, dep, fn, ft, np.array([mp[2] for mp in rec.hand.maps]), NAMES, ex, extra_label, fps=fps, tips=tips)
    S = dict(scene=name, title=title, notes=notes, duration_s=float(t[-1]), frames=len(t), fingertips={})
    for i, f in enumerate(tm.FINGERS):
        con = F[:, i, 3] > 0; nz = dep[:, i] > 0
        if not con.any() and not nz.any(): continue
        both = con & (fn[:, i] > 0.02)
        S["fingertips"][f] = dict(peak_normal_N=float(fn[:, i].max()), peak_tangential_N=float(ft[:, i].max()), peak_depth_mm=float(dep[:, i].max()), peak_level=int(deform[:, i].max()),
                                  frames_in_contact=int(con.sum()), corr_depth_force=float(np.corrcoef(dep[both, i], fn[both, i])[0, 1]) if both.sum() > 5 and dep[both, i].std() > 0 else None,
                                  corr_depth_mj_penetration=float(np.corrcoef(dep[con, i], F[con, i, 2])[0, 1]) if con.sum() > 5 and dep[con, i].std() > 0 else None,
                                  max_abs_depth_minus_mj_penetration_mm=float(np.abs(dep[con, i] - F[con, i, 2] * 1e3).max()) if con.any() else None,
                                  nonzero_map_without_contact_frames=int((nz & ~con).sum()), contact_without_map_frames=int((con & ~nz).sum()),
                                  max_force_in_contact_without_map_N=float(fn[con & ~nz, i].max()) if (con & ~nz).any() else 0.0)
    json.dump(S, open(os.path.join(od, "summary.json"), "w"), indent=1)
    for f, v in S["fingertips"].items():
        print("%-18s %-6s peak %.2f N normal, %.2f N tangential, depth %.2f mm (level %d), corr(depth, force) %s, map-without-contact %d, contact-without-map %d" % (
            name, f, v["peak_normal_N"], v["peak_tangential_N"], v["peak_depth_mm"], v["peak_level"], "%.3f" % v["corr_depth_force"] if v["corr_depth_force"] is not None else "n/a",
            v["nonzero_map_without_contact_frames"], v["contact_without_map_frames"]), flush=True)
    return S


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
