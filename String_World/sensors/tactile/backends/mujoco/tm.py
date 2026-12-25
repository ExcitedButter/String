"""Sharpa Wave hand in MuJoCo with Tacmap fingertip sensing (deform maps, arXiv:2602.21625).

The hand is Sharpa's official float-base MJCF (wave_01, right hand, 6 base + 22 finger position actuators). Two meshes are
replaced so that the collision pads are the surface Sharpa's sensor maps are defined on:
  fingers: `elastomer.STL` (the maps lie on it to 0.001 mm) instead of the older `elastomer_HB1_4F.STL` the MJCF names;
  thumb:   no mesh in Sharpa's repository matches the thumb map (the HB1 thumb pad is 1.2 mm off), so the pad is the convex
           hull of the map's own surface, thickened 4 mm inward.
MuJoCo collides the convex hull of a mesh geom, and its soft contact (the MJCF's elastomer solref) lets an object sink into
the pad; Tacmap measures that: one ray per pixel from the pad surface along the inward normal, the depth at which the ray
leaves the object, zero unless the pixel starts inside it; Sharpa's quantisation and blur. Objects are MuJoCo primitive
geoms (box, sphere, capsule, cylinder), intersected in closed form; `mj_ray` is used only as an independent check."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World/paths.py").is_file())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import os, re
import numpy as np
from time import perf_counter_ns

import mujoco
from scipy.spatial import ConvexHull
from String_World.sensors.tactile.tacmap import load_sensor_map, deform_map, capsule_exit, _sphere_exit, RES

HERE = os.path.dirname(os.path.abspath(__file__))
WAVE = (_sw.WAVE)
HAND_XML = WAVE + "/sharpa_wave_float_base_urdf_usd/right_sharpa_wave_with_float_base/right_sharpa_wave_with_float_base.xml"
MESHDIR = WAVE + "/right_sharpa_wave/meshes/"
FINGERS = ("thumb", "index", "middle", "ring", "pinky")
ACT = ["x", "y", "z", "roll", "pitch", "yaw", "thumb_CMC_FE", "thumb_CMC_AA", "thumb_MCP_FE", "thumb_MCP_AA", "thumb_IP"] + \
      ["%s_%s" % (f, j) for f in ("index", "middle", "ring") for j in ("MCP_FE", "MCP_AA", "PIP", "DIP")] + \
      ["pinky_CMC", "pinky_MCP_FE", "pinky_MCP_AA", "pinky_PIP", "pinky_DIP"]


def thumb_pad_mesh():
    """The thumb pad as the convex hull of Sharpa's thumb map, 4 mm thick. Returns the OBJ path."""
    path = os.path.join(HERE, "assets", "thumb_pad_from_map.obj")
    if not os.path.exists(path):
        P, N, valid = load_sensor_map("TH"); p = P[valid]; n = N[valid]
        pts = np.vstack([p, p - 0.004 * n]); h = ConvexHull(pts); use = np.unique(h.simplices); remap = -np.ones(len(pts), int); remap[use] = np.arange(len(use))
        c = pts[use].mean(0)
        with open(path, "w") as f:
            for v in pts[use]: f.write("v %.9f %.9f %.9f\n" % tuple(v))
            for s in h.simplices:
                a, b, d = pts[s]; s = s if np.dot(np.cross(b - a, d - a), a - c) > 0 else s[::-1]
                f.write("f %d %d %d\n" % tuple(remap[s] + 1))
    return path


def hand_xml():
    """Sharpa's float-base hand MJCF with absolute mesh paths and the two pad meshes replaced: (assets+defaults, body, actuators+contact)."""
    s = open(HAND_XML).read()
    s = s.replace('file="elastomer_HB1_4F.STL"', 'file="elastomer.STL"').replace('file="elastomer_HB1_TH.STL"', 'file="%s"' % thumb_pad_mesh())
    # the floating base stands in for an arm: Sharpa's 10 N m/rad on its three rotations lets the hand tip over under a
    # fingertip load of a few newtons, so they are stiffened; the 22 finger actuators keep Sharpa's calibrated gains
    s = re.sub(r'(joint="right_(?:roll|pitch|yaw)_joint" )kp="10"', r'\1kp="600"', s)
    s = re.sub(r'file="(?!/)([^"]+)"', lambda m: 'file="%s%s"' % (MESHDIR, m.group(1)), s)
    asset = re.search(r"<asset>(.*?)</asset>", s, re.S).group(1); default = re.search(r"<default>(.*)</default>\s*<worldbody>", s, re.S).group(1)
    body = re.search(r"<worldbody>(.*)</worldbody>", s, re.S).group(1)
    act = re.search(r"<actuator>(.*?)</actuator>", s, re.S).group(1); con = re.search(r"<contact>(.*?)</contact>", s, re.S).group(1)
    return asset, default, body, act, con


def build(world="", asset="", default="", actuator="", extra="", timestep=0.002, hand_pos="0 0 0", gravity="0 0 -9.81", cam='pos="0.35 -0.35 0.3" xyaxes="0.7 0.7 0 -0.3 0.3 0.9"'):
    """A scene: the hand plus task bodies. Task geoms that the pads should feel are named obj_*."""
    ha, hd, hb, hact, hcon = hand_xml()
    hb = hb.replace('<body name="right_sharpa_wave_with_float_base" pos="0 0 0">', '<body name="right_sharpa_wave_with_float_base" pos="%s">' % hand_pos)
    xml = """<mujoco model="tactile_scene">
  <compiler angle="radian"/>
  <option timestep="%g" gravity="%s" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <visual><global offwidth="1280" offheight="960"/><quality shadowsize="4096"/><headlight ambient="0.35 0.35 0.35" diffuse="0.55 0.55 0.55" specular="0.1 0.1 0.1"/>
    <map znear="0.005"/></visual>
  <asset>%s
    <texture type="skybox" builtin="gradient" rgb1="0.93 0.94 0.96" rgb2="0.74 0.78 0.84" width="256" height="256"/>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.86 0.87 0.89" rgb2="0.80 0.81 0.84" width="256" height="256"/>
    <material name="grid" texture="grid" texrepeat="12 12" reflectance="0.05"/>
    %s</asset>
  <default>%s
    <default class="obj"><geom group="2" condim="4" friction="0.5 0.005 0.0002"/></default>
    %s</default>
  <worldbody>
    <light pos="0.3 -0.4 0.9" dir="-0.3 0.4 -0.9" diffuse="0.5 0.5 0.5"/>
    <camera name="main" %s/>
    %s
    %s
  </worldbody>
  <actuator>%s
    %s</actuator>
  <contact>%s</contact>
  %s
</mujoco>""" % (timestep, gravity, ha, asset, hd, default, cam, hb, world, hact, actuator, hcon, extra)
    return mujoco.MjModel.from_xml_string(xml), xml


class Hand:
    """Actuator indexing, fingertip sensors and contact forces of the hand in a compiled scene."""

    def __init__(self, m, pad_friction=None):
        self.m = m
        self.act = {n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, "right_%s%s_ctrl" % (n, "_joint" if n in ACT[:6] else "")) for n in ACT}
        self.qadr = {n: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "right_%s%s" % (n, "_joint" if n in ACT[:6] else ""))] for n in ACT}
        self.pad = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "right_%s_elastomer" % f) for f in FINGERS]
        self.objs = [g for g in range(m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("obj_")]
        if pad_friction is not None:
            for g in self.pad: m.geom_friction[g, 0] = pad_friction
        self.maps = []
        for f, g in zip(FINGERS, self.pad):
            P, N, valid = load_sensor_map("TH" if f == "thumb" else "4F"); mid = m.geom_dataid[g]
            # MuJoCo re-centres a mesh: its stored vertices are R^T (v - pos) with (pos, quat) = mesh_pos, mesh_quat
            R = np.zeros(9); mujoco.mju_quat2Mat(R, m.mesh_quat[mid]); R = R.reshape(3, 3)
            self.maps.append(((P[valid] - m.mesh_pos[mid]) @ R, N[valid] @ R, valid))

    def set(self, d, **targets):
        for k, v in targets.items(): d.ctrl[self.act[k]] = v

    def rays(self, d, i):
        """Ray starts and inward directions of fingertip i in the world."""
        p, n, _ = self.maps[i]; g = self.pad[i]; X = d.geom_xmat[g].reshape(3, 3)
        return p @ X.T + d.geom_xpos[g], -(n @ X.T)

    def forces(self, d):
        """Per fingertip: normal force (N), tangential force (N), deepest MuJoCo penetration (m), number of contacts, against obj_* geoms."""
        out = np.zeros((5, 4)); f6 = np.zeros(6)
        for c in range(d.ncon):
            con = d.contact[c]
            for i, g in enumerate(self.pad):
                other = con.geom2 if con.geom1 == g else con.geom1 if con.geom2 == g else -1
                if other < 0 or other not in self.objs: continue
                mujoco.mj_contactForce(self.m, d, c, f6)
                out[i, 0] += f6[0]; out[i, 1] += np.hypot(f6[1], f6[2]); out[i, 2] = max(out[i, 2], -con.dist); out[i, 3] += 1
        return out

    def sense(self, d, i):
        """Tacmap depth (m) per valid pixel of fingertip i against the obj_* geoms; None if nothing is near."""
        g = self.pad[i]; near = [o for o in self.objs if np.linalg.norm(d.geom_xpos[o] - d.geom_xpos[g]) < self.m.geom_rbound[o] + 0.03]
        if not near: return None
        O, U = self.rays(d, i); depth = np.zeros(len(O))
        for o in near: depth = np.maximum(depth, geom_exit(self.m, d, o, O, U))
        # a ray that leaves one part of a compound object inside another part goes on (the T is two boxes)
        if len(near) > 1:
            for _ in range(2):
                idx = np.nonzero(depth > 0)[0]
                if len(idx) == 0: break
                Q = O[idx] + (depth[idx] + 1e-7)[:, None] * U[idx]; more = np.zeros(len(idx))
                for o in near: more = np.maximum(more, geom_exit(self.m, d, o, Q, U[idx]))
                depth[idx] += np.where(more > 0, more + 1e-7, 0.0)
        return depth if depth.max() > 0 else None


def geom_exit(m, d, g, O, U):
    """For rays starting inside primitive geom g: the distance at which each leaves it (0 for rays starting outside)."""
    X = d.geom_xmat[g].reshape(3, 3); o = (O - d.geom_xpos[g]) @ X; u = U @ X; s = m.geom_size[g]; t = m.geom_type[g]; out = np.zeros(len(O))
    G = mujoco.mjtGeom
    if t == G.mjGEOM_SPHERE:
        ins = (o * o).sum(1) < s[0] ** 2
        out[ins] = _sphere_exit(o[ins], u[ins], np.zeros(3), s[0])
    elif t == G.mjGEOM_CAPSULE:
        a = np.array([0, 0, -s[1]]); b = np.array([0, 0, s[1]]); z = np.clip(o[:, 2], -s[1], s[1])
        ins = (o[:, 0] ** 2 + o[:, 1] ** 2 + (o[:, 2] - z) ** 2) < s[0] ** 2
        out[ins] = capsule_exit(o[ins], u[ins], np.broadcast_to(a, o[ins].shape), np.broadcast_to(b, o[ins].shape), s[0])
    elif t == G.mjGEOM_BOX:
        ins = np.all(np.abs(o) < s, axis=1); oi = o[ins]; ui = u[ins]
        with np.errstate(divide="ignore", invalid="ignore"):
            tt = np.where(ui > 1e-12, (s - oi) / ui, np.where(ui < -1e-12, (-s - oi) / ui, np.inf))
        out[ins] = tt.min(1)
    elif t == G.mjGEOM_CYLINDER:
        ins = (o[:, 0] ** 2 + o[:, 1] ** 2 < s[0] ** 2) & (np.abs(o[:, 2]) < s[1]); oi = o[ins]; ui = u[ins]
        a = ui[:, 0] ** 2 + ui[:, 1] ** 2; b = oi[:, 0] * ui[:, 0] + oi[:, 1] * ui[:, 1]; c = oi[:, 0] ** 2 + oi[:, 1] ** 2 - s[0] ** 2
        with np.errstate(divide="ignore", invalid="ignore"):
            ts = np.where(a > 1e-18, (-b + np.sqrt(np.maximum(b * b - a * c, 0))) / a, np.inf)
            tz = np.where(ui[:, 2] > 1e-12, (s[1] - oi[:, 2]) / ui[:, 2], np.where(ui[:, 2] < -1e-12, (-s[1] - oi[:, 2]) / ui[:, 2], np.inf))
        out[ins] = np.minimum(ts, tz)
    else:
        raise ValueError("geom type %d is not sensed" % t)
    return out


def sense_mjray(m, d, hand, i, stride=7):
    """The same depth from MuJoCo's own ray caster, on a subsample of pixels (a check of `sense`): first hit along the inward
    normal within 15 mm, kept only if a ray cast back from 0.1 mm before the hit also finds the object (Sharpa's inside test)."""
    O, U = hand.rays(d, i); O = O[::stride]; U = U[::stride]; out = np.zeros(len(O)); gid = np.zeros(1, np.int32)
    grp = np.array([0, 0, 1, 0, 0, 0], np.uint8)
    for k in range(len(O)):
        t = mujoco.mj_ray(m, d, O[k], U[k], grp, 1, -1, gid)
        if t < 0 or t > 0.015: continue
        q = O[k] + (t - 1e-4) * U[k]
        if mujoco.mj_ray(m, d, q, -U[k], grp, 1, -1, gid) >= 0: out[k] = t
    return out


class Recorder:
    """Steps a scene, calls the controller, and records deform maps, depths and contact forces at `rate` Hz."""

    def __init__(self, m, d, hand, rate=100.0):
        self.m, self.d, self.hand = m, d, hand; self.every = max(int(round(1.0 / rate / m.opt.timestep)), 1)
        self.t = []; self.deform = []; self.depth = []; self.force = []; self.extra = []
        # Sample the poses at the same instant as the tactile maps. A caller can
        # inspect these states later without running a graphics context here.
        self.qpos = []
        self.mocap_pos = []
        self.mocap_quat = []
        self.step_ns = []
        self.sample_ns = []

    def record(self, extra=None):
        d, hand = self.d, self.hand
        dm = np.zeros((5, RES, RES), np.uint8); dp = np.zeros(5)
        for i in range(5):
            x = hand.sense(d, i)
            if x is not None: dm[i] = deform_map(x, hand.maps[i][2]); dp[i] = x.max() * 1e3
        self.t.append(d.time); self.deform.append(dm); self.depth.append(dp); self.force.append(hand.forces(d)); self.extra.append(extra if extra is not None else 0.0)
        self.qpos.append(d.qpos.copy())
        self.mocap_pos.append(d.mocap_pos.copy())
        self.mocap_quat.append(d.mocap_quat.copy())

    def save_states(self, path):
        np.savez_compressed(path, time_s=self.t, qpos=self.qpos,
                            mocap_pos=self.mocap_pos, mocap_quat=self.mocap_quat)

    def run(self, T, controller, extra=None):
        n = int(round(T / self.m.opt.timestep))
        for k in range(n):
            start = perf_counter_ns()
            controller(self.d.time)
            mujoco.mj_step(self.m, self.d)
            advanced = perf_counter_ns()
            if k % self.every == 0:
                self.record(extra(self.d) if extra else None)
                self.sample_ns.append(perf_counter_ns() - advanced)
            self.step_ns.append(advanced - start)

    def save(self, path, **meta):
        F = np.array(self.force)
        np.savez_compressed(path, deform=np.array(self.deform), depth_mm=np.array(self.depth, np.float32), force_normal_N=F[:, :, 0].astype(np.float32),
                            force_tangential_N=F[:, :, 1].astype(np.float32), mj_penetration_mm=(F[:, :, 2] * 1e3).astype(np.float32), n_contacts=F[:, :, 3].astype(np.int16),
                            time_s=np.array(self.t), extra=np.array(self.extra, np.float32), sensors=np.array(["right_" + f for f in FINGERS]),
                            valid=np.array([mp[2] for mp in self.hand.maps]), **meta)
