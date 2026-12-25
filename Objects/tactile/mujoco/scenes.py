#!/usr/bin/env python
"""Ten force-involving scenes for the Sharpa Wave hand with Tacmap fingertip sensing.
  source env.sh; $PY -I scenes.py <scene|all>          (results in out/<scene>/)
Hand motions are scripted keyframes on the hand's own position actuators (6 for the floating base, 22 for the fingers)."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import os, sys, json
import numpy as np
import mujoco
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from String_World_Solver.Tactile.mujoco import tm, pinch
import viz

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
    od = os.path.join(_sw.task_output(HERE, "out"), name); os.makedirs(od, exist_ok=True)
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


def push_t(name, offset_y, title, subtitle):
    hz = 0.03
    # as in the usual Push-T, the block moves in the plane against viscous resistance (no stick-slip on the table)
    T = ('<body name="T" pos="0.06 0 %g"><joint name="Tx" type="slide" axis="1 0 0" damping="90"/><joint name="Ty" type="slide" axis="0 1 0" damping="90"/>'
         '<joint name="Tyaw" type="hinge" axis="0 0 1" pos="0.022 0 0" damping="0.12"/>'
         '<geom name="obj_T_bar" class="obj" type="box" size="0.0125 0.05 %g" pos="0 0 0" rgba="0.16 0.55 0.58 1" mass="0.10"/>'
         '<geom name="obj_T_stem" class="obj" type="box" size="0.0375 0.0125 %g" pos="0.05 0 0" rgba="0.16 0.55 0.58 1" mass="0.08"/></body>') % (hz + 0.0005, hz, hz)
    goal = '<geom type="box" size="0.0125 0.05 0.0003" pos="0.14 0 0.0003" rgba="0.3 0.75 0.4 0.5" contype="0" conaffinity="0"/><geom type="box" size="0.0375 0.0125 0.0003" pos="0.19 0 0.0003" rgba="0.3 0.75 0.4 0.5" contype="0" conaffinity="0"/>'
    m, xml = tm.build(world=TABLE + T + goal, cam='pos="0.10 -0.42 0.30" xyaxes="1 0 0 0 0.58 0.81"')
    d = mujoco.MjData(m); hand = tm.Hand(m, pad_friction=0.6); q = pose(("index",))
    p0, nrm = base_for(m, hand, "index", [0.06 - 0.0125 - 0.012, offset_y, hz + 0.012], POKE, q)
    keys = [(0.0, dict(q, x=p0[0], y=p0[1], z=p0[2], roll=POKE[0], pitch=POKE[1], yaw=POKE[2])), (0.4, dict(x=p0[0])), (3.4, dict(x=p0[0] + 0.012 + 0.08)), (4.0, dict(x=p0[0] + 0.012 + 0.08))]
    sc = Script(hand, d, keys); sc.start(m); rec = tm.Recorder(m, d, hand, rate=50)
    jadr = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "Tyaw")]
    yaw = lambda d: float(np.degrees(d.qpos[jadr]))
    rec.run(4.0, sc, extra=yaw)
    return finish(name, title, subtitle, m, xml, rec, "T Rotation (deg)", tips=[1])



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


def cap(name, tighten, title, subtitle):
    """A winged cap on a bottle, turned by the index pad pushing one wing. (Turning a round cap in a thumb-index pinch was tried
    first: with Sharpa's finger gains the index holds about 2 N, the pads slide round the cap and let go before it breaks loose.)"""
    zc = 0.12; rw = 0.025; side = 1.0 if tighten else -1.0
    world = TABLE + ('<body name="bottle" pos="0.1 0 0"><geom type="cylinder" size="0.022 0.045" pos="0 0 0.045" rgba="0.55 0.75 0.85 0.9"/><geom type="cylinder" size="0.011 0.012" pos="0 0 0.100" rgba="0.55 0.75 0.85 0.9"/>'
                     '<body name="cap" pos="0 0 %g"><joint name="cap" type="hinge" axis="0 0 1" damping="0.01" armature="0.002" %s/>'
                     '<geom type="cylinder" size="0.014 0.009" rgba="0.85 0.25 0.2 1" mass="0.004" contype="0" conaffinity="0"/>'
                     '<geom name="obj_wing_a" class="obj" type="box" size="0.004 0.011 0.009" pos="0 %g 0" rgba="0.85 0.25 0.2 1" mass="0.001"/>'
                     '<geom name="obj_wing_b" class="obj" type="box" size="0.004 0.011 0.009" pos="0 %g 0" rgba="0.85 0.25 0.2 1" mass="0.001"/></body></body>') % (
        zc, 'range="-0.6 6" limited="true" solreflimit="0.01 1"' if tighten else "", rw, -rw)
    m, xml = tm.build(world=world, cam=CAM_NEAR); d = mujoco.MjData(m); hand = tm.Hand(m, pad_friction=0.6); q = pose(("index",)); dof = jdof(m, "cap")
    p0, _ = base_for(m, hand, "index", [0.1 - 0.004 - 0.012, side * (rw + 0.001), zc + 0.001], POKE, q)
    go = 0.012 + (rw * np.sin(0.6) + 0.004 if tighten else 0.022)
    keys = [(0.0, dict(q, x=p0[0], y=p0[1], z=p0[2], roll=POKE[0], pitch=POKE[1], yaw=POKE[2])), (0.4, dict(x=p0[0])), (3.4, dict(x=p0[0] + go)), (4.3, dict(x=p0[0] + go)), (5.0, dict(x=p0[0] + go - 0.01))]
    sc = Script(hand, d, keys); sc.start(m)

    def ctl(t):
        sc(t)
        if not tighten: m.dof_frictionloss[dof] = 0.03 if abs(jq(m, d, "cap")) < 0.26 else 0.004    # seated: holds 0.03 N m for the first 15 degrees, then runs on its thread
        else: m.dof_frictionloss[dof] = 0.004                                                        # runs on its thread until it seats (the joint limit) at 34 degrees

    rec = tm.Recorder(m, d, hand, rate=50); rec.run(5.0, ctl, extra=lambda d: float(np.degrees(jq(m, d, "cap"))))
    return finish(name, title, subtitle, m, xml, rec, "Cap Angle (deg)", tips=[1])


def pipette(name, travel, title, subtitle):
    x1 = 0.010; k1 = 110.0; k2 = 900.0; zt = 0.16
    world = TABLE + ('<body name="pipette" pos="0.1 0 0"><geom type="cylinder" size="0.011 0.055" pos="0 0 0.085" rgba="0.92 0.92 0.95 1"/><geom type="cylinder" size="0.004 0.03" pos="0 0 0.03" rgba="0.92 0.92 0.95 1"/>'
                     '<geom type="cylinder" size="0.0015 0.012" pos="0 0 0.006" rgba="0.95 0.85 0.3 0.8" contype="0" conaffinity="0"/>'
                     '<body name="plunger" pos="0 0 %g"><joint name="plunger" type="slide" axis="0 0 -1" range="0 0.0145" limited="true" stiffness="%g" damping="3" armature="0.05" solreflimit="0.004 1"/>'
                     '<geom type="cylinder" size="0.003 0.012" pos="0 0 -0.012" rgba="0.6 0.6 0.65 1" contype="0" conaffinity="0" mass="0.002"/>'
                     '<geom name="obj_button" class="obj" type="cylinder" size="0.008 0.003" pos="0 0 0.003" rgba="0.2 0.45 0.85 1" mass="0.004"/></body></body>') % (zt, k1)
    m, xml = tm.build(world=world, cam=CAM_NEAR.replace("0.22", "0.26")); d = mujoco.MjData(m); hand = tm.Hand(m)
    q = dict(OPEN, index_MCP_FE=-0.15); R = press_pose(m, hand, "thumb", q); top = zt + 0.006; dof = jdof(m, "plunger")
    up = press_targets(m, hand, "thumb", q, R, [0.1, 0, top + 0.004])

    st = dict(z=up["z"], t_hold=None)

    def ctl(t):                                                       # press at 8 mm/s until the plunger has travelled `travel`, hold 0.8 s, lift
        x = jq(m, d, "plunger"); dt = m.opt.timestep
        if st["t_hold"] is None:
            if t > 0.3: st["z"] -= 0.008 * dt
            if x >= travel: st["t_hold"] = t
        elif t > st["t_hold"] + 0.8: st["z"] = min(st["z"] + 0.012 * dt, up["z"])
        T = dict(up); T["z"] = st["z"]; apply(hand, d, T)
        d.qfrc_applied[dof] = -k2 * max(x - x1, 0.0)                  # the second spring engages at the first stop

    start(m, hand, d, up); rec = tm.Recorder(m, d, hand, rate=50)
    rec.run(5.0, ctl, extra=lambda d: jq(m, d, "plunger") * 1e3)
    return finish(name, title, subtitle, m, xml, rec, "Plunger Travel (mm)", tips=[0])


def button(name, title, subtitle):
    zt = 0.05
    world = TABLE + ('<body name="panel" pos="0.1 0 0"><geom type="box" size="0.03 0.03 0.02" pos="0 0 0.02" rgba="0.3 0.32 0.36 1"/>'
                     '<body name="key" pos="0 0 %g"><joint name="key" type="slide" axis="0 0 -1" range="0 0.0062" limited="true" damping="1.5" armature="0.05" solreflimit="0.004 1"/>'
                     '<geom name="obj_key" class="obj" type="box" size="0.011 0.011 0.005" rgba="0.9 0.55 0.15 1" mass="0.004"/></body></body>') % zt
    m, xml = tm.build(world=world, cam=CAM_NEAR); d = mujoco.MjData(m); hand = tm.Hand(m)
    q = pose(("index",)); R = press_pose(m, hand, "index", q); top = zt + 0.005; dof = jdof(m, "key")
    up = press_targets(m, hand, "index", q, R, [0.1, 0, top + 0.004])

    def dome(x):                                                      # a snap dome: resistance rises to 0.9 N at 3 mm, collapses to 0.3 N by 4.5 mm
        xm = x * 1e3
        return np.interp(xm, [0, 3.0, 4.5, 6.2], [0.1, 0.9, 0.3, 0.45])

    st = dict(z=up["z"], t_hold=None)

    def ctl(t):                                                       # press at 6 mm/s until the key has travelled 5.9 mm, hold 0.6 s, lift
        x = jq(m, d, "key"); dt = m.opt.timestep
        if st["t_hold"] is None:
            if t > 0.3: st["z"] -= 0.006 * dt
            if x >= 0.0059: st["t_hold"] = t
        elif t > st["t_hold"] + 0.6: st["z"] = min(st["z"] + 0.012 * dt, up["z"])
        T = dict(up); T["z"] = st["z"]; apply(hand, d, T)
        d.qfrc_applied[dof] = -dome(x)

    start(m, hand, d, up); rec = tm.Recorder(m, d, hand, rate=100)
    rec.run(5.0, ctl, extra=lambda d: jq(m, d, "key") * 1e3)
    return finish(name, title, subtitle, m, xml, rec, "Key Travel (mm)", tips=[1], fps=50)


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


def lace(name, title, subtitle):
    """A lace coming up out of an eyelet; the fingers take its free end from above and pull up against a spring behind the eyelet
    (the shoe closing). Tying the knot itself is beyond a scripted two-finger pinch and is not attempted."""
    zt = 0.24; seg = 0.01; n = 15; r = 0.0025; ze = zt - n * seg
    world = TABLE + ('<geom type="box" size="0.03 0.05 %g" pos="0.1 0 %g" rgba="0.35 0.3 0.28 1"/><geom type="cylinder" size="0.006 0.0015" pos="0.1 0 %g" rgba="0.8 0.7 0.3 1" contype="0" conaffinity="0"/>'
                     '<body name="anchor" pos="0.1 0 %g"><joint name="anchor" type="slide" axis="0 0 1" stiffness="110" damping="4" range="-0.002 0.05" limited="true"/><inertial pos="0 0 0" mass="0.01" diaginertia="1e-6 1e-6 1e-6"/></body>'
                     '<body name="lacetop" pos="0.1 0 %g"><freejoint name="lace"/><inertial pos="0 0 0" mass="0.003" diaginertia="1e-6 1e-6 1e-6"/>%s</body>') % (
        (ze - 0.004) / 2, (ze - 0.004) / 2, ze - 0.003, ze, zt, chain("lace", n, seg, r, "0.95 0.95 0.9 1", 0.0015))
    m, xml = tm.build(world=world, cam='pos="0.10 -0.36 0.24" xyaxes="1 0 0 0 0.3 0.954"', timestep=0.001,
                      extra='<equality><weld name="hang" body1="lacetop" solref="0.004 1"/><connect name="eyelet" body1="lace%d" body2="anchor" anchor="0 0 %g" solref="0.004 1"/></equality>' % (n - 1, -seg))
    d = mujoco.MjData(m); hand = tm.Hand(m)
    qo, c, ax, io = pinch.solve(m, hand, 0.022); qc, _, _, _ = pinch.solve(m, hand, 0.002, io["x"]); R0 = pinch.frame(c, ax); ctr = np.array([0.1, 0, zt - 0.018])
    eq = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, "hang")

    def ctl(t):
        grip = minjerk((t - 0.2) / 1.0); d.eq_active[eq] = 1 if t < 1.4 else 0               # the free end is held up until the fingers have it
        pull = minjerk((t - 1.7) / 2.0) - minjerk((t - 4.3) / 0.6)
        apply(hand, d, pinch.targets(m, hand, lerp(dict(OPEN, **qo), dict(OPEN, **qc), grip), R0, ctr + [0, 0, 0.02 * pull]))

    start(m, hand, d, pinch.targets(m, hand, dict(OPEN, **qo), R0, ctr)); rec = tm.Recorder(m, d, hand, rate=50)
    rec.run(5.0, ctl, extra=lambda d: jq(m, d, "anchor") * 110.0)
    return finish(name, title, subtitle, m, xml, rec, "Lace Tension At The Eyelet (N)", tips=[0, 1])


def rope(name, title, subtitle):
    seg = 0.01; n = 15; r = 0.0025; zt = 0.33
    bob = '<geom name="obj_bob" class="obj" type="sphere" size="0.009" rgba="0.85 0.3 0.25 1" mass="0.02"/>'
    world = TABLE + '<body name="ropetop" pos="0.1 0 %g"><freejoint name="rope"/><inertial pos="0 0 0" mass="0.003" diaginertia="1e-6 1e-6 1e-6"/>%s</body>' % (zt, chain("rope", n, seg, r, "0.85 0.8 0.6 1", 0.0015, bob))
    m, xml = tm.build(world=world, cam='pos="0.10 -0.38 0.27" xyaxes="1 0 0 0 0.2 0.98"', timestep=0.001,
                      extra='<equality><weld name="hang" body1="ropetop" solref="0.004 1"/></equality>'); d = mujoco.MjData(m); hand = tm.Hand(m)
    qo, c, ax, io = pinch.solve(m, hand, 0.022); qc, _, _, _ = pinch.solve(m, hand, 0.002, io["x"]); R0 = pinch.frame(c, ax); ctr = np.array([0.1, 0, zt - 0.018])
    eq = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_EQUALITY, "hang"); bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "obj_bob")

    def ctl(t):
        grip = minjerk((t - 0.2) / 1.0); d.eq_active[eq] = 1 if t < 1.4 else 0                      # the rope hangs from a hook until the fingers have it
        amp = 0.012 * minjerk((t - 1.7) / 1.0) * (1 - minjerk((t - 5.0) / 0.8)); w = 2 * np.pi * 1.25
        apply(hand, d, pinch.targets(m, hand, lerp(dict(OPEN, **qo), dict(OPEN, **qc), grip), R0, ctr + [amp * np.cos(w * t), amp * np.sin(w * t), 0]))

    start(m, hand, d, pinch.targets(m, hand, dict(OPEN, **qo), R0, ctr)); rec = tm.Recorder(m, d, hand, rate=50)
    rec.run(6.0, ctl, extra=lambda d: float(np.hypot(d.geom_xpos[bid][0] - 0.1, d.geom_xpos[bid][1]) * 1e3))
    return finish(name, title, subtitle, m, xml, rec, "Bob Distance From The Axis (mm)", tips=[0, 1])


def slip(name, title, subtitle):
    z0 = 0.10; hw = 0.006
    world = TABLE + ('<geom type="box" size="0.02 0.02 %g" pos="0.1 0 %g" rgba="0.4 0.4 0.45 1"/>'
                     '<body name="plate" pos="0.1 0 %g"><joint name="plate" type="slide" axis="0 0 1" damping="0.3"/>'
                     '<geom name="obj_plate" class="obj" type="box" size="%g 0.02 0.03" rgba="0.3 0.65 0.45 1" mass="0.10"/></body>') % ((z0 - 0.03) / 2, (z0 - 0.03) / 2, z0, hw)
    m, xml = tm.build(world=world, cam=CAM_NEAR); d = mujoco.MjData(m); hand = tm.Hand(m)
    qo, c, ax, io = pinch.solve(m, hand, 0.030); qc, _, _, _ = pinch.solve(m, hand, 0.004, io["x"]); qr, _, _, _ = pinch.solve(m, hand, 0.016, io["x"]); R0 = pinch.frame(c, ax); ctr = np.array([0.1, 0, z0 + 0.012])

    def ctl(t):
        grip = minjerk(t / 0.9); lift = minjerk((t - 1.1) / 1.0); relax = minjerk((t - 2.6) / 2.6)
        q = lerp(lerp(dict(OPEN, **qo), dict(OPEN, **qc), grip), dict(OPEN, **qr), relax)
        apply(hand, d, pinch.targets(m, hand, q, R0, ctr + [0, 0, 0.03 * lift]))

    start(m, hand, d, pinch.targets(m, hand, dict(OPEN, **qo), R0, ctr)); rec = tm.Recorder(m, d, hand, rate=50)
    rec.run(5.6, ctl, extra=lambda d: jq(m, d, "plate") * 1e3)
    return finish(name, title, subtitle, m, xml, rec, "Plate Height Above Its Stand (mm)", tips=[0, 1])


SCENES = {
    "push_t_centred": lambda: push_t("push_t_centred", 0.0, "Push-T, Centred Push", "The Index Pad Pushes The Middle Of The Bar: The T Slides Straight And The Contact Stays Centred"),
    "push_t_off_centre": lambda: push_t("push_t_off_centre", 0.034, "Push-T, Off-Centre Push", "The Same Push 34 mm Off The Middle: The T Turns And The Contact Moves Across The Pad"),
    "cap_unscrew": lambda: cap("cap_unscrew", False, "Unscrewing A Winged Bottle Cap", "The Index Pushes One Wing Of A Seated Cap: The Force Builds Until The Cap Breaks Loose At 15 Degrees, Then Drops"),
    "cap_tighten": lambda: cap("cap_tighten", True, "Tightening A Winged Bottle Cap", "The Cap Runs Freely On Its Thread Until It Seats At 34 Degrees: The Force On The Pad Jumps"),
    "pipette_first_stop": lambda: pipette("pipette_first_stop", 0.0098, "Pipette, To The First Stop", "The Thumb Presses The Plunger Against Its Soft Spring And Stops Where The Resistance Is About To Jump"),
    "pipette_second_stop": lambda: pipette("pipette_second_stop", 0.0128, "Pipette, Past The First Stop", "The Same Press Carried On: At 10 mm A Stiff Second Spring Engages And The Force Climbs Steeply"),
    "button_click": lambda: button("button_click", "Push Button With A Click", "The Index Presses A Key On A Snap Dome: The Resistance Builds, Collapses (The Click), Then The Key Bottoms Out"),
    "lace_pull": lambda: lace("lace_pull", "Pulling A Shoelace Tight", "Thumb And Index Take The Free End Of A Lace And Pull It Up Against The Shoe's Resistance; At About 1 N It Slips Out Of The Pinch"),
    "rope_twirl": lambda: rope("rope_twirl", "Twirling A Rope", "A Weighted Rope Pinched At Its Top; The Hand Circles At 1.25 Hz And The Rope Swings Round"),
    "pinch_slip": lambda: slip("pinch_slip", "Grip Relaxed Until The Object Slips", "A 100 g Plate Is Pinched And Lifted, Then The Grip Opens Slowly: The Normal Force Falls Until The Plate Slides Out"),
}
if __name__ == "__main__":
    which = list(SCENES) if sys.argv[1] == "all" else sys.argv[1:]
    for s in which: SCENES[s]()
