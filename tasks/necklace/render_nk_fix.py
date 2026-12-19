#!/usr/bin/env python
"""Tri-view video of a necklace run with the whole robot: the two YAM arms and Sharpa hands replay the recorded joint trajectory (the asset's
motion.npz); the simulated necklace (x_<step>.npy), the tray and the bust are drawn on top. Modelled on jenga/render_jenga.py and needle/render_ndl.py.
   python render_nk.py --name <run> --out out.mp4 [--every 2] [--frames 0,100,...]

RENDER-AUDIT FIXED COPY (2026-12-01, render_audit/necklace/render_nk_fix.py; task dir read only): the original drew the real thumb
DP+elastomer of both hands at their commanded IK pose (up to 3.0 mm inside the grip tabs) with the simulated envelopes (blue) on
top. Now the real DP+elastomer are hidden, only the simulated envelopes are drawn and each thumb chain is re-solved to meet its
envelope (_tools/fcdraw.py). --tmax: end the video early (f8: the two arms' link4 overlap by 2.5 mm from t = 18.7 s, after the
release, when they return; use --tmax 18.6). --vcam: verification close-up. --nofix: original drawing."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image                            # noqa: E402
HERE = SP.out("necklace", make=False); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, SP.COMMON)
import nk_scene as S                             # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("--name", required=True); ap.add_argument("--out", required=True)
ap.add_argument("--every", type=int, default=2); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2); ap.add_argument("--frames", default=None)
ap.add_argument("--title", default="YAM + SHARPA  ·  necklace onto a neck, hook + ring (4x)"); ap.add_argument("--nofix", action="store_true")
ap.add_argument("--tmax", type=float, default=None); ap.add_argument("--vcam", default=None, help="px,py,pz,tx,ty,tz,fov: replaces the 3rd panel camera")
a = ap.parse_args()
cfg = _sw.load_json(os.path.join(HERE, a.name + ".json")); meta = _sw.load_json(os.path.join(HERE, a.name + "_meta.json")); run = os.path.join(HERE, a.name); AS = os.path.join(HERE, meta["asset"]); p = meta["P"]
n_sub = int(cfg["simulation"]["save_every"]); dt = float(cfg["simulation"]["dt"]); fps_out = 1.0 / (dt * n_sub)
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
if a.tmax is not None: steps = [s for s in steps if s * dt <= a.tmax + 1e-9]
nn = meta["counts"]["necklace"]; SF = np.load(os.path.join(run, "surface_faces.npy")).astype(np.int32);
V, T, info = S.necklace_mesh(p); X0 = np.load(os.path.join(run, "x_0.npy")); perm = S.file_to_run(np.load(os.path.join(HERE, a.name + "_v0.npy")), X0[:meta.get("n_bodies", nn)])
lab = np.full(len(X0), -1, np.int32); lab[perm] = 0; lab[perm[info["ring"]]] = 1; lab[perm[info["hook"]]] = 2; lab[perm[info["tabL"]]] = 3; lab[perm[info["tabR"]]] = 3
if len(info["gate"]): lab[perm[info["gate"]]] = 4
SFa = SF; SF = SF[(lab[SF] >= 0).all(1)]; fl = lab[SF].max(1); parts = []
for k, col in ((0, (0.85, 0.15, 0.12)), (1, (0.90, 0.72, 0.20)), (2, (0.90, 0.72, 0.20)), (3, (0.15, 0.15, 0.17)), (4, (0.2, 0.7, 0.3))):
    Fk = SF[fl == k]
    if len(Fk): parts.append(("nk%d" % k, Fk.flatten(), wp.array(np.arange(Fk.size, dtype=np.int32), dtype=wp.int32), col))
if meta.get("pads") and (a.nofix or not meta.get("fc")):
    nb = meta["n_bodies"]; Fp = SFa[((lab[SFa] < 0) & (SFa < nb)).all(1)]; parts.append(("pads", Fp.flatten(), wp.array(np.arange(Fp.size, dtype=np.int32), dtype=wp.int32), (0.10, 0.45, 0.85)))
Vt, Ft, ti = S.tray_mesh(p); Vb, Fb = S.bust_mesh(p)
def flat(Vm, Fm): return wp.array(np.ascontiguousarray((Vm * 100.0).astype(np.float32)[Fm.flatten()]), dtype=wp.vec3), wp.array(np.arange(Fm.size, dtype=np.int32), dtype=wp.int32)
statics = [("tray", *flat(Vt, Ft), (0.33, 0.24, 0.17)), ("bust", *flat(Vb, Fb), (0.80, 0.78, 0.74))]
trace = os.path.join(HERE, a.name + "_trace.npy"); TR = np.load(trace) if os.path.exists(trace) else None
with np.load(os.path.join(AS, "motion.npz"), allow_pickle=True) as z:
    Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"])
phases = meta["phases"]; yc = p["yn"] - p["Rn"] - p["behind"]; zc = p["ztop"] + p["zc_off"]
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
from fcdraw import FCDraw                        # noqa: E402
FX = FCDraw(bench, meta["fc_meta"], run) if (meta.get("fc") and not a.nofix) else None
cams = [{"name": "FRONT (whole robot)", "pos": [0.0, -72.0, 66.0], "target": [0.0, 26.0, 16.0], "fov": 42.0},
        {"name": "SIDE, ABOVE (tray, bust, hands)", "pos": [52.0, 2.0, 52.0], "target": [0.0, 29.0, 15.0], "fov": 34.0},
        {"name": "CLOSE-UP behind the neck (from the robot's side)", "pos": [3.0, yc - 26.0, zc + 9.0], "target": [0.0, yc + 1.0, zc - 2.5], "fov": 30.0}]
if a.vcam:
    _v = [float(x) for x in a.vcam.split(",")]; cams[2] = {"name": "VERIFY CLOSE-UP", "pos": _v[:3], "target": _v[3:6], "fov": _v[6]}
disable_distance_fog()
pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c["name"] for c in cams]; rel = meta["release_step"]; grasp = meta["f_grasp"] * meta["sub"]
NOTE = ("necklace simulated, clasp = contact only | NO PADS: tabs pinched by force-controlled thumbs (blue = simulated link, drawn as simulated) on the rigid index; pinned in tray until t = %.1f s | robot: IK replay" % (meta.get("pad_release_step", 0) * dt)) if meta.get("fc") else ("necklace simulated, clasp = contact only | tabs held by pad FRICTION (pinned in tray until t = %.1f s) | robot: IK replay" % (meta.get("pad_release_step", 0) * dt)) if meta.get("pads") else "necklace simulated, clasp = contact only | grip tabs scripted to the index finger t = %.1f..%.1f s, then free | robot: IK replay" % (grasp * dt, rel * dt)


def phase_at(f):
    for q in phases:
        if q["start"] <= f <= q["end"]: return q["name"]
    return "-"


def render(j):
    step = steps[j]; X = np.load(os.path.join(run, "x_%d.npy" % step)).astype(np.float32) * 100.0
    f = min(int(round(step * dt * fps_rec)), len(Q) - 1); qf = Q[f] if FX is None else FX.apply(step, Q[f], X.astype(np.float64) / 100.0)[0]
    bench.joint_q[:] = qf; bench._fk()
    if FX is not None: FX.hide()
    views = []
    for ci, cam in enumerate(cams):
        viewer.set_camera(*look_at(cam["pos"], cam["target"])); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 2.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        for nm, Pw, Fw, col in statics: viewer.log_mesh("/" + nm, Pw, Fw, color=col, roughness=0.8, backface_culling=False)
        for nm, Fi, Fw, col in parts:
            viewer.log_mesh("/" + nm, wp.array(np.ascontiguousarray(X[Fi]), dtype=wp.vec3), Fw, color=col, roughness=0.5, backface_culling=False)
        if FX is not None:
            for nm, V_, F_ in FX.envelope(X, scale=1.0): viewer.log_mesh("/fc_" + nm, wp.array(np.ascontiguousarray(V_), dtype=wp.vec3), wp.array(np.ascontiguousarray(F_).flatten(), dtype=wp.int32), color=(0.10, 0.45, 0.85), roughness=0.7, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    cap = "phase: %s" % phase_at(f)
    if TR is not None:
        i = int(np.argmin(np.abs(TR[:, 0] - step))); cap += "   |   hook through ring: %s (captive %.0f mm)   |   loop round the neck: %s   |   lowest point z = %.0f mm" % ("yes" if TR[i, 3] != 0 else "no", TR[i, 4], "yes" if abs(TR[i, 7]) > 0.5 else "no", TR[i, 1])
    return lay.compose(views, names, a.title, "t = %5.2f s" % (step * dt), NOTE, cap)


if a.frames:
    for j in [int(s) for s in a.frames.split(",")]:
        render(min(j, len(steps) - 1)).save(os.path.splitext(a.out)[0] + "%s_%04d.png" % ("_nofix" if a.nofix else "", j)); print("frame", j)
else:
    w = iio.get_writer(a.out, fps=fps_out / a.every, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    todo = list(range(0, len(steps), a.every))
    for k, j in enumerate(todo):
        w.append_data(np.asarray(render(j)))
        if k % 50 == 0: print("[nk] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", a.out)
viewer.close()
