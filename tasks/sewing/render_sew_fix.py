#!/usr/bin/env python
"""Tri-view video of a sewing run with the whole robot: the two YAM arms and Sharpa hands replay the recorded joint trajectory (motion.npz);
the simulated cloth panels, needle, thread and pads (x_<step>.npy) are drawn on top.  Outside the repository, modelled on jenga/render_jenga.py.
    python render_sew.py --name <run> --out out.mp4 [--every 2] [--frames 0,100,...] [--robot asset_dir]

RENDER-AUDIT FIXED COPY (2026-12-01, render_audit/sewing/render_sew_fix.py; task dir read only): the original drew the real thumb
DP+elastomer of both hands at their commanded IK pose (up to 2.0 mm inside the needle) and did not draw the simulated force-
controlled thumb tips at all. Now the real DP+elastomer are hidden, the simulated envelope of each force-controlled thumb tip is
drawn (orange, simulated vertex positions) and each thumb chain is re-solved to meet it (_tools/fcdraw.py). --nofix: original.
viewer.log_state / log_mesh kept (lab_render/capture.py compatible)."""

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
HERE = SP.out("sewing", make=False); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, SP.COMMON)
import sew_common as S                           # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("--name", required=True); ap.add_argument("--out", required=True); ap.add_argument("--robot", default=None)
ap.add_argument("--every", type=int, default=2); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2); ap.add_argument("--frames", default=None)
ap.add_argument("--title", default=None); ap.add_argument("--nofix", action="store_true"); ap.add_argument("--vcam", default=None, help="px,py,pz,tx,ty,tz,fov: replaces the 2nd panel camera (verification close-ups)")
a = ap.parse_args()
cfg = _sw.load_json(os.path.join(HERE, a.name + ".json")); meta = _sw.load_json(os.path.join(HERE, a.name + "_meta.json")); run = os.path.join(HERE, a.name); SC = os.path.join(HERE, meta["scene"])
n_sub = int(cfg["simulation"]["save_every"]); dt = float(cfg["simulation"]["dt"]); fps_out = 1.0 / (dt * n_sub)
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
S.configure(meta["plan_options"].get("geom")); a.title = a.title or "YAM + SHARPA  ·  running stitch through pre-made eyelets"; gi = np.load(os.path.join(SC, "gidx.npz")); tp = np.load(os.path.join(SC, "topo.npz")); v0 = np.load(os.path.join(SC, "v0.npz"))
def part(nm, F, col):
    F = gi[nm][np.asarray(F)]; return (nm, F.flatten(), wp.array(np.arange(F.size, dtype=np.int32), dtype=wp.int32), col)
parts = [part("panel_a", tp["Fa"], (0.80, 0.74, 0.60)), part("panel_b", tp["Fb"], (0.45, 0.62, 0.80)), part("needle", S.tet_surface(tp["Tn"]), (0.90, 0.85, 0.45)), part("thread", S.tet_surface(tp["Tt"]), (0.90, 0.14, 0.10))]
for nm in meta["order"]:
    if nm.startswith("pad_"):
        _, Tp = S.box_tets(1, 1, 1, 10, 3, 8); parts.append(part(nm, S.tet_surface(Tp), (0.15, 0.75, 0.35)))
AS = a.robot or meta["asset"]; Q = None
if AS:
    with np.load(os.path.join(HERE, AS, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"])
phases = meta["phases"]
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
from fcdraw import FCDraw                        # noqa: E402
FX = FCDraw(bench, meta["fc_meta"], run) if (meta.get("fc_meta") and not a.nofix and Q is not None) else None
cams = [{"name": "WHOLE ROBOT (from the operator's side)", "pos": [0.0, -70.0, 60.0], "target": [0.0, 30.0, 20.0], "fov": 42.0},
        {"name": "FRONT of the seam (+x side, right hand)", "pos": [26.0, 12.0, 37.0], "target": [0.0, 38.0, 22.5], "fov": 22.0},
        {"name": "BACK of the seam (-x side, left hand)", "pos": [-26.0, 12.0, 37.0], "target": [0.0, 38.0, 22.5], "fov": 22.0}]
if meta["plan_options"].get("grasp") == "cross":          # the arms come in from the operator's side and above: look at the seam from the far side
    cams[1].update(name="FRONT of the seam (+x side, right hand), seen from the far side", pos=[24.0, 66.0, 33.0]); cams[2].update(name="BACK of the seam (-x side, left hand), seen from the far side", pos=[-24.0, 66.0, 33.0])
if a.vcam:
    _v = [float(x) for x in a.vcam.split(",")]; cams[1] = {"name": "VERIFY CLOSE-UP", "pos": _v[:3], "target": _v[3:6], "fov": _v[6]}
disable_distance_fog()
pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c["name"] for c in cams]
hold = {"plan": "needle: prescribed path", "scripted": "needle: SCRIPTED hold (rides the holding hand), free after release",
        "contact": "needle: FREE body held by the hands (contact + friction; index + middle rigid, orange thumb tip force-controlled, drawn as simulated)"}[meta["hold"]]
NOTE = ""; HOLD = "needle %.0f x %.0f mm, thread %.1f mm, eyelets %.0f mm  |  cloth, thread: simulated  |  %s" % (S.NEEDLE_D * 10, S.NEEDLE_L * 10, 20 * S.TH_A, S.HOLE_D * 10, hold)
trace = os.path.join(HERE, a.name + "_trace.npy"); TR = np.load(trace) if os.path.exists(trace) else None


def phase_at(f):
    for p in phases:
        if p["start"] <= f <= p["end"]: return p["name"]
    return "-"


def render(j):
    step = steps[j]; X = np.load(os.path.join(run, "x_%d.npy" % step)).astype(np.float32) * 100.0; f = step * dt * S.FPS
    if Q is not None:
        qf = Q[min(int(round(f)), len(Q) - 1)]
        if FX is not None: qf = FX.apply(step, qf, X.astype(np.float64) / 100.0)[0]
        bench.joint_q[:] = qf; bench._fk()
        if FX is not None: FX.hide()
    views = []
    for ci, cam in enumerate(cams):
        viewer.set_camera(*look_at(cam["pos"], cam["target"])); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 2.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        for nm, Fi, Fw, col in parts:
            viewer.log_mesh("/" + nm, wp.array(np.ascontiguousarray(X[Fi]), dtype=wp.vec3), Fw, color=col, roughness=0.6, backface_culling=False)
        if FX is not None:
            for nm, V, F in FX.envelope(X, scale=1.0): viewer.log_mesh("/fc_" + nm, wp.array(np.ascontiguousarray(V), dtype=wp.vec3), wp.array(np.ascontiguousarray(F).flatten(), dtype=wp.int32), color=(0.95, 0.45, 0.15), roughness=0.7, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    cap = "%s  |  phase: %s" % (HOLD, phase_at(f))
    if TR is not None:
        i = int(np.argmin(np.abs(TR[:, 0] - step))); cap += "  |  thread T max %.2f N  |  pull %.1f mm, seam shift %s mm" % (TR[i, 2], TR[i, 5] * 1e3, " ".join("%.1f" % (v * 1e3) for v in TR[i, 6:10]))
    return lay.compose(views, names, a.title, "t = %5.2f s" % (step * dt), NOTE, cap)


if a.frames:
    for j in [int(s) for s in a.frames.split(",")]:
        k = int(np.argmin(np.abs(np.array(steps) - j))); render(k).save(os.path.splitext(a.out)[0] + "_%05d.png" % j); print("step", j)
else:
    w = iio.get_writer(a.out, fps=fps_out / a.every, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    todo = list(range(0, len(steps), a.every))
    for k, j in enumerate(todo):
        w.append_data(np.asarray(render(j)))
        if k % 50 == 0: print("[sew] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", a.out)
viewer.close()
