#!/usr/bin/env python
"""Tri-view video of a nut-screwing run with the whole robot: the two YAM arms and Sharpa hands replay the recorded joint trajectory
(the asset's motion.npz), the simulated nut (x_<step>.npy) and the static bolt are drawn on top. Outside the repository; modelled on
jenga/render_jenga.py.
  EGL_DEVICE=<gpu> python render_nut.py --run <run dir> --config <config.json> --out out.mp4 [--every 2] [--frames 10,200]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [HERE]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image                            # noqa: E402
import nut_mesh as M                             # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--run", required=True); ap.add_argument("--config", required=True); ap.add_argument("--out", required=True)
ap.add_argument("--every", type=int, default=2); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2)
ap.add_argument("--frames", default=None, help="comma list of saved-frame indices: PNGs next to --out only")
ap.add_argument("--title", default="YAM + SHARPA  ·  screwing a nut down a bolt")
a = ap.parse_args()
cfg = _sw.load_json(a.config); n_sub = int(cfg["simulation"]["save_every"]); dt = float(cfg["simulation"]["dt"]); fps_out = 1.0 / (dt * n_sub)
meta = _sw.load_json(a.config.replace(".json", "_meta.json")); nn = meta["n_nut"]; bxy = meta["nut_xy"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(a.run)) if m)
F = np.load(os.path.join(a.run, "surface_faces.npy")).astype(np.int32); Fn = wp.array(F[(F < nn).all(1)].flatten(), dtype=wp.int32)
V0 = M.read_msh_nodes(meta["nut_msh"])
Vb, Fb = [], []
for l in open(meta["bolt_obj"]):
    if l.startswith("v "): Vb.append([float(x) for x in l.split()[1:4]])
    elif l.startswith("f "): Fb.append([int(x) - 1 for x in l.split()[1:4]])
Vb = (np.array(Vb) + [bxy[0], bxy[1], 0.0]) * 100.0; Vbw = wp.array(Vb.astype(np.float32), dtype=wp.vec3); Fbw = wp.array(np.array(Fb, np.int32).flatten(), dtype=wp.int32)
with np.load(os.path.join(meta["asset"], "motion.npz"), allow_pickle=True) as z:
    Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"]); sc = json.loads(str(z["scene"]))
phases = {"L": sc.get("left_phases", []), "R": sc.get("right_phases", [])}
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
by = bxy[1] * 100; zc = meta["z_nut"] * 100
cams = [{"name": "FRONT", "pos": [0.0, -58.0, 58.0], "target": [0.0, by - 6, 17.0], "fov": 42.0},
        {"name": "CLOSE", "pos": [-4.0, by - 34.0, 30.0], "target": [0.0, by, zc + 1.5], "fov": 32.0},
        {"name": "SIDE", "pos": [88.0, by - 40.0, 42.0], "target": [0.0, by - 4, 17.0], "fov": 38.0}]
disable_distance_fog()
pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c["name"] for c in cams]
prev = [0.0, 0.0, None]


def phase_at(f, ph_):
    for p in ph_:
        if p["start"] <= f <= p["end"]: return p["name"].split("_")[0]
    return "hover"


def pose(X, t=1.0):
    """Nut angle (unwrapped) and height relative to the state at t = 0.5 s (settled on the thread, before the first touch)."""
    ang, org, tilt, res = M.nut_pose(X.astype(np.float64), V0)
    if prev[2] is None or t <= 0.5: prev[2] = (ang, org[2]); prev[0] = ang; prev[1] = ang
    d = ang - prev[0]; d -= 2 * np.pi * np.round(d / (2 * np.pi)); prev[1] += d; prev[0] = ang
    return prev[1] - prev[2][0], org[2] - prev[2][1]


def render(j):
    step = steps[j]; Xm = np.load(os.path.join(a.run, "x_%d.npy" % step)).astype(np.float32)[:nn]; ang, dz = pose(Xm, step * dt); X = Xm * 100.0
    f = min(int(round(step * dt * fps_rec)), len(Q) - 1); bench.joint_q[:] = Q[f]; bench._fk()
    views = []
    for cam in cams:
        viewer.set_camera(*look_at(cam["pos"], cam["target"])); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 5.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        viewer.log_mesh("/bolt", Vbw, Fbw, color=(0.62, 0.64, 0.68), roughness=0.5, backface_culling=False)
        viewer.log_mesh("/nut", wp.array(np.ascontiguousarray(X), dtype=wp.vec3), Fn, color=(0.88, 0.55, 0.16), roughness=0.7, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    cap = "left: %s  |  right: %s  |  measured: nut turned %.0f deg (%.2f turns), moved %.2f mm along the bolt (pitch %.0f mm)" % (phase_at(f, phases["L"]), phase_at(f, phases["R"]), -np.degrees(ang), -ang / (2 * np.pi), dz * 1e3, M.P * 1e3)
    return lay.compose(views, names, a.title, "t = %5.2f s" % (step * dt), "nut: simulated, contact + friction only  |  bolt: static  |  robot: IK replay", cap)


if a.frames:
    want = sorted(int(s) for s in a.frames.split(","))
    for j in range(len(steps)):          # the pose readout accumulates the angle, so walk through the states
        if j in want: render(j).save(os.path.splitext(a.out)[0] + "_%04d.png" % j); print("frame", j)
        else: pose(np.load(os.path.join(a.run, "x_%d.npy" % steps[j])).astype(np.float32)[:nn], steps[j] * dt)
else:
    w = iio.get_writer(a.out, fps=fps_out / a.every, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    todo = list(range(0, len(steps), a.every))
    for k, j in enumerate(todo):
        for jj in range(todo[k - 1] + 1 if k else 0, j): pose(np.load(os.path.join(a.run, "x_%d.npy" % steps[jj])).astype(np.float32)[:nn], steps[jj] * dt)
        w.append_data(np.asarray(render(j)))
        if k % 50 == 0: print("[nut] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", a.out)
viewer.close()
