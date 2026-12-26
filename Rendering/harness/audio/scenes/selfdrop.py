#!/usr/bin/env python
"""render_scene.py NAME --view front|side|top --out FILE.mp4 [--gpu 1] : coloured render of a drop_* run (silent).
  front  the robot's head camera (the camera of the config): hand, ball, table; the floor at the robot's feet is below the picture
  side   from the robot's right and behind, raised: the floor on the robot's side, the ramp, the ball's whole path
  top    from above and behind the robot
Colours: ball orange, gripper blue, table wood, ramp red, floor dark grey."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, sys
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--view", default="front"); ap.add_argument("--out", required=True)
ap.add_argument("--gpu", default="1"); ap.add_argument("--fps", type=float, default=50.0); ap.add_argument("--label", default=""); ap.add_argument("--frames", default=None)
ap.add_argument("--robot", action="store_true", help="draw two YAM arms with Sharpa hands; the right hand cups the ball from its far side and draws it back (drawn, not simulated)")
ap.add_argument("--rig-origin", type=float, nargs=3, default=None, help="where the rig stands (m); default: on the table, its rail plate flush with the near edge")
a = ap.parse_args()
os.environ.update(CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu, EGL_DEVICE=a.gpu)
HERE = str(_sw_root / "tasks/daily_life/selfdrop"); FEM = (_sw.FEM)
sys.path[:0] = [f"{FEM}/tool/render", f"{FEM}/tool/robot"]
import render_triview as rt                                                    # noqa: E402 (sets up headless EGL)
from render_triview import look_at, read_frame_gl, disable_distance_fog        # noqa: E402
import imageio.v2 as iio, warp as wp, newton                                   # noqa: E402
from newton.viewer import ViewerGL                                             # noqa: E402
from PIL import Image, ImageDraw                                               # noqa: E402

cfg = _sw.load_json(_sw.scene_config(HERE, a.name)); d = cfg["_drop"]; dt = cfg["simulation"]["dt"]; n = cfg["simulation"]["frames"]; run = f"{_sw.FEM_OUTPUT}/{a.name}"
F = np.load(f"{run}/surface_faces.npy").astype(np.int32); nb = d["n_ball_vertices"]
counts = [sum(1 for l in open(c["file"]) if l.startswith("v ")) for c in cfg["colliders"]]; starts = np.cumsum([nb] + counts)
COL = {"ball": (0.95, 0.45, 0.10), "gripper": (0.15, 0.35, 0.75), "table": (0.62, 0.44, 0.27), "ramp": (0.75, 0.20, 0.22)}
groups = [("ball", F[(F < nb).all(1)])] + [(c["name"], F[((F >= starts[i]) & (F < starts[i + 1])).all(1)]) for i, c in enumerate(cfg["colliders"])]
cam = d["camera"]
VIEWS = {"front": (cam["pos"], cam["target"], cam["fov_deg"], (720, 540)), "side": ([2.6, -1.3, 2.3], [0.0, 0.8, 0.2], 55.0, (960, 540)),
         "top": ([0.0, -2.3, 2.9], [0.0, 0.1, 0.1], 62.0, (960, 540))}
pos, tgt, fov, (W, H) = VIEWS[a.view]; ss = 2
disable_distance_fog()
SC = 1.0; O = np.zeros(3); rig = None
if a.robot:
    sys.path.insert(0, os.path.join(_sw.ROOT, "Rendering", "harness", "audio", "robot")); from robotviz import Rig
    T = d["table"]; O = np.array(a.rig_origin or [0.0, T["y"][0] + 0.13, T["top"]]); rig = Rig(O); SC = 100.0
    COL["rail"] = (0.25, 0.26, 0.28); groups = [g for g in groups if g[0] != "gripper"]            # the hand replaces the gripper marker
X = lambda P: (np.asarray(P, np.float64) - O) * SC                             # scene metres -> drawing frame (the rig's centimetres with --robot)
viewer = ViewerGL(width=W * ss, height=H * ss, headless=True); viewer.set_model(rig.bench.model if rig else newton.ModelBuilder().finalize()); rnd = viewer.renderer
rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.04, 0.045, 0.055); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 6.0 * SC
except AttributeError: rnd._shadow_extents = 6.0 * SC
garr = [(nm, wp.array(g.flatten(), dtype=wp.int32)) for nm, g in groups if len(g)]
s, z1 = 6.0, 0.0; z0 = -0.1
gv = wp.array(X(np.array([[sx * s, sy * s, z] for z in (z0, z1) for sy in (-1, 1) for sx in (-1, 1)])).astype(np.float32), dtype=wp.vec3)
gf = wp.array(np.array([[4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4], [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]], np.int32).flatten(), dtype=wp.int32)

if rig:
    rv, rf = rig.rail_mesh(); rv = wp.array(rv, dtype=wp.vec3); rf = wp.array(rf.flatten(), dtype=wp.int32)
    viewer.begin_frame(0.0); viewer.log_state(rig.bench.state); viewer.end_frame()
    ig = [i for i, c in enumerate(cfg["colliders"]) if c["name"] == "gripper"][0]; R = d["radius"]; rel = int(round(d["release_s"] / dt)); started = False

import os as _os
PALM = tuple(float(x) for x in _os.environ.get("PALM", "0 -1 0").split()); FINGERS = tuple(float(x) for x in _os.environ.get("FINGERS", "0 0 -1").split())
def pose_robot(step, Xn):
    """The right hand over the ball, palm down, fingers curled round it; it follows the scripted carrier, which draws the ball back toward the robot."""
    global started
    g = Xn[starts[ig]: starts[ig + 1]].mean(0); p = np.array([g[0], g[1], d["start"][2]])          # the ball's centre while it is held
    frac = 0.55                                                                # the hand does not open: the ball slips out of it
    side = dict(palm_dir=PALM, standoff_cm=R * 100 - 2.5)                     # palm on the ball's far side, cupping it: the arm stays behind the ball and the head camera sees it
    if not started: rig.start("right", p, fingers_dir=FINGERS, frac=frac, **side); started = True
    else: rig.palm("right", p, frac=frac, **side)
    rig.apply()

def render(step):
    Xn = np.load(f"{run}/x_{step}.npy").astype(np.float64)
    if rig: pose_robot(step, Xn)
    V = wp.array(np.ascontiguousarray(X(Xn).astype(np.float32)), dtype=wp.vec3)
    viewer.set_camera(*look_at(list(X(pos)), list(X(tgt)))); viewer.camera.fov = fov; viewer.begin_frame(step * dt)
    if rig: viewer.log_state(rig.bench.state); viewer.log_mesh("/rail", rv, rf, color=COL["rail"], roughness=0.7, backface_culling=False)
    viewer.log_mesh("/ground", gv, gf, color=(0.20, 0.22, 0.25), roughness=0.95, backface_culling=False)
    for nm, g in garr: viewer.log_mesh("/" + nm, V, g, color=COL[nm], roughness=0.6, backface_culling=False)
    viewer.end_frame(); im = Image.fromarray(read_frame_gl(viewer)).resize((W, H), Image.LANCZOS)
    if a.label: ImageDraw.Draw(im).text((14, H - 26), "%s   t = %.2f s" % (a.label, step * dt), fill=(235, 235, 235))
    return im

every = int(round(1 / a.fps / dt))
if a.frames:
    for t in [float(x) for x in a.frames.split(",")]: render(int(round(t / dt))).save("%s_%.2f.png" % (os.path.splitext(a.out)[0], t))
else:
    w = iio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for step in range(0, n + 1, every): w.append_data(np.asarray(render(step)))
    w.close()
viewer.close(); print("wrote", a.out, rig.report() if rig else "")
