#!/usr/bin/env python
"""render_clutter.py NAME --view front|verify --out FILE.mp4 [--gpu 1] : coloured render of an acc_* run (silent).
  front   what the robot's head camera shows: the whole table until t_before, only the tray (narrow) while the accidents happen,
          the whole table again from t_after on
  verify  the whole table all the time, from a raised camera in front of the robot, with a time label: which block fell when"""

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
ap.add_argument("--gpu", default="1"); ap.add_argument("--fps", type=float, default=50.0); ap.add_argument("--frames", default=None)
ap.add_argument("--robot", action="store_true", help="draw two YAM arms with Sharpa hands on a stand at the near edge; the right hand works over the tray (drawn, not simulated)")
a = ap.parse_args()
os.environ.update(CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu, EGL_DEVICE=a.gpu)
HERE = str(_sw_root / "tasks/daily_life/clutter"); FEM = (_sw.FEM)
sys.path[:0] = [f"{FEM}/tool/render", f"{FEM}/tool/robot"]
import render_triview as rt                                                    # noqa: E402
from render_triview import look_at, read_frame_gl, disable_distance_fog        # noqa: E402
import imageio.v2 as iio, warp as wp, newton                                   # noqa: E402
from newton.viewer import ViewerGL                                             # noqa: E402
from PIL import Image, ImageDraw                                               # noqa: E402

cfg = _sw.load_json(_sw.scene_config(HERE, a.name)); S = cfg["_scene"]; dt = cfg["simulation"]["dt"]; n = cfg["simulation"]["frames"]; run = f"{_sw.FEM_OUTPUT}/{a.name}"
F = np.load(f"{run}/surface_faces.npy").astype(np.int32); nb = S["n_block_vertices"]
names = S["bodies"] + [c["name"] for c in cfg["colliders"]]
counts = [nb] * len(S["bodies"]) + [sum(1 for l in open(c["file"]) if l.startswith("v ")) for c in cfg["colliders"]]; st = np.concatenate([[0], np.cumsum(counts)])
groups = [(nm, F[((F >= st[i]) & (F < st[i + 1])).all(1)]) for i, nm in enumerate(names)]
W, H, ss = 720, 540, 2
def cam_at(t):
    if a.view == "verify": return [0.0, -0.9, 2.3], [0.0, 0.55, 0.75], 42.0
    c = S["cameras"]["narrow" if S["t_before"] <= t < S["t_after"] else "wide"]; return c["pos"], c["target"], c["fov_deg"]
disable_distance_fog()
SC = 1.0; O = np.zeros(3); rig = None
if a.robot:
    sys.path.insert(0, os.path.join(_sw.ROOT, "Rendering", "harness", "audio", "robot")); from robotviz import Rig
    T = S["table"]; O = np.array([0.0, T["y"][0] - 0.16, T["top"]]); rig = Rig(O); SC = 100.0; groups = [g for g in groups if g[0] != "gripper"]
X = lambda P: (np.asarray(P, np.float64) - O) * SC
viewer = ViewerGL(width=W * ss, height=H * ss, headless=True); viewer.set_model(rig.bench.model if rig else newton.ModelBuilder().finalize()); rnd = viewer.renderer
rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.04, 0.045, 0.055); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 4.0 * SC
except AttributeError: rnd._shadow_extents = 4.0 * SC
garr = [(nm, wp.array(g.flatten(), dtype=wp.int32)) for nm, g in groups if len(g)]
s_ = 5.0; gv = wp.array(X(np.array([[sx * s_, sy * s_, z] for z in (-0.1, 0.0) for sy in (-1, 1) for sx in (-1, 1)])).astype(np.float32), dtype=wp.vec3)
gf = wp.array(np.array([[4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4], [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]], np.int32).flatten(), dtype=wp.int32)

if rig:
    mk = lambda vf, c: (wp.array(vf[0], dtype=wp.vec3), wp.array(vf[1].flatten(), dtype=wp.int32), c)
    extra = [mk(rig.rail_mesh(), (0.45, 0.47, 0.50)), mk(rig.stand_mesh(0.0), (0.30, 0.31, 0.34))]
    viewer.begin_frame(0.0); viewer.log_state(rig.bench.state); viewer.end_frame(); ig = names.index("gripper"); started = False

def pose_robot(Xn):
    """The right hand, palm down and half open, where the scripted tool is: it works over the tray."""
    global started
    g = Xn[st[ig]: st[ig + 1]]; p = np.array([g[:, 0].mean(), g[:, 1].mean(), g[:, 2].min() + 0.02])
    if not started: rig.start("right", p, frac=0.35); started = True
    else: rig.palm("right", p, frac=0.35)
    rig.apply()

def render(step):
    t = step * dt; pos, tgt, fov = cam_at(t); Xn = np.load(f"{run}/x_{step}.npy").astype(np.float64)
    if rig: pose_robot(Xn)
    V = wp.array(np.ascontiguousarray(X(Xn).astype(np.float32)), dtype=wp.vec3)
    viewer.set_camera(*look_at(list(X(pos)), list(X(tgt)))); viewer.camera.fov = fov; viewer.begin_frame(t)
    if rig:
        viewer.log_state(rig.bench.state)
        for i, (v_, f_, c_) in enumerate(extra): viewer.log_mesh("/rig%d" % i, v_, f_, color=c_, roughness=0.7, backface_culling=False)
    viewer.log_mesh("/ground", gv, gf, color=(0.20, 0.22, 0.25), roughness=0.95, backface_culling=False)
    for nm, g in garr: viewer.log_mesh("/" + nm, V, g, color=tuple(S["colours"][nm]), roughness=0.6, backface_culling=False)
    viewer.end_frame(); im = Image.fromarray(read_frame_gl(viewer)).resize((W, H), Image.LANCZOS)
    if a.view == "verify": ImageDraw.Draw(im).text((14, H - 26), "%s   order: %s   t = %.2f s" % (a.name, " > ".join(S["order"]), t), fill=(240, 240, 240))
    return im

every = int(round(1 / a.fps / dt))
if a.frames:
    for t in [float(x) for x in a.frames.split(",")]: render(int(round(t / dt))).save("%s_%.2f.png" % (os.path.splitext(a.out)[0], t))
else:
    w = iio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for step in range(0, n + 1, every): w.append_data(np.asarray(render(step)))
    w.close()
viewer.close(); print("wrote", a.out, rig.report() if rig else "")
