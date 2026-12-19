#!/usr/bin/env python
"""Tri-view video of a letter-into-envelope run with the whole robot: the two YAM arms and Sharpa hands replay the recorded joint
trajectory (the asset's motion.npz), the simulated envelope, letter and soft pads (x_<step>.npy) are drawn on top, plus the stand
(drawn only: the envelope's clamped bottom is a prescribed region). Modelled on jenga/render_jenga.py.
  python render_envelope.py --name h1 [--every 2] [--frames 0,100,...]

RENDER-AUDIT FIXED COPY (2026-12-01, render_audit/envelope/render_envelope_fix.py; the task directory is read only):
the force-controlled thumb link is no longer drawn twice (real thumb DP+elastomer at the IK pose, sunk up to 2.2 mm into the
letter, plus the orange simulated envelope on top). Now only the simulated envelope surface is drawn (orange, simulated vertex
positions), the real DP+elastomer meshes are hidden, and the thumb chain (CMC..IP joints) is re-solved so the thumb meets the
envelope without a gap (_tools/fcdraw.py). Everything is still drawn with viewer.log_state / log_mesh (lab_render/capture.py
compatible). --nofix: original drawing.
Outputs go to render_audit/envelope/ by default."""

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
HERE = SP.out("envelope", make=False)          # task directory (read only)
OUTD = SP.out("render_audit", "envelope")
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [os.path.dirname(os.path.abspath(__file__)), SP.COMMON]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image                            # noqa: E402
import env_common as C                           # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True); ap.add_argument("--out", default=None)
ap.add_argument("--every", type=int, default=2); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2)
ap.add_argument("--frames", default=None, help="comma list of saved-frame indices: PNGs only"); ap.add_argument("--blob", action="store_true", help="also draw the orange fc tet blob (old look)"); ap.add_argument("--nofix", action="store_true"); ap.add_argument("--vcam", default=None, help="px,py,pz,tx,ty,tz,fov: replaces the 2nd panel camera (verification close-ups)"); ap.add_argument("--title", default="YAM + SHARPA  ·  letter into an envelope")
a = ap.parse_args()
run = os.path.join(HERE, a.name); cfg = _sw.load_json(run + ".json"); meta = _sw.load_json(run + "_meta.json"); out = a.out or os.path.join(OUTD, a.name + "_fix.mp4")
n_sub = int(cfg["simulation"]["save_every"]); dt = float(cfg["simulation"]["dt"]); fps_out = 1.0 / (dt * n_sub)
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
g = np.load(os.path.join(meta["scene_dir"], "grids.npz"), allow_pickle=True); ne, nl = meta["n_env"], meta["n_letter"]
both = lambda F: np.asarray(F).astype(np.int32).flatten()        # one copy of each face, drawn two-sided (backface culling off)
Fe = wp.array(both(g["Fe"]), dtype=wp.int32); Fl = wp.array(both(g["Fl"]), dtype=wp.int32)
pads = []; off = ne + nl
for nm, n in zip(meta.get("pad_names", []), meta.get("n_pads", [])):
    T = np.load(os.path.join(meta["scene_dir"], nm + "_tets.npy")); f = np.vstack([T[:, [0, 1, 2]], T[:, [0, 1, 3]], T[:, [0, 2, 3]], T[:, [1, 2, 3]]]); s = np.sort(f, axis=1)
    _, i, c = np.unique(s, axis=0, return_index=True, return_counts=True); pads.append((nm, off, n, wp.array(both(f[i[c == 1]]), dtype=wp.int32))); off += n
fcl = []          # force-controlled links: their simulated vertices follow the letter in x_<step>.npy; drawn from the tet surface
if "fc" in meta:
    fm = _sw.load_json(meta["fc_meta"]); o2 = ne + nl
    for nm, gl in fm["links"].items():
        T = np.array([[int(v) - 1 for v in l.split()[5:9]] for l in open(gl["mesh"]).read().split("$Elements\n")[1].split("$EndElements")[0].strip().split("\n")[1:]])
        f = np.vstack([T[:, [0, 1, 2]], T[:, [0, 1, 3]], T[:, [0, 2, 3]], T[:, [1, 2, 3]]]); sr = np.sort(f, axis=1)
        _, i, c = np.unique(sr, axis=0, return_index=True, return_counts=True); fcl.append((nm, o2, gl["n_vertices"], wp.array(both(f[i[c == 1]]), dtype=wp.int32))); o2 += gl["n_vertices"]
hands = meta.get("mode") == "hands"
if hands:
    with np.load(os.path.join(HERE, meta["hand_asset"], "motion.npz"), allow_pickle=True) as z:
        Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"]); sc = json.loads(str(z["scene"]))
    phases = {"L": sc.get("left_phases", []), "R": sc.get("right_phases", [])}
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
from fcdraw import FCDraw                        # noqa: E402
FX = FCDraw(bench, meta["fc_meta"], run) if ("fc" in meta and not a.nofix) else None
# the stand: a block from the table to the envelope's bottom seam with two cheeks that clamp the lowest CLAMP of the sheets
def box(x0, x1, y0, y1, z0, z1):
    V = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], np.float32) * 100
    F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]], np.int32)
    return wp.array(V, dtype=wp.vec3), wp.array(both(F), dtype=wp.int32)
hw = C.W / 2 + 0.01
stand = [box(-hw, hw, C.YC - 0.03, C.YC + 0.03, 0.0, C.Z0 - 0.001), box(-hw, hw, C.YC - 0.012, C.YC - 0.002, C.Z0 - 0.001, C.Z0 + C.CLAMP), box(-hw, hw, C.YC + 0.002, C.YC + 0.012, C.Z0 - 0.001, C.Z0 + C.CLAMP)]
yc, zl = C.YC * 100, C.ZL * 100
cams = [{"name": "FRONT", "pos": [0.0, -50.0, 58.0], "target": [0.0, yc - 2, zl + 2.0], "fov": 40.0},
        {"name": "MOUTH (from above, robot side)", "pos": [2.0, yc - 20.0, zl + 30.0], "target": [0.0, yc + 0.5, zl - 1.0], "fov": 34.0},
        {"name": "BACK (from behind the envelope)", "pos": [-22.0, yc + 44.0, zl + 16.0], "target": [0.0, yc, zl + 1.0], "fov": 30.0}]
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


def phase_at(f, ph_):
    for p in ph_:
        if p["start"] <= f <= p["end"]: return p["name"]
    return "hold"


def render(j):
    step = steps[j]; X = np.load(os.path.join(run, "x_%d.npy" % step)).astype(np.float32) * 100.0
    if hands:
        f = min(int(round(step * dt * fps_rec)), len(Q) - 1); qf = Q[f]
        if FX is not None: qf = FX.apply(step, Q[f])[0]
        bench.joint_q[:] = qf; bench._fk()
        if FX is not None: FX.hide()
    views = []
    for cam in cams:
        viewer.set_camera(*look_at(cam["pos"], cam["target"])); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 5.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        for i, (sv, sf) in enumerate(stand): viewer.log_mesh("/stand_%d" % i, sv, sf, color=(0.25, 0.27, 0.32), roughness=0.9, backface_culling=False)
        viewer.log_mesh("/envelope", wp.array(np.ascontiguousarray(X[:ne]), dtype=wp.vec3), Fe, color=(0.86, 0.72, 0.45), roughness=0.9, backface_culling=False)
        viewer.log_mesh("/letter", wp.array(np.ascontiguousarray(X[ne:ne + nl]), dtype=wp.vec3), Fl, color=(0.95, 0.95, 0.98), roughness=0.9, backface_culling=False)
        if FX is not None:
            for nm, V, F in FX.envelope(X, scale=1.0): viewer.log_mesh("/fc_" + nm, wp.array(np.ascontiguousarray(V), dtype=wp.vec3), wp.array(np.ascontiguousarray(F).flatten(), dtype=wp.int32), color=(0.95, 0.45, 0.15), roughness=0.7, backface_culling=False)
        for nm, o, n, pf in (fcl if FX is None else []): viewer.log_mesh("/fc_" + nm, wp.array(np.ascontiguousarray(X[o:o + n]), dtype=wp.vec3), pf, color=(0.95, 0.45, 0.15), roughness=0.7, backface_culling=False)
        for nm, o, n, pf in pads: viewer.log_mesh("/" + nm, wp.array(np.ascontiguousarray(X[o:o + n]), dtype=wp.vec3), pf, color=(0.15, 0.55, 0.85), roughness=0.8, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    cap = ("left hand: %s   |   right hand: %s" % (phase_at(f, phases["L"]), phase_at(f, phases["R"]))) if hands else "scripted stage (no hands)"
    return lay.compose(views, names, a.title, "t = %5.2f s" % (step * dt), (("envelope, letter, orange force-controlled thumb tip: simulated (drawn as simulated)  |  robot: IK replay" if FX is not None else "envelope, letter, orange thumb link (force-controlled): simulated  |  robot: IK replay (commanded)") if fcl else "envelope, letter, blue pads: simulated (contact + friction)  |  robot: IK joint trajectory replay"), cap)


if a.frames:
    os.makedirs(os.path.join(OUTD, "frames"), exist_ok=True)
    for j in [int(s) for s in a.frames.split(",")]:
        j = min(j, len(steps) - 1); render(j).save(os.path.join(OUTD, "frames", "%s%s_%s_%04d.png" % ("nofix" if a.nofix else "fix", "_v" if a.vcam else "", a.name, j))); print("frame", j)
else:
    w = iio.get_writer(out, fps=fps_out / a.every, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    todo = list(range(0, len(steps), a.every))
    for k, j in enumerate(todo):
        w.append_data(np.asarray(render(j)))
        if k % 50 == 0: print("[env] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", out)
viewer.close()
