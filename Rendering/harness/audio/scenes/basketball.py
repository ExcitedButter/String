#!/usr/bin/env python
"""render_dribble.py NAME AZIMUTH --out FILE.mp4 [--robot] [--gpu 1] : coloured check video of the dribble at AZIMUTH (silent), from above
and behind the listener (image left = the listener's left). The simulated run is at one bearing; other bearings turn the listener and the
camera about the listener's place, which is the same picture as turning the dribble.
  --robot   two YAM arms with Sharpa hands on a stand by the ball; the left hand, palm down, follows the scripted hand pad
            (drawn, not simulated: the pad is what touches the ball in the solver)"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, sys
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("azimuth", type=float); ap.add_argument("--out", required=True); ap.add_argument("--robot", action="store_true")
ap.add_argument("--gpu", default="1"); ap.add_argument("--fps", type=float, default=50.0); ap.add_argument("--frames", default=None)
ap.add_argument("--base", type=float, nargs=3, default=[0.46, -0.30, 0.84], help="the left arm's base relative to the dribbling spot (m): beside the ball, so the stand stays clear of the dribble as it drifts")
ap.add_argument("--cam", type=float, nargs=7, default=[0, -7.0, 5.0, 0, -1.3, 0.4, 42.0], help="camera position, target, fov in the listener's frame")
a = ap.parse_args(); os.environ.update(CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu, EGL_DEVICE=a.gpu)
HERE = str(_sw_root / "tasks/Olympics/basketball/audio"); FEM = (_sw.FEM); sys.path.insert(0, os.path.join(_sw.ROOT, "Rendering", "harness", "audio", "robot"))
from robotviz import Rig, SceneView, BASE_X                                    # noqa: E402
import imageio.v2 as iio                                                        # noqa: E402
from PIL import ImageDraw                                                       # noqa: E402
cfg = _sw.load_json(_sw.scene_config(HERE, a.name)); d = cfg["_dribble"]; dt = cfg["simulation"]["dt"]; n = cfg["simulation"]["frames"]; run = f"{_sw.FEM_OUTPUT}/{a.name}"
F = np.load(f"{run}/surface_faces.npy").astype(np.int32); nb = d["n_ball_vertices"]; X0 = np.load(f"{run}/x_0.npy"); nh = sum(1 for l in open(cfg["colliders"][1]["file"]) if l.startswith("v ")); i_head = len(X0) - nh
Fball = F[(F < nb).all(1)]; Fpad = F[((F >= nb) & (F < i_head)).all(1)]; Fhead = F[(F >= i_head).all(1)]; hz = np.load(d["hand_z"]); spot = np.array(d["spot"])
phi = np.deg2rad(a.azimuth - d["azimuth_deg"]); cs, sn = np.cos(phi), np.sin(phi)
def turn(P): P = np.array(P, float); x, y = P[..., 0].copy(), P[..., 1].copy(); P[..., 0] = x * cs - y * sn; P[..., 1] = x * sn + y * cs; return P   # listener and camera, turned the other way
rig = Rig(spot + [a.base[0] + BASE_X, a.base[1], a.base[2] - 0.0254], on_table=False) if a.robot else None; sv = SceneView(960, 540, rig, shadow=8.0, ground=8.0)
if rig: v_, f_ = rig.stand_mesh(0.0); sv.add_static("stand", v_, f_, (0.30, 0.31, 0.34))
cam = (turn(a.cam[0:3]), turn(a.cam[3:6]), a.cam[6]); started = False

def render(step):
    global started
    Xn = np.load(f"{run}/x_{step}.npy").astype(np.float64); Xn[i_head:] = turn(Xn[i_head:])
    meshes = [("ball", Xn, Fball, (0.90, 0.42, 0.10)), ("listener", Xn, Fhead, (0.30, 0.55, 0.85))]
    if rig:
        pad = Xn[nb:i_head]; p = np.array([pad[:, 0].mean(), pad[:, 1].mean(), hz[step]])                # the pad's underside is the palm
        if not started: rig.start("left", p, frac=0.12); started = True
        else: rig.palm("left", p, frac=0.12)
        rig.apply()
    else: meshes.append(("pad", Xn, Fpad, (0.15, 0.35, 0.75)))
    im = sv.frame(step * dt, cam, meshes)
    ImageDraw.Draw(im).text((14, im.height - 26), "listener (blue box, nose = facing) at centre; ball at azimuth %g deg   t = %.2f s" % (a.azimuth, step * dt), fill=(235, 235, 235)); return im

every = int(round(1 / a.fps / dt))
if a.frames:
    for t in [float(x) for x in a.frames.split(",")]: render(int(round(t / dt))).save("%s_%.2f.png" % (os.path.splitext(a.out)[0], t))
else:
    w = iio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for step in range(0, n + 1, every): w.append_data(np.asarray(render(step)))
    w.close()
sv.close(); print("wrote", a.out, rig.report() if rig else "")
