#!/usr/bin/env python
"""render_shake.py NAME --out FILE.mp4 [--cut] [--robot] [--gpu 1] : coloured render of a shake_* run (silent).
  --cut     the wall facing the camera is removed, to see the parts
  --robot   two YAM arms with Sharpa hands on a stand; the right hand holds the box from above and follows its scripted motion
            (drawn, not simulated: the box moves on its script either way)"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, sys
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--out", required=True); ap.add_argument("--cut", action="store_true"); ap.add_argument("--robot", action="store_true")
ap.add_argument("--gpu", default="1"); ap.add_argument("--fps", type=float, default=50.0); ap.add_argument("--frames", default=None)
ap.add_argument("--rig-origin", type=float, nargs=3, default=[0.0, -0.05, 0.10]); ap.add_argument("--frac", type=float, default=0.45)
a = ap.parse_args(); os.environ.update(CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu, EGL_DEVICE=a.gpu)
HERE = str(_sw_root / "tasks/daily_life/shakebox"); FEM = (_sw.FEM); sys.path.insert(0, os.path.join(_sw.ROOT, "Rendering", "harness", "audio", "robot"))
from robotviz import Rig, SceneView                                            # noqa: E402
import imageio.v2 as iio                                                        # noqa: E402
cfg = _sw.load_json(_sw.scene_config(HERE, a.name)); sh = cfg["_shake"]; dt = cfg["simulation"]["dt"]; n = cfg["simulation"]["frames"]; run = f"{_sw.FEM_OUTPUT}/{a.name}"
P = np.load(sh["pose"]); half = P["half"]; F = np.load(f"{run}/surface_faces.npy").astype(np.int32); npart = sh["parts"] * sh["n_part_vertices"]
X0 = np.load(f"{run}/x_0.npy"); Fp = F[(F < npart).all(1)]; Fb = F[(F >= npart).all(1)]
if a.cut: Fb = Fb[X0[Fb][:, :, 1].mean(1) > X0[npart:, 1].min() + 0.002]         # drop the wall nearest the camera
rig = Rig(a.rig_origin) if a.robot else None; sv = SceneView(960, 540, rig, shadow=3.0, ground=3.0)
if rig: v_, f_ = rig.stand_mesh(0.0); sv.add_static("stand", v_, f_, (0.30, 0.31, 0.34))
cam = ([0.0, -0.12, 0.42], [0.0, 0.3, 0.3], 35.0); started = False

def render(step):
    global started
    Xn = np.load(f"{run}/x_{step}.npy").astype(np.float64)
    if rig:                                                                    # palm on the lid, fingers along the box and over its end
        R = P["R"][step]; p = P["p"][step] + R @ [0.0, 0.0, half[2] + 0.003]
        if not started: rig.start("right", p, palm_dir=-R[:, 2], fingers_dir=-R[:, 0], frac=a.frac); started = True
        else: rig.palm("right", p, palm_dir=-R[:, 2], fingers_dir=-R[:, 0], frac=a.frac)
        rig.apply()
    return sv.frame(step * dt, cam, [("parts", Xn, Fp, (0.72, 0.74, 0.78)), ("box", Xn, Fb, (0.86, 0.70, 0.36))])

every = int(round(1 / a.fps / dt))
if a.frames:
    for t in [float(x) for x in a.frames.split(",")]: render(int(round(t / dt))).save("%s_%.2f.png" % (os.path.splitext(a.out)[0], t))
else:
    w = iio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for step in range(0, n + 1, every): w.append_data(np.asarray(render(step)))
    w.close()
sv.close(); print("wrote", a.out, rig.report() if rig else "")
