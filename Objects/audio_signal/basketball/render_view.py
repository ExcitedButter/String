#!/usr/bin/env python
"""render_view.py NAME AZIMUTH [GPU] : a check video of the dribble placed at AZIMUTH (the simulated run rotated about the listener),
seen from above and behind the listener (image left = listener's left), with that azimuth's binaural track. -> out/NAME_azNNN_view.mp4"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, os, subprocess, sys, shutil
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); FEM = (_sw.FEM)
name, az = sys.argv[1], float(sys.argv[2]); gpu = sys.argv[3] if len(sys.argv) > 3 else "1"
c = _sw.load_json(f"{HERE}/configs/{name}.json"); d = c["_dribble"]; n = c["simulation"]["frames"]; every = 40
src = f"{_sw.FEM_OUTPUT}/{name}"; tag = f"{name}_az{int(round(az)):03d}"
tmp = os.path.join(os.environ.get("SCRATCH", "/tmp"), tag); shutil.rmtree(tmp, ignore_errors=True); os.makedirs(tmp)
phi = np.deg2rad(az - d["azimuth_deg"]); cs, sn = np.cos(phi), np.sin(phi); n_head = 16        # the head marker's vertices are the last ones
shutil.copy(f"{src}/surface_faces.npy", tmp)
for k in range(0, n + 1, every):
    X = np.load(f"{src}/x_{k}.npy"); Y = X.copy(); m = slice(0, len(X) - n_head)
    Y[m, 0] = X[m, 0] * cs + X[m, 1] * sn; Y[m, 1] = -X[m, 0] * sn + X[m, 1] * cs; np.save(f"{tmp}/x_{k}.npy", Y)
env = dict(os.environ, CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=gpu, EGL_DEVICE=gpu)
silent = f"{_sw.task_output(HERE, 'out')}/{tag}_silent.mp4"
subprocess.run([sys.executable, "tool/render_run_npy.py", "--run", tmp, "--config", f"{HERE}/configs/{name}.json", "--out", silent, "--up", "z",
                "--cam-pos", "0", "-7.0", "5.0", "--cam-target", "0", "-1.3", "0.4", "--fov", "42", "--size", "960", "540", "--fps", "50", "--ground", "0",
                "--ground-size", "6", "--label", "listener (box, nose = facing) at centre; ball at azimuth %g deg" % az],
               cwd=FEM, env=env, check=True, stdout=open(f"{_sw.task_output(HERE, 'out')}/{tag}.render.log", "w"), stderr=subprocess.STDOUT)
subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", silent, "-i", f"{_sw.task_output(HERE, 'out')}/{tag}.wav", "-c:v", "copy", "-c:a", "aac", "-b:a", "192k", f"{_sw.task_output(HERE, 'out')}/{tag}_view.mp4"], check=True)
os.remove(silent); shutil.rmtree(tmp); print(f"{_sw.task_output(HERE, 'out')}/{tag}_view.mp4")
