
# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import os, sys, json, re
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
import numpy as np
from pencheck import Robot, check_frame, summarize, worst_per_frame
J = SP.out("nut", make=False); N = sys.argv[1] if len(sys.argv) > 1 else "screw8_i3"; every = int(sys.argv[2]) if len(sys.argv) > 2 else 4
cfg = _sw.load_json(f"{J}/{N}.json"); meta = _sw.load_json(f"{J}/{N}_meta.json"); nn = meta["n_nut"]; bxy = meta["nut_xy"]
dt = cfg["simulation"]["dt"]; run = f"{J}/{N}"
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
F = np.load(f"{run}/surface_faces.npy").astype(np.int32); Fn = F[(F < nn).all(1)]
Vb, Fb = [], []
for l in open(meta["bolt_obj"]):
    if l.startswith("v "): Vb.append([float(x) for x in l.split()[1:4]])
    elif l.startswith("f "): Fb.append([int(x) - 1 for x in l.split()[1:4]])
Vb = (np.array(Vb) + [bxy[0], bxy[1], 0.0]) * 100.0; Fb = np.array(Fb)
z = np.load(os.path.join(meta["asset"], "motion.npz"), allow_pickle=True); Q = z["joint_q"]; fps = float(z["fps"])
rob = Robot(); allr = []
for j in range(0, len(steps), every):
    s = steps[j]; X = np.load(f"{run}/x_{s}.npy")[:nn] * 100.0
    f = min(int(round(s * dt * fps)), len(Q) - 1)
    rows = check_frame(rob, Q[f], [dict(name="nut", V=X, F=Fn, closed=True), dict(name="bolt", V=Vb, F=Fb, closed=True)])
    allr.append((s * dt, j, rows))
res = summarize(allr)
json.dump(dict(run=N, every=every, worst=res, per_frame=worst_per_frame(allr)), open(os.path.join(SP.out("render_audit", "nut"), f"pen_{N}.json"), "w"), indent=1)
