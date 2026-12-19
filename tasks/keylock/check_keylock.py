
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
H = sys.argv[4] if len(sys.argv) > 4 else SP.out("keylock", make=False); N = sys.argv[1]; every = int(sys.argv[2]); asset = sys.argv[3]
cfg = _sw.load_json(f"{H}/{N}.json"); meta = _sw.load_json(f"{H}/{N}_meta.json"); run = f"{H}/{N}"; AS = meta["asset"]
dt = float(cfg["simulation"]["dt"])
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
bod = {n: (np.load(os.path.join(AS, n + "_gidx.npy")), np.load(os.path.join(AS, n + "_faces.npy")).astype(np.int32)) for n in ("plug", "bolt", "key") if os.path.exists(os.path.join(AS, n + "_gidx.npy"))}
stat = {n: (np.load(os.path.join(AS, n + "_rest.npy")) * 100.0, np.load(os.path.join(AS, n + "_faces.npy")).astype(np.int32)) for n in ("housing", "guide")}
z = np.load(os.path.join(asset, "motion.npz"), allow_pickle=True); Q = z["joint_q"]; fps = float(z["fps"])
rob = Robot(); allr = []
for j in range(0, len(steps), every):
    s = steps[j]; X = np.load(f"{run}/x_{s}.npy").astype(np.float64) * 100.0
    f = min(int(round(s * dt * fps)), len(Q) - 1)
    objs = [dict(name=n, V=X[g], F=F, closed=True) for n, (g, F) in bod.items()] + [dict(name=n, V=V, F=F, closed=True) for n, (V, F) in stat.items()]
    rows = check_frame(rob, Q[f], objs)
    allr.append((s * dt, j, rows))
res = summarize(allr, top=30)
json.dump(dict(run=N, every=every, worst=res, per_frame=worst_per_frame(allr)), open(os.path.join(SP.out("render_audit", "keylock"), f"pen_{N}.json"), "w"), indent=1)
