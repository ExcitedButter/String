#!/usr/bin/env python
"""CPU interpenetration audit of a lockpick run (render_lock.py mapping).  python audit_lock.py <name> <out> [--every N] [--mode orig|env]"""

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
import pen, audit_core                                                # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("out"); ap.add_argument("--every", type=int, default=1); ap.add_argument("--mode", default="orig")
ap.add_argument("--root", default=SP.out("sweep", "lockpick", make=False)); a = ap.parse_args()
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # lock_scene (this task folder); runs are read from --root
import lock_scene as S, compliant_hand                                # noqa: E402
RUN = os.path.join(a.root, "runs", a.name); sim = os.path.join(RUN, "sim"); ep = _sw.load_json(os.path.join(RUN, "episode.json")); dt = ep["dt"]; info = ep["info"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
sl = S.body_slices(info); O = np.array(info["O"]) * 100
surf = {b: compliant_hand.load_obj(os.path.join(info["scene_dir"], b + "_surface.obj")) for b in info["order"]}
Vh, Fh = compliant_hand.load_obj(os.path.join(info["scene_dir"], "housing.obj")); Vh = Vh * 100
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps = float(z["fps"])
x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64)
POST = (np.array([O[0] - 4.6, O[1] + 1.1, 0.0]), np.array([O[0] - 3.1, O[1] + 2.0, O[2] - 2.1])) if os.environ.get("NEWPOST") else (np.array([O[0] - 4.9, O[1] - 1.0, 0.0]), np.array([O[0] - 2.4, O[1] + 1.0, O[2] - 2.1])); BASE = (np.array([O[0] - 8.0, O[1] - 5.0, 0.0]), np.array([O[0] + 0.5, O[1] + 5.0, 0.6]))
def scene(X, st):
    sol = {b: (X[sl[b]] * 100, surf[b][1]) for b in info["order"]}; sol["housing"] = (Vh, Fh)
    return dict(solids=sol, boxes={"stand post": POST, "stand base": BASE})
audit_core.run(a.name, steps, lambda st: np.load(os.path.join(sim, "x_%d.npy" % st)).astype(np.float64),
               lambda st: Q[min(int(round(st * dt * fps)), len(Q) - 1)], ep["meta_file"], x0, scene, a.mode, a.out, every=a.every, t_of=lambda st: round(st * dt, 3))
