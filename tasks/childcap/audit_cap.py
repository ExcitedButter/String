#!/usr/bin/env python
"""CPU interpenetration audit of a child-cap run (render_cap.py mapping).  python audit_cap.py <name> <out> [--every N] [--mode orig|env]"""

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
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("out"); ap.add_argument("--every", type=int, default=1); ap.add_argument("--mode", default="orig"); ap.add_argument("--qfix", default="")
ap.add_argument("--root", default=SP.out("sweep", "childcap", make=False)); a = ap.parse_args()
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # cap_scene (this task folder); runs are read from --root
import cap_scene as S, compliant_hand                                 # noqa: E402
RUN = os.path.join(a.root, "runs", a.name); sim = os.path.join(RUN, "sim"); ep = _sw.load_json(os.path.join(RUN, "episode.json")); dt = ep["dt"]; info = ep["info"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
sl = S.body_slices(info)
surf = {b: compliant_hand.load_obj(os.path.join(info["scene_dir"], b + "_surface.obj")) for b in ("bottle", "inner", "outer")}
Vb_static = (surf["bottle"][0] + [info["xy"][0], info["xy"][1], 0.0]) * 100
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps = float(z["fps"])
x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64)
def scene(X, st):
    sol = {b: (X[sl[b]] * 100, surf[b][1]) for b in ("inner", "outer")}
    sol["bottle"] = (X[sl["bottle"]] * 100 if "bottle" in sl else Vb_static, surf["bottle"][1])
    return dict(solids=sol)
import fixdraw
from robot_scene import YamSharpaBench
_QF = fixdraw.QFix(YamSharpaBench(device="cpu", with_table=True), a.qfix) if a.qfix else None
_qf = (lambda q: _QF.apply(np.array(q, dtype=np.float64))) if _QF else (lambda q: q)
audit_core.run(a.name, steps, lambda st: np.load(os.path.join(sim, "x_%d.npy" % st)).astype(np.float64),
               lambda st: _qf(Q[min(int(round(st * dt * fps)), len(Q) - 1)]), ep["meta_file"], x0, scene, a.mode, a.out, every=a.every, t_of=lambda st: round(st * dt, 3))
