#!/usr/bin/env python
"""CPU interpenetration audit of a one-sheet run (render_one.py frame mapping).
  python audit_one.py <run dir> <out prefix> [--every N] [--mode orig|env]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "harness", "bimanual", "common"))
import pen, audit_core                                                # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import one_scene as S                                                 # noqa: E402

ap = argparse.ArgumentParser(); ap.add_argument("run"); ap.add_argument("out"); ap.add_argument("--every", type=int, default=1); ap.add_argument("--mode", default="orig"); ap.add_argument("--qfix", default=""); ap.add_argument("--qtrack", default="")
a = ap.parse_args()
ep = _sw.load_json(os.path.join(a.run, "episode.json")); sim = os.path.join(a.run, "sim")
dt, n, nv = ep["dt"], ep["n_sheets"], ep["n_sheet_vertices"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
with np.load(os.path.join(a.run, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps = float(z["fps"])
Vs, Fs = S.sheet_mesh(); Fs = np.asarray(Fs)
x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64)
PL = S.PLAT; plo = np.array([PL["x0"], PL["y0"], 0.0]) * 100; phi = np.array([PL["x1"], PL["y1"], S.Z_PLAT]) * 100


def scene(X, st):
    thin = {}
    for k in range(n):
        V = X[k * nv:(k + 1) * nv] * 100; thin["sheet%d" % k] = np.vstack([V, V[Fs].mean(1)])
    return dict(thin=thin, boxes={"platform": (plo, phi)})


import fixdraw
from robot_scene import YamSharpaBench
_QF = fixdraw.QFix(YamSharpaBench(device="cpu", with_table=True), a.qfix) if a.qfix else None
_qf = (lambda q: _QF.apply(np.array(q, dtype=np.float64))) if _QF else (lambda q: q)
_QT = fixdraw.QTrack(YamSharpaBench(device="cpu", with_table=True), a.qtrack) if a.qtrack else None
audit_core.run(a.run, steps, lambda st: np.load(os.path.join(sim, "x_%d.npy" % st)).astype(np.float64),
               lambda st: (_QT.apply(_qf(np.array(Q[min(int(round(st * dt * fps)), len(Q) - 1)])), min(int(round(st * dt * fps)), len(Q) - 1)) if _QT else _qf(Q[min(int(round(st * dt * fps)), len(Q) - 1)])), ep["meta_file"], x0, scene, a.mode, a.out, every=a.every, t_of=lambda st: round(st * dt, 3))
