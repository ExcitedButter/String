#!/usr/bin/env python
"""CPU interpenetration audit of a Jenga loop run (render_loop.py mapping).  python audit_jenga.py <name> <out> [--every N] [--mode orig|env]"""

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
ap.add_argument("--root", default=SP.out("sweep", "jenga", make=False)); a = ap.parse_args()
RUN = os.path.join(a.root, "runs", a.name); sim = os.path.join(RUN, "sim"); ep = _sw.load_json(os.path.join(RUN, "episode.json")); dt = ep["dt"]; nb, nv = ep["n_blocks"], ep["n_block_vertices"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
F = np.load(os.path.join(sim, "surface_faces.npy")).astype(np.int64)
faces = [F[(F >= i * nv).all(1) & (F < (i + 1) * nv).all(1)] - i * nv for i in range(nb)]
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps = float(z["fps"])
x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64)
def scene(X, st):
    return dict(solids={ep["blocks"][i]: (X[i * nv:(i + 1) * nv] * 100, faces[i]) for i in range(nb)})
audit_core.run(a.name, steps, lambda st: np.load(os.path.join(sim, "x_%d.npy" % st)).astype(np.float64),
               lambda st: Q[min(int(round(st * dt * fps)), len(Q) - 1)], ep["meta_file"], x0, scene, a.mode, a.out, every=a.every, t_of=lambda st: round(st * dt, 3))
