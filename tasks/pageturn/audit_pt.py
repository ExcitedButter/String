#!/usr/bin/env python
"""CPU interpenetration audit of a page-turn run (render_pt.py frame mapping).
  python audit_pt.py <name> <out prefix> [--every N] [--mode orig|env|moved]"""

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
H = SP.out(os.environ.get("SW_PAGETURN_DIR", "pageturn"), make=False); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pg_common as C                                                 # noqa: E402
from String_World.FEM.extensions.bimanual import compliant_hand                                                 # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("out"); ap.add_argument("--every", type=int, default=1); ap.add_argument("--mode", default="orig")
a = ap.parse_args()
RUN = os.path.join(H, "runs", a.name); sim = os.path.join(RUN, "sim"); ep = _sw.load_json(os.path.join(RUN, "episode.json")); dt = ep["dt"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps = float(z["fps"])
NV = C.NV; FP = [np.asarray(C.page_mesh(nm)[1]) for nm in C.NAMES]
Vb, Fb = compliant_hand.load_obj(os.path.join(RUN, "scene", "book.obj")); Vb = Vb * 100
x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64)


def scene(X, st):
    thin = {}
    for i, nm in enumerate(C.NAMES):
        V = X[i * NV:(i + 1) * NV] * 100; thin[nm] = np.vstack([V, V[FP[i]].mean(1)])
    return dict(thin=thin, solids={"book": (Vb, Fb)})


audit_core.run(a.name, steps, lambda st: np.load(os.path.join(sim, "x_%d.npy" % st)).astype(np.float64),
               lambda st: Q[min(int(round(st * dt * fps)), len(Q) - 1)], ep["meta_file"], x0, scene, a.mode, a.out, every=a.every, t_of=lambda st: round(st * dt, 3))
