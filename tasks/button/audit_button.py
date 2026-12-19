#!/usr/bin/env python
"""CPU interpenetration audit of a button run (render_button5.py frame mapping).
  python audit_button.py <name> <out prefix> [--every N] [--mode orig|env] [--root DIR]"""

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
ap.add_argument("--clear", action="store_true", help="flex with the cloth-clearance clamp (as render_button5_fix.py)"); ap.add_argument("--root", default=SP.out(os.environ.get("SW_BUTTON_DIR", "button"), make=False))
a = ap.parse_args()
H = a.root; meta = _sw.load_json(os.path.join(H, a.name + "_meta.json")); run = os.path.join(H, a.name); AS = meta["asset"]; dt = meta["dt"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
with np.load(os.path.join(meta["hand_asset"], "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps = float(z["fps"])
L = lambda n: np.load(os.path.join(AS, n))
parts = {nm: (L(nm + "_gidx.npy"), L(nm + "_faces.npy").astype(np.int64)) for nm in ("panel_a", "panel_b", "stud")}
x0 = np.load(os.path.join(run, "x_0.npy")).astype(np.float64)
bary = np.array([[1, 0, 0], [0, 1, 0], [0, 0, 1], [1 / 3, 1 / 3, 1 / 3]] + [[u, v, 1 - u - v] for u in (0.1, 0.3, 0.5, 0.7) for v in (0.1, 0.3, 0.5) if u + v < 0.95])


def scene(X, st):
    thin = {}
    for nm in ("panel_a", "panel_b"):
        g, F = parts[nm]; V = X[g] * 100.0; T = V[F]; thin[nm] = np.einsum("bk,tkd->tbd", bary, T).reshape(-1, 3)
    g, F = parts["stud"]
    return dict(thin=thin, solids={"button": (X[g] * 100.0, F)})


audit_core.run(a.name, steps, lambda st: np.load(os.path.join(run, "x_%d.npy" % st)).astype(np.float64),
               lambda st: Q[min(int(round(st * dt * fps)), len(Q) - 1)], meta["fc_meta"], x0, scene, a.mode, a.out, every=a.every, t_of=lambda st: round(st * dt, 3),
               obstacles=(lambda X: np.vstack([np.vstack([X[g] * 100.0, (X[g] * 100.0)[F].mean(1)]) for g, F in parts.values()])) if a.clear else None)
