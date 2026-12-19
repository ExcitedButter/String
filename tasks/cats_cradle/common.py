"""Shared constants / helpers for the cradle_open planner."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, glob, re, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
OUT = SP.out("cradle_open")                                  # stage 2 (s2c): assets/, configs/, runs/, logs/
SIM1 = SP.out("render_audit", "cats_cradle", "sim")          # stage 1: fd1r lives here (read-only for stage 2)
ROOT0 = SP.out("cats_cradle", make=False)                    # the original first-pick run fd1 (gen_pick.py --root default)
PREV = "fd1r"


def prev_state(root=SIM1, name=PREV):
    meta = _sw.load_json(os.path.join(root, "assets", name, "meta.json"))
    Q = np.load(os.path.join(meta["motion"], "motion.npz"))["joint_q"].astype(float)
    files = sorted(glob.glob(os.path.join(root, "runs", name, "x_*.npy")), key=lambda f: int(re.search(r"x_(\d+)", f).group(1)))
    x = np.load(files[-1]).astype(np.float64); n = meta["n"]
    return meta, Q, x, n, files[-1]


def setj(kin, q28, kvs, w=1.0):
    q = q28.copy()
    for kv in kvs:
        jn, v = kv.split("="); i = kin.jidx[jn]; v = float(np.clip(float(v), kin.lo[i] + 0.02, kin.hi[i] - 0.02)); q[i] += w * (v - q[i])
    return q


def mj(u):
    u = np.clip(u, 0, 1); return u * u * u * (10 - 15 * u + 6 * u * u)
