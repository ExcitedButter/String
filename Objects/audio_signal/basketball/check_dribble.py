#!/usr/bin/env python
"""check_dribble.py NAME : bounce times, intervals, apex heights and sideways drift of a dribble run."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import numpy as np, json, sys, os
HERE = os.path.dirname(os.path.abspath(__file__)); name = sys.argv[1]
c = _sw.load_json(f"{HERE}/configs/{name}.json"); d = c["_dribble"]; dt = c["simulation"]["dt"]; n = c["simulation"]["frames"]
m = np.load(d["ball_mass_file"]); nb = len(m); run = f"{_sw.FEM_OUTPUT}/{name}"
X = np.array([np.load(f"{run}/x_{k}.npy")[:nb] for k in range(n + 1)]); com = (X * m[None, :, None]).sum(1) / m.sum(); z = com[:, 2]
lo = [i for i in range(1, n) if z[i] < z[i - 1] and z[i] <= z[i + 1] and z[i] < 0.2]; hi = [i for i in range(1, n) if z[i] > z[i - 1] and z[i] >= z[i + 1] and z[i] > 0.5]
print(name, "bounces", len(lo), "intervals", np.round(np.diff(lo) * dt, 3), "apex", z[hi].round(3), "drift m", np.abs(com[:, :2] - com[0, :2]).max().round(4))
