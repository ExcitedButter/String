#!/usr/bin/env python
"""check_drop.py {selfdrop,tabledrop} [NAME ...] : the ball's path after the release (position every 0.2 s), its bounces' heights and where it ends."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import os
import numpy as np
import argparse
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("task", choices=("selfdrop", "tabledrop"))
parser.add_argument("names", nargs="*")
args = parser.parse_args()
HERE = os.path.join(_sw.AUDIO, args.task)
R = _sw.FEM_OUTPUT + "/"
for name in args.names or _sw.scene_names(HERE, "drop_*_s*.json"):
    c = _sw.load_json(_sw.scene_config(HERE, name))
    d = c["_drop"]; n = c["simulation"]["frames"]; dt = c["simulation"]["dt"]; nb = d["n_ball_vertices"]
    P = np.array([np.load(f"{R}{name}/x_{k}.npy")[:nb].mean(0) for k in range(0, n + 1, 40)]); ir = int(d["release_s"] / dt / 40)
    print(name, "ramp toward", np.round(d["ramp_dir"][:2], 2), "| xy every 0.2 s after release:", " ".join("(%.2f,%.2f)" % tuple(p[:2]) for p in P[ir::20]),
          "| max z after the first hit: %.2f" % P[ir + 45:, 2].max(), "| rest", P[-1].round(2), "end speed %.2f" % (np.linalg.norm(P[-1] - P[-11]) / (200 * dt)))
