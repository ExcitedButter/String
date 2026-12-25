#!/usr/bin/env python
"""Single-string plectrum pluck configs for String_World FEM (same construction as tool/gen_harp.py's pluck test,
but read-only on the repo's assets). Usage: make_pluck.py NOTE [--start 0.1] [--ring 3.0] [--dir 0.8,0.6,0]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, json, os
import numpy as np
FEM = (_sw.FEM)
ap = argparse.ArgumentParser(); ap.add_argument("note"); ap.add_argument("--start", type=float, default=0.1)
ap.add_argument("--ring", type=float, default=3.0); ap.add_argument("--dir", default="0.8,0.6,0"); ap.add_argument("--speed", type=float, default=0.3)
ap.add_argument("--name", default=None); ap.add_argument("--save-every", type=int, default=10)
a = ap.parse_args()
base = _sw.load_json(f"{FEM}/app/config/harp_pluck_angled.json")
L = _sw.load_json(f"{FEM}/asset/harp/harp_layout.json")
s = {x["name"]: x for x in L["strings"]}[a.note]
dt = base["simulation"]["dt"]
P = np.array(s["pluck_cm"]) / 100.0; u = np.array(s["dir"]); w = np.cross([1.0, 0, 0], u); w /= np.linalg.norm(w)
cx, cw, cu = [float(v) for v in a.dir.split(",")]
d = cx * np.array([1.0, 0, 0]) + cw * w + cu * u; d /= np.linalg.norm(d)
travel = 2 * 0.025 / max(d[0], 0.2); t_move = travel / a.speed
sf = int(round(a.start / dt)); ef = sf + int(round(t_move / dt)); frames = ef + int(round(a.ring / dt))
name = a.name or f"av_pluck_{a.note}"
base["simulation"].update(frames=frames, output_dir=f"{_sw.FEM_OUTPUT}/{name}", save_every=a.save_every)
pl = [c for c in base["colliders"] if c["name"] == "plectrum"][0]
pl["translation"] = (P - 0.5 * travel * d).tolist()
pl["motion"] = {"type": "translation", "velocity": (a.speed * d).tolist(), "start_frame": sf, "end_frame": ef}
base["_pluck"] = {"string": a.note, "material": s["material"], "f0": s["f0"], "point_m": P.tolist(), "start_frame": sf, "end_frame": ef,
                  "t_contact_nominal_s": (sf + ef) / 2 * dt, "plectrum_radius": 0.008, "direction": d.tolist(), "speed": a.speed}
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "configs", name + ".json")
json.dump(base, open(out, "w"), indent=1); print(out)
