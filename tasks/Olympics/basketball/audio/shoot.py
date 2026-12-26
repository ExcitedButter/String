#!/usr/bin/env python
"""shoot.py NAME [--strokes 8] [--gpu 1] [gen_dribble args...] : build a dribble stroke by stroke.
The hand is open loop in the solver, so each stroke's time and place are taken from the simulated ball: run with k strokes, find the
free apex after the k-th bounce (time, height, x, y), make the hand wait just above that point and start stroke k+1 at that instant, repeat. The solver is
deterministic, so the first k strokes replay identically. The last run (all strokes) is the result: SW_FEM_OUTPUT/NAME."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, subprocess, sys
import shutil
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); FEM = (_sw.FEM)
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--strokes", type=int, default=8); ap.add_argument("--gpu", default=os.environ.get("CUDA_VISIBLE_DEVICES") or "0")
a, rest = ap.parse_known_args()
if not a.name or a.name in {".", ".."} or _Path(a.name).name != a.name:
    ap.error("Use a single run name")
run = _Path(_sw.FEM_OUTPUT) / a.name
if run.is_symlink() or run.exists():
    ap.error("Choose a fresh run name or SW_FEM_OUTPUT directory")
env = dict(os.environ, CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu)
sched = [[0.005, 0.0, 0.0, 1.03]]; sfile = f"{_sw.task_output(HERE, 'work')}/{a.name}_schedule.json"; log = []
while True:
    json.dump(sched, open(sfile, "w"))
    cfgp = subprocess.check_output([sys.executable, f"{HERE}/gen_dribble.py", "--name", a.name, "--schedule", sfile] + rest, text=True).strip()
    if run.exists():
        # Only this invocation's previous stroke is a temporary run.
        shutil.rmtree(run)
    with open(f"{_sw.task_output(HERE, 'out')}/{a.name}.sim.log", "w") as stream:
        subprocess.run([env.get("SW_CS_RUN", "build/release/cs_run"), cfgp],
                       cwd=FEM, env=env, check=True, stdout=stream, stderr=subprocess.STDOUT)
    c = _sw.load_json(cfgp); d = c["_dribble"]; dt = c["simulation"]["dt"]; n = c["simulation"]["frames"]
    m = np.load(d["ball_mass_file"]); nb = len(m)
    X = np.array([np.load(f"{_sw.FEM_OUTPUT}/{a.name}/x_{k}.npy")[:nb] for k in range(n + 1)]); com = (X * m[None, :, None]).sum(1) / m.sum(); z = com[:, 2]
    ir = int(round((sched[-1][0] + d["t_acc"]) / dt)); ib = ir + int(np.argmin(z[ir:])); ia = ib + int(np.argmax(z[ib:]))
    top = float(z[ia] + d["radius"]); off = com[ia, :2] - np.array(d["spot"][:2])
    log.append(dict(stroke=len(sched), bounce_t=ib * dt, apex_t=ia * dt, apex_top=top, dx=float(off[0]), dy=float(off[1])))
    print(log[-1], flush=True)
    assert ia < n - 2 and top > 0.6, "the ball did not come back up"
    if len(sched) >= a.strokes: break
    sched.append([float(ia * dt), float(off[0]), float(off[1]), top + 0.004])   # wait 4 mm above the apex, start the stroke at the apex
json.dump(log, open(f"{_sw.task_output(HERE, 'out')}/{a.name}_shoot.json", "w"), indent=1)
