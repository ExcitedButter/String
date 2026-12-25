#!/usr/bin/env python
"""check_dribble.py NAME : bounce times, intervals, apex heights and sideways drift of a dribble run."""
import numpy as np, json, sys, os
HERE = os.path.dirname(os.path.abspath(__file__)); name = sys.argv[1]
c = json.load(open(f"{HERE}/configs/{name}.json")); d = c["_dribble"]; dt = c["simulation"]["dt"]; n = c["simulation"]["frames"]
m = np.load(d["ball_mass_file"]); nb = len(m); run = f"/home/ubuntu/String_World/String_World_Solver/FEM/output/output/{name}"
X = np.array([np.load(f"{run}/x_{k}.npy")[:nb] for k in range(n + 1)]); com = (X * m[None, :, None]).sum(1) / m.sum(); z = com[:, 2]
lo = [i for i in range(1, n) if z[i] < z[i - 1] and z[i] <= z[i + 1] and z[i] < 0.2]; hi = [i for i in range(1, n) if z[i] > z[i - 1] and z[i] >= z[i + 1] and z[i] > 0.5]
print(name, "bounces", len(lo), "intervals", np.round(np.diff(lo) * dt, 3), "apex", z[hi].round(3), "drift m", np.abs(com[:, :2] - com[0, :2]).max().round(4))
