#!/usr/bin/env python
"""check_drop.py [NAME ...] : the ball's path after the release (position every 0.2 s), its bounces' heights and where it ends."""
import numpy as np, json, glob, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); R = "/home/ubuntu/String_World/String_World_Solver/FEM/output/output/"
for name in sys.argv[1:] or sorted(os.path.basename(f)[:-5] for f in glob.glob(f"{HERE}/configs/drop_*_s*.json")):
    c = json.load(open(f"{HERE}/configs/{name}.json")); d = c["_drop"]; n = c["simulation"]["frames"]; dt = c["simulation"]["dt"]; nb = d["n_ball_vertices"]
    P = np.array([np.load(f"{R}{name}/x_{k}.npy")[:nb].mean(0) for k in range(0, n + 1, 40)]); ir = int(d["release_s"] / dt / 40)
    print(name, "ramp toward", np.round(d["ramp_dir"][:2], 2), "| xy every 0.2 s after release:", " ".join("(%.2f,%.2f)" % tuple(p[:2]) for p in P[ir::20]),
          "| max z after the first hit: %.2f" % P[ir + 45:, 2].max(), "| rest", P[-1].round(2), "end speed %.2f" % (np.linalg.norm(P[-1] - P[-11]) / (200 * dt)))
