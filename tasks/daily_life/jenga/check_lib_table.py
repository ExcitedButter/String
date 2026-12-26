#!/usr/bin/env python
"""Deepest point of any drawn hand/arm link below the tabletop (z = 0) over each library plan (full link meshes, sampled).
  python check_lib_table.py <lib dir> [layers...]"""
import os, sys, json, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "harness", "bimanual", "common"))
import pen                                                             # noqa: E402
from robot_scene import YamSharpaBench                                 # noqa: E402
b = YamSharpaBench(device="cpu", with_table=True); g = pen.RobotGeom(b, n_sample=1500)
lib = sys.argv[1]; Ls = [int(x) for x in sys.argv[2:]] or [4, 6, 8, 10, 12]
for L in Ls:
    z = np.load("%s/L%d/motion.npz" % (lib, L), allow_pickle=True); Q = z["joint_q"]; sc = json.loads(str(z["scene"]))
    pull = "right" if sc["jenga"]["blocks"][0]["pull_hand"] == "R" else "left"
    ph = {p["name"]: (p["start"], p["end"]) for p in sc[pull + "_phases"]}
    worst = (0.0, None, None)
    for f in range(0, len(Q), 2):
        BQ = pen.fk(b, Q[f])
        for ln, W in pen.link_samples_world(g, BQ).items():
            if not ln.startswith(("left", "right")) or "base" in ln: continue
            if W[:, 2].min() < worst[0]: worst = (W[:, 2].min(), ln, [n for n, (a, bb) in ph.items() if a <= f <= bb])
    print("L%d deepest below table %.2f mm %s %s" % (L, -worst[0] * 10, worst[1], worst[2]), flush=True)
