"""Hand-hand and robot-table interpenetration of a recorded joint trajectory alone (no simulation needed; for dry runs):
   robot_only_audit.py <motion.npz> [stride] [--table-z 0]"""
import sys, os, json, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import ra_core as C
mp = sys.argv[1]; stride = int(sys.argv[2]) if len(sys.argv) > 2 else 2
with np.load(mp, allow_pickle=True) as z: Q = np.asarray(z["joint_q"], np.float64); fps = float(z["fps"]) if "fps" in z.files else 50.0
rob = C.Robot(True)
L = [s for s in rob.shapes if s["side"] == "left" and s["finger"] != "arm"]; R = [s for s in rob.shapes if s["side"] == "right" and s["finger"] != "arm"]
lo, hi = np.array([-63.5, 30 - 38.1, -5.0]), np.array([63.5, 30 + 38.1, 0.0])
hh, tb = [], []
for f in range(0, len(Q), stride):
    bq = rob.fk(Q[f]); W = {s["i"]: rob.world(s, bq) for s in L + R}; w_hh = 0.0; w_tb = 0.0
    for sr in R:
        Vr, Rr, tr = W[sr["i"]]
        d, _ = C.box_depth(Vr, lo, hi); w_tb = max(w_tb, d)
        for sl in L:
            Vl, Rl, tl = W[sl["i"]]
            if np.any(Vr.min(0) > Vl.max(0)) or np.any(Vr.max(0) < Vl.min(0)): continue
            w_hh = max(w_hh, -C.signed_dist(sl["mesh"], (Vr - tl) @ Rl, 3.0).min(), -C.signed_dist(sr["mesh"], (Vl - tr) @ Rr, 3.0).min())
    for sl in L:
        d, _ = C.box_depth(W[sl["i"]][0], lo, hi); w_tb = max(w_tb, d)
    hh.append((f / fps, w_hh * 10)); tb.append((f / fps, w_tb * 10))
hh, tb = np.array(hh), np.array(tb)
for nm, a in (("hand_hand", hh), ("robot_table", tb)):
    i = int(np.argmax(a[:, 1])); print("%-12s worst %.2f mm @ %.2f s | frames >0.05 mm %d, >0.5 mm %d, >1 mm %d of %d" % (nm, a[i, 1], a[i, 0], (a[:, 1] > 0.05).sum(), (a[:, 1] > 0.5).sum(), (a[:, 1] > 1).sum(), len(a)))
