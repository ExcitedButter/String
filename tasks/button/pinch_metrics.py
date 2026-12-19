#!/usr/bin/env python
"""The left hand's pinch on the button: slip and rotation of the button relative to the pinching fingers, and fingertip forces.
  slip (mm): the simulated disc centre against where the hand is commanded to carry it (the disc frame rigid in the wrist, FK), given
             along the disc's commanded axes W (leading direction), A (axis), T (up);
  rotation (deg): angle between the simulated and the commanded disc orientation, and its part about the disc's own axis A (spin
             in the pinch) and about W / T;
  forces (N): the tie force of each force-controlled thumb link (its norm and the component along the pinch).
Also lists the Dirichlet regions of the button body from the scene JSON.   python pinch_metrics.py <name>"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, re, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
HERE = SP.out(os.environ.get("SW_BUTTON_DIR", "button"), make=False); name = sys.argv[1]      # the task output directory (runs, configs)
meta = _sw.load_json(os.path.join(HERE, name + "_meta.json")); cfg = _sw.load_json(os.path.join(HERE, name + ".json")); AS = meta["asset"]; run = os.path.join(HERE, name)
dt = meta["dt"]; sub = meta["substeps"]; L = lambda n: np.load(os.path.join(AS, n)); gs = L("stud_gidx.npy"); S_loc = L("stud_local.npy"); DC = L("disc_cmd.npy")
print("Dirichlet regions of the button body in %s.json:" % name)
for b in cfg["bodies"]:
    if b["name"] == "stud":
        for d in b.get("dirichlet", []): print("   %d vertices, %s, release_frame %s (step) = %.2f s" % (len(d["select"]), "keyframes" if "motion" in d else "fixed in place", d.get("release_frame", "never"), d.get("release_frame", -1) * dt))
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
def fit(P, Q):
    pc, qc = P.mean(0), Q.mean(0); U, _, Vt = np.linalg.svd((P - pc).T @ (Q - qc)); d = np.sign(np.linalg.det(Vt.T @ U.T)); R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, qc - R @ pc
rows = []
for s in steps:
    X = np.load(os.path.join(run, "x_%d.npy" % s)).astype(np.float64)[gs]; R, t = fit(S_loc, X); M = DC[min(s // sub, len(DC) - 1)]
    dl = (t - M[:3, 3]) @ M[:3, :3]; Rr = M[:3, :3].T @ R; ang = np.degrees(np.arccos(np.clip((np.trace(Rr) - 1) / 2, -1, 1)))
    rv = 0.5 * np.array([Rr[2, 1] - Rr[1, 2], Rr[0, 2] - Rr[2, 0], Rr[1, 0] - Rr[0, 1]]); rv = np.degrees(rv) if ang < 1e-6 else rv / max(np.linalg.norm(rv), 1e-12) * ang
    rows.append([s, *(dl * 1e3), np.linalg.norm(dl) * 1e3, ang, *rv])
T = np.array(rows); out = dict(step=T[:, 0], slip_w=T[:, 1], slip_a=T[:, 2], slip_t=T[:, 3], slip=T[:, 4], rot=T[:, 5], rot_w=T[:, 6], rot_a=T[:, 7], rot_t=T[:, 8])
forces = {}
if meta.get("fc_meta") and os.path.exists(meta["fc_meta"]):
    sys.path.insert(0, SP.COMMON); from String_World.FEM.extensions.bimanual import compliant_hand
    rr = compliant_hand.read_run(run, meta["fc_meta"])
    for k, g in rr.items():
        gi = [int(np.argmin(np.abs(np.asarray(g["steps"]) - s))) for s in T[:, 0]]; forces[k] = (np.asarray(g["force_norm"])[gi], np.asarray(g["force_axes"])[gi], np.asarray(g["error_mm"])[gi])
        out["force_" + k] = forces[k][0]; out["err_" + k] = forces[k][2]
np.savez(os.path.join(HERE, name + "_pinch.npz"), **out)
ref = np.searchsorted(T[:, 0], meta["fix_step"] + 100)                                      # slip is counted from 0.2 s after the fixation ends (the button has seated)
print("button against the pinching hand, per phase end (slip mm along W / A / T and total; rotation deg total and about W / A / T); slip since the seating at step %d in brackets" % T[min(ref, len(T) - 1), 0])
for p in meta["phases"]:
    s1 = (p["end"] + 1) * sub; i = np.searchsorted(T[:, 0], s1, side="right") - 1
    if i < 0 or T[i, 0] < p["start"] * sub: continue
    r = T[i]; r0 = T[min(ref, i)]; fs = "  ".join("%s %.2f N (err %.2f mm)" % (k.replace("_tip", ""), v[0][i], v[2][i]) for k, v in forces.items())
    print("  %-8s %5d | slip %6.2f %6.2f %6.2f = %5.2f mm [%5.2f] | rot %5.2f deg (W %5.2f A %5.2f T %5.2f) [%5.2f] | %s" % (p["name"], r[0], r[1], r[2], r[3], r[4], np.linalg.norm(r[1:4] - r0[1:4]), r[5], r[6], r[7], r[8], abs(r[5] - r0[5]), fs))
held = T[(T[:, 0] >= meta["fix_step"]) & (T[:, 0] < meta.get("open_step", 1e9))]
if len(held): print("while pinched and free (steps %d..%d): largest slip %.2f mm, largest rotation %.2f deg" % (held[0, 0], held[-1, 0], held[:, 4].max(), held[:, 5].max()))
