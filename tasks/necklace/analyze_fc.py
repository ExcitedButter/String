#!/usr/bin/env python
"""No-pads runs: thumb force / tracking error (compliant_hand.read_run) and how the tabs sit in the pinch.
The tab's slip is measured against the rigid index middle phalanx: <name>_tab{L,R}_kf.npy is where the tab nodes WOULD be if glued to the phalanx from the
grasp frame on; reported: displacement of the tab's centroid from that (mm) and the tab's rotation from it (deg).   python analyze_fc.py <name>"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import sys, os, json, re, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
from String_World.FEM.extensions.bimanual import compliant_hand as CH
import nk_scene as S
HERE = SP.out("necklace"); name = sys.argv[1]; m = _sw.load_json(os.path.join(HERE, name + "_meta.json")); run = os.path.join(HERE, name); AS = os.path.join(HERE, m["asset"])
V, T, info = S.necklace_mesh(m["P"]); X0 = np.load(os.path.join(run, "x_0.npy")); perm = S.file_to_run(np.load(os.path.join(HERE, name + "_v0.npy")), X0[:m["n_bodies"]])
steps = sorted(int(x.group(1)) for x in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if x); sub = m["sub"]; fg = m["f_grasp"]; rel = m["release_step"]; prs = m["pad_release_step"]
r = CH.read_run(run, m["fc_meta"]); ph_at = lambda st: next((q["name"] for q in m["phases"] if q["start"] <= st * m["dt"] * m["fps"] <= q["end"] + 0.999), "-")
def fit(A, B):
    ca, cb = A.mean(0), B.mean(0); U, _, Vh = np.linalg.svd((A - ca).T @ (B - cb)); R = (U @ Vh).T
    if np.linalg.det(R) < 0: Vh[-1] *= -1; R = (U @ Vh).T
    return np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))), cb - ca
tabs = {}
for side, key in (("L", "tabL"), ("R", "tabR")):
    kf = np.load(os.path.join(AS, "%s_tab%s_kf.npy" % (name, side)), mmap_mode="r"); ids = perm[np.array(sorted(info[key]))]; rows = []
    for st in steps:
        f = st // sub
        if st % sub or f < fg or f >= len(kf): continue
        ang, d = fit(np.asarray(kf[f], np.float64), np.load(os.path.join(run, "x_%d.npy" % st))[ids].astype(np.float64)); rows.append((st, np.linalg.norm(d) * 1e3, ang, *(d * 1e3)))
    tabs[side] = np.array(rows)
np.savez(os.path.join(HERE, name + "_fc.npz"), **{"tab" + k: v for k, v in tabs.items()}, **{n + "_" + k: v for n, d in r.items() for k, v in d.items() if isinstance(v, np.ndarray)})
print("%s: NO PADS. tabs pinned in the tray until step %d, hands let go at step %d" % (name, prs, rel))
for n, d in r.items():
    st = d["steps"]; free = st < 550; hold = (st >= fg * sub) & (st <= rel)
    print("%s: free-motion tracking error %.3f mm (max %.3f); hold (steps %d..%d): force %.2f N mean, %.2f..%.2f, tracking error (the commanded over-closure) %.2f mm mean, saturated fraction per axis %s" % (
        n, d["error_mm"][free].mean() if free.any() else np.nan, d["error_mm"][free].max() if free.any() else np.nan, fg * sub, min(rel, st[-1]), d["force_norm"][hold].mean(), d["force_norm"][hold].min(), d["force_norm"][hold].max(), d["error_mm"][hold].mean(), np.round(d["saturated"][hold].mean(0), 2)))
    aft = st > rel + 600
    if aft.any(): print("   after the hands are away: force %.3f N, error %.3f mm" % (d["force_norm"][aft].mean(), d["error_mm"][aft].mean()))
for side, A in tabs.items():
    H = A[A[:, 0] <= rel]
    if len(H) == 0: continue
    print("tab %s vs glued-to-the-index pose, grasp..release: displacement %.2f mm at the grasp frame, max %.2f mm, at release %.2f mm; rotation max %.1f deg, at release %.1f deg" % (side, H[0, 1], H[:, 1].max(), H[-1, 1], H[:, 2].max(), H[-1, 2]))
    last = None
    for row in H:
        p_ = ph_at(row[0])
        if p_ != last: print("    step %5d %-8s d %.2f mm (x %+.2f y %+.2f z %+.2f)  rot %.1f deg" % (row[0], p_, row[1], row[3], row[4], row[5], row[2]))
        last = p_
