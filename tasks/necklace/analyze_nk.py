#!/usr/bin/env python
"""Necklace run: numbers from x_<step>.npy (metres). usage: python analyze_nk.py <name> [--every 10]
Per saved step:
  zmin, zcen     lowest necklace node and the cord's mean height (the tray floor / rim are in the meta)
  through        signed crossings of the hook's centre line (shank -> tip) through the ring's hole disc (1 = hooked through once)
  captive_mm     hook centre-line length from that crossing to the tip end (0 = not through); the ring must travel this far along the hook to come off
  sep_mm         distance from the ring's centre to the hook's apex (centre line)  [seated: about 12 mm]
  clear_mm       smallest distance from the hook's surface nodes to the ring's surface (0.2 mm = d_hat = touching)
  wind           winding number of the closed curve (cord centre line, closed through the clasp) about the neck axis: +-1 = the loop encircles the neck
  tabs           tab-to-tab distance (mm)
  inside         necklace nodes inside the bust / tray solids (penetration)"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import sys, os, json, re, argparse
import numpy as np, trimesh
import nk_scene as S
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--every", type=int, default=10); a = ap.parse_args()
HERE = SP.out("necklace"); m = _sw.load_json(os.path.join(HERE, a.name + "_meta.json")); run = os.path.join(HERE, a.name); p = m["P"]; AS = os.path.join(HERE, m["asset"])
V, T, info = S.necklace_mesh(p); nn = m["counts"]["necklace"]; V0 = np.load(os.path.join(HERE, a.name + "_v0.npy")); X0 = np.load(os.path.join(run, "x_0.npy")); perm = S.file_to_run(V0, X0[:m.get("n_bodies", nn)])
cen = perm[info["centre"]]; cat = info["cat"]; hk = np.where(cat == "hook")[0]; hook_c = cen[hk]; ring = perm[info["ring"]]; hook_n = perm[info["hook"]]; tabL = perm[info["tabL"]]; tabR = perm[info["tabR"]]
SF = np.load(os.path.join(run, "surface_faces.npy")); ring_set = np.zeros(len(X0), bool); ring_set[ring] = True; RF = SF[ring_set[SF].all(1)]; hook_s = np.intersect1d(hook_n, np.unique(SF)); sidx = np.intersect1d(np.unique(SF), perm)
rj0 = perm[info["ring"][int(np.argmax(V[info["ring"]][:, 0]))]]; rj1 = perm[info["ring"][int(np.argmax(V[info["ring"]][:, 1]))]]
apex_k = hk[int(np.argmax([(V[info["centre"][k]][0]) * -1 for k in hk]))]; apex = cen[apex_k]
bust = trimesh.load(os.path.join(AS, "bust.obj"), process=False); tray = trimesh.load(os.path.join(AS, "tray.obj"), process=False)
gate_tr = []
if len(info["gate"]): gtop = perm[info["gate_top"]]; tend = perm[info["tip_end"]]
steps = sorted(int(x.group(1)) for x in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if x)
ph_at = lambda st: next((q["name"] for q in m["phases"] if q["start"] <= st * m["dt"] * m["fps"] <= q["end"] + 0.999), "-")
yn = p["yn"] * 0.01; rows = []
for st in steps:
    X = np.load(os.path.join(run, "x_%d.npy" % st)).astype(np.float64); N = X[perm]; C = X[cen]; Rg = X[ring]; rc = Rg.mean(0); _, _, vh = np.linalg.svd(Rg - rc); nr = vh[2]; nr = nr if nr @ np.cross(X[rj0] - rc, X[rj1] - rc) > 0 else -nr
    H = X[hook_c]; s = (H - rc) @ nr; thr = 0; cap = 0.0; seg = np.linalg.norm(np.diff(H, axis=0), axis=1)
    for i in np.where((s[:-1] < 0) != (s[1:] < 0))[0]:
        t = s[i] / (s[i] - s[i + 1]); pc = H[i] + t * (H[i + 1] - H[i])
        if np.linalg.norm(pc - rc - ((pc - rc) @ nr) * nr) < S.RING_RI + 0.001: thr += 1 if s[i] < 0 else -1; cap = (1 - t) * seg[i] + seg[i + 1:].sum()
    sep = np.linalg.norm(X[apex] - rc); clear = np.nan
    if sep < 0.06: clear = float(trimesh.proximity.closest_point(trimesh.Trimesh(X, RF, process=False), X[hook_s])[1].min())
    loop = np.vstack([rc, C, rc])[:, :2] - [0, yn]; ang = np.unwrap(np.arctan2(loop[:, 1], loop[:, 0])); wind = (ang[-1] - ang[0]) / (2 * np.pi)
    ins = 0
    if st % (10 * m["save_every"]) == 0 or st == steps[-1]: ins = int(bust.contains(X[sidx]).sum() + tray.contains(X[sidx]).sum())
    if len(info["gate"]): gate_tr.append((st, np.linalg.norm(X[gtop].mean(0) - X[tend].mean(0)) * 1e3))
    rows.append((st, ph_at(st), N[:, 2].min() * 1e3, C[:, 2].mean() * 1e3, thr, cap * 1e3, sep * 1e3, clear * 1e3, wind, np.linalg.norm(X[tabL].mean(0) - X[tabR].mean(0)) * 1e3, ins, rc[0] * 1e3, rc[1] * 1e3, rc[2] * 1e3, C[:, 2].max() * 1e3,
                 np.hypot(C[:, 0], C[:, 1] - yn).min() * 1e3))
A = np.array([[r[0]] + list(r[2:]) for r in rows], float); np.save(os.path.join(HERE, a.name + "_trace.npy"), A)
print("%s: steps %d..%d   (tray floor %.0f mm, rim top %.0f mm; neck top %.0f mm, neck base %.0f mm)" % (a.name, steps[0], steps[-1], m["tray"]["floor"] * 1e3, m["tray"]["rim_top"] * 1e3, p["ztop"] * 10, p["zdome"] * 10))
print(" step phase     zmin   zcen  thr captive   sep  clear  wind   tabs ins | ring centre x,y,z (mm)     cord zmax  rmin(axis)")
last = None
for k, r in enumerate(rows):
    if k % a.every == 0 or k == len(rows) - 1 or r[1] != last: print("%5d %-8s %6.1f %6.1f %3d %6.1f %6.1f %6.2f %+5.2f %6.1f %3d | %+7.1f %7.1f %7.1f   %7.1f %7.1f" % r)
    last = r[1]
rel = m["release_step"]
if steps[-1] > rel:
    B = A[A[:, 0] >= rel]; print("\nafter the release (step %d, t = %.2f s): %.2f s simulated" % (rel, rel * m["dt"], (steps[-1] - rel) * m["dt"]))
    print("  hooked-through count: min %d max %d; captive length min %.1f mm; winding min |w| %.2f; hook-ring clearance min %.2f mm" % (B[:, 3].min(), B[:, 3].max(), B[:, 4].min(), np.abs(B[:, 7]).min(), np.nanmin(B[:, 6])))
    for w0 in (1.0, 2.0, 3.0):
        Wd = B[B[:, 0] >= steps[-1] - int(w0 / m["dt"])]
        if len(Wd) > 2 and Wd[0, 0] >= rel: print("  last %.0f s: ring centre drift %.2f mm (z %.1f -> %.1f), cord mean z %.1f -> %.1f, lowest node %.1f -> %.1f mm, sep %.1f -> %.1f mm" % (
            w0, np.linalg.norm(Wd[-1, 10:13] - Wd[0, 10:13]), Wd[0, 12], Wd[-1, 12], Wd[0, 2], Wd[-1, 2], Wd[0, 1], Wd[-1, 1], Wd[0, 5], Wd[-1, 5]))
for nm_ in ("unpull", "unlower", "apart"):
    rr = [r for r in rows if r[1] == nm_]
    if rr: print("reverse test, end of %-7s: through %d, captive %.1f mm, sep %.1f mm, tabs %.1f mm" % (nm_, rr[-1][4], rr[-1][5], rr[-1][6], rr[-1][9]))
hk_rows = [r for r in rows if r[1] in ("align", "insert", "pull", "settle")]
if hk_rows: print("hooking (align..settle): min hook-ring clearance %.2f mm; through at the end %d; captive %.1f mm; sep %.1f mm" % (np.nanmin([r[7] for r in hk_rows]), hk_rows[-1][4], hk_rows[-1][5], hk_rows[-1][6]))
print("max nodes inside bust/tray at the sampled steps: %d" % max(r[10] for r in rows))
stf = os.path.join(run, "stats.csv")
if os.path.exists(stf):
    import csv
    D = list(csv.DictReader(open(stf))); tm = np.array([float(d["time_ms"]) for d in D]); oi = np.array([float(d["outer_iters"]) for d in D])
    print("stats: steps %d, wall %.0f s, mean %.0f ms/step, max outer %d, capped steps %d, max_penetration %.3e, max pairs %d" % (len(D), tm.sum() / 1e3, tm.mean(), oi.max(), (oi >= 500).sum(), max(float(d["max_penetration"]) for d in D), max(int(float(d["pairs_pt"])) + int(float(d["pairs_ee"])) for d in D)))
if gate_tr:
    Gt = np.array(gate_tr); np.save(os.path.join(HERE, a.name + "_gate.npy"), Gt); i = int(np.argmax(Gt[:, 1])); print("gate: free end to the tip end %.2f mm at rest, max %.2f mm at step %d (deflection %.2f mm), final %.2f mm" % (Gt[0, 1], Gt[i, 1], Gt[i, 0], Gt[i, 1] - Gt[0, 1], Gt[-1, 1]))
