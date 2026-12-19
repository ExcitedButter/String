#!/usr/bin/env python
"""Numbers of one episode (runs/<name>): python analyze_one.py <name>
Sheets: displacement of every sheet between the pre-pinch state and the end (mm), which sheets were lifted, the largest fold angle
(crease check), penetration (solver's debug sweep when the episode ran with --check-pen), the policy's events, the costs."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import glob, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
OUT = SP.out(os.environ.get("SW_ONESHEET_DIR", "sweep/onesheet"))      # task output dir: runs/<name> lives here (outside the repository)
import one_scene as S
name = sys.argv[1]; RUN = os.path.join(OUT, "runs", name); ep = _sw.load_json(os.path.join(RUN, "episode.json")); sim = os.path.join(RUN, "sim")
a = ep["args"]; n = ep["n_sheets"]; nv = ep["n_sheet_vertices"]; dt, sub, se = ep["dt"], ep["sub"], ep["save_every"]
steps = sorted(int(os.path.basename(f)[2:-4]) for f in glob.glob(os.path.join(sim, "x_*.npy"))); X = lambda s: np.load(os.path.join(sim, "x_%d.npy" % s)).astype(np.float64)
out = dict(name=name, mode=a["mode"], s2_cm=a["s2"], steps=steps[-1], sim_s=steps[-1] * dt)
ph = ep["phases"]; pend = lambda nm, last=False: [p[2] for p in ph if p[0] == nm][-1 if last else 0] * sub
if n:
    V, F = S.sheet_mesh(); x0 = X(0)
    for k in range(n):
        ox, oy = S.sheet_origin(k, a["s2"] / 100); assert np.abs(x0[k * nv:(k + 1) * nv, :2] - (V[:, :2] + [ox, oy])).max() < 1e-5, "sheet numbering"
    s_ref = pend("still"); s_ref -= s_ref % se; s_end = steps[-1]; A, B = X(s_ref), X(s_end)
    pile_top = S.Z_PLAT + n * 0.0003 + 0.0005
    rows = []
    for k in range(n):
        a_, b_ = A[k * nv:(k + 1) * nv], B[k * nv:(k + 1) * nv]; d = b_ - a_
        rows.append(dict(sheet=k, centroid_dxy_mm=float(np.linalg.norm(d.mean(0)[:2]) * 1e3), centroid_dz_mm=float(d.mean(0)[2] * 1e3), max_vertex_disp_mm=float(np.linalg.norm(d, axis=1).max() * 1e3),
                         min_z_above_pile_mm=float((b_[:, 2].min() - pile_top) * 1e3), max_z_above_pile_mm=float((b_[:, 2].max() - pile_top) * 1e3), settle_disp_mm=float(np.linalg.norm(a_ - x0[k * nv:(k + 1) * nv], axis=1).max() * 1e3)))
    out["sheets"] = rows; out["lifted_sheets"] = [r["sheet"] for r in rows if r["centroid_dz_mm"] > 10.0]; out["partly_lifted"] = [r["sheet"] for r in rows if r["max_z_above_pile_mm"] > 5.0]
    out["clear_of_pile"] = [r["sheet"] for r in rows if r["min_z_above_pile_mm"] > 5.0]
    # fold angle between adjacent triangles (deg), the largest over the run, per sheet
    from collections import defaultdict
    ed = defaultdict(list)
    for t, f in enumerate(F):
        for i in range(3): ed[tuple(sorted((f[i], f[(i + 1) % 3])))].append(t)
    pairs = np.array([v for v in ed.values() if len(v) == 2])
    def fold(P):
        nrm = np.cross(P[F[:, 1]] - P[F[:, 0]], P[F[:, 2]] - P[F[:, 0]]); nrm /= np.linalg.norm(nrm, axis=1)[:, None]
        return np.degrees(np.arccos(np.clip((nrm[pairs[:, 0]] * nrm[pairs[:, 1]]).sum(1), -1, 1))).max()
    mx = np.zeros(n); order_ok = True; min_sep = np.inf
    for s in steps[::4] + [s_end]:
        Xs = X(s)
        for k in range(n): mx[k] = max(mx[k], fold(Xs[k * nv:(k + 1) * nv]))
    out["max_fold_deg"] = [float(v) for v in mx]
    # sheet-sheet separation at the end: every vertex of a sheet against the triangles' vertices of the sheet below, where they overlap (vertical gap at the nearest vertex within 3 mm in plan)
    from scipy.spatial import cKDTree
    for s in (s_ref, s_end):
        Xs = X(s); seps = []
        for k in range(n - 1):
            up, lo = Xs[k * nv:(k + 1) * nv], Xs[(k + 1) * nv:(k + 2) * nv]; d, i = cKDTree(lo[:, :2]).query(up[:, :2]); m = d < 0.003
            if m.any(): seps.append(float((up[m, 2] - lo[i[m], 2]).min() * 1e3))
            else: seps.append(None)
        out["min_gap_to_sheet_below_mm_at_%s" % ("ref" if s == s_ref else "end")] = seps
st = sorted(glob.glob(os.path.join(sim, "stats_seg*.csv"))); pen = []; ms = []; caps = 0
for f in st:
    L = open(f).read().strip().split("\n"); hd = L[0].split(","); ip, it, ic = hd.index("max_penetration"), hd.index("time_ms"), hd.index("hit_cap")
    for l in L[1:]:
        c = l.split(","); pen.append(float(c[ip])); ms.append(float(c[it])); caps += int(float(c[ic]))
out["solver"] = dict(ms_per_step_mean=float(np.mean(ms)), ms_per_step_max=float(np.max(ms)), capped_steps=caps, max_penetration_m=float(np.max(pen)), penetration_checked=bool(a.get("check_pen")))
r = ep["runner"]; out["cost"] = dict(segments=r["segments"], solver_wall_s=r["solver_wall_s"], stepping_s=r["solver_steps_s"], restart_overhead_mean_s=r["restart_overhead_mean_s"], prep_mean_s=r["prep_mean_s"])
out["events"] = [{k: v for k, v in e.items() if k != "curve"} for e in ep["events"] if e["kind"] != "tare"]
json.dump(out, open(os.path.join(RUN, "analysis.json"), "w"), indent=1)
print("== %s: mode %s, s2 %.1f cm, %d steps (%.1f s), %d segments, solver %.0f s wall (%.0f ms/step mean, %.0f max, %d capped), restart overhead %.2f s + prep %.2f s per segment" % (
    name, a["mode"], a["s2"], out["steps"], out["sim_s"], r["segments"], r["solver_wall_s"], out["solver"]["ms_per_step_mean"], out["solver"]["ms_per_step_max"], caps, r["restart_overhead_mean_s"], r["prep_mean_s"]))
for e in out["events"]: print("  t %.2f %s" % (e["t"], {k: (round(v, 3) if isinstance(v, float) else v) for k, v in e.items() if k not in ("t",)}))
if n:
    for r_ in out["sheets"]: print("  sheet %d: centroid moved %.2f mm in plan, %+.2f mm in z; largest vertex displacement %.2f mm; end height above the pile top %.1f..%.1f mm; largest fold %.1f deg; (settling before the pinch %.2f mm)" % (
        r_["sheet"], r_["centroid_dxy_mm"], r_["centroid_dz_mm"], r_["max_vertex_disp_mm"], r_["min_z_above_pile_mm"], r_["max_z_above_pile_mm"], out["max_fold_deg"][r_["sheet"]], r_["settle_disp_mm"]))
    print("  lifted (centroid > 10 mm up): %s; clear of the pile (whole sheet > 5 mm above): %s; min gap to the sheet below at the end (mm): %s; solver max penetration %.2e m (checked: %s)" % (
        out["lifted_sheets"], out["clear_of_pile"], out["min_gap_to_sheet_below_mm_at_end"], out["solver"]["max_penetration_m"], out["solver"]["penetration_checked"]))
