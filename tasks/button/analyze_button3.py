#!/usr/bin/env python
"""Measurements of a button run from x_<step>.npy (numbers, not impressions). Writes <name>_trace.npz and prints a table.
  disc vs panel B: signed distance (mm) of every disc vertex from panel B's surface (nearest triangle, its normal pointing 'far', +y at rest):
                   min / max and the fraction of the disc on the far side. Goal state: min > 0 (the whole disc beyond panel B).
  slit:            the widest gap between the slit's two lips (duplicated vertex pairs) and the slit's end-to-end length.
  stud:            disc centre, tilt of the axis about z (deg, toward +x) and its droop (deg below horizontal), from a rigid fit.
  pull test:       panel A's anchor offset, the stud's displacement, and the membrane force carried by panel A across a vertical cut
                   (StVK plane-stress estimate from the triangles' Green strain; an estimate, the solver does not output forces).
  python analyze_button.py <name>"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, re, sys
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
HERE = SP.out(os.environ.get("SW_BUTTON_DIR", "button"), make=False); name = sys.argv[1]      # the task output directory (runs, configs)
meta = _sw.load_json(os.path.join(HERE, name + "_meta.json")); cfg = _sw.load_json(os.path.join(HERE, name + ".json")); AS = meta["asset"]; run = os.path.join(HERE, name)
L = lambda n: np.load(os.path.join(AS, n))
ga, gb, gs = L("panel_a_gidx.npy"), L("panel_b_gidx.npy"), L("stud_gidx.npy"); HAS_SHANK = os.path.exists(os.path.join(AS, "shank_gidx.npy")); TDE = L("thread_disc_end.npy") if os.path.exists(os.path.join(AS, "thread_disc_end.npy")) else L("thread.npy")[:, 0]
if HAS_SHANK: gk = L("shank_gidx.npy"); ttop = L("thread_top.npy"); ttop_l = L("thread_top_len.npy")
else: gk = gs; ttop = L("thread.npy").copy(); ttop_l = np.zeros(len(ttop))       # scenes before the tet shank: the springs go from the disc straight to panel A
Fa, Fb = L("panel_a_faces.npy"), L("panel_b_faces.npy")
A0, B0, S_loc = L("panel_a_rest.npy"), L("panel_b_rest.npy"), L("stud_local.npy"); pairs = L("slit_pairs.npy"); thread = L("thread.npy"); disc = L("stud_disc.npy"); a_anchor = L("a_anchor.npy")
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
dt = meta["dt"]; sub = meta["substeps"]
mat = cfg["materials"]["cloth"]; mu_mem = mat["mu_mem"]; nu = mat["nu"]; lam_mem = 2 * mu_mem * nu / (1 - nu)


def fit(P, Q):
    """Rigid fit Q ~ P R^T + t."""
    pc, qc = P.mean(0), Q.mean(0); U, _, Vt = np.linalg.svd((P - pc).T @ (Q - qc)); d = np.sign(np.linalg.det(Vt.T @ U.T)); R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, qc - R @ pc


def face_normals(V, Fc):
    n = np.cross(V[Fc[:, 1]] - V[Fc[:, 0]], V[Fc[:, 2]] - V[Fc[:, 0]]); return n / np.linalg.norm(n, axis=1)[:, None]


sgn = np.sign(face_normals(B0, Fb)[:, 1])                       # flips every face normal to +y at rest
# panel A: a vertical band for the membrane force (rest coordinates x, z)
cen0 = A0[Fa].mean(1); xa0 = A0[:, 0].max(); band = np.where((cen0[:, 0] < xa0 - 0.004) & (cen0[:, 0] > xa0 - 0.016))[0]; band_w = 0.012
def rest2d(V0, Fc):
    e1 = V0[Fc[:, 1]] - V0[Fc[:, 0]]; e2 = V0[Fc[:, 2]] - V0[Fc[:, 0]]
    Dm = np.stack([np.stack([e1[:, 0], e2[:, 0]], 1), np.stack([e1[:, 2], e2[:, 2]], 1)], 1); area = 0.5 * np.abs(np.linalg.det(Dm)); return np.linalg.inv(Dm), area
DmInv, areaA = rest2d(A0, Fa)
rows = []; A_REF = np.load(os.path.join(AS, 'kf_a_anchor.npy'))[min(meta['f_release'], len(np.load(os.path.join(AS, 'kf_a_anchor.npy'))) - 1)].astype(np.float64).mean(0)   # the edge's position at the release
for s in steps:
    X = np.load(os.path.join(run, "x_%d.npy" % s)).astype(np.float64); Xa, Xb, Xs = X[ga], X[gb], X[gs]
    R, t = fit(S_loc, Xs); A = R[:, 1]; tilt = np.degrees(np.arctan2(A[0], A[1])); droop = np.degrees(np.arcsin(np.clip(-A[2], -1, 1))) * -1
    nb = face_normals(Xb, Fb) * sgn[:, None]; cb = Xb[Fb].mean(1); _, j = cKDTree(cb).query(Xs[disc]); sd = np.einsum("ij,ij->i", Xs[disc] - cb[j], nb[j])
    _, jc = cKDTree(cb).query(t[None]); sdc = float((t - cb[jc[0]]) @ nb[jc[0]])
    rimv = np.hypot(S_loc[disc, 0], S_loc[disc, 2]) > 0.015; sdr = sd[rimv]                       # the disc's outer 5 mm only (the centre faces the open slit)
    Lb = (Xb - t) @ R; foot = np.hypot(Lb[:, 0], Lb[:, 2]) < 0.019; a_cl = Lb[foot, 1] if foot.any() else np.array([-1.0])   # panel B in the stud frame, inside the disc's outline
    cl_far = int((a_cl > -0.003).sum()); cl_amax = float(a_cl.max() + 0.003)                      # cloth beyond the disc's near face (count, and how far, m)
    Xk = X[gk]; tl = np.linalg.norm(Xk[thread[:, 0]] - Xa[thread[:, 1]], axis=1); tf = meta["thread_k"] * np.maximum(tl - meta["thread_len_m"], 0.0); ttl = np.linalg.norm(Xk[ttop[:, 0]] - Xs[ttop[:, 1]], axis=1); tft = meta["thread_k"] * (ttl - ttop_l) * (1.0 if HAS_SHANK else 0.0)   # cloth-side cables; disc-side ties      # the 4 threads' lengths and forces
    # the thread against panel B: its cloth end must be in FRONT of panel B (negative), its disc end beyond; and where the middle of the
    # 4 threads crosses, the nearest slit vertex must be close (the thread runs through the slit, not through or around the cloth)
    pa_, pd_ = Xa[thread[:, 1]], (Xs[ttop[:, 1]] if HAS_SHANK else Xs[TDE]); _, ja = cKDTree(cb).query(pa_); sda = np.einsum("ij,ij->i", pa_ - cb[ja], nb[ja]); _, jd = cKDTree(cb).query(pd_); sdd = np.einsum("ij,ij->i", pd_ - cb[jd], nb[jd])
    w_ = np.clip(sdd / np.maximum(sdd - sda, 1e-9), 0, 1)[:, None]; cross = (pd_ + w_ * (pa_ - pd_)).mean(0); slitv = Xb[pairs.reshape(-1)]; d_slit = float(np.linalg.norm(slitv - cross, axis=1).min())
    gap = np.linalg.norm(Xb[pairs[:, 0]] - Xb[pairs[:, 1]], axis=1); mid = len(pairs) // 2; lipx = (Xb[pairs[mid, 0], 0] - t[0], Xb[pairs[mid, 1], 0] - t[0]); ends = np.linalg.norm(Xb[pairs[0, 0]] - Xb[pairs[-1, 0]])
    Ds = np.stack([Xa[Fa[:, 1]] - Xa[Fa[:, 0]], Xa[Fa[:, 2]] - Xa[Fa[:, 0]]], 2); Fg = Ds @ DmInv; E = 0.5 * (np.einsum("nki,nkj->nij", Fg, Fg) - np.eye(2))
    Nxx = 2 * mu_mem * E[:, 0, 0] + lam_mem * (E[:, 0, 0] + E[:, 1, 1]); force = float((Nxx[band] * areaA[band]).sum() / band_w)
    rows.append([s, *t, tilt, droop, sd.min(), sd.max(), (sd > 0).mean(), sdc, gap.max(), ends, *(Xa[a_anchor].mean(0) - A_REF), force,
                 sdr.min(), (sdr > 0).mean(), cl_far, cl_amax, int(foot.sum()), tf.sum(), max(tf.max(), np.abs(tft).max()), tl.max(), np.abs(np.linalg.norm(Xs - (S_loc @ R.T + t), axis=1)).max(), gap[mid], sda.max(), sdd.min(), d_slit])
T = np.array(rows); grip = None
if meta.get("fc_meta") and os.path.exists(meta["fc_meta"]):
    # the force-controlled thumb: its tie force (N) and tracking error, and how far the pinched cloth has slipped from the commanded pinch point
    sys.path.insert(0, SP.COMMON); from String_World.FEM.extensions.bimanual import compliant_hand
    rr = compliant_hand.read_run(run, meta["fc_meta"]); g_ = list(rr.values())[0]; tt = np.asarray(g_["t"]); gi = [int(np.argmin(np.abs(tt - s_ * dt))) for s_ in T[:, 0]]
    grip = np.asarray(g_["force_norm"])[gi]; gerr = np.asarray(g_["error_mm"])[gi]
    bp = L("b_patch.npy"); PTm = L("patch_T.npy"); c0 = B0[bp].mean(0); slip = []
    for s_ in T[:, 0]:
        f_ = min(int(s_) // sub, len(PTm) - 1); rel_ = PTm[f_] @ np.linalg.inv(PTm[0]); slip.append(np.linalg.norm(np.load(os.path.join(run, "x_%d.npy" % s_))[gb][bp].mean(0) - (rel_[:3, :3] @ c0 + rel_[:3, 3])))
    slip = np.array(slip)
keys = ["step", "cx", "cy", "cz", "tilt_deg", "droop_deg", "sd_min", "sd_max", "frac_far", "sd_center", "slit_gap", "slit_len", "ax", "ay", "az", "force_a", "rim_sd_min", "rim_frac_far", "cloth_far_count", "cloth_a_max", "cloth_in_outline", "thread_force_sum", "thread_force_max", "thread_len_max", "stud_dev", "slit_gap_mid", "thread_cloth_end_sd_max", "thread_disc_end_sd_min", "thread_to_slit"]
np.savez(os.path.join(HERE, name + "_trace.npz"), **{k: T[:, i] for i, k in enumerate(keys)}, **({"grip_force": grip, "grip_err_mm": gerr, "cloth_slip": slip} if grip is not None else {}))
ph = {p["name"]: (p["start"] * sub, (p["end"] + 1) * sub) for p in meta["phases"]}
print("%s: %d saved steps, last %d (%.2f s)" % (name, len(steps), steps[-1], steps[-1] * dt))
print("%-9s %6s | disc centre mm (x, y-YB, z-ZC) | tilt droop deg | disc-B signed dist mm min/max  far%% centre | slit gap/len mm | A anchor mm | A force N | RIM sd min mm / far %% | B vertices inside the disc outline: beyond its near face / all, max mm beyond | THREAD: sum of the 4 cloth-side cable forces N / largest single spring force N (either end), longest cable mm | button dev mm" % ("phase end", "step"))
for nm, (s0, s1) in ph.items():
    i = np.searchsorted(T[:, 0], s1, side="right") - 1
    if i < 0 or T[i, 0] < s0: continue
    r = T[i]
    print("%-9s %6d | %6.1f %6.1f %6.1f | %6.1f %6.1f | %6.1f %6.1f %4.0f %6.1f | %5.1f %5.1f | %5.1f %5.1f | %6.3f | %6.1f %4.0f | %3d /%3d %6.1f | %6.3f %6.3f %5.2f | %.2f" % (
        nm, r[0], r[1] * 1e3, (r[2] - meta["YB"] * 0.01) * 1e3, (r[3] - meta["ZC"] * 0.01) * 1e3, r[4], r[5], r[6] * 1e3, r[7] * 1e3, r[8] * 100, r[9] * 1e3, r[10] * 1e3, r[11] * 1e3,
        r[12] * 1e3, r[13] * 1e3, r[15], r[16] * 1e3, r[17] * 100, r[18], r[20], r[19] * 1e3, r[21], r[22], r[23] * 1e3, r[24] * 1e3))
print("thread vs panel B at the phase ends: signed distance (mm) of its cloth ends (max; negative = in front of panel B) / of its disc ends (min; positive = beyond), and the distance from where the thread crosses panel B to the nearest slit vertex (mm; small = it runs THROUGH THE SLIT):")
print("   " + "  ".join("%s %.1f / %.1f, %.1f" % (nm, T[i_, 26] * 1e3, T[i_, 27] * 1e3, T[i_, 28] * 1e3) for nm, (s0, s1) in ph.items() if T[-1, 0] >= s0 for i_ in [min(np.searchsorted(T[:, 0], s1, side="right") - 1, len(T) - 1)]))
if grip is not None:
    print("force-controlled thumb pinch on panel B at the phase ends: tie force N / tracking error mm / cloth at the pinch away from the commanded pinch point mm:")
    print("   " + "  ".join("%s %.2f / %.2f / %.1f" % (nm, grip[i_], gerr[i_], slip[i_] * 1e3) for nm, (s0, s1) in ph.items() if T[-1, 0] >= s0 for i_ in [min(np.searchsorted(T[:, 0], s1, side="right") - 1, len(T) - 1)]))
i_gap = int(np.argmax(T[:, 10])); print("widest slit opening %.1f mm at step %d (slit rest length %.0f mm)" % (T[i_gap, 10] * 1e3, T[i_gap, 0], meta["slit_cm"] * 10))
after = T[T[:, 0] >= meta["release_step"]]
if len(after):
    print("after the release (step %d): over all later saved steps the disc RIM's signed distance from panel B is at least %.1f mm (worst at step %d), rim far fraction min %.0f %%; panel B vertices beyond the disc's near face inside its outline: max %d; max |force| in panel A %.2f N (at step %d); max thread force: sum of the 4 %.2f N, single %.2f N" % (
        meta["release_step"], after[:, 16].min() * 1e3, after[int(np.argmin(after[:, 16])), 0], after[:, 17].min() * 100, after[:, 18].max(), np.abs(after[:, 15]).max(), after[int(np.argmax(np.abs(after[:, 15]))), 0], after[:, 21].max(), after[:, 22].max()))
st = os.path.join(run, "stats.csv")
if os.path.exists(st):
    import csv
    R_ = list(csv.DictReader(open(st)))
    if R_:
        k_out = next((k for k in R_[0] if "outer" in k), None); tk = [k for k in R_[0] if k in ("t_step", "step_time", "time_step", "t_total")]
        o = np.array([float(r_[k_out]) for r_ in R_]) if k_out else np.zeros(1)
        print("solver: %d steps logged, outer iterations mean %.1f max %d, steps at the cap (>= 500): %d; columns %s" % (len(R_), o.mean(), o.max(), (o >= 500).sum(), list(R_[0].keys())[:12]))
