#!/usr/bin/env python
"""Measurements of a sewing run from x_<step>.npy (numbers, not the video).   python analyze_sew.py <name> [--every 50]
 - stitch topology: where the thread's centre line crosses the cloth and through which eyelet (ordered from the stopper to the eye)
 - per stitch: needle clearance to the eyelet rims, thread length pulled through, slack, stopper seat distance
 - pull test: seam separation at each eyelet against the pull displacement, thread tension from its stretch, eyelet elongation, load estimate"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
from scipy.spatial import cKDTree
import sew_common as S
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SWP  # noqa: E402  (not SP: the loop below uses SP for the springs array)
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--every", type=int, default=50); a = ap.parse_args()
HERE = SWP.out("sewing"); m = _sw.load_json(os.path.join(HERE, a.name + "_meta.json")); run = os.path.join(HERE, a.name); SC = os.path.join(HERE, m["scene"])
S.configure(m["plan_options"].get("geom")); v0 = np.load(os.path.join(SC, "v0.npz")); tp = np.load(os.path.join(SC, "topo.npz")); steps = sorted(int(g.group(1)) for g in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if g)
X0 = np.load(os.path.join(run, "x_0.npy")).astype(np.float64); tree = cKDTree(X0); gi = {}
for k in v0.files:
    d, i = tree.query(v0[k]); assert d.max() < 1e-6, (k, d.max()); gi[k] = i
np.savez(os.path.join(SC, "gidx.npz"), **gi)
cl = gi["thread"][tp["cl"]]; ax = gi["needle"][tp["n_axis"]]; rimA = gi["panel_a"][tp["rim_a"]]; rimB = gi["panel_b"][tp["rim_b"]]; NH = len(rimA); r_h = S.HOLE_D / 2 * 0.01
nk = int(tp["nk"]) if "nk" in tp.files else len(cl) - 1 - S.STOP_K; bar = tp["bar"] if "bar" in tp.files else np.array([-1, -1, -1]); rest = np.linalg.norm(np.diff(X0[cl], axis=0), axis=1); arc0 = np.r_[0, np.cumsum(rest)]        # arc length from the eye end
EA = m["options"]["E_thread"] * (2 * S.TH_A * 0.01) ** 2; H4 = len(rimA) - 1; sub = m["sub"]; ph = m["phases"]; R_n = S.NEEDLE_D / 2 * 0.01; t_half = m["options"]["t_cloth"] / 2
xs_n = np.linalg.norm(X0[ax] - X0[ax].mean(0), axis=1); r_ax = R_n * np.clip(0.3 + 0.7 * (S.NEEDLE_L * 0.005 - xs_n) / (S.NEEDLE_TP * 0.01), 0.3, 1.0)
def phase_at(st):
    f = st / sub
    for p in ph:
        if p["start"] <= f <= p["end"]: return p["name"]
    return ph[-1]["name"] if f > ph[-1]["end"] else "-"


def crossings(Pl, X, closed_arc=None):
    """crossings of a polyline with the cloth, classified by eyelet. Returns list of (index+t, hole or -1, direction +1 = toward +x, radial distance from the hole centre)"""
    cA = X[rimA].mean(1); cB = X[rimB].mean(1); c = 0.5 * (cA + cB); out = []
    mid = 0.5 * (Pl[:-1] + Pl[1:]); h = np.argmin(np.linalg.norm(mid[:, None, 1:] - c[None, :, 1:], axis=2), axis=1)
    s0 = Pl[:-1, 0] - c[h, 0]; s1 = Pl[1:, 0] - c[h, 0]
    for i in np.where((s0 < 0) != (s1 < 0))[0]:
        t = s0[i] / (s0[i] - s1[i]); p = Pl[i] + t * (Pl[i + 1] - Pl[i]); d = np.linalg.norm(p[1:] - c[h[i], 1:])
        out.append((i + t, int(h[i]) if d < r_h * 1.25 else -1, 1 if s1[i] > s0[i] else -1, d))
    return out


def seg_tri_hits(P, V, F):
    """number of polyline segments (P[i], P[i+1]) that pass through a triangle of the mesh (V, F): the true test for going through the cloth"""
    A = P[:-1]; D = P[1:] - P[:-1]; lo = np.minimum(P[:-1], P[1:]).min(0) - 1e-4; hi = np.maximum(P[:-1], P[1:]).max(0) + 1e-4
    T = V[F]; ok = (T.max(1) >= lo).all(1) & (T.min(1) <= hi).all(1); T = T[ok]
    if len(T) == 0: return 0
    v0 = T[:, 0]; e1 = T[:, 1] - v0; e2 = T[:, 2] - v0; n = 0
    for a_, d in zip(A, D):
        bb = (T.max(1) >= np.minimum(a_, a_ + d) - 1e-5).all(1) & (T.min(1) <= np.maximum(a_, a_ + d) + 1e-5).all(1)
        if not bb.any(): continue
        p = np.cross(d, e2[bb]); det = np.einsum("ij,ij->i", e1[bb], p); g = np.abs(det) > 1e-18; inv = np.where(g, 1.0 / np.where(g, det, 1.0), 0.0)
        s = a_ - v0[bb]; u = np.einsum("ij,ij->i", s, p) * inv; q = np.cross(s, e1[bb]); v = (q @ d) * inv; t = np.einsum("ij,ij->i", q, e2[bb]) * inv
        n += int((g & (u >= 0) & (v >= 0) & (u + v <= 1) & (t >= 0) & (t <= 1)).sum())
    return n


def seg_dist(P, A, B):
    """distance from points P to segments A-B (all pairs): [nP, nSeg], and the parameter"""
    AB = B - A; t = np.clip(np.einsum("psk,sk->ps", P[:, None, :] - A[None], AB) / np.einsum("sk,sk->s", AB, AB), 0, 1)
    return np.linalg.norm(P[:, None, :] - (A[None] + t[..., None] * AB[None]), axis=2), t


rows = []; topo_hist = []; clear = {}; bad_thread = 0; bad_needle = 0; sp = {}
for st in steps:
    X = np.load(os.path.join(run, "x_%d.npy" % st)).astype(np.float64); C = X[cl]; N = X[ax]; pn = phase_at(st)
    cr = crossings(C[:nk + 1], X); topo = [(h, -d) for _, h, d, _ in cr][::-1]            # from the stopper end to the eye
    crn = crossings(N, X)
    for nm_, F_ in (("panel_a", tp["Fa"]), ("panel_b", tp["Fb"])):
        Vc = X[gi[nm_]]; bad_thread += seg_tri_hits(C, Vc, F_); bad_needle += seg_tri_hits(N, Vc, F_)
    # needle clearance to the rim of the eyelet it is in
    cmin = np.nan; off = np.nan
    if crn and crn[0][1] >= 0:
        h = crn[0][1]; rim = np.vstack([X[rimA[h]], X[rimB[h]]]); D, t = seg_dist(rim, N[:-1], N[1:]); j = np.argmin(D, axis=1); rr = r_ax[j] + (r_ax[j + 1] - r_ax[j]) * t[np.arange(len(rim)), j]
        cmin = float((D.min(1) - rr - t_half).min()); off = crn[0][3]
        key = pn; clear[key] = min(clear.get(key, 9.0), cmin)
    seglen = np.linalg.norm(np.diff(C, axis=0), axis=1); strain = seglen / rest - 1
    eye = C[0]; stopc = C[nk]; h1 = 0.5 * (X[rimA[0]].mean(0) + X[rimB[0]].mean(0))
    f_sp = os.path.join(run, "springs_%d.npy" % st); SP = np.load(f_sp) if os.path.exists(f_sp) else np.full((1, 2), np.nan); spr = SP[0]
    core_T = float(SP[1:nk + 1, 1].max()) if m["options"].get("core_EA", 0) > 0 else 0.0
    sepy = [X[rimB[i]].mean(0)[1] - X[rimA[i]].mean(0)[1] for i in range(NH)]; sepx = [X[rimB[i]].mean(0)[0] - X[rimA[i]].mean(0)[0] for i in range(NH)]
    el = [max(np.ptp(X[rimA[i]][:, 1]), np.ptp(X[rimB[i]][:, 1])) for i in range(NH)]
    rows.append(dict(step=st, phase=pn, topo=topo, cr=cr, clear=cmin, off=off, tmax=EA * strain[:nk].max() + core_T, tmean=EA * strain[:nk].mean() + (float(SP[1:nk + 1, 1].mean()) if core_T else 0.0), spring_T=float(spr[1]), spring_L=float(spr[0]),
                     stop_d=float(np.linalg.norm(stopc - h1)), stop_x=float(stopc[0] - h1[0]), sepy=sepy, sepx=sepx, el=el, D=float(X[gi["panel_b"][tp["b_far"]]][:, 1].mean() - X0[gi["panel_b"][tp["b_far"]]][:, 1].mean()),
                     eye=eye, nc=N.mean(0), ndir=(N[-1] - N[0]) / np.linalg.norm(N[-1] - N[0]), bar_d=float(np.linalg.norm(C[bar[1]] - 0.5 * (X[rimA[-1]].mean(0) + X[rimB[-1]].mean(0)))) if bar[1] >= 0 else np.nan, bar_x=float(C[bar[1]][0]) if bar[1] >= 0 else np.nan,
                     bar_ang=float(np.degrees(np.arccos(abs((C[bar[2]] - C[bar[0]])[0]) / np.linalg.norm(C[bar[2]] - C[bar[0]])))) if bar[1] >= 0 else np.nan, zmin=float(C[:, 2].min()), cloth_x=float(max(np.abs(X[gi["panel_a"]][:, 0]).max(), np.abs(X[gi["panel_b"]][:, 0]).max()))))
fmt_t = lambda tp_: " ".join("h%d%s" % (h + 1, ">F" if d > 0 else ">B") if h >= 0 else "CLOTH!" for h, d in tp_) or "-"
print("%s: steps %d..%d; thread EA = %.1f N; needle hold: %s; hands: %s" % (a.name, steps[0], steps[-1], EA, m["hold"], m["hands"]))
print(" step phase     needle c (cm)            clear mm  off mm | thread: topology (stopper -> eye)            Tmax N  eyeT N | stopper to hole1 mm (x) | min z cm | cloth |x| max mm")
last = None
for k, r in enumerate(rows):
    if (r["step"] % (a.every * 10) == 0) or r["phase"] != last or k == len(rows) - 1:
        print("%5d %-9s %6.2f %6.2f %6.2f  %7.2f %6.2f | %-42s %6.2f %6.3f | %6.1f (%+5.1f) | %5.1f | %5.1f" % (r["step"], r["phase"], *(r["nc"] * 100), r["clear"] * 1e3, r["off"] * 1e3, fmt_t(r["topo"]), r["tmax"], r["spring_T"],
                                                                                                    r["stop_d"] * 1e3, r["stop_x"] * 1e3, r["zmin"] * 100, r["cloth_x"] * 1e3))
    last = r["phase"]
by = lambda nm: [r for r in rows if r["phase"] == nm]
print("\nper stitch (at the end of each pull): thread through the eyelet (arc from the crossing to the eye, mm), slack = that arc minus the straight distance (mm), min needle clearance to the rim during push/pull (mm)")
for i in range(m["plan_options"]["passes"]):
    rr = by("pull%d" % (i + 1))
    if not rr: continue
    r = rr[-1]; X = None; cr = [c for c in r["cr"] if c[1] == i]
    cpush = min([x["clear"] for x in by("push%d" % (i + 1)) + by("lift%d" % (i + 1)) + by("close%d" % (i + 1)) + by("both%d" % (i + 1)) + by("open%d" % (i + 1)) + by("lower%d" % (i + 1)) + rr if np.isfinite(x["clear"])] or [np.nan])
    if cr:
        s = cr[0][0]; i0 = int(s); arc = arc0[i0] + (s - i0) * rest[i0]
        Xs = np.load(os.path.join(run, "x_%d.npy" % r["step"])).astype(np.float64); C = Xs[cl]; pc = C[i0] + (s - i0) * (C[i0 + 1] - C[i0]); chord = np.linalg.norm(pc - C[0])
        cur = np.linalg.norm(np.diff(C[:i0 + 1], axis=0), axis=1).sum() + (s - i0) * np.linalg.norm(C[i0 + 1] - C[i0])
        print("  stitch %d (eyelet %d): through %.1f mm (rest arc), slack %.1f mm, needle clearance min %.2f mm, topology %s, stopper to eyelet 1: %.1f mm, thread Tmax %.2f N" % (i + 1, i + 1, arc * 1e3, (cur - chord) * 1e3, cpush * 1e3, fmt_t(r["topo"]), r["stop_d"] * 1e3, r["tmax"]))
    else: print("  stitch %d: the thread does NOT pass eyelet %d at the end of the pull; topology %s; needle clearance min %.2f mm" % (i + 1, i + 1, fmt_t(r["topo"]), cpush * 1e3))
po = dict(m["plan_options"]); po["pull_extra"] = tuple(po["pull_extra"]); PLAN = S.make_plan(**po); f_free = m["needle_release_step"]
print("needle against the plan (while it is %s): per phase max centre deviation mm / max tilt from the x axis deg / axial slip mm (signed, + = toward +x)" % ("held by friction (free body)" if m["hold"] == "contact" else "prescribed"))
out = []
for p in ph:
    rr = [r for r in rows if r["phase"] == p["name"] and r["step"] < (m["frames"] if m["hold"] == "contact" else f_free)]
    if not rr: continue
    d = [(r["nc"] - PLAN["C"][min(r["step"] // sub, len(PLAN["C"]) - 1)] * 0.01) for r in rr]; tl = [np.degrees(np.arccos(min(abs(r["ndir"][0]), 1.0))) for r in rr]
    out.append("%s %.1f/%.1f/%+.1f" % (p["name"], max(np.linalg.norm(x) for x in d) * 1e3, max(tl), d[-1][0] * 1e3))
print("  " + "  ".join(out))
if "plate" in gi:
    pd = []
    for st in steps: Xp = np.load(os.path.join(run, "x_%d.npy" % st)).astype(np.float64)[gi["plate"]]; pd.append((Xp - X0[gi["plate"]]).mean(0))
    pd = np.array(pd); i_ = int(np.argmax(np.linalg.norm(pd, axis=1))); print("grasp-test block: max displacement %.2f mm (x %.2f) at step %d -> push force %.2f N (200 N/m)" % (np.linalg.norm(pd[i_]) * 1e3, pd[i_, 0] * 1e3, steps[i_], 200 * np.linalg.norm(pd[i_])))
if m.get("fc_meta"):
    import sys; sys.path.insert(0, SWP.COMMON); from String_World.FEM.extensions.bimanual import compliant_hand
    try:
        fr = compliant_hand.read_run(run, m["fc_meta"])
        for nm, r_ in fr.items():
            t_ = np.asarray(r_["t"]); fn = np.asarray(r_["force_norm"]); er = np.asarray(r_["error_mm"]); o_ = []
            for p in ph:
                s_ = (t_ >= p["start"] / S.FPS) & (t_ <= p["end"] / S.FPS)
                if s_.any(): o_.append("%s %.2fN/%.2fmm" % (p["name"], fn[s_].max(), er[s_].max()))
            print("force-controlled %s: per phase max tie force / max tracking error:  " % nm + "  ".join(o_))
    except Exception as e: print("compliant read_run failed:", repr(e))
print("PENETRATION TEST (segment-triangle, every saved step): thread centre-line segments through a cloth triangle: %d; needle axis segments: %d   (CLOTH! in a topology column only means the crossing point is > 1.25 r from the mean A/B eyelet centre, which happens when the layers have shifted)" % (bad_thread, bad_needle))
# final seam geometry: arc length of thread between successive eyelets
r = rows[-1]; crs = sorted(r["cr"], key=lambda c: -c[0])
if len(crs) > 1:
    Xs = np.load(os.path.join(run, "x_%d.npy" % r["step"])).astype(np.float64); C = Xs[cl]; out = []
    for c0, c1 in zip(crs[:-1], crs[1:]):
        arc = (arc0[int(c0[0])] + (c0[0] % 1) * rest[int(c0[0])]) - (arc0[int(c1[0])] + (c1[0] % 1) * rest[int(c1[0])]); out.append("h%d-h%d %.1f" % (c0[1] + 1, c1[1] + 1, arc * 1e3))
    print("final: thread rest arc between successive crossings (mm; the eyelet pitch is %.0f): %s" % (S.PITCH * 10, ", ".join(out)))
# pull test
tt = (by("hold") if m["plan_options"].get("test_held") else by("settle"))[-1:] + by("test") + by("final") + by("release") + by("drop") + by("retreat") + by("free")
if len(tt) > 1:
    b = tt[0]; print("\npull test (B's far edge moves +y; reference = the last settle state, step %d: eyelet offsets B-A in y (mm) %s)" % (b["step"], np.round(np.array(b["sepy"]) * 1e3, 2)))
    print("  step   pull mm | seam separation B-A in y at eyelets 1..4 (mm, change)   | layer gap x (mm) | eyelet y-extent max (mm; %.0f at rest) | thread Tmax/Tmean N  eye spring N | toggle bar: centre to last eyelet mm, x mm, angle to the cloth normal deg | topology" % (S.HOLE_D * 10))
    for r in tt[::max(len(tt) // 22, 1)] + [tt[-1]]:
        print("  %5d %7.2f | %s | %s | %s | %6.2f %6.2f %6.3f | %5.1f %+5.1f %4.0f | %s" % (r["step"], r["D"] * 1e3, " ".join("%6.2f" % ((x - y) * 1e3) for x, y in zip(r["sepy"], b["sepy"])), " ".join("%5.2f" % (x * 1e3) for x in r["sepx"]),
                                                                " ".join("%5.2f" % (x * 1e3) for x in r["el"]), r["tmax"], r["tmean"], r["spring_T"], r["bar_d"] * 1e3, r["bar_x"] * 1e3, r["bar_ang"], fmt_t(r["topo"])))
    # load estimate: mean membrane strain of panel B in the band 1.5..3.5 cm from its pulled edge
    Xs = np.load(os.path.join(run, "x_%d.npy" % tt[-1]["step"])).astype(np.float64); Vb0 = v0["panel_b"]; Fb = tp["Fb"]; cen = Vb0[Fb].mean(1); band = (cen[:, 1] > S.B_Y[1] * 0.01 - 0.035) & (cen[:, 1] < S.B_Y[1] * 0.01 - 0.015)
    Xb = Xs[gi["panel_b"]]; e1 = Vb0[Fb[:, 1]] - Vb0[Fb[:, 0]]; e2 = Vb0[Fb[:, 2]] - Vb0[Fb[:, 0]]; Dm = np.stack([e1[:, 1:], e2[:, 1:]], axis=2); Ds = np.stack([Xb[Fb[:, 1]] - Xb[Fb[:, 0]], Xb[Fb[:, 2]] - Xb[Fb[:, 0]]], axis=2)
    Fd = Ds @ np.linalg.inv(Dm); Cg = np.einsum("tki,tkj->tij", Fd, Fd); eyy = 0.5 * (Cg[:, 0, 0] - 1); ar = 0.5 * np.abs(np.linalg.det(Dm)); Et = 2 * m["options"]["mu_mem"] * (1 + 0.3)
    print("  load estimate at the end: mean Green strain e_yy of panel B's band near the pulled edge %.4f -> force about %.2f N (E t = %.0f N/m x strain x 0.30 m height)" % ((eyy[band] * ar[band]).sum() / ar[band].sum(), Et * (eyy[band] * ar[band]).sum() / 0.02, Et))
import csv
stf = os.path.join(run, "stats.csv")
if os.path.exists(stf):
    D = list(csv.DictReader(open(stf))); print("\nstats.csv: %d steps, max max_penetration %.3e, mean step %.1f ms, total %.0f s, capped steps %d" % (len(D), max(float(d["max_penetration"]) for d in D), np.mean([float(d["time_ms"]) for d in D]), sum(float(d["time_ms"]) for d in D) / 1e3, sum(int(float(d["hit_cap"])) for d in D)))
np.save(os.path.join(HERE, a.name + "_trace.npy"), np.array([[r["step"], r["clear"], r["tmax"], r["spring_T"], r["stop_d"], r["D"]] + r["sepy"] + r["sepx"] + r["el"] for r in rows], float))
