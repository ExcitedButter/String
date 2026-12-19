"""Episode analysis from the simulated states (ground truth the policy never sees) and the tactile log.
usage: analyze_cap.py <name>   -> runs/<name>/analysis.json, runs/<name>/truth.npz, a printed report"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, re, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [HERE, os.path.join(HERE, "..", "..", "Rendering", "bimanual", "common")]; import swpaths as SP  # noqa: E402
OUT = SP.out("sweep", "childcap", make=False)   # run outputs: $SW_OUT/sweep/childcap/runs/<name>
import cap_mesh as M, cap_scene as S
nme = sys.argv[1]; RUN = os.path.join(OUT, "runs", nme); sim = os.path.join(RUN, "sim"); ep = _sw.load_json(os.path.join(RUN, "episode.json"))
info = ep["info"]; dt = ep["dt"]; fps = ep["fps"]; sub = ep["sub"]; args = ep["args"]
st = sorted(int(x.group(1)) for x in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if x)
sl = S.body_slices(info); V0 = S.rest_meshes(info); names = [b for b in ("bottle", "inner", "outer") if b in sl]
meta = _sw.load_json(ep["meta_file"]); x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64)
link_rng = {}
for nm_, g in meta["links"].items():
    P0 = np.array([[float(v) for v in l.split()[1:4]] for l in open(g["surface"]) if l.startswith("v ")])
    first = int(np.argmin(np.linalg.norm(x0 - np.array(g["anchors"][0]), axis=1))); k = int(np.argmin(np.linalg.norm(P0 - np.array(g["anchors"][0]), axis=1))); link_rng[nm_] = (first - k, g["n_vertices"])
ax0 = np.array(info["xy"]); zl = info["zlift"]
# inner-cap bore vertices (thread surface) in the inner's rest frame, for the thread clearance
Vi = V0["inner"] - [ax0[0], ax0[1], zl]; ri = np.hypot(Vi[:, 0], Vi[:, 1]); thi = np.arctan2(Vi[:, 1], Vi[:, 0])
bore = np.where((np.abs(ri - M.thread_r(thi, Vi[:, 2], M.C)) < 1e-6) & (Vi[:, 2] <= M.Z_IP0 + 1e-6))[0]
rows = []; prev = {b: 0.0 for b in names}; acc = {b: 0.0 for b in names}; pen = dict(thread=[], tips_cap=[], tips_bottle=[], res=[])
for s in st:
    X = np.load(os.path.join(sim, "x_%d.npy" % s)).astype(np.float64); r = [s * dt]; Rm = {}; org = {}
    for b in ("bottle", "inner", "outer"):
        if b not in sl: r += [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]; continue
        ang, o, tilt, res, R_ = M.pose(X[sl[b]], V0[b]); d = ang - prev[b]; d -= 2 * np.pi * np.round(d / (2 * np.pi)); acc[b] += d; prev[b] = ang
        c = X[sl[b]].mean(0) - V0[b].mean(0); r += [np.degrees(acc[b]), c[2] * 1e3, np.degrees(tilt), c[0] * 1e3, c[1] * 1e3, res * 1e3]; Rm[b] = R_; org[b] = o
    # thread clearance: inner bore vertices against the analytic neck surface, in the bottle's frame
    Rb = Rm.get("bottle", np.eye(3)); ob = org.get("bottle", np.zeros(3)); pb = (X[sl["inner"]][bore] - ob) @ Rb - [ax0[0], ax0[1], zl]      # R^T (x - o)
    rr = np.hypot(pb[:, 0], pb[:, 1]); th = np.arctan2(pb[:, 1], pb[:, 0]); on = pb[:, 2] < M.Z_RIM
    thr = float((rr - M.thread_r(th, pb[:, 2]))[on].min()) if on.any() else 9e-3
    # fingertip links against the outer cap's cylinder (in the outer's frame) and the bottle's octagon
    tc = 9e-3; tb = 9e-3
    for nm_, (a0, cnt) in link_rng.items():
        P = X[a0:a0 + cnt]
        if nm_.startswith("right"):
            q = (P - org["outer"]) @ Rm["outer"] - [ax0[0], ax0[1], zl]; m = (q[:, 2] > M.Z_SK0) & (q[:, 2] < M.Z_OP1)
            if m.any(): tc = min(tc, float((np.hypot(q[m, 0], q[m, 1]) - M.R_OUT).min()))
        elif "bottle" in sl:
            q = (P - org["bottle"]) @ Rm["bottle"] - [ax0[0], ax0[1], zl]; m = q[:, 2] < M.Z_BODY
            if m.any(): tb = min(tb, float((np.hypot(q[m, 0], q[m, 1]) - M.octagon_r(np.arctan2(q[m, 1], q[m, 0]))).min()))
        else:
            q = P - [ax0[0], ax0[1], 0]; m = q[:, 2] < M.Z_BODY
            if m.any(): tb = min(tb, float((np.hypot(q[m, 0], q[m, 1]) - M.octagon_r(np.arctan2(q[m, 1], q[m, 0]))).min()))
    sp = np.load(os.path.join(sim, "springs_%d.npy" % s))
    rows.append(r + [thr * 1e3, tc * 1e3, tb * 1e3, -sp[0, 1], sp[1, 1], (M.SPRING_D0 - sp[0, 0]) * 1e3])
R = np.array(rows); T = R[:, 0]
cols = ["t"] + ["%s_%s" % (b, k) for b in ("bottle", "inner", "outer") for k in ("deg", "dz_mm", "tilt_deg", "dx_mm", "dy_mm", "res_mm")] + ["thread_clear_mm", "tips_cap_mm", "tips_bottle_mm", "lift_N", "retain_N", "travel_mm"]
C = {k: R[:, i] for i, k in enumerate(cols)}; np.savez_compressed(os.path.join(RUN, "truth.npz"), **C)
at = lambda t: int(np.argmin(np.abs(T - t)))
PH = ep["phases"]; EV = ep["events"]
def span(name, k=None):
    out = []; cur = None
    for nm_, f0, f1 in PH:
        if nm_ == name:
            if cur and f0 <= cur[1] + 1: cur[1] = f1
            else: cur = [f0, f1]; out.append(cur)
        elif cur and nm_ not in ("regrip",): cur = None
    return out
print("%s: mode %s, bottle %s, %d saved states to t = %.2f s; masses g: bottle %.0f, inner %.1f, outer %.1f; design F_engage (first tooth overlap) %.2f N" % (
    nme, args["mode"], args["bottle"], len(st), T[-1], info["m_bottle"] * 1e3, info["m_inner"] * 1e3, info["m_outer"] * 1e3, info["f_engage_design"]))
sg = np.load(os.path.join(RUN, "signals.npz")); summ = dict(strokes=[])
turns = []; cur = None
for nm_, f0, f1 in PH:                                   # a stroke's turn = consecutive turn / regrip phases
    if nm_ in ("turn", "regrip"):
        if cur is None: cur = [f0, f1]; turns.append(cur)
        else: cur[1] = f1
    elif nm_ == "tug": cur = None
strokes_ev = [e for e in EV if e["kind"] == "stroke"]
print("stroke |  t0-t1 s  | outer turn  inner turn | inner rise  lead x turn | bottle turn | push N (sensed mean / lift spring) | torque mNm sensed (mean, max) | travel mm | tug")
for k, (f0, f1) in enumerate(turns):
    i0, i1 = at(f0 / fps), at(f1 / fps); din = C["inner_deg"][i1] - C["inner_deg"][i0]; dout = C["outer_deg"][i1] - C["outer_deg"][i0]; dz = C["inner_dz_mm"][i1] - C["inner_dz_mm"][i0]
    e = strokes_ev[k] if k < len(strokes_ev) else {}; segs = e.get("segs", []); Fm = np.mean([s_["F"] for s_ in segs]) if segs else np.nan; tq = [s_["tau"] * 1e3 for s_ in segs] or [np.nan]
    d = dict(stroke=k + 1, t0=f0 / fps, t1=f1 / fps, outer_deg=float(dout), inner_deg=float(din), inner_rise_mm=float(dz), lead_x_turn_mm=float(din / 360 * M.LEAD * 1e3), bottle_deg=float(C["bottle_deg"][i1] - C["bottle_deg"][i0]),
             push_sensed_mean=float(Fm), lift_mean=float(C["lift_N"][i0:i1 + 1].mean()), torque_mean_mNm=float(np.mean(tq)), torque_max_mNm=float(np.max(tq)), travel_mm=float(C["travel_mm"][i0:i1 + 1].mean()),
             tug_pull=e.get("tug_pull"), held=e.get("held"), F_target=e.get("F_target"), N_target=e.get("N_target"))
    summ["strokes"].append(d)
    print("  %d    | %5.2f-%5.2f | %8.1f  %9.1f  | %8.2f  %10.2f   | %9.2f   |  %5.2f / %5.2f                    | %6.1f, %6.1f               | %5.2f | pull %.2f N -> %s" % (
        k + 1, d["t0"], d["t1"], dout, din, dz, d["lead_x_turn_mm"], d["bottle_deg"], Fm, d["lift_mean"], d["torque_mean_mNm"], d["torque_max_mNm"], d["travel_mm"], d["tug_pull"] if d["tug_pull"] is not None else float("nan"), "not sensed (replay)" if d["held"] is None else ("holds" if d["held"] else "FREE")))
i_s = at(1.6)
summ.update(inner_total_deg=float(C["inner_deg"][-1] - C["inner_deg"][i_s]), inner_max_deg=float(C["inner_deg"].max() - C["inner_deg"][i_s]), outer_total_deg=float(C["outer_deg"][-1] - C["outer_deg"][i_s]),
            inner_rise_max_mm=float(C["inner_dz_mm"].max()), outer_rise_max_mm=float(C["outer_dz_mm"].max()), inner_final_dz_mm=float(C["inner_dz_mm"][-1]), outer_final_dz_mm=float(C["outer_dz_mm"][-1]),
            outer_final_dxy_mm=[float(C["outer_dx_mm"][-1]), float(C["outer_dy_mm"][-1])],
            bottle_rot_max_deg=float(np.abs(C["bottle_deg"]).max()), bottle_rot_final_deg=float(C["bottle_deg"][-1]), bottle_slide_max_mm=float(np.hypot(C["bottle_dx_mm"], C["bottle_dy_mm"]).max()), bottle_tilt_max_deg=float(C["bottle_tilt_deg"].max()),
            bottle_lift_max_mm=float(C["bottle_dz_mm"].max()),
            thread_clear_min_mm=float(C["thread_clear_mm"].min()), tips_cap_min_mm=float(C["tips_cap_mm"].min()), tips_bottle_min_mm=float(C["tips_bottle_mm"].min()),
            rigid_fit_res_max_mm={b: float(C[b + "_res_mm"].max()) for b in names}, events=[e for e in EV if e["kind"] not in ("stroke", "tare")], result=ep["result"], runner={k: v for k, v in ep["runner"].items() if k != "log"})
print("TOTAL from t = 1.6 s: inner cap turned %.1f deg (max %.1f), outer %.1f deg; inner rose max %.2f mm, outer max %.2f mm; final height change inner %.1f mm, outer %.1f mm; outer final xy shift %s mm" % (
    summ["inner_total_deg"], summ["inner_max_deg"], summ["outer_total_deg"], summ["inner_rise_max_mm"], summ["outer_rise_max_mm"], summ["inner_final_dz_mm"], summ["outer_final_dz_mm"], np.round(summ["outer_final_dxy_mm"], 1)))
print("BOTTLE: rotation max %.2f deg (final %.2f), slide max %.2f mm, tilt max %.2f deg, lift max %.2f mm" % (summ["bottle_rot_max_deg"], summ["bottle_rot_final_deg"], summ["bottle_slide_max_mm"], summ["bottle_tilt_max_deg"], summ["bottle_lift_max_mm"]))
print("PENETRATION CHECKS (signed clearances, mm; negative = inside): thread (inner bore vertices vs neck surface) min %.3f; cap-hand fingertip links vs the outer cap's cylinder min %.3f; bottle-hand fingertip links vs the bottle body min %.3f; rigid-fit rms max %s mm" % (
    summ["thread_clear_min_mm"], summ["tips_cap_min_mm"], summ["tips_bottle_min_mm"], {b: round(v, 4) for b, v in summ["rigid_fit_res_max_mm"].items()}))
for L in ep["links"]:
    F = sg[L + "__force"] - sg["tare_" + L]; n = np.linalg.norm(F, axis=1); print("  link %-18s force |F| mean %.2f N, max %.2f N; tracking error max %.2f mm; saturated fraction %.3f" % (L, n.mean(), n.max(), sg[L + "__error_mm"].max(), float(sg[L + "__saturated"].mean())))
    summ.setdefault("links", {})[L] = dict(F_mean=float(n.mean()), F_max=float(n.max()), err_max_mm=float(sg[L + "__error_mm"].max()))
print("EVENTS:")
for e in EV:
    if e["kind"] in ("stroke", "tare"): continue
    print("  %6.2f s  %s" % (e["t"], json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in e.items() if k not in ("t",)})))
r_ = ep["runner"]; print("RUN: %d segments, %d steps, solver wall %.0f s (stepping %.0f s = %.0f ms/step)" % (r_["segments"], r_["steps"], r_["solver_wall_s"], r_["solver_steps_s"], 1e3 * r_["solver_steps_s"] / max(r_["steps"], 1)))
json.dump(summ, open(os.path.join(RUN, "analysis.json"), "w"), indent=1)
