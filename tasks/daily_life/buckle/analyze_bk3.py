"""Episode analysis (v2) from the simulated states (ground truth the policy never sees) and the tactile log.
usage: analyze_bk.py <name>   -> runs/<name>/analysis.json, runs/<name>/truth.npz, a printed report
Truth: male origin along the female axis ('ins', mm; v2 geometry: catch contact -2.03, click -0.59, prong tips on the end wall +2.8,
start -45.5); ears engaged = ear crest behind the bar's rear face and outside its inner face; prong deflection at the buttons."""
import json, os, re, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[3]))
from String_World import paths as SP
OUT = SP.out("buckle", make=False)      # run outputs: $SW_OUT/buckle/runs/<name>
import bk_geom as G, bk_scene as S, bk_signals
nme = sys.argv[1]; RUN = os.path.join(OUT, "runs", nme); sim = os.path.join(RUN, "sim"); sgn, ep = bk_signals.series(RUN); info = ep["info"]; dt = ep["dt"]; args = ep["args"]; EV = ep["events"]
st = sorted(int(x.group(1)) for x in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if x)
tp = os.path.join(RUN, "truth.npz")
if os.path.exists(tp) and len(np.load(tp)["t"]) == len(st): C = dict(np.load(tp))
else:
    rows = []
    for s in st:
        tr = S.truth(np.load(os.path.join(sim, "x_%d.npy" % s)).astype(np.float64), info)
        rows.append([s * dt, tr["ins"] * 1e3, tr["lat_y"] * 1e3, tr["lat_z"] * 1e3, tr["ang"], tr["yaw"], tr["defl"][0] * 1e3, tr["defl"][1] * 1e3, tr["engaged"][0], tr["engaged"][1]] + [v * 1e3 for v in tr["male_pos"]] + [v * 1e3 for v in tr["female_pos"]])
    R = np.array(rows); cols = ["t", "ins_mm", "lat_y_mm", "lat_z_mm", "ang_deg", "yaw_deg", "defl_top_mm", "defl_bot_mm", "eng_top", "eng_bot", "mx", "my", "mz", "fx", "fy", "fz"]
    C = {k: R[:, i] for i, k in enumerate(cols)}; np.savez_compressed(tp, **C)
T = C["t"]; at = lambda t: int(np.argmin(np.abs(T - t)))
ev = lambda k: [e for e in EV if e["kind"] == k]
eng = lambda j: "%d/%d" % (C["eng_top"][j], C["eng_bot"][j])
out = dict(name=nme, args=args, hidden=dict(off_mm=args["off"], pitch_deg=args["pitch"], k_scale=args["k_scale"]), result=ep["result"], version=ep.get("version", 1))
mode = "OPEN-LOOP REPLAY of %s" % args["replay"] if args.get("replay") else "fasten %s, release %s" % (args["fasten"], args["release"])
print("%s: start %s, %s | hidden: off %s mm, pitch %.1f deg, prong stiffness x %.2f | %d states to t = %.2f s, %d segments, wall %.0f s" % (
    nme, args["start"], mode, args["off"], args["pitch"], args["k_scale"], len(st), T[-1], ep["runner"]["segments"], ev("end")[0]["wall_s"]))
# grasp slip: male / female position along x against the hands' commands
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: cmd = json.loads(str(z["cmd"]))
PLx = np.array([c["PL"][0] for c in cmd]) * 10; PRx = np.array([c["PR"][0] for c in cmd]) * 10; fr = np.clip(np.round(T * ep["fps"]).astype(int), 0, len(PLx) - 1)
slipL = (C["mx"] - C["mx"][0]) - PLx[fr]; slipR = (C["fx"] - C["fx"][0]) - PRx[fr]
h = ev("hold_tare")
if h:
    i = at(h[0]["t"]); out["hold"] = dict(t=h[0]["t"], lat_y_mm=C["lat_y_mm"][i], lat_z_mm=C["lat_z_mm"][i], ang_deg=C["ang_deg"][i], yaw_deg=C["yaw_deg"][i], ins_mm=C["ins_mm"][i], N=h[0]["N"])
    print("HOLD (t %.2f): male part in the female frame: lateral y %.2f mm (squeeze dir), z %.2f mm (thickness dir), angle %.2f deg (in-plane %.2f), %.1f mm to the click | grip N L %s R %s" % (
        h[0]["t"], C["lat_y_mm"][i], C["lat_z_mm"][i], C["ang_deg"][i], C["yaw_deg"][i], 1e3 * G.X_CLICK - C["ins_mm"][i], {k: round(v, 2) for k, v in h[0]["N"]["left"].items()}, {k: round(v, 2) for k, v in h[0]["N"]["right"].items()}))
ph = lambda *names: [(f0 / ep["fps"], f1 / ep["fps"]) for n_, f0, f1 in ep["phases"] if n_.replace("replay_", "") in names]
ins_ph = ph("insert", "tug")
if ins_ph:
    t0, t1 = ins_ph[0][0], ins_ph[-1][1]; m = (sgn["t"] >= t0) & (sgn["t"] <= t1); i1 = at(t1)
    both = np.where((C["eng_top"] > 0) & (C["eng_bot"] > 0) & (T >= t0))[0]; t_click = T[both[0]] if len(both) else None
    out["insert"] = dict(t0=t0, t1=t1, R_max=float(sgn["R"][m].max()), lat_max=[float(np.abs(sgn["fy"][m]).max()), float(np.abs(sgn["fz"][m]).max())], t_click_truth=t_click, engaged_end=[bool(C["eng_top"][i1]), bool(C["eng_bot"][i1])], ins_end_mm=C["ins_mm"][i1],
                         max_ins_mm=float(C["ins_mm"][at(t0):i1 + 1].max()), slip_left_mm=float(slipL[i1] - slipL[at(t0)]))
    print("INSERT (t %.2f..%.2f): max axial resistance %.2f N, max |lateral| y %.2f z %.2f N | truth: both ears behind the bars first at t = %s; deepest origin %.2f mm (end wall +2.8); left-hand slip on the male part %.2f mm" % (
        t0, t1, out["insert"]["R_max"], *out["insert"]["lat_max"], "%.2f" % t_click if t_click is not None else "never", out["insert"]["max_ins_mm"], out["insert"]["slip_left_mm"]))
    for e in ev("click"):
        j = at(e["t"]); print("   CLICK felt at t %.2f: R_ax fell from peak %.2f to %.2f N | truth then: engaged %s, origin %.2f mm, prong deflection %.2f/%.2f mm" % (e["t"], e["R_peak"], e["R_now"], eng(j), C["ins_mm"][j], C["defl_top_mm"][j], C["defl_bot_mm"][j]))
    for e in ev("stop"): j = at(e["t"]); print("   STOP felt at t %.2f: R_ax %.2f N | truth: engaged %s, origin %.2f mm" % (e["t"], e["R"], eng(j), C["ins_mm"][j]))
    lat = ev("lateral")
    if lat: print("   lateral corrections: %d steps, total y %.2f z %.2f mm (world y = thickness, z = squeeze direction)" % (len(lat), sum(e["corr_mm"][0] for e in lat), sum(e["corr_mm"][1] for e in lat)))
    out["clicks"] = ev("click"); out["n_lateral"] = len(lat)
for e in ev("tug"):
    j = at(e["t"]); i0 = at(e["t"] - args.get("tug_frames", 8) / ep["fps"])
    print("TUG at t %.2f (attempt %d, after %s): felt %s, largest pull %.2f N | truth: engaged %s before, %s after; male origin %.2f -> %.2f mm" % (e["t"], e["attempt"], "click" if e["clicked"] else "stop", "LATCHED" if e["latched"] else "not latched", e["P_peak"], eng(i0), eng(j), C["ins_mm"][i0], C["ins_mm"][j]))
out["tug"] = ev("tug")
for e in ev("fastened"):
    j = at(e["t"]); lt = bool(C["eng_top"][j] and C["eng_bot"][j]); out["fastened"] = dict(felt=e["felt"], truth_latched=lt, engaged=eng(j), ins_mm=C["ins_mm"][j])
    print("FASTENED (t %.2f): felt %s | truth %s (engaged %s, origin %.2f mm)" % (e["t"], e["felt"], "LATCHED" if lt else "NOT latched", eng(j), C["ins_mm"][j]))
if args.get("replay") and args.get("start") != "latched":
    tt = ph("tug", "reseat");
    if tt:
        j = at(tt[-1][1]); lt = bool(C["eng_top"][j] and C["eng_bot"][j]); out["fastened"] = dict(felt=None, truth_latched=lt, engaged=eng(j), ins_mm=C["ins_mm"][j])
        print("FASTEN (replay, end of the nominal tug/reseat, t %.2f): truth %s (engaged %s, origin %.2f mm); deepest origin %.2f mm" % (tt[-1][1], "LATCHED" if lt else "NOT latched", eng(j), C["ins_mm"][j], C["ins_mm"][:j + 1].max()))
for e in ev("touch"):
    j = at(e["t"]); print("TOUCH at t %.2f: %s N | truth: engaged %s, origin %.2f mm, prong deflection %.2f/%.2f mm | right hand moved %.1f mm along the housing since the hold (nominal 20.5)" % (
        e["t"], {k: round(v, 2) for k, v in e["N"].items()}, eng(j), C["ins_mm"][j], C["defl_top_mm"][j], C["defl_bot_mm"][j], abs(slipR[j] - slipR[at(ev("hold_tare")[0]["t"])]) if h else float("nan")))
for k in ("rib_found", "index_press", "seated", "bottomed", "recentre", "loaded", "clear_candidate", "probe", "held", "cleared", "squeeze_stop", "apart", "pull_out", "verify"):
    for e in ev(k):
        j = at(e["t"]); ex = {a_: (round(b_, 2) if isinstance(b_, float) else ({kk: round(vv, 2) for kk, vv in b_.items()} if isinstance(b_, dict) else b_)) for a_, b_ in e.items() if a_ not in ("kind", "t", "trace", "SL", "SR", "forked_from")}
        print("%s at t %.2f: %s | truth: prong deflection top/bottom %.2f/%.2f mm, engaged %s, origin %.2f mm" % (k.upper(), e["t"], ex, C["defl_top_mm"][j], C["defl_bot_mm"][j], eng(j), C["ins_mm"][j]))
    out[k] = ev(k)
sq = ph("squeeze")
if sq:
    m = (T >= sq[0][0]) & (T <= sq[-1][1]); ms = (sgn["t"] >= sq[0][0]) & (sgn["t"] <= sq[-1][1])
    out["squeeze"] = dict(defl_max=[float(C["defl_top_mm"][m].max()), float(C["defl_bot_mm"][m].max())], N_max=dict(thumb=float(sgn["N_right_thumb"][ms].max()), middle=float(sgn["N_right_middle"][ms].max())))
    pr = ph("probe"); un = [(p0, p1) for p0, p1 in pr]
    print("SQUEEZE (t %.2f..%.2f): max prong deflection top/bottom %.2f/%.2f mm, max squeeze force thumb %.2f middle %.2f N" % (sq[0][0], sq[-1][1], *out["squeeze"]["defl_max"], out["squeeze"]["N_max"]["thumb"], out["squeeze"]["N_max"]["middle"]))
e_ = len(T) - 1; apart = bool(C["ins_mm"][e_] < -20.0); sep = bool(C["ins_mm"][e_] < -36.0); latched_end = bool(C["eng_top"][e_] and C["eng_bot"][e_] and C["ins_mm"][e_] > -3.0)
out["end"] = dict(apart=apart, separated=sep, latched=latched_end, engaged=[bool(C["eng_top"][e_]), bool(C["eng_bot"][e_])], ins_mm=float(C["ins_mm"][e_]), rise_mm=dict(male=float(C["mz"][e_] - C["mz"][0]), female=float(C["fz"][e_] - C["fz"][0])), ang_deg=float(C["ang_deg"][e_]))
print("END (truth, t %.2f): male origin %.2f mm, ears engaged %s -> %s | parts' height change since t = 0: male %+.1f mm, female %+.1f mm (commanded lift %.0f mm) | felt: latched %s, released %s" % (
    T[e_], C["ins_mm"][e_], eng(e_), "SEPARATED" if sep else ("APART (ears past the bars)" if apart else ("LATCHED" if latched_end else ("ONE EAR ENGAGED" if (C["eng_top"][e_] or C["eng_bot"][e_]) else "not latched, not apart"))),
    out["end"]["rise_mm"]["male"], out["end"]["rise_mm"]["female"], 10 * args["lift"], ep["result"]["latched_felt"], ep["result"]["released_felt"]))
sm = ep["runner"]; print("COST: %d segments, %d steps, solver stepping %.0f s (%.0f ms/step), restart overhead mean %.1f s, preparation mean %.1f s, wall %.0f s" % (
    sm["segments"], sm["steps"], sm["solver_steps_s"], 1e3 * sm["solver_steps_s"] / max(sm["steps"], 1), sm["restart_overhead_mean_s"] or 0, sm["prep_mean_s"] or 0, ev("end")[0]["wall_s"]))
out["cost"] = dict(segments=sm["segments"], steps=sm["steps"], stepping_s=sm["solver_steps_s"], wall_s=ev("end")[0]["wall_s"])
json.dump(out, open(os.path.join(RUN, "analysis.json"), "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
