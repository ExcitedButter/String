#!/usr/bin/env python
"""Measure an episode from x_<step>.npy (numbers, not impressions): per card its pose over time (centroid, lean from the vertical,
foot height, top edge), slip in the grip while carried, the placement error against the nominal final pose, and the drift after
the hands left. Usage: cp_analyze.py <run name> [--json]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, os, re, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import cpt_paths as CPT   # runs root
name = sys.argv[1]; RUN = os.path.join(CPT.ROOT, "runs", name); sim = os.path.join(RUN, "sim")
ep = _sw.load_json(os.path.join(RUN, "episode.json")); dt = ep["dt"]; sub = ep["sub"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
NU, NV = 15, 11; NC = NU * NV
cards = list(ep["cards"])
PH = ep["phases"]
def phase_step(nm, end=False):
    p = [q for q in PH if q[0] == nm]
    if not p: return None
    return (p[-1][2] if end else p[0][1]) * sub

def pose(X):
    G = X.reshape(NU, NV, 3)
    foot = G[0].mean(0); top = G[-1].mean(0); u = top - foot; u /= np.linalg.norm(u)
    lean = np.degrees(np.arccos(np.clip(u[2], -1, 1)))
    return dict(c=X.mean(0), foot=foot, top=top, u=u, lean=lean, zmin=X[:, 2].min())

out = dict(name=name, steps=steps[-1], t_end=steps[-1] * dt, cards={})
X0 = np.load(os.path.join(sim, "x_0.npy"))
done_ops = ep["args"]["ops"].split(",") if "args" in ep and "ops" in ep["args"] else []
OPOF = {nm: op for op, prs in ep.get("ops", {}).items() if op in done_ops for _, nm in prs}
for k, cn in enumerate(cards):
    sl = slice(k * NC, (k + 1) * NC)
    pre = (OPOF[cn] + ":") if cn in OPOF else ""
    if "ops" in ep and cn not in ep.get("placed", []): continue
    fin = ep["cards"][cn]["final"]; o_f = np.array(fin[0]) / 100; R_f = np.array(fin[1])
    Vf = (o_f + np.outer(np.repeat(np.linspace(0, 0.0889, NU), NV), R_f[:, 0]) + np.outer(np.tile(np.linspace(-0.03175, 0.03175, NV), NU), R_f[:, 1]))
    pf = pose(Vf)
    tr = []
    for s in steps:
        P = pose(np.load(os.path.join(sim, "x_%d.npy" % s))[sl].astype(np.float64)); tr.append((s, P))
    res = dict()
    s_rel = phase_step(pre + "open"); s_ret = phase_step(pre + "retreat", end=True)
    s_w = phase_step(pre + "park", end=True) if pre else phase_step("watch")
    last = tr[-1][1]
    res["final_centroid_err_mm"] = float(np.linalg.norm(last["c"] - pf["c"]) * 1e3)
    res["final_lean_deg"] = float(last["lean"]); res["nominal_lean_deg"] = float(pf["lean"])
    res["final_foot_mm"] = (last["foot"] * 1e3).round(2).tolist(); res["nominal_foot_mm"] = (pf["foot"] * 1e3).round(2).tolist()
    res["final_top_mm"] = (last["top"] * 1e3).round(2).tolist(); res["nominal_top_mm"] = (pf["top"] * 1e3).round(2).tolist()
    if s_rel is not None:
        at_rel = min(tr, key=lambda t: abs(t[0] - s_rel))[1]
        res["at_release"] = dict(lean_deg=float(at_rel["lean"]), foot_mm=(at_rel["foot"] * 1e3).round(2).tolist(), top_mm=(at_rel["top"] * 1e3).round(2).tolist())
        res["drift_after_release_mm"] = float(np.linalg.norm(last["c"] - at_rel["c"]) * 1e3)
        res["top_drift_after_release_mm"] = float(np.linalg.norm(last["top"] - at_rel["top"]) * 1e3)
    if s_w is not None:
        w = [t for t in tr if t[0] >= s_w]
        if len(w) > 1:
            res["watch_s"] = float((w[-1][0] - w[0][0]) * dt)
            res["drift_during_watch_mm"] = float(np.linalg.norm(w[-1][1]["c"] - w[0][1]["c"]) * 1e3)
            res["top_drift_during_watch_mm"] = float(np.linalg.norm(w[-1][1]["top"] - w[0][1]["top"]) * 1e3)
            res["lean_change_during_watch_deg"] = float(w[-1][1]["lean"] - w[0][1]["lean"])
    # lifted height and in-grip slip (centroid motion relative to its pose at the end of 'settle', compared with the hand's commanded motion)
    s_set = phase_step(pre + "settle", end=True); s_hold = phase_step(pre + "hold", end=True) if not pre else phase_step(pre + "lift", end=True)
    if s_set is not None and s_hold is not None:
        a0 = min(tr, key=lambda t: abs(t[0] - s_set))[1]; a1 = min(tr, key=lambda t: abs(t[0] - s_hold))[1]
        res["lift_mm"] = float((a1["c"][2] - a0["c"][2]) * 1e3); res["lean_change_in_lift_deg"] = float(a1["lean"] - a0["lean"])
    res["standing"] = bool(abs(last["lean"] - pf["lean"]) < 5.0 and last["zmin"] > -0.002)
    res["trace"] = [(int(s), round(float(P["lean"]), 2), [round(float(v) * 1e3, 2) for v in P["c"]], round(float(P["zmin"]) * 1e3, 2)) for s, P in tr[::max(1, len(tr) // 60)]]
    out["cards"][cn] = res
if "--json" in sys.argv: print(json.dumps(out, indent=1))
else:
    for cn, r in out["cards"].items():
        print(cn, {k: v for k, v in r.items() if k != "trace"})
json.dump(out, open(os.path.join(RUN, "analysis.json"), "w"), indent=1)
