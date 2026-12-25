"""Summarise an audit_run.py rows file the way the FIXED renderer draws (IK DP/elastomer of force-controlled fingers hidden, the
simulated envelope drawn): drops ik_tip rows and fc-vs-hidden-link rows, subtracts each fc-vs-own-link pair's t=0 baseline (the
envelope's closed joint end overlapping its parent link at rest), and lists per category the worst frames."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, sys, collections
rows = _sw.load_json(sys.argv[1]); thr = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5
R = rows["rows"]; lag = rows["lag"]
hidden = lambda nm: nm.endswith("_DP") or nm.endswith("_elastomer")
fcf = set(l[1].rsplit("_", 1)[0] for l in lag)            # e.g. left_thumb
base = {}
t0 = min(r["t"] for r in R) if R else 0
for r in R:
    if r["cat"] == "fc_vs_ownhand" and abs(r["t"] - t0) < 1e-9: base[(r["a"], r["b"])] = r["mm"]
agg = collections.defaultdict(list)
for r in R:
    c = r["cat"]
    if c.startswith("ik_tip"): continue
    if c == "fc_vs_ownhand":
        fing = "_".join(r["b"].split("_")[:2])
        if hidden(r["b"]) and fing in fcf: continue
        mm = r["mm"] - base.get((r["a"], r["b"]), 0.0)
        if mm <= 0: continue
        r = dict(r, mm=round(mm, 3), cat="fc_vs_ownhand(-t0)")
    agg[(r["cat"], r["a"], r["b"])].append(r)
out = []
for k, v in agg.items():
    w = max(v, key=lambda r: r["mm"]); out.append((w["mm"], k, len([r for r in v if r["mm"] > thr]), len([r for r in v if r["mm"] > 1.0]), w["t"], w["tag"], w["where"]))
out.sort(key=lambda x: -x[0])
for mm, k, n05, n1, t, tag, where in out[:30]:
    print("  %-20s %-24s %-22s worst %6.2f mm @%7.2fs %-11s >%.1fmm %4d >1mm %4d at %s" % (k[0], k[1], k[2], mm, t, tag, thr, n05, n1, where))
gaps = collections.defaultdict(list)
for t, nm, lg, gp in lag: gaps[nm].append((gp, t))
for nm, v in gaps.items():
    v.sort(); g = [x[0] for x in v]
    print("  gap %-18s max %.2f mm @%.2fs  p95 %.2f  frames >1mm %d >2mm %d >4mm %d of %d" % (nm, v[-1][0], v[-1][1], g[int(0.95 * (len(g) - 1))], sum(x > 1 for x in g), sum(x > 2 for x in g), sum(x > 4 for x in g), len(g)))
