"""Policy decisions against the GROUND TRUTH, pump by pump (CPU, reads runs/<name>/episode.json + truth.npz written by analyze_lock.py).
usage: eval_events.py <name>...
For every probe / lift: the pin, lift, felt force F_bind, torque drop (tau0 - tau1), the policy's 'set' flag, and the truth: which drivers became
trapped above the shear line during that pump (at the end of the pump the driver has risen from its height at t = 1 s by more than the
nominal set lift of its key pin (16.68 mm - key pin length) minus 0.5 mm: the bore clearance is 0.4 mm), and which unset pin
truly binds (smallest hidden chamber offset among the pins whose driver is not trapped). Then: set detection (hits, misses, false sets), the torque
drop at true sets vs at all other pumps, and whether every 'decide' picked the true binding pin."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
H = SP.out("sweep", "lockpick", make=False)   # run directory: $SW_OUT/sweep/lockpick/runs/<name>
ALL = dict(set_drop=[], other_drop=[], bind_ratio=[], dec_ok=0, dec_n=0, hit=0, miss=0, false=0)
for nme in sys.argv[1:]:
    RUN = os.path.join(H, "runs", nme); ep = _sw.load_json(os.path.join(RUN, "episode.json")); T = np.load(os.path.join(RUN, "truth.npz")); lp = ep["info"]["lp"]
    t = T["t"]; dr = T["dr"]; at = lambda tt: int(np.argmin(np.abs(t - tt))); dr0 = dr[at(1.0)]; d = np.array(lp["d"])
    hset = 16.68 - 1e3 * np.array(lp["lengths"]); trapped = lambda i: dr[i] - dr0 > hset - 0.5
    print("== %s seed %d (hidden binding order %s)" % (nme, lp["seed"], "".join(str(int(j) + 1) for j in np.argsort(d))))
    prev = 0.0; hit = miss = false = 0
    for e in ep["events"]:
        k = e["kind"]
        if k in ("probe", "lift"):
            i0, i1 = at(prev), at(e["t"]); new = [j for j in range(3) if trapped(i1)[j] and not trapped(i0)[j]]; unset = [j for j in range(3) if not trapped(i0)[j]]
            binder = min(unset, key=lambda j: d[j]) if unset else None; drop = (e["tau0"] - e["tau1"]) * 1e3
            truth_set = e["pin"] in new
            tag = ("HIT" if truth_set and e["set"] else "MISS" if truth_set else "FALSE SET" if e["set"] else "")
            if truth_set: ALL["set_drop"].append(drop)
            else: ALL["other_drop"].append(drop)
            hit += tag == "HIT"; miss += tag == "MISS"; false += tag == "FALSE SET"
            print("  %6.2f %-5s pin %d h %.1f  F_bind %.3f N  drop %+5.1f mNm (%4.0f%%)  policy %-3s | truth: binder %s, newly trapped %s, plug %.1f->%.1f deg  %s" % (
                e["t"], k, e["pin"] + 1, e["h"], e["F_bind"], drop, 100 * drop / max(e["tau0"] * 1e3, 1e-9), "SET" if e["set"] else "", (binder + 1) if binder is not None else "-",
                [j + 1 for j in new] or "-", T["plug"][i0], T["plug"][i1], tag))
        if k == "decide":
            i0 = at(e["t"]); unset = [j for j in range(3) if not trapped(i0)[j]]; binder = min(unset, key=lambda j: d[j]) if unset else None
            pk = {int(a): b for a, b in e["peaks"].items()}; others = [v for j, v in pk.items() if j != binder]
            if binder is not None and binder in pk and others: ALL["bind_ratio"].append(pk[binder] / max(min(others), 1e-9))
            ok = (e["binder"] == binder); ALL["dec_ok"] += ok; ALL["dec_n"] += 1
            print("  %6.2f decide: felt %s -> policy binder %s | truth binder %s  %s" % (e["t"], {j + 1: round(v, 3) for j, v in pk.items()}, (e["binder"] + 1) if e["binder"] is not None else None, (binder + 1) if binder is not None else "-", "ok" if ok else "WRONG"))
        if k in ("SET", "YIELD", "yield_test", "torque_up", "torque_down", "fail", "not_binding", "recount"): print("  %6.2f %s %s" % (e["t"], k, {a: (round(b, 3) if isinstance(b, float) else b) for a, b in e.items() if a in ("pin", "gains", "yields", "reason", "tau_target", "pick")}))
        prev = e["t"]
    fin = trapped(len(t) - 1)
    print("  set detection: %d hits, %d missed, %d false; drivers trapped at the end %s; plug final %.1f deg" % (hit, miss, false, [bool(v) for v in fin], T["plug"][-1]))
    ALL["hit"] += hit; ALL["miss"] += miss; ALL["false"] += false
sd, od = np.array(ALL["set_drop"]), np.array(ALL["other_drop"])
print("\nALL: set detection %d hits / %d missed / %d false" % (ALL["hit"], ALL["miss"], ALL["false"]))
if len(sd): print("torque drop at true sets: %s mNm (min %.1f)" % (np.round(np.sort(sd), 1).tolist(), sd.min()))
if len(od): print("torque change at all other pumps (n=%d): min %+.1f, max %+.1f, |.| 95th pct %.1f mNm" % (len(od), od.min(), od.max(), np.percentile(np.abs(od), 95)))
if ALL["bind_ratio"]: print("decide: %d/%d correct; felt force of the true binder / lowest other: %s" % (ALL["dec_ok"], ALL["dec_n"], np.round(ALL["bind_ratio"], 2).tolist()))
