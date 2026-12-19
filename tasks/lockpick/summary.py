"""Table of episodes: summary.py <name>... (reads runs/<name>/result.json + episode.json)"""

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
print("%-6s %-4s %-26s | %-9s %-13s | %-9s %-6s | %-22s | %s" % ("run", "seed", "mode", "order", "set lifts mm", "plug deg", "open", "policy: sets, verdict", "steps, sim s, wall min"))
for n in sys.argv[1:]:
    p = os.path.join(H, "runs", n)
    if not os.path.exists(os.path.join(p, "result.json")): print("%-6s (no result yet)" % n); continue
    r = _sw.load_json(os.path.join(p, "result.json")); ep = _sw.load_json(os.path.join(p, "episode.json")); a = ep["args"]; lp = ep["info"]["lp"]
    mode = "closed loop" if (a["mode"] == "closed" and a["tau_fixed"] is None) else ("torque fixed %.0f mNm" % a["tau_fixed"] if a["mode"] == "closed" else "open loop (replay %s)" % a["ref"])
    if a["mode"] == "closed" and a["tau_fixed"] is None and a["tau0"] != 15.0: mode += " tau0=%.0f" % a["tau0"]
    ev = ep["events"]; fails = [e["reason"] for e in ev if e["kind"] == "fail"]; ups = sum(e["kind"] == "torque_up" for e in ev); dn = sum(e["kind"] == "torque_down" for e in ev)
    pol = "%s %s" % ("".join(str(j + 1) for j in ep["result"]["sets"]) or "-", "OPEN+turned %.0f" % ep["result"]["turned"] if ep["result"]["opened"] else ("fail: " + fails[-1] if fails else "not opened"))
    if ups or dn: pol += " (torque up x%d, down x%d)" % (ups, dn)
    print("%-6s %-4d %-26s | %-9s %-13s | %5.1f     %-6s | %-22s | %d, %.1f, %.0f" % (n, lp["seed"], mode, "".join(str(int(i) + 1) for i in np.argsort(lp["d"])), "/".join("%.1f" % (16.68 - 1e3 * l) for l in lp["lengths"]), r["plug_final_deg"], "YES" if r["opened_truth"] else "no",
          pol, r["steps"], r["sim_s"], ep["runner"]["solver_wall_s"] / 60.0))
