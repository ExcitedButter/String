#!/usr/bin/env python
"""One line per run (numbers from <name>_trace.npz of analyze_button3.py and, for closed-loop runs, tac_<name>/tactile_log.json).
  outcome at the END (under panel A's 5 cm downward pull): rim fraction beyond panel B, nearest rim point (mm, + = beyond), thread force (sum, N)
  FASTENED = rim 100 % beyond (>= 99 %) and the thread carries >= 8 N under the pull (the button bears the pull through the slit)
  python summary5.py name1 name2 ..."""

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
HERE = SP.out(os.environ.get("SW_BUTTON_DIR", "button"), make=False)      # the task output directory
print("%-12s %-26s | %6s %7s %6s | %-9s | %s" % ("run", "start", "rim %", "rim mm", "thr N", "verdict", "policy (tactile decisions)"))
for n in sys.argv[1:]:
    tp = os.path.join(HERE, n + "_trace.npz")
    if not os.path.exists(tp): print("%-12s (no trace)" % n); continue
    z = np.load(tp); meta = _sw.load_json(os.path.join(HERE, n + "_meta.json")); o = meta.get("options", {})
    lg = os.path.join(HERE, "tac_" + n, "tactile_log.json"); L = _sw.load_json(lg) if os.path.exists(lg) else None
    args = L["args"] if L else o
    start = "x%+.0f mm yaw %+.0f" % (10 * float(args.get("b_shift", 0) or 0), float(args.get("b_yaw", 0) or 0)) + (" (fork of %s)" % args["fork"] if L and args.get("fork") else "")
    rim, rmm, thr = z["rim_frac_far"][-1] * 100, z["rim_sd_min"][-1] * 1e3, z["thread_force_sum"][-1]
    ver = "FASTENED" if rim >= 99 and thr >= 8 else ("partial" if rim >= 50 else "FAILED")
    pol = "open loop (tp4 motion)"
    if L:
        e = {x["phase"]: x for x in L["log"]}; p = []
        if "C slit sensed" in e: p.append("lip onset %s steps -> dx %+.1f mm (applied %+.1f)" % (("%.0f" % e["C slit sensed"]["lip_onset_steps"]) if e["C slit sensed"]["lip_onset_steps"] == e["C slit sensed"]["lip_onset_steps"] else "none", e["C slit sensed"]["dx_mm"], 10 * e["C slit sensed"]["lateral_applied_cm"]))
        if "F end" in e: fe = e["F end"]; p.append("push %.1f cm, %d re-pinch, tests %s" % (fe["push_travel"], fe.get("repinches", 0), ",".join("%.1f" % t["dF_push_axis"] for t in fe.get("tests", [])) or "-") + (" THROUGH" if fe.get("through_by_touch") else " not-through"))
        if "H tug" in e: h = e["H tug"]; p.append(("check: tug0 %.2f, pull %.2f N, tug %.2f N" % (e.get("H0 tug", {}).get("tug0_load_z", float("nan")), h["pull_load_z"], h["tug_load_z"]) if "pull_load_z" in h else "old tug check dF %.2f N" % h.get("dF_right", float("nan"))) + (" -> RETAINED" if h["retained_by_touch"] else " -> not retained"))
        pol = "; ".join(p)
    print("%-12s %-26s | %6.0f %+7.1f %6.1f | %-9s | %s" % (n, start, rim, rmm, thr, ver, pol))
