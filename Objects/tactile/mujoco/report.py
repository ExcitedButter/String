#!/usr/bin/env python
"""Table of the scenes' results from out/<scene>/summary.json (printed as Markdown)."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
OUT = os.path.join(HERE, "out") if "--archived" in sys.argv else _sw.task_output(HERE, create=False)
ORDER = ["push_t_centred", "push_t_off_centre", "cap_unscrew", "cap_tighten", "pipette_first_stop", "pipette_second_stop", "button_click", "lace_pull", "rope_twirl", "pinch_slip"]
print("| Scene | Fingertip | Peak normal force, N | Peak tangential, N | Peak Tacmap depth, mm | Peak level | Corr(depth, normal force) | Max abs(depth - MuJoCo penetration), mm | Frames: map without contact / contact without map |")
print("| --- | --- | --- | --- | --- | --- | --- | --- | --- |")
for s in ORDER:
    p = os.path.join(OUT, s, "summary.json")
    if not os.path.exists(p): print("| %s | not run | | | | | | | |" % s); continue
    S = _sw.load_json(p)
    for f, v in S["fingertips"].items():
        if v["peak_normal_N"] < 0.05 and v["peak_depth_mm"] < 0.02: continue
        print("| %s | %s | %.2f | %.2f | %.2f | %d | %s | %s | %d / %d (max %.2f N) |" % (s, f, v["peak_normal_N"], v["peak_tangential_N"], v["peak_depth_mm"], v["peak_level"],
              "%.2f" % v["corr_depth_force"] if v["corr_depth_force"] is not None else "n/a", "%.3f" % v["max_abs_depth_minus_mj_penetration_mm"] if v["max_abs_depth_minus_mj_penetration_mm"] is not None else "n/a",
              v["nonzero_map_without_contact_frames"], v["contact_without_map_frames"], v.get("max_force_in_contact_without_map_N", 0.0)))
