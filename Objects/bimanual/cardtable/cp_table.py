"""One-line summary per run: events (touch/lean) and the analysis numbers. usage: cp_table.py run1 run2 ..."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__))); import cpt_paths as CPT   # runs root
for run in sys.argv[1:]:
    p = os.path.join(CPT.ROOT, "runs", run)
    try: ep = _sw.load_json(os.path.join(p, "episode.json")); an = _sw.load_json(os.path.join(p, "analysis.json"))
    except Exception as e: print(run, "missing", e); continue
    ev = [e for e in ep["events"] if e["kind"] in ("touch", "lean_contact", "op_end")]
    print("==", run, ep["args"]["mode"], "du", ep["args"].get("du"), "dz", ep["args"].get("dz"), "steps", an["steps"], "t_end %.1f s" % an["t_end"])
    for e in ev: print("   ", json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in e.items() if k not in ("dF",)}))
    for cn, r in an["cards"].items():
        print("   %s: lean %.1f (nominal %.1f), centroid err %.1f mm, drift after release %.2f mm, top drift %.2f mm, watch %.1f s drift %.2f mm, lean change %.2f deg, standing %s" % (
            cn, r["final_lean_deg"], r["nominal_lean_deg"], r["final_centroid_err_mm"], r.get("drift_after_release_mm", float("nan")), r.get("top_drift_after_release_mm", float("nan")),
            r.get("watch_s", 0), r.get("drift_during_watch_mm", float("nan")), r.get("lean_change_during_watch_deg", float("nan")), r["standing"]))
