"""Ground truth of an open-loop replay, phase by phase (CPU; needs truth.npz from analyze_lock.py): usage replay_truth.py <name>...
Prints, at the end of every pump / turn / withdraw phase, the plug angle and how far each driver has risen above its rest height relative to the
rise its key pin needs to reach the shear line (driver rise - nominal set lift: >= -0.5 mm = above the shear line (bore clearance 0.4 mm))."""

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
for nme in sys.argv[1:]:
    RUN = os.path.join(H, "runs", nme); ep = _sw.load_json(os.path.join(RUN, "episode.json")); T = np.load(os.path.join(RUN, "truth.npz")); lp = ep["info"]["lp"]
    ref = ep["args"].get("ref"); t = T["t"]; at = lambda tt: int(np.argmin(np.abs(t - tt))); dr0 = T["dr"][at(1.0)]; hset = 16.68 - 1e3 * np.array(lp["lengths"])
    fps = ep["fps"]; ph = ep["phases"]
    refev = _sw.load_json(os.path.join(H, "runs", ref, "episode.json"))["events"] if ref else []
    pumps = [e for e in refev if e["kind"] in ("probe", "lift")]
    print("== %s: seed %d, %s | hidden order %s, set lifts %s mm" % (nme, lp["seed"], ("open-loop replay of " + ref) if ref else ep["args"]["mode"], "".join(str(int(j) + 1) for j in np.argsort(lp["d"])), np.round(hset, 2).tolist()))
    k = 0
    for name, f0, f1 in ph:
        if not (name.startswith("pump") or name in ("turn", "withdraw", "end")): continue
        i = at((f1 + 1) / fps); m = T["dr"][i] - dr0 - hset; lab = ""
        if name.startswith("pump") and k < len(pumps): lab = "(ref: %s pin %d to %.1f mm)" % (pumps[k]["kind"], pumps[k]["pin"] + 1, pumps[k]["h"]); k += 1
        print("  %6.2f s %-8s %-30s plug %6.1f deg | driver rise - set lift %s mm | set %s" % ((f1 + 1) / fps, name, lab, T["plug"][i], " ".join("%+5.2f" % v for v in m), "".join("x" if v >= -0.5 else "." for v in m)))
    m = T["dr"][-1] - dr0 - hset
    print("  END plug %.1f deg (max %.1f), pins above the shear line %s -> %s" % (T["plug"][-1], T["plug"].max(), "".join("x" if v >= -0.5 else "." for v in m), "OPEN" if T["plug"][-1] > 80 else "NOT open"))
