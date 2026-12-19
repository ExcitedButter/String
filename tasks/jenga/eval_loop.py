#!/usr/bin/env python
"""Evaluation of closed-loop Jenga episodes from the simulated block poses (the policy never sees these): eval_loop.py <name>..."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, re, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
OUT = SP.out(os.environ.get("SW_JENGA_DIR", "render_audit/jenga/resim"), make=False)   # task output dir holding runs/<name>
for name in sys.argv[1:]:
    run = os.path.join(OUT, "runs", name); ep = _sw.load_json(os.path.join(run, "episode.json")); sim = os.path.join(run, "sim")
    st = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m); nb, nv = ep["n_blocks"], ep["n_block_vertices"]
    X = lambda s: np.load(os.path.join(sim, "x_%d.npy" % s))[:nb * nv].reshape(nb, nv, 3).astype(np.float64)
    s_set = min(st, key=lambda k: abs(k * ep["dt"] - 0.8)); X0 = X(s_set); X1 = X(st[-1]); c0, c1 = X0.mean(1), X1.mean(1); names = ep["blocks"]
    thin = {int(k): v for k, v in ep["thin"].items()}; cands = [int(x) for x in ep["args"]["cands"].split(",")]
    done = next((e for e in ep["events"] if e["what"] == "done"), {"extracted": [], "candidates_tried": 0})
    moved = np.linalg.norm(c1 - c0, axis=1); out = [i for i in range(nb) if abs(c1[i, 0] - c0[i, 0]) > 0.10 or moved[i] > 0.12]      # left the tower
    keep = np.array([i not in out for i in range(nb)]); d = c1 - c0
    drift = np.linalg.norm(d[keep, :2], axis=1).max() * 1e3; fell = int((d[keep, 2] < -0.005).sum())
    print("%s  mode %s  seed %s  hidden thin slots %s (centre loose in layers %s)" % (name, ep["args"]["mode"] + (" rigid-poke" if ep["args"]["rigid_poke"] else ""), ep["args"]["seed"], thin, [l for l in cands if thin[l] == 1]))
    print("   t = %.1f s simulated, %d segments, wall %.0f min; policy says extracted %s after %d candidates" % (st[-1] * ep["dt"], len(ep["segments"]), ep["wall_s"] / 60, done["extracted"], done["candidates_tried"]))
    print("   blocks that left the tower: %s; rest of the tower: max horizontal drift %.2f mm, blocks fallen (> 5 mm down) %d -> %s" % (
        [names[i] for i in out], drift, fell, "STANDING" if fell == 0 and drift < 15 else "DAMAGED"))
    ty, hw = ep["tower_y"], ep["block_L"] / 2
    for L in cands:
        i = names.index("b%02d_1" % L); V = X1[i]; c = V.mean(0); _, _, vt = np.linalg.svd(V - c)
        gap = np.linalg.norm(np.maximum(np.c_[np.abs(V[:, 0]) - hw, np.abs(V[:, 1] - ty) - hw], 0.0), axis=1).min()
        ev = [e for e in ep["events"] if e.get("layer") == L]
        pr = next((e for e in ev if e["what"] == "probe"), None); verdict = next((e["what"] for e in ev if e["what"] in ("tight", "loose")), "-")
        pulls = [e for e in ev if e["what"] == "pull"]; tch = next((e for e in ev if e["what"] in ("touch", "no touch")), None)
        line = "   layer %2d centre (%s): " % (L, "LOOSE" if thin[L] == 1 else "tight")
        if pr is None: print(line + "not tried"); continue
        line += "probe force %.2f N -> %s; block moved x %+.1f mm" % (pr["push_force"], verdict if ep["args"]["mode"] == "closed" else "no decision (open loop)", (c1[i, 0] - c0[i, 0]) * 1e3)
        if pulls:
            line += "; pull: rho %.2f..%.2f, thumb N %.2f..%.2f N, resist max %.2f N, thumb setting %.2f -> %.2f N" % (min(p["rho"] for p in pulls), max(p["rho"] for p in pulls), min(p["N"] for p in pulls), max(p["N"] for p in pulls),
                                                                                                                  max(p["resist"] for p in pulls), pulls[0]["thumb_setting"], pulls[-1]["thumb_setting"])
            if any("ABORT" in p.get("decision", "") for p in pulls): line += " ABORTED"
        if tch: line += "; set-down: %s" % ("table felt (support force %.2f -> %.2f N)" % (tch["carry_level"], tch["support_up"]) if tch["what"] == "touch" else "no touch felt")
        if i in out: line += "; rests at (%.0f, %.0f, %.1f) mm, long axis %.0f deg from horizontal, %.0f mm outside the tower footprint, %s" % (
            c[0] * 1e3, c[1] * 1e3, c[2] * 1e3, np.degrees(np.arcsin(abs(vt[0][2]))), gap * 1e3, "flat on the table" if c[2] < ep["block_H"] / 2 + 0.003 else "not flat")
        print(line)
    ok = sorted(done["extracted"]) == sorted(l for l in cands if names.index("b%02d_1" % l) in out)
    wrong = [l for l in done["extracted"] if thin[l] != 1]; tight_moved = [l for l in cands if thin[l] != 1 and abs(c1[names.index("b%02d_1" % l), 0] - c0[names.index("b%02d_1" % l), 0]) > 0.003]
    print("   check: extracted blocks really out: %s; tight blocks extracted: %s; tight candidate blocks displaced > 3 mm: %s" % (ok, wrong, tight_moved))
