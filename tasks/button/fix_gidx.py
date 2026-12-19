"""Tactile runs: the force-controlled links are free bodies numbered before the prescribed vertices; shift the prescribed vertices' global ids."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, sys, os, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
HERE = SP.out(os.environ.get("SW_BUTTON_DIR", "button"), make=False); n = sys.argv[1]; AS = os.path.join(HERE, "scene_" + n); flag = os.path.join(AS, "gidx_fixed")
if os.path.exists(flag): sys.exit(0)
fc = _sw.load_json(os.path.join(HERE, "tac_" + n, "asset", "fc", "compliant_meta.json")); nfc = sum(g["n_vertices"] for g in fc["links"].values())
G = {b: np.load(os.path.join(AS, b + "_gidx.npy")) for b in ("panel_a", "panel_b", "stud")}; ntot = sum(len(g) for g in G.values())
npres = len(np.load(os.path.join(AS, "a_anchor.npy"))) + int((np.load(os.path.join(AS, "panel_b_rest.npy"))[:, 2] < 0).sum() * 0) ; thr = None
pres = np.concatenate([G["panel_a"][np.load(os.path.join(AS, "a_anchor.npy"))]]); thr = int(pres.min())       # first prescribed id (panel A's edge comes first)
for b, g in G.items(): g2 = g.copy(); g2[g >= thr] += nfc; np.save(os.path.join(AS, b + "_gidx.npy"), g2)
open(flag, "w").write("%d %d\n" % (thr, nfc)); print("gidx fixed:", n, "threshold", thr, "shift", nfc)
