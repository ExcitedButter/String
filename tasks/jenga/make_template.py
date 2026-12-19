#!/usr/bin/env python
"""Writes data/fourc_template.json, the scene template that run_jenga_loop.py reads (added for this repository; not part of the original runs).
Source: $SW_OUT/fem_spring/jenga_fc4/fourc.json, the two-hand four-block scene of fem_spring/COMPLIANT_HAND.md (generated there by
fem_spring/jenga_fc4/gen_jenga_fc.py from a baked hand motion). run_jenga_loop.py uses only its materials, planes, contact, newton,
linear_solver and logging blocks and its 48 tower blocks (b<layer>_<slot>); only those are kept, and the block mesh path
(jenga/asset_jenga_static/block.msh, copied to data/block.msh) is stored relative to data/.
  python make_template.py [path of fourc.json]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
src = sys.argv[1] if len(sys.argv) > 1 else os.path.join(SP.out("fem_spring", "jenga_fc4", make=False), "fourc.json")
T = _sw.load_json(src)
out = {k: T[k] for k in ("materials", "planes", "contact", "newton", "linear_solver", "logging")}
out["bodies"] = [dict(b, file=os.path.basename(b["file"])) for b in T["bodies"] if b["name"][0] == "b" and b["name"][1:3].isdigit()]
assert len(out["bodies"]) == 48 and all(b["file"] == "block.msh" for b in out["bodies"])
dst = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "fourc_template.json")
json.dump(out, open(dst, "w"), indent=1); print("wrote", dst, "(%d bodies)" % len(out["bodies"]))
