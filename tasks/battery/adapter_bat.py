"""Audit adapter: battery runs (render_bat.py geometry)."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, re, sys
import numpy as np
CODE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(CODE, "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
T = SP.out("battery", make=False)       # task run directory: runs/<name>
sys.path[:0] = [CODE, SP.COMMON, os.path.join(SP.task_dir("buckle"), "tools")]
from String_World.FEM.extensions.bimanual import compliant_hand
import ra_core as C
import bat_scene2 as S


class A: pass


def load(run):
    a = A(); R = os.path.join(T, "runs", run); sim = os.path.join(R, "sim")
    ep = _sw.load_json(os.path.join(R, "episode.json")); info = ep["info"]; a.dt = ep["dt"]
    a.steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
    sl = S.slices(info)
    surf = {b: compliant_hand.load_obj(os.path.join(info["scene_dir"], b + "_surface_local.obj"))[1] for b in ("battery", "plate", "box")}
    statics = []
    for nm in ("cradle_v_p", "cradle_v_m", "pedestal"):
        p = os.path.join(info["scene_dir"], nm + ".obj")
        if os.path.exists(p): V, F = compliant_hand.load_obj(p); statics.append((nm, V * 100.0, F))
    with np.load(os.path.join(R, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], np.float64); fps = float(z["fps"])
    a.q = lambda step: Q[min(int(round(step * a.dt * fps)), len(Q) - 1)]
    a.X = lambda step: np.load(os.path.join(sim, "x_%d.npy" % step)).astype(np.float64)
    a.x0 = a.X(0); a.q0 = Q[0]; a.meta_file = ep["meta_file"]; a.with_table = True
    a.table = [((-63.5, 30 - 38.1, -5.0), (63.5, 30 + 38.1, 0.0))]
    def objects(X):
        out = []
        for b in ("battery", "plate", "box"):
            o = C.Obj(b, X[sl[b]] * 100.0, surf[b], True); o.hand = True; out.append(o)
        for nm, V, F in statics:
            o = C.Obj(nm, V, F, True); o.hand = False; out.append(o)
        return out
    a.objects = objects
    a.obj_pairs = [("plate", "cradle_v_p"), ("plate", "cradle_v_m"), ("plate", "pedestal")]
    return a
