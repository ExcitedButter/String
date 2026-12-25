"""Audit adapter: cardpyr_table f0_* runs (render_cp.py geometry): free FEM cards (thin cloth), the simulated table box."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, os, re, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import cpt_paths as CPT   # noqa: E402  runs roots; puts common/ on sys.path
T = CPT.ROOT
# ra_core.py (+ the driver audit_run.py, summ_audit.py) is the render audit's shared tool (original: render_audit/buckle/tools/),
# not in this folder: put its directory on PYTHONPATH (see README)
import ra_core as C
import cp_geom as G


class A: pass


def load(run):
    a = A()
    if run.startswith("sim:"): run = run[4:]; R = os.path.join(CPT.AUDIT, "sim", "runs", run)   # render-audit re-simulations
    else: R = os.path.join(T, "runs", run)
    sim = os.path.join(R, "sim")
    ep = _sw.load_json(os.path.join(R, "episode.json")); a.dt = ep["dt"]
    a.steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
    NC = 165; cards = list(ep["cards"]); Fc = G.card_faces()
    boxes = [(bn, G.obox_mesh({k: np.array(v) for k, v in b.items()})) for bn, b in ep["boxes"].items()]
    with np.load(os.path.join(R, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], np.float64); fps = float(z["fps"])
    a.q = lambda step: Q[min(int(round(step * a.dt * fps)), len(Q) - 1)]
    a.X = lambda step: np.load(os.path.join(sim, "x_%d.npy" % step)).astype(np.float64)
    a.x0 = a.X(0); a.q0 = Q[0]; a.meta_file = ep["meta_file"]; a.with_table = False; a.table = []
    def objects(X):
        out = []
        for k, cn in enumerate(cards):
            o = C.Obj("card_" + cn, X[k * NC:(k + 1) * NC] * 100.0, Fc, False); o.hand = True; out.append(o)
        for bn, (V, F) in boxes:
            o = C.Obj("box_" + bn, V, F, True); o.hand = False; out.append(o)
        return out
    a.objects = objects; a.obj_pairs = [("card_" + c, "box_table") for c in cards]
    return a
