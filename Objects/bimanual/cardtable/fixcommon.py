"""Shared drawing fix for the render-audit renderers (render_audit/<task>/render_*_fix.py).
(Unchanged copy of the render audit's render_audit/buckle/tools/fixcommon.py, used here by render_cp_fix.py.)

Brief 01:20 UTC: draw every force-controlled (compliant) fingertip as its SIMULATED ENVELOPE (the solver's own surface triangles at the
simulated vertex positions, no enlargement), and keep every other hand link drawn exactly at its kinematic-collider (IK) pose. The robot's
own copy of a compliant link (its DP + elastomer bodies, drawn by ViewerGL.log_state at the commanded pose) is removed from the drawing by
moving those bodies far below the scene after FK, so newton's ViewerGL draws nothing there and the Lab capture records them out of view
(lab_render.py additionally hides them by name when a /fc_<side>_<finger>_tip mesh is present).
"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json
import numpy as np

FAR = np.array([0.0, 0.0, -5000.0], np.float32)


class TipHider:
    def __init__(self, bench, meta_file):
        labels = [str(x).split("/")[-1] for x in bench.model.body_label]
        meta = _sw.load_json(meta_file); self.parts = []; self.links = []
        for nm, g in meta["links"].items():
            ps = g.get("parts") or []
            if not ps or not all(p in labels for p in ps): continue
            self.links.append(nm); self.parts += ps
        self.idx = np.array([labels.index(p) for p in self.parts], np.int64)
        self.bench = bench

    def apply(self):
        """Call right after bench._fk() (or after any other change of bench.state.body_q)."""
        if len(self.idx) == 0: return
        bq = self.bench.state.body_q.numpy().copy(); bq[self.idx, :3] = FAR; self.bench.state.body_q.assign(bq)


def envelope_meshes(meta_file, x0):
    """[(link name, first vertex index in x_<step>.npy, n vertices, faces (n,3) int)] of the compliant links' simulated envelopes."""
    from String_World_Solver.FEM.extensions.bimanual import compliant_hand
    meta = _sw.load_json(meta_file); out = []
    for nm, g in meta["links"].items():
        if not nm.endswith("_tip") or not g.get("parts"): continue
        P0, SF = compliant_hand.load_obj(g["surface"])
        first = int(np.argmin(np.linalg.norm(x0 - np.array(g["anchors"][0]), axis=1))); k = int(np.argmin(np.linalg.norm(P0 - np.array(g["anchors"][0]), axis=1)))
        out.append((nm, first - k, g["n_vertices"], np.asarray(SF, np.int32)))
    return out


def kabsch(A, B):
    ca, cb = A.mean(0), B.mean(0); H = (A - ca).T @ (B - cb); U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T)); R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, cb - R @ ca


def smooth_series(T, Y, sigma):
    """Gaussian smoothing of Y (n, k) sampled at times T (n,), sigma in the same unit as T."""
    T = np.asarray(T, float); Y = np.asarray(Y, float); out = np.empty_like(Y)
    for i, t in enumerate(T):
        w = np.exp(-0.5 * ((T - t) / sigma) ** 2); w /= w.sum(); out[i] = w @ Y
    return out
