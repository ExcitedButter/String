"""Penetration / clearance checks of the colliding hands against the cards and the static boxes (CPU, before any GPU run).

For every checked frame: (1) the REAL force-controlled bodies (fc_*_surface.obj, ray-sampled envelopes of the distal links, placed
by a rigid fit to the link's collider vertices as in buckle/ex_fcclear.py) and (2) the rest of each hand (the kinematic collider
vertices) against every card (point-triangle distance to the card's mid-surface) and every static box (inside test + distance).
Reports the smallest clearance per pair; a card the hand is meant to hold is reported separately."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json
import numpy as np
import trimesh
import os, sys; sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "harness", "bimanual", "common"))   # compliant_hand
from String_World.solvers.FEM.extensions.bimanual import compliant_hand as CH


class Checker:
    def __init__(self, rb, fc_meta_file=None):
        self.rb = rb; self.bodies = {}
        if fc_meta_file:
            meta = _sw.load_json(fc_meta_file)
            K0 = rb.bake([rb.Q[0]])
            for nm, g in meta["links"].items():
                side = g["side"]; idx = np.concatenate([np.arange(*rb.mesh[side]["links"][p]) for p in g["parts"]])
                P, F = CH.load_obj(g["surface"]); self.bodies[nm] = (side, idx, K0[side][0][idx].astype(np.float64), P)
        self.fc_idx = {s: np.concatenate([b[1] for b in self.bodies.values() if b[0] == s]) if any(b[0] == s for b in self.bodies.values()) else np.zeros(0, int) for s in ("left", "right")}

    def points(self, K):
        """Hand points (m) of one baked frame K = {side: [nv, 3]}: {label: [n, 3]}; compliant bodies at their commanded pose."""
        out = {}
        for s in ("left", "right"):
            keep = np.ones(len(K[s]), bool); keep[self.fc_idx[s]] = False
            for ln, (lo, hi) in self.rb.mesh[s]["links"].items():
                sel = np.zeros(len(K[s]), bool); sel[lo:hi] = True; sel &= keep
                if sel.any(): out[ln] = K[s][sel].astype(np.float64)
        for nm, (side, idx, V0, P) in self.bodies.items():
            R, p = CH._rigid_fit(V0, K[side][idx].astype(np.float64)[None]); out[nm] = P @ R[0].T + p[0]
        return out

    @staticmethod
    def card_clear(pts, Vc, Fc):
        m = trimesh.Trimesh(Vc, Fc, process=False)
        lo, hi = Vc.min(0) - 0.01, Vc.max(0) + 0.01
        sel = np.all((pts > lo) & (pts < hi), axis=1)
        if not sel.any(): return 1.0
        return float(trimesh.proximity.closest_point(m, pts[sel])[1].min())

    @staticmethod
    def box_clear(pts, b):
        pts = (pts - b["c"] / 100) @ b["R"]; hi = b["h"] / 100; lo = -hi
        d_out = np.maximum(np.maximum(lo - pts, pts - hi), 0); dist = np.linalg.norm(d_out, axis=1)
        inside = np.all((pts > lo) & (pts < hi), axis=1)
        if inside.any(): return -float(np.max(np.minimum(pts[inside] - lo, hi - pts[inside]).min(1)))
        return float(dist.min())

    def frame(self, K, cards, boxes, Fc):
        """cards: {name: V [n,3] m}; boxes: {name: obox cm}; Fc card faces. Returns {(hand part, object): clearance m}."""
        pts = self.points(K); res = {}
        for lab, P in pts.items():
            for cn, Vc in cards.items(): res[(lab, cn)] = self.card_clear(P, Vc, Fc)
            for bn, b in boxes.items(): res[(lab, bn)] = self.box_clear(P, b)
        from scipy.spatial import cKDTree
        Lp = np.vstack([P for lab, P in pts.items() if lab.startswith("left")]); Rp = np.vstack([P for lab, P in pts.items() if lab.startswith("right")])
        res[("left_hand", "right_hand")] = float(cKDTree(Lp).query(Rp)[0].min())
        return res
