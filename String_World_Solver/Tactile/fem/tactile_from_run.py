#!/usr/bin/env python
"""Tacmap deform maps of the ten Sharpa fingertips for a finished String_World FEM run with strings (the harp scenes).

  python tactile_from_run.py <run_dir> [--out tacmap.npz] [--every 1] [--first 0] [--last -1]

<run_dir> is the solver's output directory (resolved_config.json, strings_meta.json, strings_<step>.npy). For every saved
step the string nodes are read, each hand collider is put where the solver had it at that step, and each fingertip's rays
are cast against the strings near it. Output (npz):

  deform      (frames, 10, 240, 240) uint8   Sharpa's deform map (their quantisation and blur)
  depth_mm    (frames, 10) float32           deepest pixel before quantisation
  area_px     (frames, 10) int32             pixels in contact before the blur
  string      (frames, 10) int16             index of the string that reaches deepest (-1: none)
  force_N     (frames, 10, 3) float32        normal contact force of the strings on the fingertip, world frame: the string
                                             module's penalty k (r + offset - d) summed over the nodes in contact (elastic
                                             part only: no damping term, no friction)
  force_normal_N (frames, 10), force_point_m (frames, 10, 3; nan without contact), nodes_in_contact (frames, 10)
  steps, time_s, sensors, strings, valid (10, 240, 240), offset_m, stiffness_N_per_m"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, glob, os, re, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from String_World_Solver.Tactile.fem.tacmap import deform_map, RES
from String_World_Solver.Tactile.fem.hand import load_run

REACH = 0.03          # strings are looked for within this distance of a fingertip's centre (the pad is under 2 cm from it)


def saved_steps(run_dir):
    s = sorted(int(re.search(r"strings_(\d+)\.npy$", f).group(1)) for f in glob.glob(os.path.join(run_dir, "strings_*.npy")))
    assert s, "no strings_<step>.npy in %s" % run_dir
    return s


def string_chains(nodes, smeta, centre, reach):
    """The strings with a node within `reach` of `centre`, as (index, nodes of the nearby part, radius)."""
    out = []
    near = np.linalg.norm(nodes - centre, axis=1) < reach
    if not near.any(): return out
    for k, s in enumerate(smeta["strings"]):
        a = s["first"]; b = a + s["n"]
        m = near[a:b]
        if not m.any(): continue
        i0 = max(np.argmax(m) - 1, 0); i1 = min(len(m) - np.argmax(m[::-1]) + 1, len(m))
        out.append((k, nodes[a + i0: a + i1], s["radius"]))
    return out


def sense_step(run_dir, step, smeta, hands, shift=0.0, stiffness=None):
    """Every fingertip at one saved step: list of (depth per valid pixel in m or None, deepest string index, normal force on
    the fingertip in N (world), its point of application, nodes in contact). The force is computed when `stiffness` is given."""
    nodes = np.load(os.path.join(run_dir, "strings_%d.npy" % step)).astype(np.float64)
    res = []
    for h in hands:
        V = h.verts(step + shift)
        for tip in h.tips:
            chains = string_chains(nodes, smeta, V[tip.fit_idx].mean(0), REACH)
            d, k = tip.depth(V, chains) if chains else (None, -1)
            F, cop, n = tip.force(V, chains, stiffness) if (chains and stiffness) else (np.zeros(3), np.full(3, np.nan), 0)
            res.append((d, k, F, cop, n))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir"); ap.add_argument("--out", default=None)
    ap.add_argument("--every", type=int, default=1, help="use every n-th saved step")
    ap.add_argument("--first", type=int, default=0); ap.add_argument("--last", type=int, default=-1, help="solver step range")
    a = ap.parse_args()
    cfg, smeta, hands = load_run(a.run_dir)
    assert hands, "the run has no keyframed hand collider that the strings feel"
    steps = [s for s in saved_steps(a.run_dir) if s >= a.first and (a.last < 0 or s <= a.last)][:: a.every]
    tips = [t for h in hands for t in h.tips]; dt = cfg["simulation"]["dt"]
    deform = np.zeros((len(steps), len(tips), RES, RES), np.uint8)
    depth_mm = np.zeros((len(steps), len(tips)), np.float32); area = np.zeros((len(steps), len(tips)), np.int32)
    string = -np.ones((len(steps), len(tips)), np.int16); kc = float(smeta["contact"]["stiffness"])
    force = np.zeros((len(steps), len(tips), 3), np.float32); cop = np.full((len(steps), len(tips), 3), np.nan, np.float32); nodes_in = np.zeros((len(steps), len(tips)), np.int16)
    t0 = time.time()
    for i, st in enumerate(steps):
        for j, (d, k, F, c, n) in enumerate(sense_step(a.run_dir, st, smeta, hands, stiffness=kc)):
            force[i, j] = F; cop[i, j] = c; nodes_in[i, j] = n
            if d is None: continue
            deform[i, j] = deform_map(d, tips[j].valid); depth_mm[i, j] = d.max() * 1e3; area[i, j] = int((d > 0).sum()); string[i, j] = k
        if i % 200 == 0: print("step %d (%d of %d), %.0f s" % (st, i + 1, len(steps), time.time() - t0), flush=True)
    out = a.out or os.path.join(a.run_dir, "tacmap.npz")
    np.savez_compressed(out, deform=deform, depth_mm=depth_mm, area_px=area, string=string, force_N=force, force_normal_N=np.linalg.norm(force, axis=-1),
                        force_point_m=cop, nodes_in_contact=nodes_in, steps=np.array(steps), time_s=np.array(steps) * dt,
                        sensors=np.array([t.name for t in tips]), strings=np.array([s["name"] for s in smeta["strings"]]),
                        valid=np.array([t.valid for t in tips]), offset_m=smeta["contact"]["offset"], stiffness_N_per_m=smeta["contact"]["stiffness"])
    touched = (depth_mm > 0)
    print("%s: %d frames, %d with contact; per sensor frames in contact / peak depth mm:" % (out, len(steps), int(touched.any(1).sum())))
    for j, t in enumerate(tips):
        if touched[:, j].any(): print("  %-13s %4d  %.3f   peak force %.1f N" % (t.name, int(touched[:, j].sum()), depth_mm[:, j].max(), np.linalg.norm(force[:, j], axis=-1).max()))


if __name__ == "__main__":
    main()
