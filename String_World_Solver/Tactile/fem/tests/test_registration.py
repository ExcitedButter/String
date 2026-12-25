#!/usr/bin/env python
"""Where the sensors sit: the recorded motion against the keyframed colliders, the snapped sensing surface against the
collider, and Sharpa's map against Sharpa's own elastomer mesh.
  python tests/test_registration.py <run_dir> [--sharpa-assets <clone of sharpa-urdf-usd-xml>]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, os, sys
import numpy as np
import trimesh
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from String_World_Solver.Tactile.fem.hand import load_run
from String_World_Solver.Tactile.fem.raycast import RayMesh
from String_World_Solver.Tactile.fem.tacmap import load_sensor_map, point_mesh_distance

FAILED = []


def check(name, ok, detail=""):
    print("%s  %-62s %s" % ("PASS" if ok else "FAIL", name, detail))
    if not ok: FAILED.append(name)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("run_dir"); ap.add_argument("--sharpa-assets", default=None)
    a = ap.parse_args()
    cfg, smeta, hands = load_run(a.run_dir); offset = smeta["contact"]["offset"]
    res = max(v for h in hands for v in h.residual.values())
    check("link poses of motion.npz reproduce the keyframed colliders", res < 1e-6, "largest vertex error %.1e m over the 10 fingertips" % res)
    rng = np.random.default_rng(0); worst_key = 0.0; worst_sub = 0.0; worst_att = 0.0; worst_d = 0.0
    for h in hands:
        last = (len(h.kf) - 1) * h.substeps
        for st in rng.integers(0, last, 12):
            for sub, key in ((float(st), False), (float(st // h.substeps * h.substeps), True)):
                V = h.verts(sub)
                for t in h.tips:
                    R, tr = t.pose(V); e = np.abs(t.local_verts[: len(t.fit_idx)] @ R.T + tr - V[t.fit_idx]).max()
                    if key: worst_key = max(worst_key, e)
                    else:
                        worst_sub = max(worst_sub, e)
                        O, U = t.rays(V); v, f = t.collider(V)
                        d = point_mesh_distance(O[::97], v, f)
                        worst_d = max(worst_d, float((d - offset).max()))
                    worst_att = max(worst_att, t.attach_error)
    check("a fingertip is rigid at the keyframes", worst_key < 1e-6, "largest fit error %.1e m" % worst_key)
    check("pixels ride their collider triangles", worst_att < 1e-7 and worst_d < 2e-6,
          "between keyframes the rigid fit is off by up to %.0f um, the pixels by %.2f um" % (worst_sub * 1e6, max(worst_d, 0) * 1e6))
    for h in hands:
        for t in (h.tips[0], h.tips[1]):
            sub = slice(None, None, 9)
            d = point_mesh_distance(t.start[sub], t.local_verts, t.faces)
            on = np.abs(d - offset) < 5e-5
            check("%s: sensing surface is the collider moved out by the offset" % t.name, on.mean() > 0.85 and d.max() < offset + 2e-6,
                  "%.1f%% of pixels within 0.05 mm of %.2f mm (the rest are in the groove around the pad), farthest %.4f mm" % (100 * on.mean(), offset * 1e3, d.max() * 1e3))
            out = RayMesh(t.local_verts, t.faces).first_hit(t.start[sub], -t.dir[sub], 0.05)
            check("%s: rays point into the finger" % t.name, np.isinf(out).mean() > 0.97, "%.1f%% of pixels see nothing of the fingertip outward" % (100 * np.isinf(out).mean()))
            n_map = int(load_sensor_map(t.kind)[2].sum())
            check("%s: every pixel of Sharpa's map has collider under it" % t.name, t.valid.sum() >= 0.99 * n_map,
                  "%d of %d; collider minus map along the normal: median %.2f mm, 5%%..95%% %.2f..%.2f mm" % (t.valid.sum(), n_map, np.median(t.snap) * 1e3, *np.percentile(t.snap * 1e3, [5, 95])))
    if a.sharpa_assets:
        d0 = os.path.join(a.sharpa_assets, "wave_01", "right_sharpa_wave", "meshes")
        for kind, cur, old in (("4F", "elastomer.STL", "elastomer_HB1_4F.STL"),):
            P, N, valid = load_sensor_map(kind); p = P[valid][::23]
            mc = trimesh.load(os.path.join(d0, cur)); mo = trimesh.load(os.path.join(d0, old))
            dc = point_mesh_distance(p, mc.vertices, mc.faces); do = point_mesh_distance(p, mo.vertices, mo.faces)
            check("Sharpa's finger map lies on Sharpa's current elastomer mesh", np.median(dc) < 1e-4, "median %.3f mm (on the older pad this repository uses: %.3f mm)" % (np.median(dc) * 1e3, np.median(do) * 1e3))
    else:
        print("SKIP  Sharpa's map against Sharpa's elastomer mesh (no --sharpa-assets)")
    print("\n%d failed" % len(FAILED)); sys.exit(1 if FAILED else 0)


if __name__ == "__main__":
    main()
