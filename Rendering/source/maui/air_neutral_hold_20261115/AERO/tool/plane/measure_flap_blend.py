"""Measure option (F) of S4 sec. 1, which the generator does not use: the flap's wing part warped by a
blend of two rigid placements instead of the fallback bend crease (Task 1, round 2 ruling).

The right half of the 8-panel dart (keel, wing, flap keel part N-C-T-V, flap wing part V-T-LB) is placed
rigidly, except the flap's wing part. That part is placed per vertex by P = (1 - w) P1 + w P2, where:
  P1  is continuous with the flap keel part across the flap's wing crease V-T (folded -rho_wing);
  P2  is continuous with the wing across the corner crease's wing portion V-LB (folded +rho_corner,
      the gap angle);
  w   is d1/(d1 + d2) as ruled ("ratio"), or its smoothstep 3w^2 - 2w^3, flat on both creases.
d1 and d2 are the flat-sheet distances to V-T and to V-LB. Each placement is exact on its own crease.

The script prints, per weight and mesh size:
  - the P1-P2 mismatch;
  - the fold-angle ranges along both creases against the requested angles (bound 2 deg);
  - the panel's interior dihedrals (bound 2 deg);
  - its signed distance under the wing (>= 0) and its crossings;
  - its area change and the whole sheet's (both sides; the S4 sec. 1 area check is 0.1 %);
  - its edge strain.
It also prints the P1 fold angle that minimises the mismatch, and the angle between the two placements'
planes.

Run: uv run --project tool/plane python tool/plane/measure_flap_blend.py [--layer-gap 4] [--h-mesh 5 4]

It gave (layer gap 4 mm; at h 4 mm in brackets where it differs):
  - P1-P2 mismatch 5.109 mm.
  - ratio: flap-wing crease deviation 2.409 deg (2.412) and corner-wing crease deviation 2.412 deg, both over
    the 2 deg bound; interior 0.697 deg (0.517); sheet area -0.554 % (-0.555 %), over the 0.1 % bound;
    edge strain down to -5.17 % (-5.19 %).
  - smoothstep: flap-wing crease 2.080 deg (1.697); corner-wing crease still 2.412 deg, because the
    triangle at V touches both creases and the weight cannot move it; interior 1.564 deg (1.786); sheet
    area -0.534 %.
  - No crossing, and the panel stays under the wing.
  - The best P1 fold, -78.458 deg, still leaves 4.473 mm; the two placements' planes stay 2.412 deg apart.
So option (F) fails the 2 deg and 0.1 % bounds, and the generator uses the fallback bend crease
(crease_pattern.py).
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import minimize_scalar

sys.path.insert(0, str(Path(__file__).resolve().parent))
import crease_pattern as cp  # noqa: E402
import panel_mesh as pm  # noqa: E402


def right_half(layer_gap):
    """The 8-panel dart's right half, rigid except the flap wing part, and its two placements P1, P2."""
    L, b, d = cp.SHEET_L, cp.SHEET_W / 2, cp.KEEL_DEPTH
    alpha, _, rho_wing, rho_corner, _ = cp.fold_angles(layer_gap)
    k = cp.key_points()
    c, s = np.cos(np.radians(alpha / 2)), np.sin(np.radians(alpha / 2))
    keel = cp.Panel("keel", np.array([[0.0, 0.0], k["N"], k["V"], [0.0, d]]))
    keel.R, keel.t = np.array([[1.0, 0.0, 0.0], [0.0, -s, -c], [0.0, c, -s]]), np.zeros(3)
    wing = cp.Panel("wing", np.array([[0.0, d], k["V"], k["LB"], [0.0, b]]))
    flap_keel = cp.Panel("flap_keel", np.array([k["N"], k["C"], k["T"], k["V"]]))
    tri = np.array([k["V"], k["T"], k["LB"]])
    p1, p2 = cp.Panel("p1", tri), cp.Panel("p2", tri)
    cp.fold_child(keel, wing, cp.directed_edge(keel.poly, k["V"], k["W0"]), rho_wing)
    cp.fold_child(keel, flap_keel, cp.directed_edge(keel.poly, k["N"], k["V"]), rho_corner)
    cp.fold_child(flap_keel, p1, cp.directed_edge(flap_keel.poly, k["V"], k["T"]), -rho_wing)
    cp.fold_child(wing, p2, cp.directed_edge(wing.poly, k["V"], k["LB"]), rho_corner)
    return keel, wing, flap_keel, p1, p2, rho_wing, rho_corner, k


def segment_distance(P, a, b):
    return pm.point_segment_distance(np.c_[P, np.zeros(len(P))], np.r_[a, 0.0][None], np.r_[b, 0.0][None])


def measure(layer_gap, h, weight):
    keel, wing, flap_keel, p1, p2, rho_wing, rho_corner, k = right_half(layer_gap)
    names = ["keel", "wing", "flap_keel", "flap_wing"]
    meshes = [(n, *pm.mesh_polygon(p.poly, h)) for n, p in zip(names, (keel, wing, flap_keel, p1))]
    uv, F, members = pm.merge(meshes)
    tri_panel = np.repeat(np.arange(4), [len(m[2]) for m in meshes])
    X = np.zeros((len(uv), 3))
    for idx, P in zip(members[:3], (keel, wing, flap_keel)):
        X[idx] = P.to_3d(uv[idx])
    idx = members[3]
    q = uv[idx]
    d1, d2 = segment_distance(q, k["V"], k["T"]), segment_distance(q, k["V"], k["LB"])
    w = np.where(d1 + d2 > 0, d1 / np.maximum(d1 + d2, 1e-300), 0.0)
    if weight == "smoothstep":
        w = w * w * (3 - 2 * w)
    X1, X2 = p1.to_3d(q), p2.to_3d(q)
    X[idx] = (1 - w)[:, None] * X1 + w[:, None] * X2
    dirs = pm.directed_edge_triangles(F)

    def crease(a, b, parent, child):
        on = segment_distance(uv, a, b) < 1e-12
        vals = [pm.signed_fold_deg(X, F, i, dirs[(t, s)], s, t) for (s, t), i in dirs.items()
                if on[s] and on[t] and tri_panel[i] == parent and (t, s) in dirs and tri_panel[dirs[(t, s)]] == child]
        return np.array(vals)

    fw = crease(k["V"], k["T"], 2, 3)  # flap keel part | flap wing part
    cw = crease(k["V"], k["LB"], 1, 3)  # wing | flap wing part
    inner = [abs(pm.signed_fold_deg(X, F, i, dirs[(t, s)], s, t)) for (s, t), i in dirs.items()
             if s < t and tri_panel[i] == 3 and (t, s) in dirs and tri_panel[dirs[(t, s)]] == 3]
    below = (X[idx] - wing.t) @ wing.front_normal
    off = (d1 > 1e-12) & (d2 > 1e-12)
    tf = F[tri_panel == 3]
    flat = np.c_[uv, np.zeros(len(uv))]
    a3, a0 = pm.triangle_areas(X, tf).sum(), pm.triangle_areas(flat, tf).sum()
    E = pm.edges_of(tf)
    strain = np.linalg.norm(X[E[:, 0]] - X[E[:, 1]], axis=1) / np.linalg.norm(flat[E[:, 0]] - flat[E[:, 1]], axis=1) - 1
    crossings = len(pm.self_intersections(X, F, tri_panel))
    print(f"  {weight:10s} h {h * 1e3:g} mm: mismatch P1-P2 {np.linalg.norm(X1 - X2, axis=1).max() * 1e3:.3f} mm; "
          f"flap-wing crease {fw.min():+.3f}..{fw.max():+.3f} (requested {-rho_wing:+.3f}, dev {np.abs(fw + rho_wing).max():.3f}); "
          f"corner-wing crease {cw.min():+.3f}..{cw.max():+.3f} (requested {rho_corner:+.3f}, dev {np.abs(cw - rho_corner).max():.3f}); "
          f"interior max {max(inner):.3f} deg; under the wing min {below[off].min() * 1e3:.3f} mm "
          f"(never above: {bool((below >= -1e-12).all())}); crossings {crossings}; panel area {a3 / a0 - 1:+.3%}, "
          f"sheet (both sides) {2 * (a3 - a0) / (cp.SHEET_L * cp.SHEET_W):+.3%}; edge strain {strain.min():+.2%}..{strain.max():+.2%}")


def best_p1(layer_gap):
    keel, wing, flap_keel, p1, p2, rho_wing, rho_corner, k = right_half(layer_gap)
    tri = p1.poly

    def mismatch(rho):
        p = cp.Panel("p", tri)
        cp.fold_child(flap_keel, p, cp.directed_edge(flap_keel.poly, k["V"], k["T"]), rho)
        return float(np.linalg.norm(p.to_3d(tri) - p2.to_3d(tri), axis=1).max())

    opt = minimize_scalar(mismatch, bounds=(-120.0, -40.0), method="bounded", options={"xatol": 1e-10})
    p = cp.Panel("p", tri)
    cp.fold_child(flap_keel, p, cp.directed_edge(flap_keel.poly, k["V"], k["T"]), opt.x)
    planes = np.degrees(np.arccos(np.clip(p.front_normal @ p2.front_normal, -1.0, 1.0)))
    print(f"  P1 at -rho_wing {-rho_wing:.3f}: mismatch {mismatch(-rho_wing) * 1e3:.3f} mm; best P1 fold {opt.x:.3f} deg: "
          f"mismatch {opt.fun * 1e3:.3f} mm, the two placements' planes {planes:.3f} deg apart")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--layer-gap", type=float, default=4.0, help="mm")
    ap.add_argument("--h-mesh", type=float, nargs="+", default=[5.0, 4.0], help="mm")
    args = ap.parse_args(argv)
    g = args.layer_gap * 1e-3
    print(f"option (F), layer gap {args.layer_gap:g} mm:")
    best_p1(g)
    for weight in ("ratio", "smoothstep"):
        for h in args.h_mesh:
            measure(g, h * 1e-3, weight)
    return 0


if __name__ == "__main__":
    sys.exit(main())
