"""The dart's crease pattern and its folded embedding (S4 §1, amended 2026-10-05).

Flat sheet coordinates (u, v) in metres: u along the long axis from the tail (0) to the nose (L),
v across, v in [-b, b]. The sheet's front face is the +z side of the flat sheet; it is the side the
OBJ's triangle winding faces. The three folds of the dart:

  (1) the centre line v = 0 (the keel's bottom edge): a mountain fold of the front face, so the
      front face is the keel's outer face;
  (2) the nose corners folded to the centre line over the 45-degree creases from the nose tip
      (L, 0) -> (L - b, +-b): valley folds, so the flaps lie on the front face, outside the keel;
  (3) the wings folded along v = +-d (d = the keel depth): valley folds, after which the front
      face is the wings' lower face; the flap's own wing crease runs from V = (L - d, d) to T = (L - d, b).

The wing fold crosses the corner fold at V, a flat-foldable degree-4 vertex with one rigid-folding
degree of freedom. Opening the flap by the layer gap leaves it about 1.1 x the gap angle of excess
material at V (the flap is the inner layer of the wing fold). A rigid flap then closes only by passing
through the wing. Blending two rigid placements of the flap's wing part also fails S4 §1: its crease
angles move 2.4 deg and the sheet's area shrinks 0.55 % (measured by measure_flap_blend.py). So the
generator uses the fallback of S4 §1 (Task 1 round 2): a bend crease per flap wing part, from V to the
midpoint Q of its top edge.
V then has five creases and two degrees of freedom. The flap's wing fold and the bend are solved so
that the flap closes against the wing, every panel rigid and every crease exact.

Per side ('right' is v > 0, which becomes y < 0 in the plane's frame), with N = (L, 0), C = (L, b),
T = (L - d, b), LB = (L - b, b), Q = (T + LB)/2:
  keel         (0,0) N V (0,d)
  wing         (0,d) V LB (0,b)
  flap_keel    N C T V
  flap_wing_a  V T Q
  flap_wing_b  V Q LB

Fold angles are signed, in degrees: 0 is flat, +-180 is folded flat, positive is a valley of the
front face. A child panel's flat points map into its parent's flat frame by the rotation of -rho
about the crease, the crease directed as the parent's counter-clockwise boundary traverses it.

The plane's frame: x along the keel from the tail (x = 0) to the nose (x = L), y = 0 the symmetry
plane, z up, the keel's bottom edge on the x axis, the wings above.
"""
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import least_squares

SHEET_L = 0.297  # the A4 sheet's long side, along u (m)
SHEET_W = 0.210  # its short side, across v (m)
KEEL_DEPTH = 0.020
WING_DIHEDRAL_DEG = 165.0


class Refusal(Exception):
    """The generator refuses its input; the message says why (S4 §1)."""


@dataclass
class Panel:
    name: str
    poly: np.ndarray  # (n, 2) flat vertices, counter-clockwise
    R: np.ndarray = field(default=None)  # flat (u, v, w) -> plane frame: x = R p + t
    t: np.ndarray = field(default=None)

    def to_3d(self, uv):
        uv = np.atleast_2d(uv)
        return np.c_[uv, np.zeros(len(uv))] @ self.R.T + self.t

    @property
    def front_normal(self):
        return self.R[:, 2]


@dataclass
class Fold:
    name: str
    parent: str
    child: str
    rho_deg: float  # signed fold angle, valley of the front face positive
    source: str  # how the angle was chosen
    in_tree: bool  # False: the crease closing the cycle around V; its angle is measured from the embedding
    seg: np.ndarray  # (2, 2) flat endpoints, directed as the parent's boundary traverses it


@dataclass
class Dart:
    panels: list
    folds: list
    layer_gap: float
    keel_depth: float
    wing_dihedral_deg: float
    keel_opening_deg: float  # the interior angle between the keel's two layers
    flap_reach: float  # the flap corner's distance from the corner crease (sets the corner fold)
    closure_residual: float

    def panel(self, name):
        return next(p for p in self.panels if p.name == name)

    def fold(self, name):
        return next(f for f in self.folds if f.name == name)


def polygon_area(poly):
    x, y = poly[:, 0], poly[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def points_in_convex_polygon(pts, poly, tol=0.0):
    """True where a point lies strictly inside a counter-clockwise convex polygon (by more than tol)."""
    pts = np.atleast_2d(pts)
    inside = np.ones(len(pts), dtype=bool)
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        e = b - a
        cross = e[0] * (pts[:, 1] - a[1]) - e[1] * (pts[:, 0] - a[0])
        inside &= cross > tol * np.linalg.norm(e)
    return inside


def rotation(axis, angle):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])
    return np.eye(3) + np.sin(angle) * K + (1.0 - np.cos(angle)) * (K @ K)


def mirror(poly):
    """The panel across the centre line, kept counter-clockwise."""
    return (poly * np.array([1.0, -1.0]))[::-1].copy()


def directed_edge(poly, p, q):
    """The edge {p, q} of the polygon, directed as its counter-clockwise boundary traverses it."""
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        if (np.allclose(a, p, atol=1e-12) and np.allclose(b, q, atol=1e-12)) or \
                (np.allclose(a, q, atol=1e-12) and np.allclose(b, p, atol=1e-12)):
            return np.array([a, b])
    raise ValueError("the crease is not an edge of the parent panel")


def fold_child(parent, child, seg, rho_deg):
    """Place `child` hinged to `parent` along the flat crease `seg` (directed by the parent)."""
    H = np.r_[seg[0], 0.0]
    e = np.r_[seg[1] - seg[0], 0.0]
    Q = rotation(e, -np.radians(rho_deg))
    child.R = parent.R @ Q
    child.t = parent.R @ (H - Q @ H) + parent.t


def measured_fold_deg(parent, child, seg):
    """The signed fold angle between two placed panels along their shared crease `seg`."""
    f_p, f_c = parent.front_normal, child.front_normal
    e = parent.R @ np.r_[seg[1] - seg[0], 0.0]
    e /= np.linalg.norm(e)
    return float(np.degrees(np.arctan2(np.cross(f_c, f_p) @ e, f_p @ f_c)))


def key_points(L=SHEET_L, b=SHEET_W / 2, d=KEEL_DEPTH):
    """The right side's named flat points (W0 is the wing crease's tail end)."""
    V, T, LB = np.array([L - d, d]), np.array([L - d, b]), np.array([L - b, b])
    return {"N": np.array([L, 0.0]), "C": np.array([L, b]), "V": V, "T": T, "LB": LB, "Q": 0.5 * (T + LB),
            "W0": np.array([0.0, d])}


def right_panels(L, b, d):
    k = key_points(L, b, d)
    N, C, V, T, LB, Q = k["N"], k["C"], k["V"], k["T"], k["LB"], k["Q"]
    return {
        "keel_right": np.array([[0.0, 0.0], N, V, [0.0, d]]),
        "wing_right": np.array([[0.0, d], V, LB, [0.0, b]]),
        "flap_keel_right": np.array([N, C, T, V]),
        "flap_wing_a_right": np.array([V, T, Q]),
        "flap_wing_b_right": np.array([V, Q, LB]),
    }


# per side: (fold name, parent role, child role, the crease's two key points, how the angle is chosen)
SIDE_FOLDS = [
    ("wing", "keel", "wing", ("V", "W0"), "90 - keel_opening/2 - (180 - wing dihedral)/2, valley"),
    ("corner", "keel", "flap_keel", ("N", "V"), "180 - 2 asin(layer_gap / (2 flap reach)), valley"),
    ("flap_wing", "flap_keel", "flap_wing_a", ("V", "T"), "solved with the bend so that the flap closes against the wing"),
    ("flap_bend", "flap_wing_a", "flap_wing_b", ("V", "Q"), "solved: the bend crease that takes the flap's excess at V (the S4 sec. 1 fallback)"),
    ("corner_wing", "wing", "flap_wing_b", ("V", "LB"), "closes the cycle around V: measured from the embedding"),
]


def fold_angles(layer_gap, keel_depth=KEEL_DEPTH, wing_dihedral_deg=WING_DIHEDRAL_DEG):
    """(keel opening, keel fold, wing fold, corner fold) in degrees and the flap's reach (m) for a layer gap (m)."""
    b, d, g = SHEET_W / 2, keel_depth, layer_gap
    if not 0.0 <= g < 2 * d:
        raise Refusal(f"layer_gap {g * 1e3:g} mm: the keel fold needs 0 <= layer_gap < 2 x keel depth "
                      f"({2 * d * 1e3:g} mm)")
    # (1) the keel: its two layers' top edges a chord layer_gap apart (the brief's formula)
    alpha = 2 * np.degrees(np.arcsin(g / (2 * d)))
    # (3) the wings: the keel's layers lean alpha/2 off the vertical, each wing rises (180 - dihedral)/2
    rho_wing = 90.0 - alpha / 2 - (180.0 - wing_dihedral_deg) / 2
    # (2) the corner fold: the flap's farthest point, the sheet's corner (L, b) at b/sqrt2 from the
    # crease, a chord layer_gap off the keel (the keel's rule applied to the flap's reach)
    reach = b / np.sqrt(2.0)
    rho_corner = 180.0 - 2 * np.degrees(np.arcsin(g / (2 * reach)))
    return alpha, -(180.0 - alpha), rho_wing, rho_corner, reach


def build_dart(layer_gap=0.004, keel_depth=KEEL_DEPTH, wing_dihedral_deg=WING_DIHEDRAL_DEG):
    """The dart's panels, folds and rigid placements for a given layer gap (all lengths in metres)."""
    L, b, d = SHEET_L, SHEET_W / 2, keel_depth
    alpha, rho_keel, rho_wing, rho_corner, reach = fold_angles(layer_gap, keel_depth, wing_dihedral_deg)
    c, s = np.cos(np.radians(alpha / 2)), np.sin(np.radians(alpha / 2))
    R_root = np.array([[1.0, 0.0, 0.0], [0.0, -s, -c], [0.0, c, -s]])  # columns: e_u, e_v, front normal
    k = key_points(L, b, d)
    polys = right_panels(L, b, d)
    polys.update({n.replace("_right", "_left"): mirror(p) for n, p in list(polys.items())})
    sides = ("right", "left")
    panels = [Panel(f"{role}_{side}", polys[f"{role}_{side}"]) for side in sides
              for role in ("keel", "wing", "flap_keel", "flap_wing_a", "flap_wing_b")]
    by_name = {p.name: p for p in panels}

    folds = [Fold("keel", "keel_right", "keel_left", rho_keel, "180 - 2 asin(layer_gap / (2 keel_depth)), mountain",
                  True, directed_edge(polys["keel_right"], [0.0, 0.0], [L, 0.0]))]
    for side in sides:
        m = np.array([1.0, 1.0 if side == "right" else -1.0])
        for name, parent, child, (p, q), source in SIDE_FOLDS:
            seg = directed_edge(polys[f"{parent}_{side}"], k[p] * m, k[q] * m)
            folds.append(Fold(f"{name}_{side}", f"{parent}_{side}", f"{child}_{side}", float("nan"), source,
                              name != "corner_wing", seg))
    by_fold = {f.name: f for f in folds}
    for side in sides:
        by_fold[f"wing_{side}"].rho_deg = rho_wing
        by_fold[f"corner_{side}"].rho_deg = rho_corner

    def walk(rho_flap_wing, rho_bend):
        for f in folds:
            if f.name.startswith("flap_wing_"):
                f.rho_deg = rho_flap_wing
            elif f.name.startswith("flap_bend_"):
                f.rho_deg = rho_bend
        root = by_name["keel_right"]
        root.R, root.t = R_root, np.zeros(3)
        placed = {root.name}
        while len(placed) < len(panels):
            for f in folds:
                if f.in_tree and f.parent in placed and f.child not in placed:
                    fold_child(by_name[f.parent], by_name[f.child], f.seg, f.rho_deg)
                    placed.add(f.child)

    lead = np.r_[k["LB"] - k["V"], 0.0]
    lead /= np.linalg.norm(lead)

    def residual(x):  # the corner fold's wing segment, placed through the wing and through the flap
        walk(*np.degrees(x))
        return by_name["wing_right"].R @ lead - by_name["flap_wing_b_right"].R @ lead

    # The bend bifurcates from 0 at zero gap. Its positive branch keeps the flap under the wing; the
    # negative one sends the flap's tip through the wing. Start on the positive branch, scaled from the
    # default gap's solution.
    scale = np.sqrt(layer_gap / 0.004)
    best = None
    for f0 in (1.0, 1.5, 0.5):
        x0 = np.radians([-rho_wing - 17.2 * scale * f0, 35.2 * scale * f0])
        sol = least_squares(residual, x0, xtol=1e-15, ftol=1e-15, gtol=1e-15)
        r = float(np.abs(residual(sol.x)).max())
        if r < 1e-12 and np.degrees(sol.x[1]) > -1e-9 and (best is None or sol.x[1] < best[1]):
            best = sol.x.copy()
    if best is None:
        raise Refusal(f"the flap does not close against the wing at layer_gap {layer_gap * 1e3:g} mm")
    walk(*np.degrees(best))
    closure = 0.0
    for f in folds:
        if not f.in_tree:
            f.rho_deg = measured_fold_deg(by_name[f.parent], by_name[f.child], f.seg)
        # every crease shared: both panels put its endpoints at the same place
        closure = max(closure, float(np.abs(by_name[f.parent].to_3d(f.seg) - by_name[f.child].to_3d(f.seg)).max()))
    if closure > 1e-12:
        raise Refusal(f"the embedding does not close (crease mismatch {closure:.2e} m)")
    return Dart(panels, folds, layer_gap, keel_depth, wing_dihedral_deg, alpha, reach, closure)


# --- the layer gap check (S4 §1): sampled distances between non-adjacent panels ---------------------

def shared_points(A, B, tol=1e-12):
    """Flat points two panels share: vertices of one on the other's boundary."""
    pts = []
    for P, Q in ((A.poly, B.poly), (B.poly, A.poly)):
        for p in P:
            for a, q in zip(Q, np.roll(Q, -1, axis=0)):
                e = q - a
                t = np.clip(np.dot(p - a, e) / np.dot(e, e), 0.0, 1.0)
                if np.linalg.norm(a + t * e - p) <= tol:
                    pts.append(p)
                    break
    return np.array(pts).reshape(-1, 2)


def adjacent(A, B):
    """Panels sharing a crease or a vertex are adjacent (their gap grows from 0 there)."""
    return len(shared_points(A, B)) > 0


def boundary_samples(poly, spacing):
    out = []
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / spacing)))
        out.append(a + (b - a) * (np.arange(n)[:, None] / n))
    return np.vstack(out)


def point_polygon_distance(X, panel):
    """Exact distances from 3D points to a placed (planar, convex) panel."""
    local = (X - panel.t) @ panel.R  # (u, v, w) in the panel's flat frame
    uv, w = local[:, :2], local[:, 2]
    inside = points_in_convex_polygon(uv, panel.poly)
    d_edge = np.full(len(X), np.inf)
    for a, b in zip(panel.poly, np.roll(panel.poly, -1, axis=0)):
        e = b - a
        t = np.clip(((uv - a) @ e) / (e @ e), 0.0, 1.0)
        d_edge = np.minimum(d_edge, np.linalg.norm(uv - (a + t[:, None] * e), axis=1))
    return np.where(inside, np.abs(w), np.hypot(d_edge, w))


def panel_distance(A, B, spacing=0.5e-3):
    """Minimum distance between two placed panels, sampling both boundaries (S4 §1: by sampling).

    For convex panels that do not cross, the closest pair has a point on a boundary; the sampled
    minimum is exact for parallel edges (the keel's) and otherwise within ~spacing x sin(angle).
    """
    dab = point_polygon_distance(A.to_3d(boundary_samples(A.poly, spacing)), B)
    dba = point_polygon_distance(B.to_3d(boundary_samples(B.poly, spacing)), A)
    return float(min(dab.min(), dba.min()))


def gap_report(dart, layer_gap):
    """Every non-adjacent pair's minimum distance; the threshold of S4 §1 and the pairs below it."""
    threshold = max(layer_gap - 0.5e-3, 0.2e-3)
    pairs = []
    P = dart.panels
    for i in range(len(P)):
        for j in range(i + 1, len(P)):
            if not adjacent(P[i], P[j]):
                pairs.append((panel_distance(P[i], P[j]), P[i].name, P[j].name))
    pairs.sort()
    failing = [p for p in pairs if p[0] < threshold]
    return threshold, pairs, failing
