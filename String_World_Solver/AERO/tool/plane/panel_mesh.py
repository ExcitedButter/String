"""Per-panel meshing of the flat crease pattern, the crease-sharing merge, and the mesh checks (S4 §1).

Every panel is meshed in the flat sheet. Each edge is split into equal segments of length <= h,
parametrized from its lexicographically smaller endpoint and ending on the polygon's own vertices, so
the two panels of a crease produce bitwise identical crease points. The interior points come from one
triangular lattice of spacing h over the whole sheet, rows along u, kept where they lie at least
CLEARANCE x h inside the panel.
The triangles are scipy's Delaunay of those points (the boundary points bulged inward by a few tens of
nanometres so that the points of one edge are never collinear only up to rounding, see
boundary_points), with a few passes of Laplacian smoothing of the interior points (the boundary points
never move). Triangles whose centroid is outside the panel are removed and all are oriented
counter-clockwise in the flat sheet, which is the sheet's front face.
"""
from collections import defaultdict

import numpy as np
from scipy.spatial import Delaunay, cKDTree

CLEARANCE = 0.45  # lattice points this close to a panel's boundary (in units of h) are dropped
SMOOTHING_PASSES = 6
BULGE = 1e-6  # the inward bulge of the boundary points for the Delaunay, relative to the edge length


def edge_points(a, b, h):
    """Points along a segment at spacing <= h, the same floats whichever panel asks; the two ends are the
    polygon's own vertices, bit for bit."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    if (b[0], b[1]) < (a[0], a[1]):
        a, b = b, a
    n = max(1, int(np.ceil(np.linalg.norm(b - a) / h - 1e-9)))
    pts = a + (b - a) * (np.arange(n + 1)[:, None] / n)
    pts[-1] = b  # a + (b - a) * 1.0 can be an ulp off b
    return pts


def lattice(h, lo, hi):
    dy = h * np.sqrt(3.0) / 2
    j = np.arange(np.floor(lo[1] / dy) - 1, np.ceil(hi[1] / dy) + 2)
    i = np.arange(np.floor(lo[0] / h) - 1, np.ceil(hi[0] / h) + 2)
    I, J = np.meshgrid(i, j)
    return np.c_[((I + 0.5 * (J % 2)) * h).ravel(), (J * dy).ravel()]


def distance_to_boundary(pts, poly):
    d = np.full(len(pts), np.inf)
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        e = b - a
        t = np.clip(((pts - a) @ e) / (e @ e), 0.0, 1.0)
        d = np.minimum(d, np.linalg.norm(pts - (a + t[:, None] * e), axis=1))
    return d


def inside_convex(pts, poly):
    ok = np.ones(len(pts), dtype=bool)
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        e = b - a
        ok &= e[0] * (pts[:, 1] - a[1]) - e[1] * (pts[:, 0] - a[0]) > 0
    return ok


def _orient_ccw(pts, tris):
    a, b, c = pts[tris[:, 0]], pts[tris[:, 1]], pts[tris[:, 2]]
    cw = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0]) < 0
    tris = tris.copy()
    tris[cw] = tris[cw][:, [0, 2, 1]]
    return tris


def boundary_points(poly, h):
    """The panel's boundary points, counter-clockwise, each with the set of polygon edges it lies on,
    and the same points pushed inward by a tiny parabolic bulge for the Delaunay.

    Points on one edge are collinear only up to rounding, and Delaunay builds slivers between such
    points. Bulged inward by BULGE x t(1-t) x |edge| (at most about 75 nm), they form a strictly concave
    chain. Delaunay then covers the thin lens outside the chain with triangles whose three vertices lie
    on one edge, which are dropped, and the rest is used with the exact points.
    """
    pts, bulged, on = [], [], []
    n = len(poly)
    for k in range(n):
        a, b = poly[k], poly[(k + 1) % n]
        seg = edge_points(a, b, h)
        if (a[0], a[1]) > (b[0], b[1]):
            seg = seg[::-1]
        e = b - a
        inward = np.array([-e[1], e[0]]) / np.linalg.norm(e)
        m = len(seg) - 1
        for i in range(m):  # the edge's last point is the next edge's first
            t = i / m
            pts.append(seg[i])
            bulged.append(seg[i] + inward * BULGE * t * (1 - t) * np.linalg.norm(e))
            on.append({k, (k - 1) % n} if i == 0 else {k})
    return np.array(pts), np.array(bulged), on


def mesh_polygon(poly, h):
    """Triangulate a convex counter-clockwise polygon: (points (n, 2), triangles (m, 3))."""
    bnd, bnd_bulged, on = boundary_points(poly, h)
    lo, hi = poly.min(axis=0), poly.max(axis=0)
    lat = lattice(h, lo, hi)
    lat = lat[inside_convex(lat, poly)]
    lat = lat[distance_to_boundary(lat, poly) >= CLEARANCE * h]
    nb = len(bnd)
    for _ in range(SMOOTHING_PASSES if len(lat) else 0):
        tris = Delaunay(np.vstack([bnd_bulged, lat])).simplices
        nbr = defaultdict(set)
        for t in tris:
            for k in range(3):
                nbr[t[k]].update((t[(k + 1) % 3], t[(k + 2) % 3]))
        pts = np.vstack([bnd, lat])
        lat = np.array([pts[list(nbr[i])].mean(axis=0) for i in range(nb, nb + len(lat))])
    pts = np.vstack([bnd, lat])
    tris = Delaunay(np.vstack([bnd_bulged, lat])).simplices
    lens = np.array([all(v < nb for v in t) and bool(on[t[0]] & on[t[1]] & on[t[2]]) for t in tris], dtype=bool)
    tris = tris[~lens]
    cen = pts[tris].mean(axis=1)
    tris = tris[inside_convex(cen, poly)]
    return pts, _orient_ccw(pts, tris)


def merge(panel_meshes):
    """Merge panel meshes by their flat coordinates; crease points become shared vertices.

    panel_meshes: list of (name, points (n, 2), triangles (m, 3)). Returns the flat coordinates of
    the merged vertices, the triangles (panel by panel, in order) and the vertex indices per panel.
    """
    key_to_index, uv = {}, []
    tris, members = [], []
    for name, pts, t in panel_meshes:
        idx = np.empty(len(pts), dtype=np.int64)
        for i, p in enumerate(pts):
            k = (round(p[0] * 1e10), round(p[1] * 1e10))
            if k not in key_to_index:
                key_to_index[k] = len(uv)
                uv.append(p)
            idx[i] = key_to_index[k]
        tris.append(idx[t])
        members.append(np.unique(idx))
    return np.array(uv), np.vstack(tris), members


# --- mesh geometry ------------------------------------------------------------------------------------

def edges_of(tris):
    e = np.sort(np.vstack([tris[:, [0, 1]], tris[:, [1, 2]], tris[:, [2, 0]]]), axis=1)
    return np.unique(e, axis=0)


def triangle_angles_deg(X, tris):
    out = []
    for k in range(3):
        u = X[tris[:, (k + 1) % 3]] - X[tris[:, k]]
        v = X[tris[:, (k + 2) % 3]] - X[tris[:, k]]
        cs = (u * v).sum(1) / np.linalg.norm(u, axis=1) / np.linalg.norm(v, axis=1)
        out.append(np.degrees(np.arccos(np.clip(cs, -1.0, 1.0))))
    return np.stack(out, axis=1)


def triangle_areas(X, tris):
    return 0.5 * np.linalg.norm(np.cross(X[tris[:, 1]] - X[tris[:, 0]], X[tris[:, 2]] - X[tris[:, 0]]), axis=1)


def directed_edge_triangles(tris):
    """Map a directed edge (a, b) to the triangle traversing it in its counter-clockwise order."""
    out = {}
    for i, t in enumerate(tris):
        for k in range(3):
            out[(int(t[k]), int(t[(k + 1) % 3]))] = i
    return out


def signed_fold_deg(X, tris, i, j, a, b):
    """The fold angle across edge a -> b between triangle i (traversing a -> b) and triangle j.

    Valley of the front face positive, so it is comparable with crease_pattern's fold angles.
    """
    f1 = np.cross(X[tris[i, 1]] - X[tris[i, 0]], X[tris[i, 2]] - X[tris[i, 0]])
    f2 = np.cross(X[tris[j, 1]] - X[tris[j, 0]], X[tris[j, 2]] - X[tris[j, 0]])
    f1 /= np.linalg.norm(f1)
    f2 /= np.linalg.norm(f2)
    e = (X[b] - X[a]) / np.linalg.norm(X[b] - X[a])
    return float(np.degrees(np.arctan2(np.cross(f2, f1) @ e, f1 @ f2)))


def hinges(tris):
    """Interior edges as contact_solver's bending builds them (src/fem/bending.cu): rows (a, b, c, d)
    with b < c the edge and a, d the opposite vertices of its first and second triangle."""
    faces = defaultdict(list)
    for t in tris:
        for k in range(3):
            u, w, o = int(t[k]), int(t[(k + 1) % 3]), int(t[(k + 2) % 3])
            faces[(min(u, w), max(u, w))].append(o)
    return np.array([(f[0], e[0], e[1], f[1]) for e, f in sorted(faces.items()) if len(f) == 2], dtype=np.int64)


def hinge_angles(X, H):
    """bending.cu's signed dihedral angle of every hinge (0 when flat)."""
    a, b, c, d = (X[H[:, k]] for k in range(4))
    n1 = np.cross(b - a, c - a)
    n2 = np.cross(c - d, b - d)
    cs = np.clip((n1 * n2).sum(1) / np.sqrt((n1 * n1).sum(1) * (n2 * n2).sum(1)), -1.0, 1.0)
    th = np.arccos(cs)
    th[(np.cross(n2, n1) * (b - c)).sum(1) < 0] *= -1
    return th


def hinge_lengths_heights(X, H):
    """Rest edge length |e| and bending.cu's hbar = (A1 + A2) / (3 |e|) of every hinge."""
    a, b, c, d = (X[H[:, k]] for k in range(4))
    length = np.linalg.norm(c - b, axis=1)
    a1 = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    a2 = 0.5 * np.linalg.norm(np.cross(c - d, b - d), axis=1)
    return length, (a1 + a2) / (3 * length)


def mesh_checks(X, tris, sheet_area):
    """The checks of S4 §1 on the merged mesh: components, duplicates, angles, Euler characteristic, area."""
    n = len(X)
    parent = np.arange(n)

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    E = edges_of(tris)
    for a, b in E:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb
    components = len({find(i) for i in range(n)})
    dup_pairs = cKDTree(X).query_pairs(1e-7)
    directed = directed_edge_triangles(tris)
    consistent = len(directed) == 3 * len(tris)
    counts = defaultdict(int)
    for a, b in E:
        counts[(a, b)] = int((a, b) in directed) + int((b, a) in directed)
    manifold = all(c in (1, 2) for c in counts.values())
    area = float(triangle_areas(X, tris).sum())
    return {
        "components": components,
        "duplicate_vertices": len(dup_pairs),
        "min_angle_deg": float(triangle_angles_deg(X, tris).min()),
        "euler_characteristic": int(n - len(E) + len(tris)),
        "area_m2": area,
        "area_rel_error": area / sheet_area - 1.0,
        "consistent_orientation": bool(consistent),
        "manifold": bool(manifold),
    }


def point_segment_distance(P, A, B):
    """Exact distances from points to segments, row by row."""
    e = B - A
    t = np.clip(((P - A) * e).sum(1) / (e * e).sum(1), 0.0, 1.0)
    return np.linalg.norm(P - (A + t[:, None] * e), axis=1)


def point_triangle_distance(P, A, B, C):
    """Exact distances from points to triangles, row by row: the plane distance when the point projects
    inside the triangle, else the distance to the nearest edge."""
    n = np.cross(B - A, C - A)
    nn = (n * n).sum(1)
    w = ((P - A) * n).sum(1)
    Pp = P - (w / nn)[:, None] * n
    inside = np.ones(len(P), dtype=bool)
    for U, W in ((A, B), (B, C), (C, A)):
        inside &= (np.cross(W - U, Pp - U) * n).sum(1) >= 0
    d_edge = np.minimum(np.minimum(point_segment_distance(P, A, B), point_segment_distance(P, B, C)),
                        point_segment_distance(P, C, A))
    return np.where(inside, np.abs(w) / np.sqrt(nn), d_edge)


def segment_segment_distance(P1, Q1, P2, Q2):
    """Exact distances between segments, row by row (Ericson, Real-Time Collision Detection, 5.1.9)."""
    d1, d2, r = Q1 - P1, Q2 - P2, P1 - P2
    a, e = (d1 * d1).sum(1), (d2 * d2).sum(1)
    b, c, f = (d1 * d2).sum(1), (d1 * r).sum(1), (d2 * r).sum(1)
    denom = a * e - b * b
    general = denom > 1e-12 * a * e  # not parallel
    s = np.where(general, np.clip((b * f - c * e) / np.where(general, denom, 1.0), 0.0, 1.0), 0.0)
    t = (b * s + f) / e
    s = np.where(t < 0, np.clip(-c / a, 0.0, 1.0), np.where(t > 1, np.clip((b - c) / a, 0.0, 1.0), s))
    t = np.clip(t, 0.0, 1.0)
    return np.linalg.norm(P1 + d1 * s[:, None] - (P2 + d2 * t[:, None]), axis=1)


def near_pairs(X, tris, radius):
    """Every non-incident vertex-triangle and edge-edge pair (sharing no vertex) closer than `radius`,
    with its exact distance: the primitive pairs a contact solver tests. Candidates come from cKDTree
    queries on bounding spheres, so no pair closer than `radius` is missed.

    Returns ((vertices, triangles, distances), (edges_a (k, 2), edges_b (k, 2), distances)).
    """
    cen = X[tris].mean(axis=1)
    rad = np.linalg.norm(X[tris] - cen[:, None, :], axis=2).max(axis=1)
    lists = cKDTree(X).query_ball_point(cen, rad + radius)
    t_idx = np.repeat(np.arange(len(tris)), [len(l) for l in lists])
    v_idx = np.fromiter((v for l in lists for v in l), dtype=np.int64, count=len(t_idx))
    keep = ~(tris[t_idx] == v_idx[:, None]).any(axis=1)
    t_idx, v_idx = t_idx[keep], v_idx[keep]
    d_vt = point_triangle_distance(X[v_idx], X[tris[t_idx, 0]], X[tris[t_idx, 1]], X[tris[t_idx, 2]])
    vt = d_vt < radius
    E = edges_of(tris)
    mid = 0.5 * (X[E[:, 0]] + X[E[:, 1]])
    half = 0.5 * np.linalg.norm(X[E[:, 1]] - X[E[:, 0]], axis=1)
    pairs = cKDTree(mid).query_pairs(2 * half.max() + radius, output_type="ndarray")
    i, j = pairs[:, 0], pairs[:, 1]
    keep = (np.linalg.norm(mid[i] - mid[j], axis=1) <= half[i] + half[j] + radius) & \
        ~(E[i][:, :, None] == E[j][:, None, :]).any(axis=(1, 2))
    i, j = i[keep], j[keep]
    d_ee = segment_segment_distance(X[E[i, 0]], X[E[i, 1]], X[E[j, 0]], X[E[j, 1]])
    ee = d_ee < radius
    return (v_idx[vt], t_idx[vt], d_vt[vt]), (E[i[ee]], E[j[ee]], d_ee[ee])


REST_THRESHOLDS = {"below_0p25mm": 0.25e-3, "below_0p5mm": 0.5e-3, "below_1mm": 1e-3}


def rest_clearance(X, tris, tri_panel, names, radius=1e-3):
    """The rest mesh's clearance as contact_solver sees it: the minimum distance over non-incident
    vertex-triangle and edge-edge pairs, the number of such pairs below 0.25, 0.5 and 1 mm (0.25 mm is
    the teaser's d_hat 2e-4 plus xi = t/2), and the panels where the minimum is."""
    (v, t, dvt), (ea, eb, dee) = near_pairs(X, tris, radius)
    vpanels = defaultdict(set)
    epanels = defaultdict(set)
    for k, tri in enumerate(tris):
        for m in range(3):
            vpanels[int(tri[m])].add(names[tri_panel[k]])
            epanels[tuple(sorted((int(tri[m]), int(tri[(m + 1) % 3]))))].add(names[tri_panel[k]])
    out = {"search_radius_m": radius,
           "min_vertex_triangle": float(dvt.min()) if len(dvt) else None,
           "min_edge_edge": float(dee.min()) if len(dee) else None}
    for key, thr in REST_THRESHOLDS.items():
        out[key] = {"vertex_triangle": int((dvt < thr).sum()), "edge_edge": int((dee < thr).sum())}
    best_vt = float(dvt.min()) if len(dvt) else np.inf
    best_ee = float(dee.min()) if len(dee) else np.inf
    if best_vt <= best_ee and len(dvt):
        k = int(np.argmin(dvt))
        out["min_location"] = {"kind": "vertex_triangle", "distance_m": best_vt,
                               "vertex_panels": sorted(vpanels[int(v[k])]), "triangle_panel": names[tri_panel[t[k]]],
                               "vertex_m": X[v[k]].tolist()}
    elif len(dee):
        k = int(np.argmin(dee))
        out["min_location"] = {"kind": "edge_edge", "distance_m": best_ee,
                               "edge_a_panels": sorted(epanels[tuple(int(x) for x in ea[k])]),
                               "edge_b_panels": sorted(epanels[tuple(int(x) for x in eb[k])]),
                               "edge_a_midpoint_m": (0.5 * (X[ea[k, 0]] + X[ea[k, 1]])).tolist()}
    else:
        out["min_location"] = None
    return out


def _segment_hits_triangle(P, Q, A, B, C, eps=1e-12):
    """Vectorized: does segment PQ cross triangle ABC transversally at an interior point?"""
    n = np.cross(B - A, C - A)
    dp = ((P - A) * n).sum(1)
    dq = ((Q - A) * n).sum(1)
    cross = (dp * dq) < 0
    t = np.where(cross, dp / np.where(cross, dp - dq, 1.0), 0.0)
    X = P + (Q - P) * t[:, None]
    def side(U, W):
        return (np.cross(W - U, X - U) * n).sum(1)
    s1, s2, s3 = side(A, B), side(B, C), side(C, A)
    scale = (n * n).sum(1) * eps
    inside = ((s1 > scale) & (s2 > scale) & (s3 > scale)) | ((s1 < -scale) & (s2 < -scale) & (s3 < -scale))
    return cross & inside


def self_intersections(X, tris, tri_panel):
    """Pairs of triangles of different panels, sharing no vertex, that intersect (an edge of one
    passes through the other). Candidates are taken by bounding-sphere proximity."""
    cen = X[tris].mean(axis=1)
    rad = np.linalg.norm(X[tris] - cen[:, None, :], axis=2).max(axis=1)
    tree = cKDTree(cen)
    pairs = np.array(sorted(tree.query_pairs(2 * rad.max())), dtype=np.int64).reshape(-1, 2)
    if len(pairs) == 0:
        return []
    i, j = pairs[:, 0], pairs[:, 1]
    keep = (tri_panel[i] != tri_panel[j]) & (np.linalg.norm(cen[i] - cen[j], axis=1) <= rad[i] + rad[j])
    shared = (tris[i][:, :, None] == tris[j][:, None, :]).any(axis=(1, 2))
    i, j = i[keep & ~shared], j[keep & ~shared]
    hit = np.zeros(len(i), dtype=bool)
    for s, o in ((i, j), (j, i)):
        A, B, C = X[tris[o, 0]], X[tris[o, 1]], X[tris[o, 2]]
        for k in range(3):
            P, Q = X[tris[s, k]], X[tris[s, (k + 1) % 3]]
            hit |= _segment_hits_triangle(P, Q, A, B, C)
    return list(zip(i[hit].tolist(), j[hit].tolist()))
