"""Battery-in-compartment task: geometry (m), tet meshes, static colliders. Compartment local frame = world frame shifted by the
compartment origin O (+ a hidden offset/yaw): x = channel axis (spring at small x, fixed + contact at large x), y = across, z = up,
floor top at z = 0. The battery is a 2x scaled AA cell (D 29 mm, L 101 mm; real AA 14.5 x 50.5 mm) for mesh/fingertip resolution.

Parts
  battery   free stiff tet cylinder (E 5e7, density 1000 -> 67 g; a real 2x AA would be 8x 23 g: lighter on purpose, stated).
  plate     the spring contact: free stiff tet plate, its back face tied by 4 linear solver springs (k_tot) to world points behind
            it (physical springs, no preload, no cap); it slides on the floor between the rails, a back wall stops it after 9 mm.
  tabs      two flexible snap tabs (free tet strips, Dirichlet-pinned along their bottom row) on the rails, with inward lips
            (overlap with the battery 0.7-1.0 mm) above the battery's equator, near the + end: the battery must push them apart to pass = click.
  colliders static triangle boxes: floor (with a finger-notch pocket under the battery's + half), two low rails (z < 6 mm; the -y
            rail is cut at the notch so fingers can reach under the battery), the + contact post, the back wall behind the plate.
"""
import numpy as np
mm = 1e-3
R_B, L_B = 14.5 * mm, 101.0 * mm            # battery radius, length
GAP_F = 0.4 * mm                              # battery bottom above the floor when seated (contact d_hat 0.2 mm)
C_Z = R_B + GAP_F                             # seated axis height above the floor
W_IN = R_B + 0.6 * mm                         # inner face of rails / tabs (|y|)
V_ANG = 30.0                                  # v1.2: channel = V-groove, faces 30 deg from horizontal (self-centring; v1.1 had a flat floor + low rails that never touched the battery)
Z_V = None                                    # set below (V apex height)
RAIL_H = 6.9 * mm                             # top of the V faces / side walls
PLATE_T = 4.0 * mm                            # plate thickness (x)
PLATE_Y = 8.0 * mm                            # plate half-width (rests on the V faces)
X_P0 = 0.0                                    # plate front face at rest (springs at rest length)
SEAT_C = 3.0 * mm                             # plate compression when seated
X_W = X_P0 - SEAT_C + L_B                     # + contact post face: seated battery spans [X_P0 - SEAT_C, X_W]
PLATE_TRAVEL = 14.0 * mm                      # back wall this far behind the plate's rest back face
K_TOT = 400.0                                 # N/m nominal (hidden factor k_scale)
TAB_X = (X_W - 32.0 * mm, X_W - 14.0 * mm)    # snap tab extent along x (+ end region: the tilted battery passes above them; v1 had them mid-channel and the tilted battery cut through the lips)
TAB_T = 2.5 * mm                              # tab wall thickness (y)
TAB_Z0, TAB_Z1 = RAIL_H + 0.3 * mm, C_Z + 9.0 * mm     # tab bottom (pinned row) and top
LIP_Z = (C_Z + 3.0 * mm, C_Z + 6.5 * mm)      # lip lower face / top of the lip's flat part; above it a 45 deg-ish ramp to the top
LIP_IN = 1.6 * mm                             # lip protrudes this far inward of W_IN (inner edge at |y| = W_IN - LIP_IN = 13.5 mm)
NOTCH_X = (X_W - 50.0 * mm, X_W - 2.0 * mm)   # finger notch (floor pocket 16 mm deep, -y rail cut)
NOTCH_D = 16.0 * mm
POST_Y, POST_Z = 8.0 * mm, C_Z + 4.0 * mm     # + contact post half-width and top
Z_V = C_Z - R_B / np.cos(np.radians(V_ANG))      # V apex (below the seated battery bottom at C_Z - R_B)
PLATE_Z0 = Z_V + PLATE_Y * np.tan(np.radians(V_ANG)) + 0.4 * mm
E_BAT, E_PLATE, E_LIP0 = 5e7, 5e7, 2e7
DENS_BAT, DENS_PLATE, DENS_LIP = 1000.0, 1000.0, 1000.0
PERM = [(0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0), (2, 0, 1), (2, 1, 0)]


def voxel_mesh(xs, ys, zs, fill):
    """Conforming tet mesh (Kuhn split) of the filled cells of a tensor grid (as buckle/bk_geom.py)."""
    nx, ny, nz = len(xs), len(ys), len(zs); F = np.zeros((nx - 1, ny - 1, nz - 1), bool)
    for i in range(nx - 1):
        for j in range(ny - 1):
            for k in range(nz - 1): F[i, j, k] = bool(fill(0.5 * (xs[i] + xs[i + 1]), 0.5 * (ys[j] + ys[j + 1]), 0.5 * (zs[k] + zs[k + 1])))
    used = np.zeros((nx, ny, nz), bool)
    for d in np.ndindex(2, 2, 2): used[d[0]:nx - 1 + d[0], d[1]:ny - 1 + d[1], d[2]:nz - 1 + d[2]] |= F
    idx = -np.ones((nx, ny, nz), int); idx[used] = np.arange(used.sum())
    I, J, K = np.nonzero(used); V = np.c_[xs[I], ys[J], zs[K]]; T = []
    for i, j, k in zip(*np.nonzero(F)):
        c = np.array([i, j, k])
        for p in PERM:
            a = c.copy(); t = [idx[tuple(a)]]
            for ax in p: a[ax] += 1; t.append(idx[tuple(a)])
            if p in ((0, 2, 1), (1, 0, 2), (2, 1, 0)): t[1], t[2] = t[2], t[1]
            T.append(t)
    return V, np.array(T), idx


def tet_volumes(V, T): return np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]]) / 6


def battery_mesh(n_th=24, n_x=18):
    """Cylinder in its own frame: axis = x from 0 (- end) to L_B, radius R_B. Disk = centre + rings at R/2 and R (n_th/2, n_th points),
    triangulated, extruded along x; prisms split into 3 tets by the global-index rule (conforming). Ends chamfered 1 mm."""
    pts = [(0.0, 0.0)]; rings = []
    for r, n in ((0.5 * R_B, n_th // 2), (R_B, n_th)):
        ids = []
        for k in range(n):
            a = 2 * np.pi * k / n; ids.append(len(pts)); pts.append((r * np.cos(a), r * np.sin(a)))
        rings.append(ids)
    tri = [(0, rings[0][k], rings[0][(k + 1) % len(rings[0])]) for k in range(len(rings[0]))]
    a_in, a_out = rings
    for k in range(len(a_in)):                                    # annulus between rings: each inner segment faces two outer segments
        i0, i1 = a_in[k], a_in[(k + 1) % len(a_in)]; o0, o1, o2 = a_out[2 * k], a_out[2 * k + 1], a_out[(2 * k + 2) % len(a_out)]
        tri += [(i0, o0, o1), (i0, o1, i1), (i1, o1, o2)]
    P = np.array(pts); m = len(P); xs = np.linspace(0, L_B, n_x + 1)
    V = np.vstack([np.c_[np.full(m, x), P] for x in xs])
    rr = np.hypot(V[:, 1], V[:, 2]); end = (V[:, 0] < 1e-9) | (V[:, 0] > L_B - 1e-9); sc = np.where(end & (rr > R_B - 1e-9), (R_B - 1.0 * mm) / R_B, 1.0)
    V[:, 1:] *= sc[:, None]                                        # 1 mm chamfer of the end edges
    T = []
    for l in range(n_x):
        for t in tri:
            a, b, c = sorted(t); A, B, C = a + l * m, b + l * m, c + l * m; A2, B2, C2 = A + m, B + m, C + m
            for tt in ((A, B, C, C2), (A, B, B2, C2), (A, A2, B2, C2)): T.append(list(tt))
    T = np.array(T); vol = tet_volumes(V, T); T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    assert tet_volumes(V, T).min() > 0
    return V, T


def plate_mesh():
    xs = np.linspace(X_P0 - PLATE_T, X_P0, 3); ys = np.linspace(-PLATE_Y, PLATE_Y, 5); zs = np.linspace(PLATE_Z0, PLATE_Z0 + 24 * mm, 8)
    V, T, _ = voxel_mesh(xs, ys, zs, lambda x, y, z: True); return V, T


def tab_mesh(side):
    """side +1 / -1: the tab on +y / -y. Wall y in [W_IN, W_IN + TAB_T] (mirrored), lip from W_IN - LIP_IN to W_IN at LIP_Z, ramp above."""
    xs = np.linspace(TAB_X[0], TAB_X[1], 9)
    ys = np.array([W_IN - LIP_IN, W_IN, W_IN + 0.5 * TAB_T, W_IN + TAB_T])
    zs = np.array([TAB_Z0, TAB_Z0 + 3 * mm, C_Z - 1 * mm, LIP_Z[0], LIP_Z[1], TAB_Z1])
    def fill(x, y, z):
        if y > W_IN: return True
        return LIP_Z[0] < z < TAB_Z1
    V, T, _ = voxel_mesh(xs, ys, zs, fill); V = V.copy()
    top_in = (np.abs(V[:, 1] - (W_IN - LIP_IN)) < 1e-9) & (np.abs(V[:, 2] - TAB_Z1) < 1e-9); V[top_in, 1] = W_IN - 0.15 * mm    # ramp: the lip's inner edge recedes to the wall at the top
    V[:, 1] *= side
    vol = tet_volumes(V, T); T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    assert tet_volumes(V, T).min() > 0
    pin = np.nonzero(np.abs(V[:, 2] - TAB_Z0) < 1e-9)[0]
    return V, T, pin


def box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float); V = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    F = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return V, np.array(F)


def prism(poly_yz, x0, x1):
    """Convex polygon (y, z) listed counter-clockwise seen from +x, extruded from x0 to x1: closed triangle mesh."""
    P = np.asarray(poly_yz, float); n = len(P); V = np.vstack([np.c_[np.full(n, x0), P], np.c_[np.full(n, x1), P]]); F = []
    for i in range(1, n - 1): F += [(n, n + i, n + i + 1), (0, i + 1, i)]
    for i in range(n):
        j = (i + 1) % n; F += [(i, j, n + j), (i, n + j, n + i)]
    return V, np.array(F)


def collider_parts():
    """Static compartment parts (local frame): list of (name, V, F); plus boxes for the CPU gap checks."""
    x0, x1 = X_P0 - PLATE_T - PLATE_TRAVEL - 4 * mm, X_W + 6 * mm; yo = W_IN + 6 * mm; t = np.tan(np.radians(V_ANG)); zb = Z_V - 8 * mm
    yv = (RAIL_H - Z_V) / t                                       # where the V face reaches the wall top
    vp = [(0.0, zb), (yo, zb), (yo, RAIL_H), (yv, RAIL_H), (0.0, Z_V)]
    vm = [(-y, z) for y, z in vp][::-1]
    parts = [("v_p",) + prism(vp, x0, x1), ("v_m",) + prism(vm, x0, x1)]
    for nm, lo, hi in [("post", (X_W, -POST_Y, Z_V), (X_W + 5 * mm, POST_Y, POST_Z)), ("back", (x0, -yo, Z_V), (X_P0 - PLATE_T - PLATE_TRAVEL, yo, C_Z + 14 * mm))]:
        V, F = box(lo, hi); parts.append((nm, V, F))
    return parts


def collider_boxes():
    """Axis-aligned boxes for quick checks (post, back) - the V faces are checked by v_gap()."""
    x0 = X_P0 - PLATE_T - PLATE_TRAVEL - 4 * mm; yo = W_IN + 6 * mm
    return [("post", (X_W, -POST_Y, Z_V), (X_W + 5 * mm, POST_Y, POST_Z)), ("back", (x0, -yo, Z_V), (X_P0 - PLATE_T - PLATE_TRAVEL, yo, C_Z + 14 * mm))]


def v_gap(P):
    """Smallest signed height of points above the V faces (negative = inside the V body), for |y| <= the wall."""
    t = np.tan(np.radians(V_ANG)); P = np.asarray(P); m = np.abs(P[:, 1]) < W_IN + 6 * mm
    zf = np.minimum(Z_V + np.abs(P[m, 1]) * t, RAIL_H); return float(((P[m, 2] - zf) * np.cos(np.radians(V_ANG))).min()) if m.any() else np.inf


def compartment_tris():
    Vs, Fs, o = [], [], 0
    for nm, V, F in collider_parts(): Vs.append(V); Fs.append(F + o); o += len(V)
    return np.vstack(Vs), np.vstack(Fs)


def surface_tris(T):
    f = np.vstack([T[:, [1, 2, 3]], T[:, [0, 3, 2]], T[:, [0, 1, 3]], T[:, [0, 2, 1]]]); key = np.sort(f, axis=1)
    _, idx, cnt = np.unique(key, axis=0, return_index=True, return_counts=True)
    return f[idx[cnt == 1]]


def write_msh(path, V, T):
    with open(path, "w") as f:
        f.write("$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$Nodes\n%d\n" % len(V))
        for i, p in enumerate(V): f.write("%d %.9g %.9g %.9g\n" % (i + 1, *p))
        f.write("$EndNodes\n$Elements\n%d\n" % len(T))
        for i, t in enumerate(T): f.write("%d 4 2 0 1 %d %d %d %d\n" % (i + 1, *(t + 1)))
        f.write("$EndElements\n")


def write_obj(path, V, F):
    with open(path, "w") as f:
        for p in V: f.write("v %.9g %.9g %.9g\n" % tuple(p))
        for t in F: f.write("f %d %d %d\n" % tuple(int(i) + 1 for i in t))


def rot_y(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg)); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg)); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def battery_pose(Vb, xm, zc, tilt):
    """Battery local -> compartment local: the - end face centre at (xm, 0, zc), the + end raised by `tilt` deg."""
    return Vb @ rot_y(-tilt).T + np.array([xm, 0.0, zc])


def comp_to_world(P, origin, off=(0, 0, 0), yaw=0.0):
    """Compartment local -> world: hidden offset (m) and yaw (deg about z through the seated battery centre)."""
    c = np.array([0.5 * (X_P0 - SEAT_C + X_W), 0, 0])
    return (np.asarray(P) - c) @ rot_z(yaw).T + c + np.asarray(origin) + np.asarray(off)


def rigid_fit(X0, X):
    c0, c = X0.mean(0), X.mean(0); U, S, Vt = np.linalg.svd((X0 - c0).T @ (X - c)); D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ D @ U.T
    return R, c - R @ c0


def min_dist_pts_boxes(P, boxes):
    """Smallest signed distance of points to axis-aligned boxes (negative = inside)."""
    best = np.inf
    for nm, lo, hi in boxes:
        lo, hi = np.asarray(lo), np.asarray(hi); d_out = np.linalg.norm(np.maximum(np.maximum(lo - P, P - hi), 0), axis=1)
        inside = np.all((P > lo) & (P < hi), axis=1); d_in = np.min(np.minimum(P - lo, hi - P), axis=1)
        d = np.where(inside, -d_in, d_out); best = min(best, float(d.min()))
    return best


if __name__ == "__main__":
    Vb, Tb = battery_mesh(); Vp, Tp = plate_mesh(); tabs = [tab_mesh(s) for s in (1, -1)]
    for nm, V, T in (("battery", Vb, Tb), ("plate", Vp, Tp), ("tab+", tabs[0][0], tabs[0][1]), ("tab-", tabs[1][0], tabs[1][1])):
        print("%s: %d verts %d tets vol %.2f cm3 min tet %.4f mm3 bbox %s %s" % (nm, len(V), len(T), tet_volumes(V, T).sum() * 1e6, tet_volumes(V, T).min() * 1e9, np.round(V.min(0) * 1e3, 2), np.round(V.max(0) * 1e3, 2)))
    print("battery mass %.1f g; X_W %.1f mm; seated span [%.1f, %.1f] mm; tabs x %s; notch x %s" % (tet_volumes(Vb, Tb).sum() * DENS_BAT * 1e3, X_W * 1e3, (X_P0 - SEAT_C) * 1e3, X_W * 1e3, np.round(np.array(TAB_X) * 1e3, 1), np.round(np.array(NOTCH_X) * 1e3, 1)))
    # retention overlap of the lips: battery half-width at the lip's lower face vs the lip's inner edge
    dz = LIP_Z[0] - C_Z; print("lip: battery half-width at lip lower face %.2f mm, lip inner edge %.2f mm -> overlap %.2f mm; lip must open %.2f mm to pass the equator" % (np.sqrt(R_B ** 2 - dz ** 2) * 1e3, (W_IN - LIP_IN) * 1e3, (np.sqrt(R_B ** 2 - dz ** 2) - W_IN + LIP_IN) * 1e3, (R_B - W_IN + LIP_IN) * 1e3))
