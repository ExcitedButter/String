"""Pin-tumbler lock, scaled up about 2.5x: geometry and meshes (metres, LOCK FRAME: plug axis +y, front face y = 0, z up, axis x = z = 0).

  plug      free tet body: cylinder R = 20 mm, 46 mm long, keyway slot |x| < 2 mm, z -16..3 mm (through), three square pin bores
            (6.8 mm) from the keyway's top (the shoulders the key pins rest on, z = 3 mm) to the surface.
  key pins  6 x 6 mm square, length = the combination; drivers 6 x 6 x 8 mm, each pushed down by a compression spring.
  housing   static triangle collider: bore R = 20.4 mm with openings, the three driver chambers above them (their -x walls are offset
            by d_i: the binding order), a front lip (annulus) and a back wall.
The plug turns in NEGATIVE direction about +y (its top moves to -x) when the wrench handle (pointing -x) is pushed down.
"""
import numpy as np
from scipy.spatial import Delaunay

MM = 1e-3
R, RH, LP = 20 * MM, 20.4 * MM, 46 * MM
PIN_Y = np.array([10.0, 22.0, 34.0]) * MM; NPIN = 3
HB, HP = 3.4 * MM, 3.0 * MM                 # half width of a bore / of a pin
HC, HD = 2.4 * MM, 2.0 * MM                 # half width ALONG THE AXIS of a driver chamber / of a driver: narrower than the key pins, which therefore cannot enter the chambers (no overset)
KW, KZ0, ZSEAT = 2.0 * MM, -16 * MM, 3.0 * MM
KZW = -12.2 * MM                            # below this height the keyway is as wide as a bore (the channel that holds the wrench blade; its ceiling is a ward)
DRV_L = 8.0 * MM
ZTOP = 44 * MM                              # top of the chambers
GAP0 = 0.35 * MM                            # initial gaps between stacked parts
R_LIP = 17.2 * MM
YL = np.array([0, 3.3, 6.6, 10, 13.4, 16, 18.6, 22, 25.4, 28, 30.6, 34, 37.4, 41.7, 46]) * MM


def fix_orient(V, T):
    T = np.array(T); vol = np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]])
    assert np.abs(vol).min() > 1e-16, "degenerate tet %g" % np.abs(vol).min()
    T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    return T


def compress(V, T):
    used = np.unique(T); re = -np.ones(len(V), int); re[used] = np.arange(len(used))
    return V[used], re[T]


def tet_volumes(V, T): return np.abs(np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]])) / 6.0


def write_msh(path, V, T):
    with open(path, "w") as f:
        f.write("$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$Nodes\n%d\n" % len(V))
        for i, p in enumerate(V): f.write("%d %.9g %.9g %.9g\n" % (i + 1, *p))
        f.write("$EndNodes\n$Elements\n%d\n" % len(T))
        for i, t in enumerate(T): f.write("%d 4 2 0 1 %d %d %d %d\n" % (i + 1, *(np.asarray(t) + 1)))
        f.write("$EndElements\n")


def write_obj(path, V, F):
    with open(path, "w") as f:
        for p in V: f.write("v %.9g %.9g %.9g\n" % tuple(p))
        for t in F: f.write("f %d %d %d\n" % tuple(int(i) + 1 for i in t))


def surface_tris(T):
    f = np.vstack([T[:, [0, 2, 1]], T[:, [0, 1, 3]], T[:, [0, 3, 2]], T[:, [1, 2, 3]]]); s = np.sort(f, axis=1)
    _, i, c = np.unique(s, axis=0, return_index=True, return_counts=True)
    return f[i[c == 1]]


def voxel_tets(xs, ys, zs, keep):
    """Kuhn-split rectilinear grid; keep(i, j, k) says whether a cell exists."""
    nx, ny, nz = len(xs) - 1, len(ys) - 1, len(zs) - 1
    V = np.array([[x, y, z] for x in xs for y in ys for z in zs], float); idx = lambda i, j, k: (i * (ny + 1) + j) * (nz + 1) + k
    T = []
    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                if not keep(i, j, k): continue
                c = [idx(i + p, j + q, k + r) for p in (0, 1) for q in (0, 1) for r in (0, 1)]
                for u, v in ((4, 6), (6, 2), (2, 3), (3, 1), (1, 5), (5, 4)): T.append([c[0], c[u], c[v], c[7]])
    V, T = compress(V, np.array(T)); return V, fix_orient(V, T)


def box_mesh(lo, hi, n):
    return voxel_tets(np.linspace(lo[0], hi[0], n[0] + 1), np.linspace(lo[1], hi[1], n[1] + 1), np.linspace(lo[2], hi[2], n[2] + 1), lambda i, j, k: True)


# ---------------------------------------------------------------- plug
def plug_section():
    """2D points (x, z) and triangles of the plug's section, with flags: in the keyway, in the pin bore."""
    a0 = np.arcsin(HB / R); pts = []
    ring = [0.0, a0, -a0] + list(np.linspace(a0, 2 * np.pi - a0, 37)[1:-1])          # angle from +z toward +x
    for t in ring: pts.append((R * np.sin(t), R * np.cos(t)))
    zs_lo = np.array([-16, -12.2, -8.4, -4.6, -0.8, 3.0]) * MM; zs_hi = np.array([3.0, 6.3, 9.6, 12.9, 16.2]) * MM
    for z in zs_lo: pts += [(-KW, z), (KW, z)]
    for z in zs_hi: pts += [(-HB, z), (HB, z)]
    pts += [(0.0, ZSEAT)] + [(0.0, z) for z in zs_hi[1:]] + [(0.0, 18.3 * MM)]
    xs = np.array([5.2, 8.6, 12.0, 15.4]) * MM; zs = np.array([-16, -12.2, -8.4, -4.6, -0.8, 3.0, 6.3, 9.6, 12.9, 16.2]) * MM
    for x in xs:
        for z in zs:
            if np.hypot(x, z) < R - 2.2 * MM: pts += [(x, z), (-x, z)]
    pts += [(0.0, -18.2 * MM), (-HB, -18.0 * MM), (HB, -18.0 * MM), (-HB, -16 * MM), (HB, -16 * MM)] + [(s * HB, z) for s in (-1, 1) for z in zs_lo[1:-1]]
    P = np.unique(np.round(np.array(pts), 9), axis=0)
    tri = Delaunay(P).simplices
    e1, e2 = P[tri[:, 1]] - P[tri[:, 0]], P[tri[:, 2]] - P[tri[:, 0]]; ar = 0.5 * np.abs(e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0]); tri = tri[ar > 1e-10]; ar = ar[ar > 1e-10]
    c = P[tri].mean(1); e = 1e-9
    in_key = ((np.abs(c[:, 0]) < KW) & (c[:, 1] > KZ0) & (c[:, 1] < ZSEAT)) | ((np.abs(c[:, 0]) < HB) & (c[:, 1] > KZ0) & (c[:, 1] < KZW)); in_bore = (np.abs(c[:, 0]) < HB) & (c[:, 1] > ZSEAT)
    inK = lambda p: (abs(p[0]) <= KW + e and KZ0 - e <= p[1] <= ZSEAT + e) or (abs(p[0]) <= HB + e and KZ0 - e <= p[1] <= KZW + e)
    for t in tri[in_key]: assert all(inK(P[i]) for i in t), "keyway outline not respected"
    for t in tri[in_bore]: assert all(abs(P[i, 0]) <= HB + e and P[i, 1] >= ZSEAT - e for i in t), "bore rectangle not respected"
    for t in tri[~in_key & ~in_bore]:
        q = P[t]; assert not ((np.abs(q[:, 0]) < KW - e) & (q[:, 1] > KZ0 + e) & (q[:, 1] < ZSEAT - e)).any() and not ((np.abs(q[:, 0]) < HB - e) & (q[:, 1] > KZ0 + e) & (q[:, 1] < KZW - e)).any()
    assert abs(ar[in_key].sum() - (2 * KW * (ZSEAT - KZW) + 2 * HB * (KZW - KZ0))) < 1e-10, "keyway area"
    return P, tri, in_key, in_bore


def plug_mesh():
    P, tri, in_key, in_bore = plug_section(); n2 = len(P)
    V = np.array([[p[0], y, p[1]] for y in YL for p in P]); T = []
    for l in range(len(YL) - 1):
        ym = 0.5 * (YL[l] + YL[l + 1]); pin = (np.abs(ym - PIN_Y) < HB).any()
        for t, k_, b_ in zip(tri, in_key, in_bore):
            if k_ or (b_ and pin): continue
            a, b, c = sorted(int(i) for i in t); lo = l * n2; hi = (l + 1) * n2
            T += [[lo + a, lo + b, lo + c, hi + c], [lo + a, lo + b, hi + b, hi + c], [lo + a, hi + a, hi + b, hi + c]]
    V, T = compress(V, np.array(T)); return V, fix_orient(V, T)


def pin_meshes(lengths):
    """Key pins and drivers at their initial positions (each GAP0 above what it rests on). lengths: key pin lengths (m)."""
    out = {}
    for i, (y, l) in enumerate(zip(PIN_Y, lengths)):
        z0 = ZSEAT + GAP0; z1 = z0 + l
        out["kp%d" % i] = box_mesh((-HP, y - HP, z0), (HP, y + HP, z1), (2, 2, max(2, int(round(l / (3.2 * MM))))))
        out["dr%d" % i] = box_mesh((-HP, y - HD, z1 + GAP0), (HP, y + HD, z1 + GAP0 + DRV_L), (2, 2, 3))
    return out


# ---------------------------------------------------------------- housing (static collider)
def housing_mesh(d):
    """d[i] >= 0: the -x wall of chamber i is at x = -HB - d[i]."""
    V = []; F = []
    def add(P, quads=None, tris=None):
        o = len(V); V.extend(P)
        for q in (quads or []): F.extend([[o + q[0], o + q[1], o + q[2]], [o + q[0], o + q[2], o + q[3]]])
        for t in (tris or []): F.append([o + t[0], o + t[1], o + t[2]])
    xw = sorted(set([float(-HB - di) for di in d] + [HB, -6.5 * MM, 6.5 * MM, 0.0, -2.2 * MM]))
    th = [np.arcsin(x / RH) for x in xw]; th = th + list(np.linspace(th[-1], 2 * np.pi + th[0], 34)[1:-1])     # angle from +z toward +x
    ys = sorted(set([-0.4 * MM, LP + 0.4 * MM, 4 * MM, 16 * MM, 28 * MM, 40 * MM] + [float(y + s * HC) for y in PIN_Y for s in (-1, 1)]))
    nt, ny = len(th), len(ys); G = np.array([[RH * np.sin(t), y, RH * np.cos(t)] for t in th for y in ys]); quads = []
    for i in range(nt):
        i2 = (i + 1) % nt; t0 = th[i]; t1 = th[i2] if i2 else th[0] + 2 * np.pi; xm = RH * np.sin(0.5 * (t0 + t1)); top = np.cos(0.5 * (t0 + t1)) > 0
        for j in range(ny - 1):
            ym = 0.5 * (ys[j] + ys[j + 1]); hole = False
            for k, yc in enumerate(PIN_Y):
                if abs(ym - yc) < HC and top and -HB - d[k] < xm < HB: hole = True
            if not hole: quads.append((i * ny + j, i * ny + j + 1, i2 * ny + j + 1, i2 * ny + j))
    add(G, quads)
    zr = lambda x: float(np.sqrt(RH * RH - x * x))
    for k, yc in enumerate(PIN_Y):
        x0 = -HB - d[k]; y0, y1 = yc - HC, yc + HC
        for x in (x0, HB): add([[x, y0, zr(x)], [x, y1, zr(x)], [x, y1, ZTOP], [x, y0, ZTOP]], quads=[(0, 1, 2, 3)])
        xs = [x for x in xw if x0 - 1e-12 <= x <= HB + 1e-12]
        for y in (y0, y1):
            for xa, xb in zip(xs[:-1], xs[1:]): add([[xa, y, zr(xa)], [xb, y, zr(xb)], [xb, y, ZTOP], [xa, y, ZTOP]], quads=[(0, 1, 2, 3)])
    # front lip and back lip (annuli)
    ang = np.linspace(0, 2 * np.pi, 33)[:-1]
    ring = lambda r, y: [[r * np.cos(t), y, r * np.sin(t)] for t in ang]
    add(ring(RH, -0.4 * MM) + ring(R_LIP, -0.4 * MM), quads=[(i, (i + 1) % 32, 32 + (i + 1) % 32, 32 + i) for i in range(32)])
    add(ring(RH, LP + 0.4 * MM) + ring(R_LIP, LP + 0.4 * MM), quads=[(i, (i + 1) % 32, 32 + (i + 1) % 32, 32 + i) for i in range(32)])     # back lip (annulus: the wrench's head turns inside it)
    return np.array(V), np.array(F)


def housing_visual(d, cut=True):
    """Triangles of a block-shaped housing for the video (cut away: only the half x > +HB side wall slab and the base)."""
    return housing_mesh(d)


# ---------------------------------------------------------------- tools
# wrench: a flat blade in the keyway's bottom channel (under the ward) + a handle bar pointing -x in front of the lock face
WB_T, WB_Z0, WB_Z1 = 3.05 * MM, -15.6 * MM, -12.6 * MM      # blade half width, bottom, top
W_Y0, W_Y1, W_YB = -13 * MM, -7 * MM, 24 * MM               # handle bar y range (in front of the face), blade's far end
W_XH = -60 * MM; W_HZ0, W_HZ1 = WB_Z0, -9.6 * MM              # handle: x from W_XH to the blade; taller than the blade (6 mm) so that it does not bend under the finger


W_HEAD0, W_HEAD1, W_HEADZ = 47.2 * MM, 50.0 * MM, -9.6 * MM   # the blade goes through the plug and ends in a head that stands up behind the plug's back face (above the ward): the wrench cannot slide out


def wrench_mesh():
    xs = np.r_[np.linspace(W_XH, -WB_T, 12), [0.0, WB_T]]; ys = np.r_[[W_Y0, -10 * MM, W_Y1], np.linspace(W_Y1, W_HEAD0, 11)[1:], [W_HEAD1]]; zs = np.array([WB_Z0, 0.5 * (WB_Z0 + WB_Z1), WB_Z1, W_HEADZ])
    ny = len(ys) - 1
    return voxel_tets(xs, ys, zs, lambda i, j, k: (i >= 11 and (k < 2 or j == ny - 1)) or (i < 11 and j < 2))


# pick: handle slab (held in the hand) + blade + hook tip. Local frame: tip's top centre at the origin, blade toward -y, z up.
PK_T = 1.0 * MM            # blade half thickness
PK_HOOK, PK_BH = 5.7 * MM, 6.0 * MM      # hook height above the blade's top, blade height
PK_TIPL = 3.0 * MM         # hook length along y
PK_BL = 60 * MM            # blade length (tip end to the handle)
PK_HL, PK_HW, PK_HH = 50 * MM, 26 * MM, 12 * MM   # handle slab


def pick_mesh():
    zt = 0.0; zb1 = -PK_HOOK; zb0 = zb1 - PK_BH; zh0 = zb0 - 0.5 * (PK_HH - PK_BH); zh1 = zh0 + PK_HH
    xs = np.array([-PK_HW / 2, -PK_HW / 4, -PK_T, PK_T, PK_HW / 4, PK_HW / 2])
    ys = np.r_[np.linspace(-PK_BL - PK_HL, -PK_BL, 6), np.linspace(-PK_BL, -PK_TIPL / 2, 9)[1:], [PK_TIPL / 2]] + 0.0
    zs = np.array([zh0, zb0, zb0 + PK_BH / 2, zb1, zh1, zt]); zs = np.unique(zs)
    def keep(i, j, k):
        zc = 0.5 * (zs[k] + zs[k + 1]); mid = (i == 2)
        if j < 5: return zh0 < zc < zh1
        if j == len(ys) - 2: return mid and zc > zb0
        return mid and zb0 < zc < zb1
    return voxel_tets(xs, ys, zs, keep)


def rigid_fit(X, V0):
    """Least-squares rigid motion X ~ R V0 + t. Returns R, t, rms residual."""
    c0 = V0.mean(0); c1 = X.mean(0); H = (V0 - c0).T @ (X - c1); U, S, Vt = np.linalg.svd(H); D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    Rm = Vt.T @ D @ U.T; t = c1 - Rm @ c0
    return Rm, t, float(np.sqrt((((V0 @ Rm.T + t) - X) ** 2).sum(1).mean()))


if __name__ == "__main__":
    V, T = plug_mesh(); print("plug: %d vertices, %d tets, volume %.2f cm3 (solid cylinder %.2f)" % (len(V), len(T), tet_volumes(V, T).sum() * 1e6, np.pi * R * R * LP * 1e6))
    S = surface_tris(T); print("  surface tris", len(S), "min tet vol mm3 %.3f" % (tet_volumes(V, T).min() * 1e9))
    for nm, (v, t) in pin_meshes([0.0135] * 3).items(): print(nm, len(v), len(t), v.min(0) / MM, v.max(0) / MM)
    v, f = housing_mesh([0, 0.5 * MM, 1.0 * MM]); print("housing", len(v), len(f))
    v, t = wrench_mesh(); print("wrench", len(v), len(t), "vol cm3 %.2f" % (tet_volumes(v, t).sum() * 1e6), v.min(0) / MM, v.max(0) / MM)
    v, t = pick_mesh(); print("pick", len(v), len(t), "vol cm3 %.2f" % (tet_volumes(v, t).sum() * 1e6), v.min(0) / MM, v.max(0) / MM)
