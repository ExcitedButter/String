"""Side-release buckle: geometry (m), voxel tet meshes, frames. Local frame of each part: x = insertion axis (male moves +x into the
female, female mouth at x = 0), y = width (the prongs flex in y), z = thickness. World: local (x, y, z) -> world (x, -z, y) + centre, i.e.
the buckle plane is vertical, the squeeze direction is world z (thumb below, fingers on top)."""
import numpy as np
mm = 1e-3
WO, WI, WP = 20.5 * mm, 15.0 * mm, 14.5 * mm        # outer half-width of housing/base, inner face of the catch bars, outer face of the prongs
EAR_H, BTN_Y, RIB_Y = 3.0 * mm, 25.0 * mm, 25.0 * mm  # ear height above the prong face; button top; rib top (|y|)
TH = 9.5 * mm                                        # half thickness
UNDER = np.tan(np.radians(30.0))                     # undercut of the catch faces
X_EAR, X_BAR = 26.5 * mm, 24.18 * mm                 # ear back face (male frame, at the prong face); bar rear face (female frame, at y = WI)
LATCH_X = X_BAR - X_EAR + (WI - WP) * UNDER          # male origin (female frame) when the catch faces touch (pulled): -2.03 mm (v1 had the sign of the last term wrong: -2.61)
X_CLICK = X_BAR - (X_EAR - EAR_H * UNDER)             # male origin at which the ears' top-back corners pass the bars' inner corners (the click): -0.59 mm
NECK = 3.0 * mm                                       # v2: the base's front face (shoulder) is 3 mm behind the prong roots (a neck as wide as the prongs) -> shoulder at origin +3 mm
BTN_X = (26.5 * mm, 33.1 * mm)                       # button extent (male frame)
XS_M = np.array([-109.5, -99.5, -89.5, -79.5, -77.5, -75, -69, -63, -60.5, -57, -54.5, -48.5, -42.5, -39, -34.4, -28, -21, -14, -7, -3, 0, 4, 8, 12, 16, 20, 26.5, 28.5, 30.5, 33.1, 35.7]) * mm   # v2: -3 added (neck), 37.5 removed (prong tips end at 35.7)
YS_M = np.array([-25, -23.5, -20.5, -17.5, -14.5, -12.5, -10.5, -5, 0, 5, 10.5, 12.5, 14.5, 17.5, 20.5, 23.5, 25]) * mm
ZS_M = np.array([-9.5, -6, -2.5, 2.5, 6, 9.5]) * mm
XS_F = np.array([0, 6.5, 13, 19, 21.5, 24.18, 28, 32.5, 37, 38.5, 40, 42.5, 48.5, 54.5, 56, 57.5, 58.5, 60, 63, 69, 75, 77.5, 79.5]) * mm   # v3: 57 -> 57.5, 60.5 -> 60 (mid rib)
YS_F = np.array([-25, -23, -20.5, -18, -15, -7.5, 0, 7.5, 15, 18, 20.5, 23, 25]) * mm   # v2.4: +-23 added (2.5 mm bump)
ZS_F = np.array([-9.5, -7, -3.5, 3.5, 7, 9.5]) * mm   # v3.1: back to v2.4 (v3.0 widened the channel/slot to 7.75/4.25: the male yawed 20-34 deg in the channel and jammed)
# finger positions along x: male frame (left hand) and female frame (right hand; fasten grasp, release grasp = shifted by REGRASP)
XL = dict(thumb=-48.5 * mm, index=-69.0 * mm, middle=-48.5 * mm)     # mirror image of the right hand: thumb over the inner finger
L_BASE = 109.5 * mm      # the base is extended behind the fingers (strap bar) so that the part's centre of mass lies between the two supporting fingers
XR = dict(thumb=48.5 * mm, index=69.0 * mm, middle=48.5 * mm)
REGRASP = -20.5 * mm     # v3: back to -20.5: the release index lands at 48.5, just in front of the mid rib RIB_MID (v2: -19.0)     # v2 (v1: -20.5): the release thumb sits 1.5 mm in front of the bump BUMP_F, so a pull on a latched buckle is held by the right hand
BUMP_F = (37.0 * mm, 38.5 * mm); BUMP_H = 23.0 * mm   # v2.4: the bump is 2.5 mm high (v2.0-2.3: 4.5 mm, and its corner started INSIDE the fasten thumb's body)   # v2 (v1: 38.5..40, 4-6 mm in front of the release thumb: a latched buckle slid along with the left hand)
L_PRONG = 35.7 * mm      # v2 (v1: 37.5): with the neck, the over-travel from the click to the first stop is 2.8 mm (v1: 0.6 mm)
GAP0 = 9.8 * mm                                       # prong tips to the mouth at the start (v2: start pose of the male part unchanged, X_M0 = -45.5 mm)
X_M0 = -(L_PRONG + GAP0)                            # male origin at the start, in the female (nominal world) frame
SEAT_M = [(-79.5, -77.5), (-39, -34.4)]      # seat ribs (mm, male frame): a fingertip (radius 8 mm) sits on the two inner top edges, 12 mm apart
SEAT_F = [(77.5, 79.5)]   # v3.1: the front seat rib (37..38.5) is removed: the mid rib takes its role, and the rising release index caught on it (w3lc)
RIB_MID = (56.0, 58.5)   # v3: bottom rib between the fasten middle (48.5) and index (69); after the re-grasp it is just behind the release index: the housing is held against the pull   # v2.3 (v1-v2.2: first rib at 38.5..40: the right middle fingertip BODY started with a vertex inside it, interlocked, and dragged the housing at every re-grasp)
SKEW = 0.0      # (a V-seat variant with skewed ribs was tried and dropped: the parts yawed in the seats)
PERM = [(0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0), (2, 0, 1), (2, 1, 0)]


def voxel_mesh(xs, ys, zs, fill):
    """Conforming tet mesh (Kuhn split) of the filled cells of a tensor grid. fill(cx, cy, cz) -> bool. Returns V, T, node index grid."""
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


def _near(a, b, tol=1e-6): return np.abs(a - b) < tol


def male_mesh():
    def fill(x, y, z):
        ay, az = abs(y), abs(z)
        if -34.4 * mm < x < -7 * mm and ay < 14.5 * mm: return False                                      # strap window through the base (also keeps the centre of mass between the left hand's fingers)
        if x < -NECK: return ay < WO or (y < 0 and az < 2.5 * mm and ay < RIB_Y and any(lo * mm < x < hi * mm for lo, hi in SEAT_M))                 # base + the seat ribs of the two supporting fingers (bottom side)
        if x < 0: return ay < WP and az < 6 * mm                                                         # v2: neck (fits the housing mouth; the shoulder meets the mouth at origin +3 mm)
        if 10.5 * mm < ay < WP: return az < 6 * mm
        if WP < ay < WP + EAR_H and az > 2.5 * mm: return X_EAR < x < 35.7 * mm and az < 6 * mm
        if ay > WP and az < 2.5 * mm: return BTN_X[0] < x < BTN_X[1]
        return False
    V, T, _ = voxel_mesh(XS_M, YS_M, ZS_M, fill); V = V.copy(); x, ay, sy = V[:, 0].copy(), np.abs(V[:, 1]), np.sign(V[:, 1])
    top = _near(ay, WP + EAR_H)
    V[top & _near(x, 33.1 * mm), 1] = (sy * (WP + 0.55 * EAR_H))[top & _near(x, 33.1 * mm)]          # ear ramp (30 deg)
    V[top & _near(x, 35.7 * mm), 1] = (sy * (WP + 0.12 * EAR_H))[top & _near(x, 35.7 * mm)]
    V[top & _near(x, X_EAR), 0] -= EAR_H * UNDER                                                    # undercut of the ears' back faces
    m = (x < 0) & _near(ay, RIB_Y); V[m, 0] += -SKEW * V[m, 2]                                           # the rib tops follow the left hand's fingers (yawed 20 deg)
    tip = (x > 0) & (ay < WP + EAR_H + 1e-6)
    V[tip & _near(x, 35.7 * mm), 2] *= 0.55; V[_near(x, 33.1 * mm) & (ay < WP + 1e-6), 2] *= 0.8          # two-stage z taper of the prong tips; v2.2: at 33.1 the prong body only (v2.1 also tapered the ears there: the bars wedged the ear lobes, insertion stalled at -13 mm)
    V[_near(x, 33.1 * mm) & (ay > 20 * mm), 2] *= 0.5                                                 # z taper of the buttons' front
    assert tet_volumes(V, T).min() > 0
    return V, T


def female_mesh():
    def fill(x, y, z):
        ay, az = abs(y), abs(z)
        if ay > WO: return (y > 0 and az < 3.5 * mm and BUMP_F[0] < x < BUMP_F[1] and y < BUMP_H) or (y < 0 and az < 3.5 * mm and any(lo * mm < x < hi * mm for lo, hi in SEAT_F + [RIB_MID]))   # top: central bump that holds the housing against the release thumb; bottom: seat ribs
        if 40 * mm < x < 57.5 * mm and ay < 18 * mm and az < 7 * mm: return False                              # hollow behind the cavity: centre of mass between the right hand's fingers
        if x > 38.5 * mm: return True
        if az > 7 * mm: return True
        if ay > 18 * mm: return not (az < 3.5 * mm and x < 37 * mm)
        if ay > WI: return (19 * mm < x < 24.18 * mm and az > 3.5 * mm) or x > 37 * mm
        return False
    V, T, _ = voxel_mesh(XS_F, YS_F, ZS_F, fill); V = V.copy(); x, ay, az = V[:, 0].copy(), np.abs(V[:, 1]), np.abs(V[:, 2]); sy, sz = np.sign(V[:, 1]), np.sign(V[:, 2])
    m = _near(ay, RIB_Y) & (V[:, 1] < 0); V[m, 0] += SKEW * V[m, 2]                                      # the rib tops follow the right hand's fingers
    V[_near(x, 24.18 * mm) & _near(ay, 18 * mm), 0] -= 3 * mm * UNDER                                 # undercut of the bars' rear faces
    m = _near(x, 0) & _near(az, 7 * mm) & (ay < WO + 1e-6); V[m, 2] = (sz * 9.0 * mm)[m]              # mouth funnel (v2.1: 9.0, v1/v2.0: 8.3)
    m = _near(x, 0) & _near(ay, 18 * mm); V[m, 1] = (sy * 20.0 * mm)[m]                               # (v2.1: 20.0, v1/v2.0: 19.3)
    m = _near(x, 0) & _near(az, 3.5 * mm) & (ay > 18 * mm - 1e-6); V[m, 2] = (sz * 5.0 * mm)[m]          # v2.1: the window slot (|z| < 3.5) opens to 5.0 at the mouth, so the buttons are guided in
    assert tet_volumes(V, T).min() > 0
    return V, T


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


def box_obj(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float); V = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    F = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return V, np.array(F)


R_LW = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])     # local -> world rotation: (x, y, z) -> (x, -z, y)


def rot_y(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg)); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def to_world(V, centre, origin_x=0.0, off=(0, 0, 0), pitch=0.0, pivot_x=0.0):
    """Local part coordinates -> world (m). centre = world position of the female frame's origin (mouth centre); origin_x = the part's
    origin along x in the female frame; off, pitch (deg about world y through the point pivot_x on the axis): hidden pose offset."""
    W = (np.asarray(V) + [origin_x, 0, 0]) @ R_LW.T
    if pitch: p = np.array([pivot_x, 0, 0]); W = (W - p) @ rot_y(pitch).T + p
    return W + np.asarray(centre) + np.asarray(off)


def rigid_fit(X0, X):
    c0, c = X0.mean(0), X.mean(0); U, S, Vt = np.linalg.svd((X0 - c0).T @ (X - c)); D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); R = Vt.T @ D @ U.T
    return R, c - R @ c0


if __name__ == "__main__":
    from collections import Counter
    for nm, (V, T) in (("male", male_mesh()), ("female", female_mesh())):
        S = surface_tris(T); ec = Counter(tuple(sorted((int(f[a]), int(f[b])))) for f in S for a, b in ((0, 1), (0, 2), (1, 2)))
        print("%s: %d vertices, %d tets, %d surface tris, volume %.1f cm3, min tet %.4f mm3, non-manifold surface edges %d, bbox %s %s" % (
            nm, len(V), len(T), len(S), tet_volumes(V, T).sum() * 1e6, tet_volumes(V, T).min() * 1e9, sum(1 for v in ec.values() if v != 2), np.round(V.min(0) * 1e3, 1), np.round(V.max(0) * 1e3, 1)))
        vol = tet_volumes(V, T); print("   centre of mass x %.1f mm" % ((V[T].mean(1)[:, 0] * vol).sum() / vol.sum() * 1e3))
    print("LATCH_X %.3f mm, click at origin %.3f mm, X_M0 %.2f mm" % (LATCH_X * 1e3, X_CLICK * 1e3, X_M0 * 1e3))
