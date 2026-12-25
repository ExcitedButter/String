"""Child-proof cap task: geometry and meshes (new research code, outside the repository). Metres, local frame: bottle axis = +z
through the origin, z = 0 on the table.

SCALE: about 2x a real 33 mm push-and-turn closure (outer cap 60 mm across, neck thread 36 mm major diameter), because a Sharpa
fingertip is about 15 mm thick. The thread is the one of nut/ (sinusoidal profile, amplitude 2 mm, radial clearance 0.8 mm), cut as
a TWO-START thread: axial pitch 10 mm, lead 20 mm per turn (a closure thread: 194 degrees take the cap off):
    bottle neck   r = RB + A cos(2 pi z / P - 2 theta)        inner cap bore   r = RB + C + A cos(2 pi z / P - 2 (theta - psi))
so the inner cap turned by psi about +z (counter-clockwise seen from above) sits LEAD psi / 2 pi higher: counter-clockwise unscrews.

Three bodies, all stiff tets on a cylindrical grid (48 sectors):
  bottle     octagonal body (56 mm across flats, 85 mm high), shoulder, threaded neck up to Z_RIM; hollow bore above a solid base
  inner cap  threaded ring (12 mm) + top plate (3 mm) + 8 dog teeth standing UP on the plate (15 deg wide, 3 mm high, r 15..22.5 mm)
  outer cap  skirt (r 23..30 mm) around the inner cap + top plate + 8 dog teeth hanging DOWN from the plate
The outer cap touches the inner one only by contact (skirt bore / dog teeth) and by two springs on the axis (see gen_scene):
a compression spring that lifts it (teeth 3 mm apart) and a tension-only retainer."""
import numpy as np

NTH = 48
P = 0.010; NSTART = 2; LEAD = P * NSTART
RB, A, C = 0.016, 0.002, 0.0008
AXIAL_PLAY = P / np.pi * np.arcsin(C / (2 * A))
# bottle
AF = 0.056; PHI0 = np.radians(15.0)           # octagon across flats; flat normals at PHI0 + m 45 deg
Z_BASE, Z_BODY, Z_SHOULDER = 0.010, 0.085, 0.095
N_NECK = 18; DZ_NECK = 0.00125; Z_RIM = Z_SHOULDER + N_NECK * DZ_NECK        # 0.1175
R_BORE = 0.009
# inner cap
RIM_GAP = 0.0012                              # plate underside above the rim when screwed on (the thread carries the cap, not the rim)
H_RING, N_RING = 0.012, 10
ZC0 = Z_RIM + RIM_GAP - H_RING                # ring bottom
T_PLATE_I = 0.003; H_TOOTH = 0.003; R_TOOTH0 = 0.015; R_IN_OUT = 0.0225
Z_IP0 = ZC0 + H_RING; Z_IP1 = Z_IP0 + T_PLATE_I; Z_IT = Z_IP1 + H_TOOTH
# outer cap
TOOTH_GAP = 0.003                             # axial gap between the dog teeth at rest = travel to first engagement
SKIRT_CLEAR = 0.0005; R_SK_IN = R_IN_OUT + SKIRT_CLEAR; R_OUT = 0.030
Z_OT = Z_IT + TOOTH_GAP; Z_OP0 = Z_OT + H_TOOTH; T_PLATE_O = 0.004; Z_OP1 = Z_OP0 + T_PLATE_O
Z_SK0 = ZC0 - 0.0022
N_TEETH = 8; TOOTH_W = 2                      # teeth: TOOTH_W sectors wide, period NTH / N_TEETH sectors
BACKLASH_DEG = (360.0 / N_TEETH - 2 * TOOTH_W * 360.0 / NTH) / 2
UNSCREW_DEG = (Z_RIM - ZC0) / LEAD * 360.0    # rotation that takes the thread out of engagement
# axis vertices the two springs attach to (local coordinates)
SPRING_A = (0.0, 0.0, Z_IP0)                  # inner cap: plate underside, on the axis
SPRING_B = (0.0, 0.0, Z_OP1)                  # outer cap: top face, on the axis
SPRING_D0 = Z_OP1 - Z_IP0


def thread_r(th, z, clearance=0.0): return RB + clearance + A * np.cos(2 * np.pi * z / P - NSTART * th)


def octagon_r(th):
    w = np.pi / 4
    return (AF / 2) / np.cos((th - PHI0 + w / 2) % w - w / 2)


def grid_mesh(nth, nr, zs, rfun, fill):
    """Tet mesh on a cylindrical grid. Vertex (i, j, k): angle 2 pi i / nth, radius rfun(i, j, k), height zs[k]; a radius 0 is the
    axis (one vertex per level). fill(i, j, k): the cell between i..i+1, j..j+1, k..k+1 is solid. Every cell gets a centre vertex and
    each of its faces is split by the diagonal through its lowest-numbered vertex, so the mesh is conforming.
    Returns V, T (positive volumes)."""
    ids = {}; V = []

    def vid(i, j, k):
        r = rfun(i % nth, j, k); key = (0, j, k) if r == 0.0 else (i % nth, j, k)
        if key not in ids:
            th = 2 * np.pi * (i % nth) / nth; ids[key] = len(V); V.append([r * np.cos(th), r * np.sin(th), zs[k]])
        return ids[key]
    T = []
    for k in range(len(zs) - 1):
        for j in range(nr):
            for i in range(nth):
                if not fill(i, j, k): continue
                c = {(p, q, r): vid(i + p, j + q, k + r) for p in (0, 1) for q in (0, 1) for r in (0, 1)}
                quads = [[c[0, 0, 0], c[0, 1, 0], c[0, 1, 1], c[0, 0, 1]], [c[1, 0, 0], c[1, 1, 0], c[1, 1, 1], c[1, 0, 1]],
                         [c[0, 0, 0], c[1, 0, 0], c[1, 0, 1], c[0, 0, 1]], [c[0, 1, 0], c[1, 1, 0], c[1, 1, 1], c[0, 1, 1]],
                         [c[0, 0, 0], c[1, 0, 0], c[1, 1, 0], c[0, 1, 0]], [c[0, 0, 1], c[1, 0, 1], c[1, 1, 1], c[0, 1, 1]]]
                cv = set(c.values()); cen = len(V); V.append(np.mean([V[v] for v in cv], axis=0).tolist())
                for qd in quads:
                    u = [v for n_, v in enumerate(qd) if v not in qd[:n_]]              # a degenerate quad at the axis is a triangle or an edge
                    if len(u) < 3: continue
                    if len(u) == 3: T.append([u[0], u[1], u[2], cen]); continue
                    m = int(np.argmin(u)); u = u[m:] + u[:m]
                    T.append([u[0], u[1], u[2], cen]); T.append([u[0], u[2], u[3], cen])
    V = np.array(V); T = np.array(T, dtype=np.int64)
    vol = np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]])
    T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    return V, T


def tet_volumes(V, T): return np.abs(np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]])) / 6


def bottle_mesh():
    zs = [0.0, Z_BASE, 0.025, 0.040, 0.055, 0.070, Z_BODY] + [Z_SHOULDER + m * DZ_NECK for m in range(N_NECK + 1)]
    kb = 6                                                                           # level index of Z_BODY

    def rfun(i, j, k):
        th = 2 * np.pi * i / NTH
        if j == 0: return 0.0
        if j == 1: return R_BORE
        return octagon_r(th) if k <= kb else thread_r(th, zs[k])
    return grid_mesh(NTH, 2, zs, rfun, lambda i, j, k: j == 1 or k == 0)


def tooth_sector(i, offset): return (i - offset) % (NTH // N_TEETH) < TOOTH_W


INNER_TOOTH_OFF = 0; OUTER_TOOTH_OFF = (NTH // N_TEETH) // 2        # outer teeth start centred in the inner teeth's gaps


def inner_mesh():
    zs = [ZC0 + m * H_RING / N_RING for m in range(N_RING + 1)] + [Z_IP1, Z_IT]

    def rfun(i, j, k):
        th = 2 * np.pi * i / NTH
        if j == 0: return 0.0
        if j == 1: return 0.009
        if j == 2: return thread_r(th, zs[k], C) if k <= N_RING else R_TOOTH0
        return R_IN_OUT

    def fill(i, j, k):
        if k < N_RING: return j == 2
        if k == N_RING: return True
        return j == 2 and tooth_sector(i, INNER_TOOTH_OFF)
    return grid_mesh(NTH, 3, zs, rfun, fill)


def outer_mesh(knurl=0.0):
    zs = [Z_SK0 + m * (Z_OT - Z_SK0) / 4 for m in range(5)] + [Z_OP0, Z_OP1]
    rr = [0.0, 0.009, R_TOOTH0, R_SK_IN, 0.5 * (R_SK_IN + R_OUT), R_OUT]

    def rfun(i, j, k): return rr[j] - (knurl if (j == 5 and i % 2 == 1) else 0.0)

    def fill(i, j, k):
        if k == 5: return True
        if j >= 3: return True
        return k == 4 and j == 2 and tooth_sector(i, OUTER_TOOTH_OFF)
    return grid_mesh(NTH, 5, zs, rfun, fill)


def surface_tris(T):
    """Boundary triangles of a tet mesh (outward for positively oriented tets)."""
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


def pose(X, V0):
    """Rigid fit of X to the rest mesh V0 (both about the same origin): angle about z (rad), position of the local origin (m),
    tilt of the axis (rad), rms residual (m), rotation matrix."""
    c0 = V0.mean(0); c = X.mean(0); H = (V0 - c0).T @ (X - c)
    U, S, Vt = np.linalg.svd(H); D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); Rm = Vt.T @ D @ U.T
    org = c - Rm @ c0; res = np.sqrt((((V0 - c0) @ Rm.T + c - X) ** 2).sum(1).mean())
    return np.arctan2(Rm[1, 0] - Rm[0, 1], Rm[0, 0] + Rm[1, 1]), org, np.arccos(np.clip(Rm[2, 2], -1, 1)), res, Rm


if __name__ == "__main__":
    for nm, (V, T) in (("bottle", bottle_mesh()), ("inner", inner_mesh()), ("outer", outer_mesh())):
        vol = tet_volumes(V, T); S = surface_tris(T)
        from collections import Counter
        ec = Counter(tuple(sorted((int(f[a]), int(f[b])))) for f in S for a, b in ((0, 1), (0, 2), (1, 2)))
        print("%s: %d vertices, %d tets, %d surface triangles, volume %.1f cm3, min tet %.3g mm3, surface edges used != 2 times: %d, z %.4f..%.4f" % (
            nm, len(V), len(T), len(S), vol.sum() * 1e6, vol.min() * 1e9, sum(1 for v in ec.values() if v != 2), V[:, 2].min(), V[:, 2].max()))
    print("Z_RIM %.4f  ring %.4f..%.4f  inner plate ..%.4f  inner teeth ..%.4f | outer skirt from %.4f, teeth %.4f..%.4f, top %.4f | backlash +-%.1f deg, unscrew %.0f deg, spring D0 %.4f" % (
        Z_RIM, ZC0, Z_IP0, Z_IP1, Z_IT, Z_SK0, Z_OT, Z_OP0, Z_OP1, BACKLASH_DEG, UNSCREW_DEG, SPRING_D0))
