"""Meshes of the screw task (new research code, outside the repository). Lengths in metres, bolt axis = +z through the origin,
z = 0 at the bottom of the bolt head. Right-hand thread with a sinusoidal ("rounded") profile:
    bolt surface  r = RB + A cos(2 pi z / P - theta)          nut bore  r = RB + C + A cos(2 pi (z - z_nut) / P - (theta - psi))
so a nut turned by psi about +z (counter-clockwise seen from above) sits P psi / 2 pi higher: clockwise from above screws it DOWN."""
import numpy as np

P = 0.010          # pitch = lead (single start)
RB = 0.016         # mean thread radius of the bolt (major diameter 36 mm, minor 28 mm)
A = 0.002          # thread amplitude (depth 4 mm)
C = 0.0008         # radial clearance; axial play = +-(P/pi) asin(C / 2A) = +-0.64 mm
HEAD_H, HEAD_AF = 0.012, 0.064      # hexagonal head the bolt stands on (across flats 64 mm)
NUT_H = 0.025      # nut height (2.5 pitches)
R0, R1 = 0.028, 0.050               # nut body radius, radius of the four arms
NARM = 4
AXIAL_PLAY = P / np.pi * np.arcsin(C / (2 * A))


def bolt_mesh(length, nth=72, per_pitch=12):
    """Static collider: hex head (z 0..HEAD_H) + threaded shank up to z = length. Outward-facing triangles."""
    th = np.arange(nth) * 2 * np.pi / nth
    zs = np.linspace(HEAD_H, length, int(round((length - HEAD_H) / P * per_pitch)) + 1)
    V = []; F = []
    for z in zs:
        r = RB + A * np.cos(2 * np.pi * z / P - th); V += [[r[i] * np.cos(th[i]), r[i] * np.sin(th[i]), z] for i in range(nth)]
    nz = len(zs); idx = lambda i, k: k * nth + (i % nth)
    for k in range(nz - 1):
        for i in range(nth):
            a, b, c, d = idx(i, k), idx(i + 1, k), idx(i + 1, k + 1), idx(i, k + 1); F += [(a, b, c), (a, c, d)]
    top = len(V); V.append([0, 0, length])
    for i in range(nth): F.append((top, idx(i, nz - 1), idx(i + 1, nz - 1)))
    # head: hexagon ring at the top (z = HEAD_H) and at the bottom (z = 0)
    rh = (HEAD_AF / 2) / np.cos((th + np.pi / 6) % (np.pi / 3) - np.pi / 6)
    h1 = len(V); V += [[rh[i] * np.cos(th[i]), rh[i] * np.sin(th[i]), HEAD_H] for i in range(nth)]
    h0 = len(V); V += [[rh[i] * np.cos(th[i]), rh[i] * np.sin(th[i]), 0.0] for i in range(nth)]
    for i in range(nth):
        j = (i + 1) % nth
        F += [(idx(i, 0), h1 + i, h1 + j), (idx(i, 0), h1 + j, idx(j, 0))]          # head top face (annulus), normal +z
        F += [(h1 + i, h0 + i, h0 + j), (h1 + i, h0 + j, h1 + j)]                    # head side
    return np.array(V), np.array(F)


def r_out(i, nth):
    """Outer radius at grid column i: four arms, each 3 nodes wide at R1, flanks one sector wide."""
    per = nth // NARM; m = i % per; m = min(m, per - m)
    return R1 if m <= 1 else R0


def nut_mesh(nth=32, nz=20, clearance=C, height=None, r1=None):
    """Tet body, local frame: axis z, z in [0, NUT_H], thread in phase with the bolt's when the local origin is on the bolt's.
    Returns V, T (positively oriented), and the grid shape."""
    assert nth % (NARM * 4) == 0
    height = NUT_H if height is None else height; r1 = R1 if r1 is None else r1
    th = np.arange(nth) * 2 * np.pi / nth; zs = np.linspace(0, height, nz + 1); NR = 3; R_MID = 0.0245
    V = np.zeros((nth, NR + 1, nz + 1, 3))
    for i in range(nth):
        ro = r1 if r_out(i, nth) == R1 else R0
        for k, z in enumerate(zs):
            rin = RB + clearance + A * np.cos(2 * np.pi * z / P - th[i])
            rr = [rin, R_MID, R_MID + 0.45 * (ro - R_MID), ro]
            for j in range(NR + 1): V[i, j, k] = [rr[j] * np.cos(th[i]), rr[j] * np.sin(th[i]), z]
    nid = lambda i, j, k: ((i % nth) * (NR + 1) + j) * (nz + 1) + k
    T = []
    for i in range(nth):
        for j in range(NR):
            for k in range(nz):
                c = [nid(i + p, j + q, k + r) for p in (0, 1) for q in (0, 1) for r in (0, 1)]
                for u, v in ((4, 6), (6, 2), (2, 3), (3, 1), (1, 5), (5, 4)): T.append([c[0], c[u], c[v], c[7]])
    V = V.reshape(-1, 3); T = np.array(T)
    vol = np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]])
    T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    vol = np.abs(vol) / 6
    return V, T, vol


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


def nut_pose(X, V0):
    """Rigid fit of the nut's vertices X to the rest mesh V0 (local frame). Returns angle about z (rad, in (-pi, pi]), the position
    of the nut's local origin (m), tilt of its axis (rad), rms residual (m)."""
    c0 = V0.mean(0); c = X.mean(0); H = (V0 - c0).T @ (X - c)
    U, S, Vt = np.linalg.svd(H); D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]); Rm = Vt.T @ D @ U.T
    org = c - Rm @ c0; res = np.sqrt((((V0 - c0) @ Rm.T + c - X) ** 2).sum(1).mean())
    return np.arctan2(Rm[1, 0] - Rm[0, 1], Rm[0, 0] + Rm[1, 1]), org, np.arccos(np.clip(Rm[2, 2], -1, 1)), res


def read_msh_nodes(path):
    L = open(path).read().split("\n"); i = L.index("$Nodes"); n = int(L[i + 1])
    return np.array([[float(v) for v in l.split()[1:4]] for l in L[i + 2:i + 2 + n]])


def surface_tris(T):
    """Boundary triangles of a tet mesh (outward for positively oriented tets)."""
    f = np.vstack([T[:, [1, 2, 3]], T[:, [0, 3, 2]], T[:, [0, 1, 3]], T[:, [0, 2, 1]]]); key = np.sort(f, axis=1)
    _, idx, cnt = np.unique(key, axis=0, return_index=True, return_counts=True)
    return f[idx[cnt == 1]]
