"""Layout and meshes of the letter-into-envelope task (metres, rig frame: z up, table z = 0, robot bases at x = +-0.2667, y = 0).

The envelope STANDS on its closed long edge, clamped in a stand (the bottom CLAMP of both sheets is anchored), its sheets in
the x-z plane: the front sheet faces the robot (-y), the back sheet faces +y and carries the open flap, which leans back.
The mouth (the open long side) is on top. The letter hangs in the x-z plane above the mouth and is lowered in (-z).
Read by the scene generator (m) and the IK generator (cm)."""
import numpy as np

YC = 0.42                  # mid-plane of the pocket
W = 0.22                   # envelope length (x): the mouth's width
H = 0.112                  # envelope height (z): seam to lip
Z0 = 0.08                  # the bottom seam (the stand's top)
ZL = Z0 + H                # the lip
HM = 0.004                 # mesh size
G = 0.003                  # gap between the sheets away from the bottom seam
FLAP = 0.036               # flap length
FLAP_DEG = 25.0            # the flap leans back this far from vertical (rest shape)
FLARE, FLARE_H = 0.008, 0.016   # the front lip curls outward (-y) by FLARE over its top FLARE_H (rest shape)
CLAMP = 0.008              # both sheets are anchored up to this height above the seam
LW, LH = 0.20, 0.096       # letter: width (x), height (z)
Y_BACK, Y_FRONT = YC + G / 2, YC - G / 2
LETTER_Y = YC              # the letter's plane: mid-gap
LETTER_Z0 = ZL + 0.036     # the letter's bottom edge at the start (the flap's top is 3.26 cm above the lip, 1.5 cm behind)
LETTER_DY0 = 0.030         # the letter waits this far behind its insertion plane (+y) until the finger has opened the mouth
T_ENV, T_LET = 0.0002, 0.0003


def _quads(F, idx, i0, i1, k0, k1, flip, force=None):
    for i in range(i0, i1):
        for k in range(k0, k1):
            a, b, c, d = idx[(i, k)], idx[(i + 1, k)], idx[(i + 1, k + 1)], idx[(i, k + 1)]
            ac = force[(i, k)] if (force and (i, k) in force) else (i + k) % 2 == 0
            tris = [(a, b, c), (a, c, d)] if ac else [(a, b, d), (b, c, d)]
            for t in tris: F.append(t[::-1] if flip else t)


GUS = 0.015                # side gussets: each short side is closed by two strips GUS wide, folded OUTWARD (a bellows), each a wedge that widens from 0 at the bottom seam to GUS at the lip, so the front sheet can hinge forward about the seam (up to 2 GUS at the lip)


def envelope_mesh(flap=True):
    """One cloth mesh: back sheet (+ flap), front sheet, joined along the bottom seam and by a folded-in gusset on each short side.
    Returns dict: V, F, grids back[NX+1, NZ+1], front[NX+1, NZ+1] (bottom-row ids shared), flap[NX+1, NF+1] (row 0 = the back lip),
    fold[2, NZ+1] (gusset fold lines, row 0 = the corner seam vertex), anchor ids."""
    NX, NZ, NF = int(round(W / HM)), int(round(H / HM)), int(round(FLAP / HM))
    xs = -W / 2 + HM * np.arange(NX + 1); zs = Z0 + HM * np.arange(NZ + 1)
    V = []; back = {}; front = {}; fl = {}
    sm = lambda u: float(np.clip(u, 0, 1)) ** 2 * (3 - 2 * float(np.clip(u, 0, 1)))
    for i in range(NX + 1):
        for k in range(NZ + 1): back[(i, k)] = len(V); V.append([xs[i], YC + 0.5 * G * min(1.0, k / 2.0), zs[k]])
    for i in range(NX + 1):
        for k in range(NZ + 1):
            if k == 0: front[(i, k)] = back[(i, k)]; continue
            s = max(zs[k] - (ZL - FLARE_H), 0.0) / FLARE_H; side = sm(min(i, NX - i) / 5.0)
            front[(i, k)] = len(V); V.append([xs[i], YC - 0.5 * G * min(1.0, k / 2.0) - FLARE * s * s * side, zs[k] - 0.3 * FLARE * s * s * side])
    fold = {}
    for sd, i_e, sg in ((0, 0, -1.0), (1, NX, 1.0)):
        fold[(sd, 0)] = back[(i_e, 0)]
        for k in range(1, NZ + 1): fold[(sd, k)] = len(V); V.append([xs[i_e] + sg * GUS * k / NZ, YC, zs[k]])
    th = np.radians(FLAP_DEG)
    if flap:
        for i in range(NX + 1):
            fl[(i, 0)] = back[(i, NZ)]; p0 = np.array(V[back[(i, NZ)]])
            for m in range(1, NF + 1): fl[(i, m)] = len(V); V.append(list(p0 + m * HM * np.array([0.0, np.sin(th), np.cos(th)])))
    V = np.array(V); F = []
    _quads(F, back, 0, NX, 0, NZ, True); _quads(F, front, 0, NX, 0, NZ, False)
    if flap: _quads(F, fl, 0, NX, 0, NF, True)
    for sd, i_e in ((0, 0), (1, NX)):
        for sheet in (back, front):
            F.append((sheet[(i_e, 0)], sheet[(i_e, 1)], fold[(sd, 1)]))
            for k in range(1, NZ):
                a_, b_, c_, d_ = sheet[(i_e, k)], fold[(sd, k)], fold[(sd, k + 1)], sheet[(i_e, k + 1)]
                F += [(a_, b_, c_), (a_, c_, d_)]
    grid = lambda idx, n: np.array([[idx[(i, k)] for k in range(n + 1)] for i in range(NX + 1)])
    # anchored: the bottom CLAMP of everything, and the back sheet's two short edges (the stand's side rails); without the rails the back sheet,
    # a 11 cm paper cantilever (0.5 N/m at the lip), follows whatever the front sheet does through the gusset folds
    anchor = np.union1d(np.where(V[:, 2] <= Z0 + CLAMP + 1e-9)[0], [back[(i, k)] for i in (0, NX) for k in range(NZ + 1)])
    return dict(V=V, F=np.array(F), back=grid(back, NZ), front=grid(front, NZ), flap=grid(fl, NF) if flap else None, anchor=anchor, xs=xs, zs=zs,
                fold=np.array([[fold[(sd, k)] for k in range(NZ + 1)] for sd in (0, 1)]))


def letter_mesh():
    """Flat sheet in the x-z plane at y = LETTER_Y, bottom edge at LETTER_Z0. Returns V, F, grid[NX+1, NZ+1]."""
    NX, NZ = int(round(LW / HM)), int(round(LH / HM))
    V = []; idx = {}
    for i in range(NX + 1):
        for k in range(NZ + 1): idx[(i, k)] = len(V); V.append([-LW / 2 + HM * i, LETTER_Y, LETTER_Z0 + HM * k])
    F = []; _quads(F, idx, 0, NX, 0, NZ, False)
    return np.array(V), np.array(F), np.array([[idx[(i, k)] for k in range(NZ + 1)] for i in range(NX + 1)])


def capsule(r, L, n=16, m=6):
    """Finger stand-in: axis along +x from the origin (the hemispherical tip's centre is at x = 0, the body extends to -L)."""
    V = [[r, 0, 0]]; rings = []
    for a in range(1, m + 1):
        ph = 0.5 * np.pi * a / m; rings.append((r * np.cos(ph), r * np.sin(ph)))
    rings += [(-L * j / 6.0, r) for j in range(1, 7)]
    for x, rr in rings:
        for b in range(n): V.append([x, rr * np.cos(2 * np.pi * b / n), rr * np.sin(2 * np.pi * b / n)])
    V.append([-L, 0, 0]); V = np.array(V); F = []
    for b in range(n): F.append([0, 1 + b, 1 + (b + 1) % n])
    for j in range(len(rings) - 1):
        for b in range(n):
            p, q = 1 + j * n + b, 1 + j * n + (b + 1) % n; F += [[p, p + n, q + n], [p, q + n, q]]
    last = 1 + (len(rings) - 1) * n
    for b in range(n): F.append([len(V) - 1, last + (b + 1) % n, last + b])
    return V, np.array(F)


def write_obj(path, V, F):
    with open(path, "w") as f:
        for p in V: f.write("v %.9g %.9g %.9g\n" % tuple(p))
        for t in F: f.write("f %d %d %d\n" % tuple(int(i) + 1 for i in t))


def write_msh(path, V, T):
    with open(path, "w") as f:
        f.write("$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$Nodes\n%d\n" % len(V))
        for i, p in enumerate(V): f.write("%d %.9g %.9g %.9g\n" % (i + 1, *p))
        f.write("$EndNodes\n$Elements\n%d\n" % len(T))
        for i, t in enumerate(T): f.write("%d 4 2 0 1 %d %d %d %d\n" % (i + 1, *(t + 1)))
        f.write("$EndElements\n")


def quat_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
