"""Layout and meshes of the page-turning task (metres; rig frame: z up, table z = 0, robot bases at x = +-0.2667, y = 0).

A thick open book lies on the table, spine along y at x = XS. The lower pages and the cover are one rigid block (static collider,
top at z = HB). On it lie the simulated leaves: NR on the right (+x) side, NL on the left. Every leaf is a thin shell PINNED along
its spine edge (one vertex row: a hinge binding), the pin lines staggered (FAN per leaf) so that the stack fans into a gutter GUT wide.
Leaf size PW (x) by PH (y): real size, 0.2 mm paper (160 g/m2)."""
import numpy as np

XS = -0.085                # spine line
Y0, PH = 0.27, 0.18        # leaves span y in [Y0, Y0 + PH]
PW = 0.12                  # leaf width (spine to fore-edge)
HB = 0.040                 # top of the rigid book block
NR, NL = 5, 3              # simulated leaves right / left
PITCH = 0.0004             # initial spacing of the leaves (d_hat = 2e-4)
GUT, FAN = 0.003, 0.001    # gutter between the two top leaves' pin lines; stagger of the pin lines per leaf
DIVE = 0.0005              # every leaf's pin line lies this far BELOW the leaf's plane (the leaf dives into the gutter over its first mesh row: a set crease)
GROOVE = 0.008             # the block is open (the gutter) within this distance of the spine line
HX, HYM = 0.004, 0.006     # mesh size across (x) and along (y) the spine
T_PAGE = 0.0002
NX, NY = int(round(PW / HX)), int(round(PH / HYM))
NV = (NX + 1) * (NY + 1)
NAMES = ["pR%d" % k for k in range(NR)] + ["pL%d" % k for k in range(NL)]      # pR{NR-1} is the top right leaf: the one to turn
TOP = NR - 1


def pin_x(name):
    side, k = name[1], int(name[2:])
    return XS + GUT / 2 + (NR - 1 - k) * FAN if side == "R" else XS - GUT / 2 - (NL - 1 - k) * FAN


def page_z(name): return HB + (int(name[2:]) + 1) * PITCH


def page_mesh(name):
    """V [(NX+1)(NY+1), 3] (id = i (NY+1) + j, i = 0 on the spine), F."""
    sg = 1.0 if name[1] == "R" else -1.0; x0 = pin_x(name); z = page_z(name)
    V = np.array([[x0 + sg * i * HX, Y0 + j * HYM, z - (DIVE if i == 0 else 0.0)] for i in range(NX + 1) for j in range(NY + 1)])
    F = []
    for i in range(NX):
        for j in range(NY):
            a, b, c, d = i * (NY + 1) + j, (i + 1) * (NY + 1) + j, (i + 1) * (NY + 1) + j + 1, i * (NY + 1) + j + 1
            tris = [(a, b, c), (a, c, d)] if (i + j) % 2 == 0 else [(a, b, d), (b, c, d)]
            F += [t if sg > 0 else t[::-1] for t in tris]
    return V, np.array(F)


def _box(x0, x1, y0, y1, h):
    nx, ny = max(int(round((x1 - x0) / h)), 1), max(int(round((y1 - y0) / h)), 1); xs, ys = np.linspace(x0, x1, nx + 1), np.linspace(y0, y1, ny + 1)
    V = [[x, y, HB] for x in xs for y in ys]; F = []
    for i in range(nx):
        for j in range(ny):
            a, b, c, d = i * (ny + 1) + j, (i + 1) * (ny + 1) + j, (i + 1) * (ny + 1) + j + 1, i * (ny + 1) + j + 1; F += [(a, b, c), (a, c, d)]
    n0 = len(V); V += [[x0, y0, 0], [x1, y0, 0], [x1, y1, 0], [x0, y1, 0]]; c = [0, nx * (ny + 1), nx * (ny + 1) + ny, ny]      # top corners in the same order
    for k in range(4):
        k2 = (k + 1) % 4; F += [(n0 + k, n0 + k2, c[k2]), (n0 + k, c[k2], c[k])]
    return np.array(V), np.array(F)


def block_mesh(h=0.01, margin=0.012):
    """The rigid book block (lower pages + cover): two boxes, left and right of the gutter, top faces gridded."""
    x0, x1 = XS - PW - NL * FAN - margin, XS + PW + NR * FAN + margin; y0, y1 = Y0 - 0.006, Y0 + PH + 0.006
    Va, Fa = _box(x0, XS - GROOVE, y0, y1, h); Vb, Fb = _box(XS + GROOVE, x1, y0, y1, h)
    return np.vstack([Va, Vb]), np.vstack([Fa, Fb + len(Va)]), (x0, x1, y0, y1)


def capsule(r, L, n=16, m=6):
    """Finger stand-in: axis along +x, the hemispherical tip's centre at the origin, the body extends to x = -L."""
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


def quat_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def sm(u):
    u = float(np.clip(u, 0, 1)); return u * u * (3 - 2 * u)


def cruise(a, ramp=0.15):
    a = float(np.clip(a, 0.0, 1.0)); v = 1.0 / (1.0 - ramp)
    if a < ramp: return 0.5 * v * a * a / ramp
    if a > 1.0 - ramp: return 1.0 - 0.5 * v * (1.0 - a) ** 2 / ramp
    return v * (a - 0.5 * ramp)
