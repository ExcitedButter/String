"""Sewing (running stitch through pre-made eyelets): shared geometry, meshes and the motion plan. New research code outside the repository.
Units: the PLAN and the IK are in centimetres (rig frame, z up, robot bases on the x axis); meshes are written in metres.

Layout (cm).  The cloth frame is the plane x = 0 (the y-z plane).  Panel A (back layer, x = -GAPX/2) spans y 28.5..40.5, panel B (front layer,
x = +GAPX/2) spans y 35.5..47.5; both span z 1.5..31.5.  They overlap for 5 cm (y 35.5..40.5): the seam allowance.  The seam line is the
vertical line y = 38; NH pre-made round holes (eyelets) of diameter HOLE_D go through BOTH layers at z = HZ[i], pitch PITCH.
The right hand works on the front (+x), the left hand on the back (-x).  The needle is TWIN-POINTED with the eye in the middle (the kind used
for frame work with one hand on each side), so it is never turned round: it lies along x all the time and each hand always holds its own half.
The thread hangs from the eye; its other end carries a square stopper plate (the knot).

Scale (stated): about 4-5x.  Needle 5 mm x 140 mm, thread 2.4 mm square, eyelets 14 mm, pitch 25 mm, stopper 19 x 19 x 4.5 mm."""
import numpy as np

# ---------------------------------------------------------------- geometry (cm)
HY = 38.0; ZC = 23.5; NH = 4; PITCH = 2.5
HZ = [ZC + (i - (NH - 1) / 2) * PITCH for i in range(NH)]            # hole 1 is the lowest; sewing goes upward
HOLE_D = 1.4; GAPX = 0.2
A_Y = (28.5, 40.5); B_Y = (35.5, 47.5); P_Z = (1.5, 31.5)
H_FINE, H_COARSE = 0.25, 0.5; FINE_Y = (35.0, 41.0); FINE_Z = (16.5, 30.5)
NEEDLE_L, NEEDLE_D = 14.0, 0.5
TH_A, TH_CELL = 0.12, 0.15                                           # thread: 2 x 2 cells of TH_A across, cells TH_CELL long
STOP_N, STOP_K = 8, 3                                                # stopper: (2 STOP_N)^2 cells of TH_A, STOP_K cells thick
PINCH = 5.5                                                          # pinch point on the needle, from its centre (each hand on its own half)
AIM = 0.15                                                           # needle axis above the hole centre (the thread hangs from the eye's lower side)
FPS = 50


NEEDLE_TP = 1.6                                                      # cm: taper length at each end
NEEDLE_SQ = False                                                    # True: square section (flat faces), across flats NEEDLE_D
TOGGLE = None                                                        # dict(l_up cm, bar_n cells across, bar_l cells long): a T-bar on the thread (the knot substitute)


def configure(geom):
    """override the module's geometry constants (HOLE_D, NEEDLE_D, AIM, TH_A, TH_CELL, TOGGLE ...) from a plan's "geom" dict"""
    g = globals()
    for k, v in (geom or {}).items():
        assert k in g, k; g[k] = v


def hole_centres():
    return np.array([[0.0, HY, z] for z in HZ])


# ---------------------------------------------------------------- meshes
def panel_mesh(yr, x):
    """Delaunay cloth panel in the plane x: fine lattice near the seam, coarse elsewhere, a ring of vertices on every eyelet rim.
    Returns V [n,3] (cm), F, rim vertex ids per hole."""
    from scipy.spatial import Delaunay
    r = HOLE_D / 2; pts = []
    ys = np.arange(yr[0], yr[1] + 1e-9, H_COARSE); zs = np.arange(P_Z[0], P_Z[1] + 1e-9, H_COARSE)
    fy0, fy1 = max(FINE_Y[0], yr[0]), min(FINE_Y[1], yr[1])
    inf = lambda y, z: fy0 - 1e-9 <= y <= fy1 + 1e-9 and FINE_Z[0] - 1e-9 <= z <= FINE_Z[1] + 1e-9
    for y in ys:
        for z in zs:
            if not inf(y, z): pts.append((y, z))
    for y in np.arange(fy0, fy1 + 1e-9, H_FINE):
        for z in np.arange(FINE_Z[0], FINE_Z[1] + 1e-9, H_FINE): pts.append((y, z))
    pts = np.array(pts); keep = np.ones(len(pts), bool)
    for hz in HZ: keep &= np.hypot(pts[:, 0] - HY, pts[:, 1] - hz) > r + 0.6 * H_FINE
    pts = pts[keep]; nring = 18; rims = []
    for hz in HZ:
        t = (np.arange(nring) + 0.5) * 2 * np.pi / nring; rims.append(len(pts) + np.arange(nring)); pts = np.vstack([pts, np.c_[HY + r * np.cos(t), hz + r * np.sin(t)]])
    tri = Delaunay(pts).simplices; e1, e2 = pts[tri[:, 1]] - pts[tri[:, 0]], pts[tri[:, 2]] - pts[tri[:, 0]]; ar = 0.5 * (e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0])
    tri[ar < 0] = tri[ar < 0][:, [0, 2, 1]]; tri = tri[np.abs(ar) > 1e-9]; cen = pts[tri].mean(1); ok = np.ones(len(tri), bool)
    for hz in HZ: ok &= np.hypot(cen[:, 0] - HY, cen[:, 1] - hz) > 0.97 * r
    tri = tri[ok]; assert len(np.unique(tri)) == len(pts)
    e1, e2 = pts[tri[:, 1]] - pts[tri[:, 0]], pts[tri[:, 2]] - pts[tri[:, 0]]; area = 0.5 * np.abs(e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0]).sum()
    exact = (yr[1] - yr[0]) * (P_Z[1] - P_Z[0]) - NH * 0.5 * nring * r * r * np.sin(2 * np.pi / nring); assert abs(area - exact) < 1e-6, (area, exact)
    V = np.c_[np.full(len(pts), x), pts[:, 0], pts[:, 1]]
    return V, tri, rims


def voxel_tets(cells, h):
    """cells: integer (i,j,k) list; h: spacing (3). Kuhn 6-tet split (consistent across neighbours). Returns V, T, node dict {(i,j,k): id}."""
    node = {}; V = []; T = []
    def nid(c):
        if c not in node: node[c] = len(V); V.append([c[0] * h[0], c[1] * h[1], c[2] * h[2]])
        return node[c]
    for (i, j, k) in cells:
        c = [nid((i + p, j + q, k + r)) for p in (0, 1) for q in (0, 1) for r in (0, 1)]
        for u, v in ((4, 6), (6, 2), (2, 3), (3, 1), (1, 5), (5, 4)): T.append([c[0], c[u], c[v], c[7]])
    V = np.array(V, float); T = np.array(T); vol = np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]]); T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    return V, T, node


def thread_mesh(L):
    """Thread hanging along -z from the origin (its top end face centre), with the stopper plate at the bottom. cm.
    Returns V, T, centre-line node ids from the top (eye end) to the bottom, ids of the stopper nodes."""
    nk = int(round(L / TH_CELL)); cells = [(i, j, k) for i in (-1, 0) for j in (-1, 0) for k in range(nk)]
    cells += [(i, j, k) for i in range(-STOP_N, STOP_N) for j in range(-STOP_N, STOP_N) for k in range(nk, nk + STOP_K)]
    V, T, node = voxel_tets(cells, (TH_A, TH_A, -TH_CELL))
    cl = np.array([node[(0, 0, k)] for k in range(nk + STOP_K + 1)]); stop = np.array([v for c, v in node.items() if c[2] >= nk])
    return V, T, cl, stop, nk


def thread_mesh_toggle(L):
    """Thread with a TOGGLE BAR (the physical knot substitute, like the T-bar of a tag fastener).  Rest shape, cm, origin = top end face centre:
    the upper thread hangs along -z from the eye and runs straight into the END of a thicker bar (also along -z); the lower thread leaves
    the bar's MIDDLE sideways (+y) and carries the stopper plate at its far end.  Pulled from the needle the bar goes through an eyelet
    lengthwise; pulled from the seam side the load acts at its middle and it lies across the eyelet.
    Returns V, T, centre-line node ids (eye end -> stopper), stopper node ids, index of the first stopper node in the centre line, (bar start, middle, end) indices."""
    h = TH_A; nb = TOGGLE["bar_n"] // 2; nl_b = TOGGLE["bar_l"]; km = int(round(TOGGLE["l_up"] / h)); kt = km - nl_b // 2; nl = int(round((L - TOGGLE["l_up"]) / h)) - nb
    cells = set((i, j, k) for i in (-1, 0) for j in (-1, 0) for k in range(kt))
    cells |= set((i, j, k) for i in range(-nb, nb) for j in range(-nb, nb) for k in range(kt, kt + nl_b))
    cells |= set((i, j, k) for i in range(nb, nb + nl) for j in (-1, 0) for k in (km - 1, km))
    cells |= set((i, j, k) for i in range(nb + nl, nb + nl + STOP_K) for j in range(-STOP_N, STOP_N) for k in range(km - STOP_N, km + STOP_N))
    V, T, node = voxel_tets(sorted(cells), (h, h, -h)); V = V[:, [1, 0, 2]]                         # voxel i -> world y, j -> world x, k -> -z
    vol = np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]]); T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    path = [(0, 0, k) for k in range(km + 1)] + [(i, 0, km) for i in range(1, nb + nl + STOP_K + 1)]
    cl = np.array([node[c] for c in path]); stop = np.array([v for c, v in node.items() if c[0] >= nb + nl])
    return V, T, cl, stop, len(path) - 1 - STOP_K, (kt, km, kt + nl_b)


def needle_mesh(nseg=56, nrim=8):
    """Twin-pointed needle along x, centred at the origin (the eye): tet rod, stations along x, a centre node + nrim rim nodes each. cm.
    Returns V, T, id of the rim node under the eye (-z side of the centre station), ids of the axis nodes."""
    xs = np.linspace(-NEEDLE_L / 2, NEEDLE_L / 2, nseg + 1); R = NEEDLE_D / 2; tp = NEEDLE_TP                 # taper over the last tp cm to a blunt 0.3 R point
    rs = R * np.clip(0.3 + 0.7 * (NEEDLE_L / 2 - np.abs(xs)) / tp, 0.3, 1.0); V = []
    for x, r in zip(xs, rs):
        V.append([x, 0, 0])
        if NEEDLE_SQ: V += [[x, r * yy, r * zz] for yy, zz in ((0, -1), (1, -1), (1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1))]           # flat faces; rim node 0 is the middle of the -z face
        else: V += [[x, r * np.sin(2 * np.pi * j / nrim), -r * np.cos(2 * np.pi * j / nrim)] for j in range(nrim)]     # rim node 0 is at -z
    V = np.array(V); m = nrim + 1; T = []
    for s in range(nseg):
        for j in range(nrim):
            a0, b0, c0 = s * m, s * m + 1 + j, s * m + 1 + (j + 1) % nrim; a1, b1, c1 = a0 + m, b0 + m, c0 + m
            w = sorted([(a0, a1), (b0, b1), (c0, c1)]); lo = [p[0] for p in w]; hi = [p[1] for p in w]
            T += [[lo[0], lo[1], lo[2], hi[0]], [lo[1], lo[2], hi[0], hi[1]], [lo[2], hi[0], hi[1], hi[2]]]
    T = np.array(T); vol = np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]]); assert np.abs(vol).min() > 1e-9
    T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    return V, T, (nseg // 2) * m + 1, np.arange(nseg + 1) * m


def box_tets(lx, ly, lz, nx, ny, nz):
    cells = [(i, j, k) for i in range(nx) for j in range(ny) for k in range(nz)]; V, T, _ = voxel_tets(cells, (lx / nx, ly / ny, lz / nz))
    return V - [lx / 2, ly / 2, lz / 2], T


def tet_surface(T):
    f = np.vstack([T[:, [0, 2, 1]], T[:, [0, 1, 3]], T[:, [0, 3, 2]], T[:, [1, 2, 3]]]); s = np.sort(f, axis=1)
    _, i, c = np.unique(s, axis=0, return_index=True, return_counts=True)
    return f[i[c == 1]]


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


# ---------------------------------------------------------------- the plan
def minjerk(u): return u * u * u * (10 - 15 * u + 6 * u * u)
def cruise(u, r=0.15):
    """constant speed with short smooth ends (trapezoid of ramp fraction r)"""
    u = np.clip(u, 0, 1); v = 1.0 / (1 - r)
    return np.where(u < r, 0.5 * v * u * u / r, np.where(u > 1 - r, 1 - 0.5 * v * (1 - u) ** 2 / r, v * (u - r / 2)))


DEFAULTS = dict(thread_l=17.0, x0=9.0, slack=0.6, v_push=4.0, v_pull=5.0, low=0.4, gap=0.9, gap_open=1.9, t_close=0.5, t_lift=0.3, t_both=0.2, t_transfer=1.2,
                ret=4.0, settle=1.5, pull=2.5, v_test=0.5, hold=1.0, passes=NH, test_held=False, gtest=False, grasp="along", palm="up", yaw=60.0, xi=1.3, clr=0.03, over=0.2, base=None, pinch=PINCH, tip_touch=False, pull_extra=(0.0, 0.0, 0.0, 0.0))


def make_plan(**kw):
    """Per-frame targets (cm): needle centre C, for each hand the pinch point X and the thumb gap G, who holds the needle, the pull-test offset.
    State variables are interpolated segment by segment.  hold[f]: 'W' static (before the first grasp), 'R', 'L', or 'N' (released, free)."""
    o = dict(DEFAULTS); o.update(kw); P = o["pinch"]; G, O, LOW = o["gap"], o["gap_open"], o["low"]; npass = o["passes"]
    aim = lambda i: np.array([0.0, HY, HZ[i] + AIM])
    st = {"C": aim(0) + [o["x0"], 0, 0]}; st["XR"] = st["C"] + [P, 0, -LOW]; st["XL"] = aim(0) + [-P, 0, -LOW]; st["GR"] = O; st["GL"] = O; st["D"] = 0.0
    rec = {k: [np.array(v, float)] for k, v in st.items()}; hold = ["W"]; phases = []; cur = {"h": "W"}
    def seg(name, dur, prof=cruise, h=None, **tg):
        n = max(int(round(dur * FPS)), 1); f0 = len(hold); a0 = {k: np.array(st[k], float) for k in st}
        for i in range(1, n + 1):
            u = float(prof(i / n))
            for k in st: rec[k].append(a0[k] + u * (np.array(tg[k], float) - a0[k]) if k in tg else a0[k])
            hold.append(cur["h"])
        for k in tg: st[k] = np.array(tg[k], float)
        if h is not None: cur["h"] = h
        phases.append(dict(name=name, start=f0, end=len(hold) - 1))
    sgn = {"R": 1.0, "L": -1.0}; ev = {}
    seg("lead", 0.3)
    seg("lift0", o["t_lift"], XR=st["XR"] + [0, 0, LOW]); seg("close0", o["t_close"], GR=G); ev["f_grasp0"] = len(hold) - 1; cur["h"] = "R"; seg("settle0", 0.3)
    if o["gtest"]:
        # GRASP TEST: the right hand takes the needle, holds it free for 3 s, then pushes its tip 8 mm into a spring-held block (about 1 N), holds, backs off
        seg("hold3", 3.0); c1 = st["C"] - [0.8, 0, 0]; seg("poke", 2.0, C=c1, XR=c1 + [P, 0, 0]); seg("pokehold", 1.0); c0 = c1 + [0.8, 0, 0]; seg("back", 1.0, C=c0, XR=c0 + [P, 0, 0]); seg("end", 0.5)
        ev["f_release"] = len(hold); ev["f_unclamp"] = len(hold) - 1
        out = {k: np.array(v) for k, v in rec.items()}; out.update(hold=np.array(hold), phases=phases, events=ev, X_taut=[], options=o, last_holder="R"); return out
    S, V = "R", "L"; X_taut = []
    for i in range(npass):
        s, v = sgn[S], sgn[V]; p = "%d" % (i + 1)
        c1 = aim(i); seg("push" + p, o["x0"] / o["v_push"], C=c1, **{"X" + S: c1 + [s * P, 0, 0]})
        seg("lift" + p, o["t_lift"], **{"X" + V: st["X" + V] + [0, 0, LOW]}); seg("close" + p, o["t_close"], **{"G" + V: G})
        f_a = len(hold); seg("both" + p, o["t_both"]); ev["switch%d" % (i + 1)] = (f_a, len(hold) - 1, S, V); cur["h"] = V
        seg("open" + p, o["t_close"], **{"G" + S: O}); seg("lower" + p, o["t_lift"], **{"X" + S: st["X" + S] - [0, 0, LOW]})
        # the thread from the stopper at hole 1 to hole i+1 uses i * (pitch + layer crossing) + one crossing; the rest reaches from the cloth to the eye
        xt = o["thread_l"] - i * (PITCH + 0.3) - 0.3 - o["slack"] + o["pull_extra"][i]; X_taut.append(xt)
        c2 = c1 + [v * xt, 0, 0]; seg("pull" + p, xt / o["v_pull"], C=c2, **{"X" + V: c2 + [v * P, 0, 0], "X" + S: st["X" + S] + [s * o["ret"], 0, 0]})     # the hand that let go backs away from the cloth
        if i < npass - 1:
            c3 = aim(i + 1) + [v * o["x0"], 0, 0]
            seg("move" + p, o["t_transfer"], prof=minjerk, C=c3, **{"X" + V: c3 + [v * P, 0, 0], "X" + S: aim(i + 1) + [s * P, 0, -LOW]})
        S, V = V, S
    H = S                                                             # the hand that holds the needle after the last pull
    if o["test_held"]:
        # the pull test is made while the last hand still holds the needle at the taut position (it stands in for tying off: nothing here can tie a knot);
        # only afterwards the needle is let go and the seam is watched with the thread end free
        seg("hold", 0.5); ev["f_unclamp"] = len(hold) - 1 - int(0.25 * FPS)
        seg("test", o["pull"] / o["v_test"], D=o["pull"]); seg("final", o["hold"]); ev["f_release"] = len(hold); cur["h"] = "N"
        seg("release", o["t_close"], **{"G" + H: O}); seg("drop", o["t_lift"], **{"X" + H: st["X" + H] - [0, 0, 1.0 * np.sign(LOW)]})
        seg("retreat", 1.0, prof=minjerk, **{"X" + H: st["X" + H] + [sgn[H] * 4.0, 0, -3.0 * np.sign(LOW)]}); seg("free", o["settle"])
    else:
        seg("hold", 0.3); ev["f_release"] = len(hold); cur["h"] = "N"
        seg("release", o["t_close"], **{"G" + H: O}); seg("drop", o["t_lift"], **{"X" + H: st["X" + H] - [0, 0, 1.0 * np.sign(LOW)]})
        seg("retreat", 1.0, prof=minjerk, **{"X" + H: st["X" + H] + [sgn[H] * 4.0, 0, -3.0 * np.sign(LOW)]}); seg("settle", o["settle"])
        ev["f_unclamp"] = len(hold) - 1 - int(0.5 * FPS)
        seg("test", o["pull"] / o["v_test"], D=o["pull"]); seg("final", o["hold"])
    out = {k: np.array(v) for k, v in rec.items()}; out.update(hold=np.array(hold), phases=phases, events=ev, X_taut=X_taut, options=o, last_holder=H)
    return out
