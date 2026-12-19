"""Necklace on a mannequin neck: shared geometry (metres unless said), layout, tab path and solver block. New research code outside the repository.

Layout (rig frame, z up, table z = 0, robot bases at x = +-26.67 cm, y = 0):
  tray   an open box: floor at z = ZF, a rim, and two finger wells (pockets through the floor) under the necklace's two grip tabs
  bust   a static mannequin bust seen from behind (its back faces the robot): shoulder dome + neck stub, no head
  necklace  ONE tet body: cord (3 mm square rod) lying in the tray as an open loop, a grip tab at each end, a RING on the left end
            (flat, hole axis vertical) and an open HOOK on the right end (U in the vertical plane, opening upward-back).
Scale: clasp about 4x a real one (ring 20 mm hole / 28 mm outside, 4 x 6 mm wire; hook 4 mm square wire, channel 10 mm), cord 3 mm, neck 84 mm diameter (0.7x)."""
import numpy as np

P = dict(                       # centimetres
    yt=20.0, zf=9.0, xt=4.5,    # tab line in the tray, tray floor height, |x| of the tab centres in the tray
    xs=6.0, rho=2.5,            # loop: straight to |x| = xs, semicircles of radius rho
    yn=34.5, Rn=4.2, ztop=19.5, zdome=11.5, dome=(12.0, 7.0, 5.0),
    zc_off=-3.0,                # clasp height relative to the neck top
    behind=2.9,                 # tab plane to the neck's back surface
    zcar=24.5, xw=13.0, gap=0.6, gap_open=1.6,
)
CLEAR0 = 0.0004                 # m: clasp underside above the tray floor at the start
SEC = dict(stem=(0.002, 0.004), tab=(0.002, 0.004), cord=(0.0015, 0.0015), hook=(0.002, 0.002))
RING_RI, RING_RO, RING_H, RING_N = 0.010, 0.014, 0.003, 44
TAB_HALF, STEM, TRANS, SHANK, HOOK_R, TIP = 0.006, 0.008, 0.004, 0.016, 0.007, 0.006
import os as _os
GATE_ON = _os.environ.get("NK_GATE", "") == "1"     # spring-gate clasp variant: bigger ring, longer shank and tip, a thin flexure strip closing the mouth
if GATE_ON: RING_RI, RING_RO, RING_N, SHANK, TIP = 0.014, 0.018, 56, 0.024, 0.009
GATE_ROOT, GATE_TOP, GATE_Z, GATE_NL = (0.010, 0.012), (0.0054, 0.0068), 0.0116, 6     # m from xb: root cell on the shank, free end under the tip; top height above the shank axis
DS = 0.002
GATES = {}
# clasp kinematics (m), from the tab centres: ring centre at a = RING_A along the ring tab's axis; hook inner apex at HOOK_IN, outer apex HOOK_OUT, tip end HOOK_TIP
RING_A = TAB_HALF + STEM + RING_RO
HOOK_IN, HOOK_OUT, HOOK_TIPA = TAB_HALF + SHANK + HOOK_R - 0.002, TAB_HALF + SHANK + HOOK_R + 0.002, TAB_HALF + SHANK - TIP
SEAT = RING_A + RING_RI + HOOK_IN            # tab-to-tab distance at which the ring's far arc touches the hook's inner apex
INSERT = RING_A - RING_RI + 0.003 + HOOK_OUT  # tab-to-tab distance for passing the hook through the hole (3 mm from the hole's near edge)


def _transport(Pts, e2):
    n = len(Pts); T = np.gradient(Pts, axis=0); T /= np.linalg.norm(T, axis=1)[:, None]; E2 = np.zeros((n, 3)); e2 = e2 - (e2 @ T[0]) * T[0]; E2[0] = e2 / np.linalg.norm(e2)
    for k in range(1, n):
        ax = np.cross(T[k - 1], T[k]); s = np.linalg.norm(ax); c = T[k - 1] @ T[k]; v = E2[k - 1]
        if s > 1e-12:
            ax /= s; ang = np.arctan2(s, c); v = v * np.cos(ang) + np.cross(ax, v) * np.sin(ang) + ax * (ax @ v) * (1 - np.cos(ang))
        v = v - (v @ T[k]) * T[k]; E2[k] = v / np.linalg.norm(v)
    return T, E2


def default_gate(hexes, owner, d):
    """flexure gate: rooted on the shank's top face (one 2 mm cell, full width), leaning toward the apex, its free end 0.4 mm under the tip bar and overlapping it,
    so it swings inward (toward the apex) freely and is stopped by the tip when pushed outward"""
    xb = d["xb"]; z0 = SEC["hook"][1]; ys = (-SEC["hook"][0], 0.0, SEC["hook"][0])
    def node(l, a_, b_):
        u = l / GATE_NL; x0 = GATE_ROOT[1] + u * (GATE_TOP[1] - GATE_ROOT[1]); x1 = GATE_ROOT[0] + u * (GATE_TOP[0] - GATE_ROOT[0])
        return np.array([xb + (x0 if a_ == 0 else x1), ys[b_], z0 + u * (GATE_Z - z0)])
    for l in range(GATE_NL):
        for b_ in range(2):
            hexes.append([node(l + i, j, b_ + k) for i in (0, 1) for j in (0, 1) for k in (0, 1)]); owner.append(("gate", l))


def necklace_mesh(p=P, gate="auto"):
    if isinstance(gate, str): gate = default_gate if GATE_ON else None
    """Returns V [n,3] (m, tray frame: origin at the midpoint between the tab centres, mid-plane z = 0, +y away from the robot), T [m,4], info."""
    xt, xs, rho = p["xt"] * 0.01, p["xs"] * 0.01, p["rho"] * 0.01
    # ---- centre line, from the ring's outer surface (left) round the loop to the hook's tip (right)
    x_att = -(xt - TAB_HALF - STEM); pieces = []; cat = []
    def line(a, b, c): pieces.append(("line", np.array(a, float), np.array(b, float))); cat.append(c)
    def arc(fn, L, c): pieces.append(("arc", fn, L)); cat.append(c)
    line((x_att, 0, 0), (-(xt - TAB_HALF), 0, 0), "stem"); line((-(xt - TAB_HALF), 0, 0), (-(xt + TAB_HALF), 0, 0), "tabL"); line((-(xt + TAB_HALF), 0, 0), (-(xt + TAB_HALF + TRANS), 0, 0), "trans")
    line((-(xt + TAB_HALF + TRANS), 0, 0), (-xs, 0, 0), "cord")
    arc(lambda u: np.array([-xs + rho * np.cos(-np.pi / 2 - np.pi * u), rho + rho * np.sin(-np.pi / 2 - np.pi * u), 0]), np.pi * rho, "cord")
    line((-xs, 2 * rho, 0), (xs, 2 * rho, 0), "cord")
    arc(lambda u: np.array([xs + rho * np.cos(np.pi / 2 - np.pi * u), rho + rho * np.sin(np.pi / 2 - np.pi * u), 0]), np.pi * rho, "cord")
    line((xs, 0, 0), (xt + TAB_HALF + TRANS, 0, 0), "cord"); line((xt + TAB_HALF + TRANS, 0, 0), (xt + TAB_HALF, 0, 0), "trans"); line((xt + TAB_HALF, 0, 0), (xt - TAB_HALF, 0, 0), "tabR")
    xb = xt - TAB_HALF - SHANK; line((xt - TAB_HALF, 0, 0), (xb, 0, 0), "hook")
    arc(lambda u: np.array([xb - HOOK_R * np.sin(np.pi * u), 0, HOOK_R - HOOK_R * np.cos(np.pi * u)]), np.pi * HOOK_R, "hook")
    line((xb, 0, 2 * HOOK_R), (xb + TIP, 0, 2 * HOOK_R), "hook")
    Pts = []; C = []
    for (kind, a, b), c in zip(pieces, cat):
        L = np.linalg.norm(b - a) if kind == "line" else b; m = max(int(round(L / DS)), 1)
        for i in range(m):
            u = i / m; Pts.append(a + u * (b - a) if kind == "line" else a(u)); C.append(c)
    Pts.append(np.array([xb + TIP, 0, 2 * HOOK_R])); C.append("hook"); Pts = np.array(Pts); ns = len(Pts)
    T_, E2 = _transport(Pts, np.array([0, 0, 1.0])); E1 = np.cross(E2, T_)
    # section half sizes: a boundary section takes the larger of its two neighbours; the transition tapers
    size = {"stem": SEC["stem"], "tabL": SEC["tab"], "tabR": SEC["tab"], "cord": SEC["cord"], "hook": SEC["hook"]}
    H = np.zeros((ns, 2)); k = 0
    while k < ns:
        if C[k] == "trans":
            j = k
            while j < ns and C[j] == "trans": j += 1
            a_ = np.array(size[C[k - 1]]); b_ = np.array(size[C[j]])
            for i in range(k, j): H[i] = a_ + (i - k) / (j - k) * (b_ - a_)
            k = j
        else:
            H[k] = size[C[k]]
            if k > 0 and C[k - 1] != "trans" and C[k - 1] != C[k]: H[k] = np.maximum(size[C[k - 1]], size[C[k]])
            k += 1
    rail = p.get("rail", 0.0) * 0.01          # grip rails: the tab is thicker by `rail` per side at its two ends (|a| >= 4 mm), so a finger sits on two lines 8 mm apart
    if rail > 0:
        for k in range(ns):
            if abs(Pts[k, 2]) < 1e-9 and abs(Pts[k, 1]) < 1e-9 and 0.0039 <= abs(abs(Pts[k, 0]) - xt) <= TAB_HALF + 1e-6: H[k, 0] += rail
    S = np.zeros((ns, 3, 3, 3))
    for k in range(ns):
        for i in range(3):
            for j in range(3): S[k, i, j] = Pts[k] + (i - 1) * H[k, 0] * E1[k] + (j - 1) * H[k, 1] * E2[k]
    # ---- ring (polar grid in the x-y plane), centre left of the attachment point
    rc = np.array([x_att + RING_RO, 0, 0]); rr = [RING_RI, (RING_RI + RING_RO) / 2, RING_RO]; dth = 2 * np.pi / RING_N
    ring_node = lambda ir, m, iz: rc + np.array([rr[ir] * np.cos(m * dth), rr[ir] * np.sin(m * dth), (iz - 1) * RING_H])
    m0 = RING_N // 2                     # theta = pi
    for i in range(3):
        for j in range(3): S[0, i, j] = ring_node(2, m0 - (1 - i), j)        # i = 0 -> +y side (theta = pi - dth)
    hexes = []; owner = []
    for k in range(ns - 1):
        for i in range(2):
            for j in range(2):
                hexes.append([S[k + a, i + b, j + c] for a in (0, 1) for b in (0, 1) for c in (0, 1)]); owner.append(("sweep", k))
    for m in range(RING_N):
        for ir in range(2):
            for iz in range(2):
                hexes.append([ring_node(ir + a, m + b, iz + c) for a in (0, 1) for b in (0, 1) for c in (0, 1)]); owner.append(("ring", m))
    if gate is not None: gate(hexes, owner, dict(xb=xb, xt=xt))
    hexes = np.array(hexes)                                                   # [nh, 8, 3], corner index = 4a + 2b + c
    key = np.round(hexes.reshape(-1, 3) * 1e8).astype(np.int64); _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    V = hexes.reshape(-1, 3)[first]; G = inv.reshape(-1, 8); nv = len(V); cen = hexes.mean(1); V = np.vstack([V, cen])
    faces = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]; T = []
    for h in range(len(G)):
        g = G[h]; c = nv + h
        for f in faces:
            q = [g[i] for i in f]; r = int(np.argmin(q)); q = q[r:] + q[:r]                 # diagonal from the smallest global index: conforming across hexes
            T.append([q[0], q[1], q[2], c]); T.append([q[0], q[2], q[3], c])
    T = np.array(T); vol = np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]]); T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    assert np.abs(vol).min() > 1e-13, np.abs(vol).min()
    from scipy.spatial import cKDTree
    tree = cKDTree(V[:nv]); sid = np.array([[[tree.query(S[k, i, j])[1] for j in range(3)] for i in range(3)] for k in range(ns)])
    C = np.array(C); own_k = np.array([o[1] if o[0] == "sweep" else -1 for o in owner])
    def group(name):
        ks = np.where(C == name)[0]; ks = np.r_[ks, ks[-1] + 1] if name in ("tabL", "tabR") else ks
        ids = set(sid[ks].ravel().tolist()); ids |= set((nv + np.where(np.isin(own_k, ks[:-1]))[0]).tolist()); return np.array(sorted(ids)), ks
    tabL, kL = group("tabL"); tabR, kR = group("tabR")
    ring_ids = np.unique(G[[i for i, o in enumerate(owner) if o[0] == "ring"]]); hook_k = np.where(C == "hook")[0]
    info = dict(n_sections=ns, centre=sid[:, 1, 1], cat=C, tabL=tabL, tabR=tabR, ring=ring_ids, hook=np.unique(sid[hook_k]), ring_centre=rc, sid=sid, n_corner=nv,
                cord_len=float(np.sum(np.linalg.norm(np.diff(Pts[np.where(C == "cord")[0]], axis=0), axis=1))), pts=Pts,
                gate=np.unique(G[[i for i, o in enumerate(owner) if o[0] == "gate"]]) if gate is not None else np.zeros(0, int))
    if gate is not None:
        gi = info["gate"]; info["gate_top"] = gi[V[gi][:, 2] > GATE_Z - 1e-6]; info["tip_end"] = sid[-1].ravel()
    return V, T, info


def heightfield(xs, ys, Hc):
    """closed triangle surface of a block whose top is piecewise constant: cell (i, j) spans xs[i]..xs[i+1] x ys[j]..ys[j+1] with top Hc[i, j]; base at z = 0."""
    V = []; F = []
    def quad(a, b, c, d):
        n = len(V); V.extend([a, b, c, d]); F.extend([[n, n + 1, n + 2], [n, n + 2, n + 3]])
    nx, ny = Hc.shape
    for i in range(nx):
        for j in range(ny):
            x0, x1, y0, y1, h = xs[i], xs[i + 1], ys[j], ys[j + 1], Hc[i, j]
            quad((x0, y0, h), (x1, y0, h), (x1, y1, h), (x0, y1, h)); quad((x0, y0, 0), (x0, y1, 0), (x1, y1, 0), (x1, y0, 0))
            for di, dj, e in ((1, 0, ((x1, y0), (x1, y1))), (-1, 0, ((x0, y1), (x0, y0))), (0, 1, ((x1, y1), (x0, y1))), (0, -1, ((x0, y0), (x1, y0)))):
                ii, jj = i + di, j + dj; hn = Hc[ii, jj] if 0 <= ii < nx and 0 <= jj < ny else 0.0
                if hn < h:
                    (ax, ay), (bx, by) = e; zz = np.r_[np.arange(hn, h - 1e-9, 0.006), h]
                    for z0, z1 in zip(zz[:-1], zz[1:]): quad((ax, ay, z0), (bx, by, z0), (bx, by, z1), (ax, ay, z1))
    V = np.array(V, float); F = np.array(F); key = np.round(V * 1e7).astype(np.int64); _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    return V[first], inv.reshape(-1)[F]


def tray_mesh(p=P, cell=0.005):
    yt, zf = p["yt"] * 0.01, p["zf"] * 0.01; wall = 0.006; rim = 0.010
    x_in = p["xs"] * 0.01 + p["rho"] * 0.01 + 0.012; y0_in, y1_in = yt - 0.070, yt + 2 * p["rho"] * 0.01 + 0.012
    wx0, wx1 = p["xt"] * 0.01 - 0.016, p["xt"] * 0.01 + 0.013; wy0, wy1 = yt - 0.060, yt + 0.027; wz = zf - 0.050
    def breaks(bk):
        bk = sorted(set(np.round(bk, 6))); out = []
        for a, b in zip(bk[:-1], bk[1:]): out += list(np.linspace(a, b, max(int(np.ceil((b - a) / cell)), 1) + 1)[:-1])
        return np.array(out + [bk[-1]])
    xs = breaks([-x_in - wall, -x_in, -wx1, -wx0, wx0, wx1, x_in, x_in + wall]); ys = breaks([y0_in - wall, y0_in, wy0, wy1, y1_in, y1_in + wall])
    xc = (xs[:-1] + xs[1:]) / 2; yc = (ys[:-1] + ys[1:]) / 2; X, Y = np.meshgrid(xc, yc, indexing="ij"); Hc = np.full(X.shape, zf)
    Hc[(np.abs(X) > x_in) | (Y < y0_in) | (Y > y1_in)] = zf + rim
    Hc[(np.abs(X) > wx0) & (np.abs(X) < wx1) & (Y > wy0) & (Y < wy1)] = wz
    V, F = heightfield(xs, ys, Hc)
    return V, F, dict(x_in=x_in, y_in=(y0_in, y1_in), well_x=(wx0, wx1), well_y=(wy0, wy1), well_z=wz, rim_top=zf + rim, floor=zf)


def bust_mesh(p=P, nseg=96):
    """two closed surfaces: shoulder dome on an elliptical pedestal, and the neck stub with a rounded top"""
    yn, Rn, ztop, zd = p["yn"] * 0.01, p["Rn"] * 0.01, p["ztop"] * 0.01, p["zdome"] * 0.01; a, b, c = [v * 0.01 for v in p["dome"]]; z0 = zd - c
    def revolve(prof, ax, ay):                 # prof: list of (scale, z); closes with poles at both ends
        V = []; F = []
        for s, z in prof: V += [[ax * s * np.cos(2 * np.pi * i / nseg), yn + ay * s * np.sin(2 * np.pi * i / nseg), z] for i in range(nseg)]
        for r in range(len(prof) - 1):
            for i in range(nseg):
                q0, q1, q2, q3 = r * nseg + i, r * nseg + (i + 1) % nseg, (r + 1) * nseg + (i + 1) % nseg, (r + 1) * nseg + i; F += [[q0, q1, q2], [q0, q2, q3]]
        nb = len(V); V.append([0, yn, prof[0][1]]); nt = len(V); V.append([0, yn, prof[-1][1] + (0.0 if prof[-1][0] < 0.2 else 0.0)]); last = (len(prof) - 1) * nseg
        for i in range(nseg): F.append([nb, (i + 1) % nseg, i]); F.append([nt, last + i, last + (i + 1) % nseg])
        return np.array(V), np.array(F)
    th = np.linspace(0, np.pi / 2, 22)[:-1]; th = np.r_[th, np.pi / 2 - 0.04]
    profS = [(1.0, z) for z in np.linspace(0, z0, 8)[:-1]] + [(np.cos(t), z0 + c * np.sin(t)) for t in th]
    VS, FS = revolve(profS, a, b); VS[-1, 2] = zd
    cap = 0.015; tn = np.linspace(0, np.pi / 2, 9)[:-1]; tn = np.r_[tn, np.pi / 2 - 0.08]
    profN = [(1.0, z) for z in np.arange(zd - 0.03, ztop - cap - 1e-9, 0.005)] + [(np.cos(t), ztop - cap + cap * np.sin(t)) for t in tn]
    VN, FN = revolve(profN, Rn, Rn); VN[-1, 2] = ztop
    return np.vstack([VS, VN]), np.vstack([FS, FN + len(VS)])


def tab_path(p=P, fps=50.0):
    """The scripted path of the two tab centres (cm, world) and the thumb gap, per frame; orientation is constant (tab plane = x-z, clasp axis toward the other hand).
    Returns dict: CR, CL [F, 3], gap [F], phases, f_grasp, f_release."""
    yt = p["yt"]; zt = p["zf"] + (RING_H + CLEAR0) * 100; xt = p["xt"]; yc = p["yn"] - p["Rn"] - p["behind"]; zc = p["ztop"] + p["zc_off"]; yfar = p["yn"] + p["Rn"] + 2.5; O, G = p["gap_open"], p["gap"]
    xw, zcar = p["xw"], p["zcar"]; xl = -SEAT * 50 + 0.075                 # final: tabs symmetric, 1.5 mm short of seating
    ins = INSERT * 100; fin = SEAT * 100 - 0.15 + p.get("pull_extra", 0.0); zlow = zc - (2 * HOOK_R + 0.002 + RING_H + 0.002) * 100; zin = zc - HOOK_R * 100 + p.get("zin_extra", 0.0)
    mj = lambda u: u * u * u * (10 - 15 * u + 6 * u * u)
    R = lambda x, y, z: np.array([x, y, z], float); L = lambda x, y, z: np.array([-x, y, z], float)
    seg = [("descend", 1.2, R(xt, yt, zt), L(xt, yt, zt), O, O), ("close", 0.5, None, None, O, G), ("grip", 0.2, None, None, G, G),
           ("lift", 1.4, R(xt, yt, zt + 13), L(xt, yt, zt + 13), G, G), ("spread", 1.6, R(xw, yt + 3, zcar), L(xw, yt + 3, zcar), G, G),
           ("forward", 1.8, R(xw, yfar, zcar), L(xw, yfar, zcar), G, G), ("lower", 1.4, R(xw, yfar, zc + 2.5), L(xw, yfar, zc + 2.5), G, G),
           ("back1", 1.4, R(9.0, p["yn"], zc + 2.0), L(9.0, p["yn"], zc + 2.0), G, G), ("back2", 1.4, R(5.5, yc + 1.5, zc + 0.5), L(5.5, yc + 1.5, zc + 0.5), G, G),
           ("pre", 1.2, R(xl + 8.5, yc, zlow), np.array([xl, yc, zc]), G, G), ("align", 0.8, R(xl + ins, yc, zlow), None, G, G), ("insert", 0.8, R(xl + ins, yc, zin), None, G, G),
           ("pull", 0.8, R(xl + fin, yc, zin), None, G, G), ("settle", 0.4, None, None, G, G)]
    if p.get("test"):       # reverse the insertion with the tabs still held (no release): push back to the insert distance, then lower the hook; a plain hook comes off
        seg += [("unpull", 0.8, R(xl + ins, yc, zin), None, G, G), ("unlower", 0.8, R(xl + ins, yc, zlow), None, G, G), ("apart", 1.0, R(xl + 8.5, yc, zlow), None, G, G), ("hold", 0.6, None, None, G, G)]
    else:
        if p.get("ease", 0) > 0: seg += [("ease", p["ease"], None, None, G, G + 0.2 * (O - G))]       # force-controlled thumb: let the pinch force run down slowly before opening
        seg += [("open", 0.5, None, None, G + 0.2 * (O - G) if p.get("ease", 0) > 0 else G, O), ("rise", 1.4, "dz", "dz", O, O), ("retreat", 1.0, "dy", "dy", O, O), ("hold", 2.6, None, None, O, O)]
    cr = R(xt, yt, zt + 7); cl = L(xt, yt, zt + 7); CR = [cr]; CL = [cl]; Gp = [O]; phases = []
    for name, dur, tr, tl, g0, g1 in seg:
        n = max(int(round(dur * fps)), 1); f0 = len(CR); a_r, a_l = CR[-1].copy(), CL[-1].copy()
        tr = a_r if tr is None else (a_r + [0, 0, 9.0] if isinstance(tr, str) and tr == "dz" else (a_r + [0, -5.0, 0] if isinstance(tr, str) else tr))
        tl = a_l if tl is None else (a_l + [0, 0, 9.0] if isinstance(tl, str) and tl == "dz" else (a_l + [0, -5.0, 0] if isinstance(tl, str) else tl))
        for i in range(1, n + 1):
            u = mj(i / n); CR.append(a_r + u * (tr - a_r)); CL.append(a_l + u * (tl - a_l)); Gp.append(g0 + (i / n) * (g1 - g0))
        phases.append(dict(name=name, start=f0, end=len(CR) - 1))
    phases[0]["start"] = 0; ph = {q["name"]: q for q in phases}
    return dict(CR=np.array(CR), CL=np.array(CL), gap=np.array(Gp), phases=phases, f_grasp=ph["grip"]["end"], f_release=(len(CR) - 1 if p.get("test") else ph["settle"]["end"]), zt=zt, yc=yc, zc=zc, fps=fps)


def box_tets(lx, ly, lz, nx, ny, nz):
    xs, ys, zs = np.linspace(-lx / 2, lx / 2, nx + 1), np.linspace(-ly / 2, ly / 2, ny + 1), np.linspace(-lz / 2, lz / 2, nz + 1)
    V = np.array([[x, y, z] for x in xs for y in ys for z in zs]); idx = lambda i, j, k: (i * (ny + 1) + j) * (nz + 1) + k; T = []
    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                c = [idx(i + p, j + q, k + r) for p in (0, 1) for q in (0, 1) for r in (0, 1)]
                for u, v in ((4, 6), (6, 2), (2, 3), (3, 1), (1, 5), (5, 4)): T.append([c[0], c[u], c[v], c[7]])
    T = np.array(T); vol = np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]]); T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    return V, T


def file_to_run(V_file, X0):
    from scipy.spatial import cKDTree
    d, i = cKDTree(X0).query(V_file); assert d.max() < 1e-6, d.max(); return i


def write_msh(path, V, T):
    with open(path, "w") as f:
        f.write("$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$Nodes\n%d\n" % len(V))
        for i, q in enumerate(V): f.write("%d %.9g %.9g %.9g\n" % (i + 1, *q))
        f.write("$EndNodes\n$Elements\n%d\n" % len(T))
        for i, t in enumerate(T): f.write("%d 4 2 0 1 %d %d %d %d\n" % (i + 1, *(t + 1)))
        f.write("$EndElements\n")


def write_obj(path, V, F):
    with open(path, "w") as f:
        for q in V: f.write("v %.9g %.9g %.9g\n" % tuple(q))
        for t in F: f.write("f %d %d %d\n" % tuple(int(i) + 1 for i in t))


def solver(d_hat=2e-4, rigid_coarse=False, rel_tol=1e-4, inner=30, K_min=6, eps_v=1e-3):
    return {
     "contact": {"enable": True, "d_hat": d_hat, "epsilon": 1e-3, "K_min": K_min, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01,
                 "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6,
                 "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 10},
                 "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "auto", "self_collision_default": False,
                 "friction": {"enable": True, "eps_v": eps_v, "normal_force": "lambda"}},
     "newton": {"inner_max_iters": inner, "increment_velocity_tol": 1e-4, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
     "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": rel_tol, "max_iters": 10000, "check_interval": 8, "rigid_coarse": rigid_coarse},
     "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": False}}
