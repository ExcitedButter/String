#!/usr/bin/env python
"""Three bimanual touch scenes for the String_World FEM solver (cs_run), after the tasks of the ACTS / React data
(https://acts-anon.github.io/): PushT, Rope, Motherboard. Two handheld GelSight-type sensors, one per robot hand.

What is simulated: the gel pad of each sensor (a soft tet body whose back face is bonded to the sensor's window and follows the
scripted sensor pose), the object (the T: a stiff tet body on the table; the rope: a soft twisted three-strand rod; the board: a
fixed triangle collider) and their contact with friction. The sensor housing, the handle and the robot are drawn by the renderer.

Frame: metres, z up, the table top is z = 0. The robot stands at y < 0 and faces +y. A sensor's pose is the apex of its gel
face (x, y, z) and its yaw; the gel face looks down.
    scenes.py pusht|rope|board|calib   ->  configs/<name>.json, assets/<name>_*, assets/<name>_scene.npz"""
import json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import gel

DT, SUB = 0.002, 10                                                             # solver step; steps per keyframe (20 ms)
GEL = {"model": "SNH", "E": 1.5e5, "nu": 0.45, "density": 1050, "snh_lambda_reparam": True}     # a soft silicone elastomer
PAD = dict(size=(0.018, 0.018), thick=0.003, cell=0.0003, sag=0.0005)
MU_GEL, MU_TABLE = 1.0, 0.25


def rotz(deg):
    c, s = np.cos(np.deg2rad(deg)), np.sin(np.deg2rad(deg)); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def path(way, T):
    """way: [(t, x, y, z, yaw_deg), ...] -> pose at every keyframe time, eased between waypoints. Returns p [K, 3], yaw [K]."""
    way = np.array(way, float); t = np.arange(int(round(T / (DT * SUB))) + 1) * DT * SUB; out = np.zeros((len(t), 4))
    for a, b in zip(way[:-1], way[1:]):
        m = (t >= a[0]) & (t <= b[0]); u = (t[m] - a[0]) / max(b[0] - a[0], 1e-9); u = u * u * (3 - 2 * u); out[m] = a[1:] + (b[1:] - a[1:]) * u[:, None]
    out[t > way[-1, 0]] = way[-1, 1:]; out[t < way[0, 0]] = way[0, 1:]; return out[:, :3], out[:, 3], t


def grid_tets(occ, cell, origin):
    """Tets of the occupied cells of a boolean grid [nx, ny, nz]."""
    nx, ny, nz = occ.shape; ids = -np.ones((nx + 1, ny + 1, nz + 1), int); V = []; T = []
    def vid(i, j, k):
        if ids[i, j, k] < 0: ids[i, j, k] = len(V); V.append(origin + cell * np.array([i, j, k]))
        return ids[i, j, k]
    for i, j, k in zip(*np.nonzero(occ)):
        c = [vid(i + a, j + b, k + d) for a in (0, 1) for b in (0, 1) for d in (0, 1)]
        for p in ((1, 2, 4), (1, 4, 2), (2, 1, 4), (2, 4, 1), (4, 1, 2), (4, 2, 1)): T.append([c[0], c[p[0]], c[p[0] + p[1]], c[7]])
    return np.array(V), fix(np.array(V), np.array(T))


def fix(V, T):
    vol = np.einsum("ij,ij->i", V[T[:, 1]] - V[T[:, 0]], np.cross(V[T[:, 2]] - V[T[:, 0]], V[T[:, 3]] - V[T[:, 0]])); T = T.copy(); T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]; return T


def rope_tets(length, radius, lobes=3, lobe=0.14, pitch=0.050, m=8, ds=0.0015):
    """A twisted rope along x: a round section with `lobes` strands (radius r (1 + lobe cos(lobes (theta - 2 pi x / pitch))))."""
    n = int(round(length / ds)); g = np.linspace(-1, 1, m + 1); V = []; idx = lambda s, i, j: (s * (m + 1) + i) * (m + 1) + j; T = []
    for s in range(n + 1):
        x = -length / 2 + length * s / n; tw = 2 * np.pi * x / pitch
        for u in g:
            for v in g:
                r = np.hypot(u, v); q = max(abs(u), abs(v)); th = np.arctan2(v, u); rr = radius * q * (1 + lobe * q * np.cos(lobes * th)); V.append([x, rr * np.cos(th + tw), rr * np.sin(th + tw)] if r > 0 else [x, 0, 0])      # the section turns with the strands: mesh lines run along them
    for s in range(n):
        for i in range(m):
            for j in range(m):
                c = [idx(s + a, i + b, j + d) for a in (0, 1) for b in (0, 1) for d in (0, 1)]
                for p in ((1, 2, 4), (1, 4, 2), (2, 1, 4), (2, 4, 1), (4, 1, 2), (4, 2, 1)): T.append([c[0], c[p[0]], c[p[0] + p[1]], c[7]])
    V = np.array(V); return V, fix(V, np.array(T))


def cyl_mesh(c, r, h, seg=20):
    a = np.linspace(0, 2 * np.pi, seg, endpoint=False); V = [[c[0] + r * np.cos(t), c[1] + r * np.sin(t), z] for z in (c[2], c[2] + h) for t in a] + [[c[0], c[1], c[2]], [c[0], c[1], c[2] + h]]; F = []
    for i in range(seg):
        j = (i + 1) % seg; F += [[i, j, seg + j], [i, seg + j, seg + i], [2 * seg, j, i], [2 * seg + 1, seg + i, seg + j]]
    return np.array(V), np.array(F)


def rbox(c, half, yaw=0.0, z0=0.0, h=0.01):
    V, F = gel.box_mesh([-half[0], -half[1], z0], [half[0], half[1], z0 + h]); V = V @ rotz(yaw).T + [c[0], c[1], 0]; return V, F


# ---------------------------------------------------------------------------------------------------------------- the scenes
def pusht():
    """The two pads press on top of the T and carry it by friction to the outlined pose: 55 mm to the right, 35 mm forward, turned 35 deg."""
    cell = 0.01; occ = np.zeros((12, 12, 2), bool); occ[:, 9:12] = True; occ[4:8 - 1 + 1 - 1 + 0:1] = occ[4:8 - 1 + 1 - 1 + 0:1]      # bar 120 x 30
    occ[4:8, 0:9] = True; occ[4:5, 0:9] = occ[7:8, 0:9] = False; occ[5:7, 0:9] = True; occ[4, 0:9] = True; occ[4, 0:9] = False       # stem 30 wide: cells 5..7 are 20 mm; use 4.5..7.5 below
    occ[:] = False; occ[:, 9:12] = True; occ[4:8, 0:9] = True                    # bar 120 x 30, stem 40 x 90 (10 mm cells)
    V, T = grid_tets(occ, cell, np.array([-0.06, -0.075, 0.0])); top = 0.02; c0 = np.array([-0.035, 0.335]); yaw0 = 10.0
    X0 = V @ rotz(yaw0).T + [c0[0], c0[1], 0.00005]
    move, turn, press, lift = np.array([0.055, 0.035]), 35.0, 0.00032, 0.012
    def w(local):                                                               # a point of the T (its own frame) at rest and at the goal, as waypoints of a pad
        a = rotz(yaw0)[:2, :2] @ local + c0; way = [(0.0, a[0], a[1], top + lift, yaw0), (0.7, a[0], a[1], top - press, yaw0), (1.1, a[0], a[1], top - press, yaw0)]
        for k in range(1, 9):
            u = k / 8; b = rotz(yaw0 + turn * u)[:2, :2] @ local + c0 + move * u; way.append((1.1 + 4.0 * u, b[0], b[1], top - press, yaw0 + turn * u))
        b = way[-1]; way += [(5.5, b[1], b[2], top - press, b[4]), (6.1, b[1], b[2], top + lift, b[4]), (6.4, b[1], b[2], top + lift, b[4])]; return way
    ways = {"L": w(np.array([-0.024, 0.011])), "R": w(np.array([0.020, -0.040]))}      # as in the real frames, edges of the T cross the pads: left pad over the inner corner of bar and stem, right pad half over the stem's right edge
    return dict(name="pusht", cell=0.0005, T=6.4, ways=ways, bodies=[dict(name="tee", V=X0, T=T, mat={"model": "SNH", "E": 5e7, "nu": 0.35, "density": 700}, colour=(0.10, 0.30, 0.85))],
                colliders=[], table=True, goal=dict(local_V=V, c=(c0 + move).tolist(), yaw=yaw0 + turn), extra=dict(tee_centre=c0.tolist(), tee_yaw=yaw0, move=move.tolist(), turn=turn))


def rope_stiff():
    """(Earlier version, E 3 MPa, 16 mm: stays nearly straight.) The left pad holds the rope down near one end; the right pad presses near the other end and drags it forward round the first."""
    L, r = 0.30, 0.008; V, T = rope_tets(L, r); zc = r * 1.14 + 0.00005; c0 = np.array([0.0, 0.30]); X0 = V + [c0[0], c0[1], zc]; top = zc + r * 1.14; press, lift = 0.0018, 0.012
    a = np.array([-0.085, 0.30]); wl = [(0.0, a[0], a[1], top + lift, 0), (0.7, a[0], a[1], top - press, 0), (6.6, a[0], a[1], top - press, 0), (7.2, a[0], a[1], top + lift, 0), (7.5, a[0], a[1], top + lift, 0)]
    piv = np.array([-0.07, 0.30]); R0 = 0.165; wr = [(0.0, piv[0] + R0, piv[1], top + lift, 0), (0.7, piv[0] + R0, piv[1], top - press, 0), (1.1, piv[0] + R0, piv[1], top - press, 0)]
    for k in range(1, 11):
        u = k / 10; ang = 32.0 * u; b = piv + R0 * np.array([np.cos(np.deg2rad(ang)), np.sin(np.deg2rad(ang))]); wr.append((1.1 + 5.0 * u, b[0], b[1], top - press, ang))
    b = wr[-1]; wr += [(6.6, b[1], b[2], top - press, b[4]), (7.2, b[1], b[2], top + lift, b[4]), (7.5, b[1], b[2], top + lift, b[4])]
    return dict(name="rope", cell=0.0004, T=7.5, ways={"L": wl, "R": wr}, bodies=[dict(name="rope", V=X0, T=T, mat={"model": "SNH", "E": 3e6, "nu": 0.35, "density": 600}, colour=(0.60, 0.45, 0.28))],
                colliders=[], table=True, extra=dict(radius=r, length=L))


def bend_s(V, amp, lam):
    """Lay a rope meshed along x onto the S curve y = amp sin(2 pi x / lam) on the table: each section keeps its shape, turned to the curve."""
    x = V[:, 0]; k = 2 * np.pi / lam; ty = amp * k * np.cos(k * x); nn = np.hypot(1, ty)
    return np.stack([x - V[:, 1] * ty / nn, amp * np.sin(k * x) + V[:, 1] / nn, V[:, 2]], 1)


def rope():
    """A soft rope after the React rope recordings: 24 mm thick (the sensors' gel centre sits 24 mm above the table when they press
    on it), about 0.62 m long, lying in an S on the table. The left pad holds it down near its left end; the right pad presses on its
    right part and pushes it 0.12 m back along the rope towards the left pad, so the rope between them buckles on the table. (Dragged
    across its axis instead, the round rope rolled out from under the flat pad.)"""
    L, r = 0.62, 0.012; V, T = rope_tets(L, r, pitch=0.070, m=8, ds=0.0025); lobe = 1.14; zc = r * lobe + 0.00005; c0 = np.array([0.0, 0.40])
    X0 = bend_s(V, 0.030, 0.40) + [c0[0], c0[1], zc]; top = zc + r * lobe; press, lift = 0.0050, 0.015
    on = lambda x: np.array([c0[0] + x, c0[1] + 0.030 * np.sin(2 * np.pi * x / 0.40)])
    a = on(-0.24); wl = [(0.0, a[0], a[1], top + lift, 0), (0.7, a[0], a[1], top - press, 0), (6.6, a[0], a[1], top - press, 0), (7.2, a[0], a[1], top + lift, 0), (7.5, a[0], a[1], top + lift, 0)]
    b0 = on(0.20); wr = [(0.0, b0[0], b0[1], top + lift, 0), (0.7, b0[0], b0[1], top - press, 0), (1.1, b0[0], b0[1], top - press, 0)]
    for k in range(1, 11):
        u = k / 10; b = b0 + np.array([-0.10, 0.06]) * (1 - np.cos(np.pi * u)) / 2; wr.append((1.1 + 5.0 * u, b[0], b[1], top - press, 15.0 * u))
    b = wr[-1]; wr += [(6.6, b[1], b[2], top - press, b[4]), (7.2, b[1], b[2], top + lift, b[4]), (7.5, b[1], b[2], top + lift, b[4])]
    return dict(name="rope", cell=0.0004, T=7.5, ways={"L": wl, "R": wr}, mu_table=0.3,
                bodies=[dict(name="rope", V=X0, T=T, mat={"model": "SNH", "E": 3e5, "nu": 0.35, "density": 770}, colour=(0.60, 0.45, 0.28))],
                colliders=[], table=True, extra=dict(radius=r, length=L))


def board():
    """A fixed board; each pad visits three parts, presses and lifts: touch reads the part's shape."""
    c0 = np.array([0.0, 0.33]); parts = []; zb = 0.0036                          # board top
    def add(name, VF, col): parts.append((name, VF[0] + [c0[0], c0[1], 0], VF[1], col))
    add("pcb", rbox((0, 0), (0.085, 0.085), 0, 0.002, 0.0016), (0.07, 0.16, 0.30))
    for i, x in enumerate((-0.062, -0.050)):                                    # two memory slots: each two walls 1.4 mm thick, 3.2 mm apart, 8 mm tall
        for s in (-1, 1): add(f"slot{i}{s}", rbox((x + s * 0.0023, 0.0), (0.0007, 0.055), 0, zb, 0.008), (0.10, 0.10, 0.11))
        add(f"slotbase{i}", rbox((x, 0.0), (0.0035, 0.057), 0, zb, 0.004), (0.13, 0.13, 0.14))
    add("sink", rbox((-0.015, 0.045), (0.017, 0.017), 0, zb, 0.008), (0.62, 0.64, 0.67))      # heat sink: base and nine fins 1.2 mm wide, 3.6 mm apart
    for k in range(9): add(f"fin{k}", rbox((-0.015 + (k - 4) * 0.0036, 0.045), (0.0006, 0.017), 0, zb + 0.008, 0.008), (0.70, 0.72, 0.75))
    for k in range(3): add(f"cap{k}", cyl_mesh((-0.026 + k * 0.011, -0.045, zb), 0.004, 0.011), (0.16, 0.16, 0.18))      # three capacitors, 8 mm across, 11 mm apart
    add("chip", rbox((0.045, 0.040), (0.011, 0.011), 30.0, zb, 0.0022), (0.05, 0.05, 0.06))                              # a chip turned 30 deg: the pad lands on its corner
    add("hdrbase", rbox((0.050, -0.010), (0.0085, 0.0027), 0, zb, 0.0025), (0.08, 0.08, 0.08))                           # pin header 2 x 6, 2.54 mm pitch, pins 1 mm square
    for i in range(6):
        for j in range(2): add(f"pin{i}{j}", rbox((0.050 + (i - 2.5) * 0.00254, -0.010 + (j - 0.5) * 0.00254), (0.0005, 0.0005), 0, zb + 0.0025, 0.0055), (0.85, 0.70, 0.25))
    for nm, (dx, dy, hx, hy) in {"w0": (0, 0.00305, 0.0066, 0.00045), "w1": (0, -0.00305, 0.0066, 0.00045), "w2": (0.00615, 0, 0.00045, 0.0035), "w3": (-0.00615, 0, 0.00045, 0.0035)}.items():
        add(f"usb{nm}", rbox((0.040 + dx, -0.060 + dy), (hx, hy), 0, zb, 0.014), (0.72, 0.73, 0.75))                    # a port: a sheet-metal frame 13.2 x 7 mm, walls 0.9 mm
    add("usbtongue", rbox((0.040, -0.0605), (0.0052, 0.0009), 0, zb, 0.0125), (0.12, 0.25, 0.75))
    press, hop = 0.00045, 0.026
    def visits(start, stops):                                                   # stops: (x, y, top height, yaw, slide dx, dy)
        way = [(0.0, start[0], start[1], hop, 0)]; t = 0.0
        for x, y, top, yaw, sx, sy in stops:
            x += c0[0]; y += c0[1]; way += [(t + 0.8, x, y, hop, yaw), (t + 1.4, x, y, top - press, yaw), (t + 1.8, x, y, top - press, yaw), (t + 2.3, x + sx, y + sy, top - press, yaw), (t + 2.5, x + sx, y + sy, top - press, yaw), (t + 3.0, x + sx, y + sy, hop, yaw)]; t += 3.0
        return way + [(t + 0.3, way[-1][1], way[-1][2], hop, way[-1][4])]
    wl = visits((-0.10, 0.27), [(-0.056, -0.020, zb + 0.008, 0, 0, 0.004), (-0.015, 0.045, zb + 0.016, 0, 0.0, 0.0), (-0.015, -0.045, zb + 0.011, 0, 0.004, 0)])
    wr = visits((0.10, 0.27), [(0.045 + 0.0125, 0.040 + 0.0072, zb + 0.0022, 0, 0, 0), (0.050, -0.010, zb + 0.008, 0, 0, 0), (0.040, -0.060, zb + 0.014, 0, 0, 0)])
    return dict(name="board", T=9.3, ways={"L": wl, "R": wr}, bodies=[], colliders=parts, table=False, extra=dict(centre=c0.tolist(),
                stops=dict(L=["memory slot", "heat sink fins", "capacitors"], R=["chip corner", "pin header", "port frame"])))


def calib(flat=True):
    """One pad pressed on a fixed flat plate in steps of 0.1 mm: the pad's force against indentation."""
    z = 0.01; way = [(0.0, 0, 0.3, z + 0.001, 0), (0.3, 0, 0.3, z, 0)]; t = 0.3
    for k in range(1, 9): way += [(t + 0.25, 0, 0.3, z - 1e-4 * k, 0), (t + 0.5, 0, 0.3, z - 1e-4 * k, 0)]; t += 0.5
    way += [(t + 0.4, 0, 0.3, z + 0.001, 0)]; V, F = gel.box_mesh([-0.03, 0.27, 0], [0.03, 0.33, z])
    return dict(name="calib", T=t + 0.4, ways={"L": way}, bodies=[], colliders=[("plate", V, F, (0.5, 0.5, 0.5))], table=False, extra={})


def sphere_mesh(c, r, n=24):
    th = np.linspace(0, np.pi, n + 1); ph = np.linspace(0, 2 * np.pi, 2 * n, endpoint=False); V = [[c[0], c[1], c[2] + r]]
    for t in th[1:-1]: V += [[c[0] + r * np.sin(t) * np.cos(p), c[1] + r * np.sin(t) * np.sin(p), c[2] + r * np.cos(t)] for p in ph]
    V.append([c[0], c[1], c[2] - r]); m = 2 * n; F = [[0, 1 + j, 1 + (j + 1) % m] for j in range(m)]
    for i in range(n - 2):
        for j in range(m):
            a, b = 1 + i * m + j, 1 + i * m + (j + 1) % m; F += [[a, a + m, b], [b, a + m, b + m]]
    last = len(V) - 1; base = 1 + (n - 2) * m; F += [[last, base + (j + 1) % m, base + j] for j in range(m)]; return np.array(V), np.array(F)


def probe(kind):
    """Like calib, the pad pressed in 0.1 mm steps, on a 4 mm radius ball (probe_ball) or on the edge of a block that covers half
    the pad (probe_edge): the same tests are run in MuJoCo by mujoco_compare.py."""
    sc = calib(); z = 0.01
    if kind == "ball": V, F = sphere_mesh((0, 0.3, z - 0.004), 0.004)
    else: V, F = gel.box_mesh([0.0, 0.27, 0], [0.03, 0.33, z])
    sc.update(name=f"probe_{kind}", colliders=[(kind, V, F, (0.5, 0.5, 0.5))]); return sc


def write(sc):
    name = sc["name"]; A = f"{HERE}/assets"; os.makedirs(A, exist_ok=True); os.makedirs(f"{HERE}/configs", exist_ok=True); PADS = dict(PAD, cell=sc.get("cell", PAD["cell"])); pad = gel.Pad(**PADS)
    n = int(round(sc["T"] / DT / SUB)) * SUB; cfg = gel.solver_blocks(DT, n, f"gs_{name}", save_every=SUB); cfg["linear_solver"].update(rigid_coarse=False, rel_tol=1e-4)   # a soft pad against a free body: the per-body coarse correction costs more than it saves
    mats = {"gel": GEL}; bodies = []; cols = []; fr = []; save = dict(t=None)
    for side, way in sc["ways"].items():
        p, yaw, t = path(way, n * DT); R = np.stack([rotz(a) for a in yaw]); kf = np.einsum("kij,nj->kni", R, pad.V[pad.back]) + p[:, None]
        np.save(f"{A}/{name}_pad{side}_kf.npy", kf); gel.write_mesh(f"{A}/{name}_pad{side}.mesh", pad.V @ R[0].T + p[0], pad.T); save.update({f"p{side}": p, f"yaw{side}": yaw, "t": t})
        bodies.append({"name": f"pad{side}", "type": "tet", "file": f"{A}/{name}_pad{side}.mesh", "material": "gel", "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0],
                       "initial_velocity": [0, 0, 0], "thickness": 0.0, "friction": MU_GEL, "self_collision": False,
                       "dirichlet": [{"select": pad.back.tolist(), "motion": {"type": "keyframes", "file": f"{A}/{name}_pad{side}_kf.npy", "substeps": SUB}}]})
    for b in sc["bodies"]:
        gel.write_mesh(f"{A}/{name}_{b['name']}.mesh", b["V"], b["T"]); mats[b["name"]] = b["mat"]; save[f"rest_{b['name']}"] = b["V"]; save[f"tets_{b['name']}"] = b["T"]
        bodies.append({"name": b["name"], "type": "tet", "file": f"{A}/{name}_{b['name']}.mesh", "material": b["name"], "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0],
                       "initial_velocity": [0, 0, 0], "thickness": 0.0, "friction": sc.get("mu_table", MU_TABLE), "self_collision": False})
        fr += [[f"pad{s}", b["name"], MU_GEL] for s in sc["ways"]]
    if sc["colliders"]:
        Vs, Fs, o = [], [], 0
        for nm, V, F, col in sc["colliders"]: Vs.append(V); Fs.append(F + o); o += len(V)
        gel.write_obj(f"{A}/{name}_fixed.obj", np.vstack(Vs), np.vstack(Fs)); cols.append({"name": "fixed", "type": "tri", "file": f"{A}/{name}_fixed.obj", "thickness": 0.0, "friction": MU_GEL, "motion": None})
        fr += [[f"pad{s}", "fixed", MU_GEL] for s in sc["ways"]]
        save["parts"] = np.array([nm for nm, *_ in sc["colliders"]]); save["part_col"] = np.array([c for *_, c in sc["colliders"]])
        for nm, V, F, col in sc["colliders"]: save[f"partV_{nm}"] = V; save[f"partF_{nm}"] = F
    if len(sc["ways"]) == 2: ex = [["padL", "padR"]]
    else: ex = []
    cfg.update({"materials": mats, "bodies": bodies, "colliders": cols, "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": sc.get("mu_table", MU_TABLE)}] if sc["table"] else [],
                "contact_table": {"exclude": ex, "friction": fr},
                "_scene": dict(name=name, duration_s=n * DT, sides=list(sc["ways"]), pad=PADS, bodies=[dict(name=b["name"], colour=b["colour"]) for b in sc["bodies"]], scene_file=f"{A}/{name}_scene.npz",
                               goal=({k: (v if k != "local_V" else None) for k, v in sc["goal"].items()} if "goal" in sc else None), **sc["extra"])})
    if "goal" in sc: save["goal_V"] = sc["goal"]["local_V"]
    np.savez(f"{A}/{name}_scene.npz", **save); out = f"{HERE}/configs/gs_{name}.json"; json.dump(cfg, open(out, "w"), indent=1); print(out, "steps", n, "pad tets", len(pad.T))


if __name__ == "__main__":
    for nm in sys.argv[1:]: write({"pusht": pusht, "rope": rope, "rope_stiff": rope_stiff, "board": board, "calib": calib, "probe_ball": lambda: probe("ball"), "probe_edge": lambda: probe("edge")}[nm]())
