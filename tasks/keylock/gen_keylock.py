#!/usr/bin/env python
"""Key-and-lock scene for the FEM contact solver (new research scene, outside the repository).

Lock frame (metres): the plug axis is +Y (the key travels along +Y), the plug's front face is at y = 0, Z is up.
  plug     free tet body: a cylinder (R, L) with a blind rectangular keyway slot open at the front face, and an eccentric
           cam pin sticking out of its back face. Held only by contact with the static housing (bore + front lip + back stops).
  bolt     free tet body: a bar that slides along X in a static guide channel behind the plug, with an upright lug that the
           cam pin pushes when the plug turns.
  key      tet body: blade (free elastic) + bow; the bow's nodes are a Dirichlet region with keyframes (the scripted grasp).
  housing, guide   static triangle colliders.
The lock frame is placed in the world by a yaw about z and a translation.

  python gen_keylock.py <name> [--poses key_poses.npy] [--asset <baked hand dir>] ...
Without --poses a synthetic key trajectory is used (insert along the axis, then turn about it): the physics-only stage."""
import argparse, json, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
from scipy.spatial import Delaunay

ap = argparse.ArgumentParser()
ap.add_argument("name")
ap.add_argument("--pos", type=float, nargs=3, default=[0.0, 0.40, 0.20], help="world position of the plug's front-face centre (m)")
ap.add_argument("--yaw", type=float, default=0.0, help="deg about z: lock +Y in the world")
ap.add_argument("--psi0", type=float, default=90.0, help="deg: section angle (from lock x toward z) of the keyway's wide direction at rest")
ap.add_argument("--sense", type=float, default=1.0, help="+1: the key turns from x toward z seen in the section (the pin at the top moves to -x); -1 mirrored")
ap.add_argument("--turn", type=float, default=95.0, help="deg the synthetic key turns")
ap.add_argument("--depth", type=float, default=0.034, help="planned depth of the blade tip behind the plug's front face (m)")
ap.add_argument("--axis-drop", type=float, default=0.0003, help="the key axis is this far below the bore axis (the plug rests on the bore's bottom)")
ap.add_argument("--E", type=float, default=5e7); ap.add_argument("--E-key", type=float, default=5e7)
ap.add_argument("--mu-plug-housing", type=float, default=0.05); ap.add_argument("--mu-key-plug", type=float, default=0.3)
ap.add_argument("--mu-grip", type=float, default=0.8); ap.add_argument("--mu-bolt-guide", type=float, default=0.15); ap.add_argument("--mu-pin-bolt", type=float, default=0.1)
ap.add_argument("--clear-bore", type=float, default=0.0005); ap.add_argument("--clear-slot", type=float, default=0.0008)
ap.add_argument("--clear-axial", type=float, default=0.0006); ap.add_argument("--clear-guide", type=float, default=0.0006)
ap.add_argument("--poses", default=None, help=".npy [F,4,4] world transforms of the key frame per 50 fps frame (key frame: origin at the blade tip, +Y along the blade toward the tip, X across the blade's width, Z through its thickness)")
ap.add_argument("--asset", default=None, help="baked hand directory (hand_left.obj, hand_left_kf.npy, ...)")
ap.add_argument("--hands", default="left,right")
ap.add_argument("--no-key", action="store_true"); ap.add_argument("--frames", type=int, default=-1)
ap.add_argument("--dt", type=float, default=0.002); ap.add_argument("--settle", type=float, default=0.4)
ap.add_argument("--t-insert", type=float, default=2.0); ap.add_argument("--t-turn", type=float, default=3.0); ap.add_argument("--t-hold", type=float, default=0.6)
ap.add_argument("--release-step", type=int, default=-1, help="solver step at which the bow's nodes are freed (the key is then held by the hand colliders' friction only); implies --key-contact-hand")
ap.add_argument("--key-contact-hand", action="store_true", help="keep contact between the key and the hand colliders (default: excluded, the grasp is scripted)")
a = ap.parse_args()
HERE = SP.out("keylock"); AS = os.path.join(HERE, "asset_" + a.name); os.makedirs(AS, exist_ok=True)
D_HAT = 2e-4

# ---------------------------------------------------------------- dimensions (m)
R, L = 0.018, 0.042                      # plug radius and length
TB, WB, LB = 0.0044, 0.016, 0.055        # blade thickness, width, length
BOW_W, BOW_L, BOW_T = 0.040, 0.040, 0.008
SLOT_T, SLOT_W, SLOT_D = TB + 2 * a.clear_slot, WB + 2 * a.clear_slot, 0.036
RC, RP, PIN_L = 0.010, 0.003, 0.011      # cam pin: radius of its circle, its own radius, its length behind the plug
RB = R + a.clear_bore                    # bore radius
R_HOLE = 0.0115                          # front lip hole (the blade's corner sweeps r = 8.3 mm)
Y0, Y1 = -a.clear_axial, L + a.clear_axial
BAR_Z0, BAR_Z1 = -0.026, -0.016; BAR_Y0, BAR_Y1 = L + 0.002, L + 0.010; BAR_X0, BAR_X1 = -0.038, 0.044
LUG_X0, LUG_X1, LUG_Z1 = -RP - 0.0006 - 0.008, -RP - 0.0006, 0.004
HOUSE_X = 0.033                          # half width of the (visual) housing box; the bolt tip sticks out of its +x side
sx = -a.sense                            # mirror of the bolt mechanism along x: the pin hangs at the bottom (stable) and swings toward sx * (-x)
PLUG_DROP = a.clear_bore - 0.0003        # the plug starts 0.3 mm above the bore's bottom

yaw = np.radians(a.yaw); Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1.0]]); P0 = np.array(a.pos)
to_world = lambda X: np.asarray(X) @ Rz.T + P0


def fix_orient(V, T):
    T = np.array(T); vol = np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]])
    assert np.abs(vol).min() > 1e-14, "degenerate tet"
    T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    return T


def compress(V, T):
    used = np.unique(T); re = -np.ones(len(V), int); re[used] = np.arange(len(used))
    return V[used], re[T]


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


def voxel_tets(xs, ys, zs, keep):
    """Kuhn-split rectilinear grid; keep(i, j, k) says whether a cell exists."""
    nx, ny, nz = len(xs) - 1, len(ys) - 1, len(zs) - 1
    V = np.array([[x, y, z] for x in xs for y in ys for z in zs]); idx = lambda i, j, k: (i * (ny + 1) + j) * (nz + 1) + k
    T = []
    for i in range(nx):
        for j in range(ny):
            for k in range(nz):
                if not keep(i, j, k): continue
                c = [idx(i + p, j + q, k + r) for p in (0, 1) for q in (0, 1) for r in (0, 1)]
                for u, v in ((4, 6), (6, 2), (2, 3), (3, 1), (1, 5), (5, 4)): T.append([c[0], c[u], c[v], c[7]])
    return V, np.array(T)


def tet_surface(T):
    f = np.vstack([T[:, [0, 1, 2]], T[:, [0, 1, 3]], T[:, [0, 2, 3]], T[:, [1, 2, 3]]]); s = np.sort(f, axis=1)
    _, i, c = np.unique(s, axis=0, return_index=True, return_counts=True)
    return f[i[c == 1]]


# ---------------------------------------------------------------- the plug: a 2D triangulation of the section, extruded along Y
def plug_mesh():
    ps = np.radians(a.psi0); u = np.array([np.cos(ps), np.sin(ps)]); v = np.array([-np.sin(ps), np.cos(ps)])
    hu, hv = SLOT_W / 2, SLOT_T / 2
    ul = [0.0, hu / 2, hu, hu + 0.0045]; ul = sorted(set([-t for t in ul] + ul))
    vl = [hv, hv + 0.0042, hv + 0.0087, hv + 0.0132]; vl = sorted(set([-t for t in vl] + vl))
    nseg = 32; pc = np.array([0.0, -RC]); npin = 10
    pts = [p for p in ([uu * u + vv * v for uu in ul for vv in vl])]
    ring = [R * np.array([np.cos(t), np.sin(t)]) for t in (np.arange(nseg) + 0.5) * 2 * np.pi / nseg]   # a flat at the bottom: the faceted plug seats on it
    pin = [pc + RP * np.array([np.cos(t), np.sin(t)]) for t in np.arange(npin) * 2 * np.pi / npin]
    on_slot = lambda p: abs(p @ u) <= hu + 1e-9 and abs(p @ v) <= hv + 1e-9
    keep = []
    for p in pts:
        if np.linalg.norm(p) > R - 0.0022: continue
        if np.linalg.norm(p - pc) < RP + 0.0016 and not on_slot(p): continue
        keep.append(p)
    P2 = np.array(keep + ring + pin + [pc])
    tri = Delaunay(P2).simplices
    e1, e2 = P2[tri[:, 1]] - P2[tri[:, 0]], P2[tri[:, 2]] - P2[tri[:, 0]]; ar = 0.5 * np.abs(e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0]); tri = tri[ar > 1e-10]; ar = ar[ar > 1e-10]
    cen = P2[tri].mean(1)
    in_slot = (np.abs(cen @ u) < hu) & (np.abs(cen @ v) < hv)
    in_pin = np.linalg.norm(cen - pc, axis=1) < RP * np.cos(np.pi / npin)
    for t in tri[in_slot]: assert all(on_slot(P2[i]) for i in t), "the keyway's rectangle is not respected by the triangulation"
    for t in tri[in_pin]: assert all(np.linalg.norm(P2[i] - pc) < RP + 1e-9 for i in t), "the pin's circle is not respected by the triangulation"
    a_slot = ar[in_slot].sum(); assert abs(a_slot - SLOT_W * SLOT_T) < 1e-9, "slot area %g" % a_slot
    ys = list(np.linspace(0, SLOT_D, 7)) + [L] + list(np.linspace(L, L + PIN_L, 3)[1:])
    n2 = len(P2); V = np.array([[p[0], y, p[1]] for y in ys for p in P2]); T = []
    for l in range(len(ys) - 1):
        ym = 0.5 * (ys[l] + ys[l + 1])
        for t, s_, p_ in zip(tri, in_slot, in_pin):
            if ym < SLOT_D and s_: continue
            if ym > L and not p_: continue
            w = sorted(t); b = [l * n2 + i for i in w]; tp = [(l + 1) * n2 + i for i in w]
            T += [[b[0], b[1], b[2], tp[0]], [b[1], b[2], tp[0], tp[1]], [b[2], tp[0], tp[1], tp[2]]]
    V, T = compress(V, np.array(T)); V[:, 2] -= PLUG_DROP; return V, fix_orient(V, T)


def bolt_mesh():
    xs = [BAR_X0, -0.0314, -0.0248, -0.0182, LUG_X0, LUG_X1, 0.0044, 0.0124, 0.0204, 0.0284, 0.0362, BAR_X1]
    ys = [BAR_Y0, 0.5 * (BAR_Y0 + BAR_Y1), BAR_Y1]; zs = [BAR_Z0, 0.5 * (BAR_Z0 + BAR_Z1), BAR_Z1, BAR_Z1 + (LUG_Z1 - BAR_Z1) / 3, BAR_Z1 + 2 * (LUG_Z1 - BAR_Z1) / 3, LUG_Z1]
    il = xs.index(LUG_X0)
    V, T = voxel_tets(xs, ys, zs, lambda i, j, k: k < 2 or i == il)
    V, T = compress(V, T); V[:, 0] *= sx
    return V, fix_orient(V, T)


def key_mesh():
    """Key frame: +Y along the blade toward the tip (tip at y = 0), X across the width, Z through the thickness."""
    xs = [-0.020, -0.014, -0.008, -0.004, 0.0, 0.004, 0.008, 0.014, 0.020]
    yb = list(np.linspace(-LB - BOW_L, -LB, 6)); ybl = list(np.linspace(-LB, 0.0, 12))
    ys = yb + ybl[1:]; zs = [-TB / 2, 0.0, TB / 2]
    V, T = voxel_tets(xs, ys, zs, lambda i, j, k: j < 5 or 2 <= i < 6)
    V, T = compress(V, T)
    # the bow is thicker than the blade (a ramp over the first blade cell), the tip is tapered
    s = np.clip((-LB - V[:, 1]) / 0.004 + 1.0, 0.0, 1.0); V[:, 2] *= 1.0 + s * (BOW_T / TB - 1.0)
    tp = np.clip(1.0 + V[:, 1] / 0.006, 0.0, 1.0); V[:, 0] *= 1.0 - 0.3 * tp; V[:, 2] *= 1.0 - 0.5 * tp
    return V, fix_orient(V, T)


# ---------------------------------------------------------------- static colliders (lock frame)
def tube(r, y0, y1, n=64):
    th = np.arange(n) * 2 * np.pi / n; c, s = np.cos(th), np.sin(th)
    V = np.vstack([np.c_[r * c, np.full(n, y0), r * s], np.c_[r * c, np.full(n, y1), r * s]]); F = []
    for i in range(n):
        j = (i + 1) % n; F += [[i, j, n + j], [i, n + j, n + i]]
    return V, np.array(F)


def annulus(r0, r1, y, n=64, square=None):
    th = np.arange(n) * 2 * np.pi / n; c, s = np.cos(th), np.sin(th)
    if square is not None: ro = square / np.maximum(np.abs(c), np.abs(s))
    else: ro = np.full(n, r1)
    V = np.vstack([np.c_[r0 * c, np.full(n, y), r0 * s], np.c_[ro * c, np.full(n, y), ro * s]]); F = []
    for i in range(n):
        j = (i + 1) % n; F += [[i, j, n + j], [i, n + j, n + i]]
    return V, np.array(F)


def disc(r, y, n=24):
    th = np.arange(n) * 2 * np.pi / n
    V = np.vstack([np.c_[r * np.cos(th), np.full(n, y), r * np.sin(th)], [[0, y, 0]]]); F = [[i, (i + 1) % n, n] for i in range(n)]
    return V, np.array(F)


def rect(p, e1, e2, n1=1, n2=1):
    p, e1, e2 = map(np.asarray, (p, e1, e2)); V = np.array([p + e1 * i / n1 + e2 * j / n2 for i in range(n1 + 1) for j in range(n2 + 1)]); F = []
    for i in range(n1):
        for j in range(n2):
            q = i * (n2 + 1) + j; F += [[q, q + n2 + 1, q + n2 + 2], [q, q + n2 + 2, q + 1]]
    return V, np.array(F)


def merge(parts):
    Vs, Fs, off = [], [], 0
    for V, F in parts: Vs.append(V); Fs.append(F + off); off += len(V)
    return np.vstack(Vs), np.vstack(Fs)


housing = merge([tube(RB, Y0, Y1, 96), annulus(R_HOLE, RB, Y0, square=HOUSE_X), annulus(RC + RP + 0.0015, RB, Y1), disc(RC - RP - 0.0015, Y1)])
g = a.clear_guide; GX0, GX1 = BAR_X0 - 0.014, BAR_X1 + 0.002; GZ0, GZ1 = BAR_Z0 - g, BAR_Z1 + g; GY0, GY1 = BAR_Y0 - g, BAR_Y1 + g
guide_parts = [rect([GX0, GY0, GZ0], [GX1 - GX0, 0, 0], [0, GY1 - GY0, 0], 12, 1),                                   # floor
               rect([GX0, GY0, GZ0], [GX1 - GX0, 0, 0], [0, 0, GZ1 - GZ0], 12, 1), rect([GX0, GY1, GZ0], [GX1 - GX0, 0, 0], [0, 0, GZ1 - GZ0], 12, 1),   # walls
               rect([GX0, GY0, GZ1], [LUG_X0 - 0.013 - GX0, 0, 0], [0, GY1 - GY0, 0], 2, 1), rect([LUG_X1 + 0.0008, GY0, GZ1], [GX1 - LUG_X1 - 0.0008, 0, 0], [0, GY1 - GY0, 0], 6, 1),  # ceiling, open over the lug's travel
               rect([GX0, GY0, GZ0], [0, GY1 - GY0, 0], [0, 0, GZ1 - GZ0])]                                          # end stop
guide = merge(guide_parts); guide[0][:, 0] *= sx

bodies, meta_b = [], []
mats = {"lock": {"model": "NH", "E": a.E, "nu": 0.3, "density": 1000.0}, "key": {"model": "NH", "E": a.E_key, "nu": 0.3, "density": 1000.0}}


def add_body(name, V, T, mat, mu, dirichlet=None):
    Vw = to_world(V) if name != "key" else V
    write_msh(os.path.join(AS, name + ".msh"), Vw, T)
    b = {"name": name, "type": "tet", "file": os.path.join(AS, name + ".msh"), "material": mat, "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0],
         "translation": [0, 0, 0], "initial_velocity": [0, 0, 0], "thickness": 0.0, "friction": mu, "self_collision": False}
    if dirichlet: b["dirichlet"] = dirichlet
    bodies.append(b); np.save(os.path.join(AS, name + "_rest.npy"), Vw); np.save(os.path.join(AS, name + "_tets.npy"), T)
    np.save(os.path.join(AS, name + "_faces.npy"), tet_surface(T))
    meta_b.append({"name": name, "n": int(len(Vw)), "tets": int(len(T))})


Vp, Tp = plug_mesh(); add_body("plug", Vp, Tp, "lock", 0.2)
Vb, Tb = bolt_mesh(); add_body("bolt", Vb, Tb, "lock", 0.2)

# ---------------------------------------------------------------- the key and its trajectory
fps = 50.0; sub = int(round(1.0 / fps / a.dt)); info = {}
Vk, Tk = key_mesh()
if a.poses:
    Tkey = np.load(a.poses)                                                    # [F, 4, 4] world
else:
    # synthetic: key frame X -> the section direction at angle psi (from lock x toward z), Z = Y x ... (right-handed with +Y along the axis)
    def pose(y_tip, psi):
        c, s = np.cos(psi), np.sin(psi); Rl = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])      # columns: key X, Y, Z in the lock frame
        if np.linalg.det(Rl) < 0: Rl[:, 2] *= -1
        M = np.eye(4); M[:3, :3] = Rz @ Rl; M[:3, 3] = to_world([0, y_tip, -a.axis_drop]); return M
    sm = lambda u: u * u * (3 - 2 * u)
    y_start = -0.012; segs = [("settle", a.settle), ("insert", a.t_insert), ("pause", 0.3), ("turn", a.t_turn), ("hold", a.t_hold)]
    Tl = []; ph = []; f = 0
    for nm, T_ in segs:
        n = int(round(T_ * fps)); ph.append({"name": nm, "start": f, "end": f + n - 1}); f += n
        for i in range(n):
            uu = sm((i + 1) / n)
            if nm == "settle": Tl.append(pose(y_start, np.radians(a.psi0)))
            elif nm == "insert": Tl.append(pose(y_start + uu * (a.depth - y_start), np.radians(a.psi0)))
            elif nm == "pause": Tl.append(pose(a.depth, np.radians(a.psi0)))
            elif nm == "turn": Tl.append(pose(a.depth, np.radians(a.psi0 + a.sense * a.turn * uu)))
            else: Tl.append(pose(a.depth, np.radians(a.psi0 + a.sense * a.turn)))
    Tkey = np.array([Tl[0]] + Tl); info["phases"] = ph
nkf = len(Tkey)
if not a.no_key:
    sel = np.where(Vk[:, 1] < -LB - 0.007)[0]                                   # the bow's nodes (all but its first row next to the blade)
    kf = np.einsum("fij,nj->fni", Tkey[:, :3, :3], Vk[sel]) + Tkey[:, None, :3, 3]
    np.save(os.path.join(AS, "key_bow_kf.npy"), kf.astype(np.float32))
    Vk0 = Vk @ Tkey[0, :3, :3].T + Tkey[0, :3, 3]
    add_body("key", Vk0, Tk, "key", 0.3, [{"select": [int(i) for i in sel], "motion": {"type": "keyframes", "file": os.path.join(AS, "key_bow_kf.npy"), "substeps": sub}, **({"release_frame": a.release_step} if a.release_step >= 0 else {})}])
    np.save(os.path.join(AS, "key_local.npy"), Vk); np.save(os.path.join(AS, "key_poses.npy"), Tkey); info["key_bow_nodes"] = [int(i) for i in sel]

colliders = []
for name, (V, F), mu in (("housing", housing, 0.2), ("guide", guide, 0.2)):
    write_obj(os.path.join(AS, name + ".obj"), to_world(V), F)
    colliders.append({"name": name, "type": "tri", "file": os.path.join(AS, name + ".obj"), "thickness": 0.0, "friction": mu, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0]})
    meta_b.append({"name": name, "n": int(len(V)), "collider": True}); np.save(os.path.join(AS, name + "_faces.npy"), F); np.save(os.path.join(AS, name + "_rest.npy"), to_world(V))
exclude = []
if a.asset:
    for side in a.hands.split(","):
        colliders.append({"name": "hand_" + side, "type": "tri", "file": os.path.join(a.asset, "hand_%s.obj" % side), "thickness": 0.0, "friction": 0.5,
                          "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0],
                          "motion": {"type": "keyframes", "file": os.path.join(a.asset, "hand_%s_kf.npy" % side), "substeps": sub}})
        if not a.no_key and not a.key_contact_hand and a.release_step < 0: exclude.append(["key", "hand_" + side])
fric = [["plug", "housing", a.mu_plug_housing], ["plug", "bolt", a.mu_pin_bolt], ["bolt", "guide", a.mu_bolt_guide], ["bolt", "housing", a.mu_bolt_guide]]
if not a.no_key: fric += [["key", "plug", a.mu_key_plug], ["key", "housing", 0.2]]
if a.asset and a.release_step >= 0: fric += [["key", "hand_" + sd, a.mu_grip] for sd in a.hands.split(",")]
frames = (nkf - 1) * sub if a.frames < 0 else a.frames
cfg = {
 "_comment": "Key and lock. Generated by gen_keylock.py (outside the repository).",
 "simulation": {"dt": a.dt, "frames": frames, "gravity": [0, 0, -9.81], "output_dir": os.path.join(HERE, a.name), "save_bgeo": False, "save_npy": True,
                "save_every": 10, "checkpoint_every": 0, "abort_after_capped_steps": 20},
 "materials": mats, "bodies": bodies, "colliders": colliders, "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": 0.5}],
 "contact_table": {"exclude": exclude, "friction": fric},
 "contact": {"enable": True, "d_hat": D_HAT, "epsilon": 1e-3, "K_min": 6, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01,
             "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6,
             "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 10},
             "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "auto", "self_collision_default": False,
             "friction": {"enable": True, "eps_v": 1e-3, "normal_force": "lambda"}},
 "newton": {"inner_max_iters": 30, "increment_velocity_tol": 1e-4, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
 "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-4, "max_iters": 10000, "check_interval": 8, "rigid_coarse": True},
 "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": False},
}
json.dump(cfg, open(os.path.join(HERE, a.name + ".json"), "w"), indent=1)
# the solver's global numbering: every body's free vertices (bodies in order), then every body's prescribed vertices, then the colliders
nf = 0; parts = []
for m, b in zip(meta_b, bodies):
    pres = np.zeros(m["n"], bool)
    for d in b.get("dirichlet", []):
        if d.get("release_frame", -1) < 0: pres[d["select"]] = True      # a held region that is released later is numbered with the free vertices
    parts.append(pres)
gidx = [np.zeros(len(p), int) for p in parts]; c = 0
for p, g in zip(parts, gidx): g[~p] = c + np.arange((~p).sum()); c += (~p).sum()
for p, g in zip(parts, gidx): g[p] = c + np.arange(p.sum()); c += p.sum()
for m, g in zip(meta_b, gidx): np.save(os.path.join(AS, m["name"] + "_gidx.npy"), g)
for m in meta_b[len(bodies):]: np.save(os.path.join(AS, m["name"] + "_gidx.npy"), c + np.arange(m["n"])); c += m["n"]
meta = {"bodies": meta_b, "asset": AS, "pos": list(a.pos), "yaw_deg": a.yaw, "Rz": Rz.tolist(), "psi0_deg": a.psi0, "sense": a.sense, "mirror": sx, "plug_drop": PLUG_DROP, "dt": a.dt, "save_every": 10, "fps": fps, "substeps": sub,
        "dims": dict(R=R, L=L, TB=TB, WB=WB, LB=LB, BOW_W=BOW_W, BOW_L=BOW_L, BOW_T=BOW_T, SLOT_T=SLOT_T, SLOT_W=SLOT_W, SLOT_D=SLOT_D, RC=RC, RP=RP, PIN_L=PIN_L, RB=RB, R_HOLE=R_HOLE,
                     Y0=Y0, Y1=Y1, BAR=[BAR_X0, BAR_X1, BAR_Y0, BAR_Y1, BAR_Z0, BAR_Z1], LUG=[LUG_X0, LUG_X1, LUG_Z1], HOUSE_X=HOUSE_X, GUIDE=[GX0, GX1, GY0, GY1, GZ0, GZ1]),
        "release_step": a.release_step, "depth": a.depth, "axis_drop": a.axis_drop, "options": vars(a), **info}
json.dump(meta, open(os.path.join(HERE, a.name + "_meta.json"), "w"), indent=1)
print(a.name, "plug %d nodes %d tets | bolt %d / %d | key %d / %d | frames %d = %.1f s" % (len(Vp), len(Tp), len(Vb), len(Tb), len(Vk), len(Tk), frames, frames * a.dt))
