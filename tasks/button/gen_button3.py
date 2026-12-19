#!/usr/bin/env python
"""VERSION 2: a one-piece disc button SEWN to panel A by 4 thread springs (needs the spring-enabled solver build).
Button-through-buttonhole scene for the FEM contact solver (new research scene, outside the repository). Geometry: plan.py.

  panel_a   cloth, anchored along its left edge (Dirichlet keyframes: at rest, then the pull test). A round hole carries the stud.
  panel_b   cloth, anchored along its top and bottom edges (fixed). A vertical slit (duplicated vertices). A small patch near the slit's top
            is the right hand's scripted hold (Dirichlet keyframes, released at the release frame).
  button    ONE stiff tet disc (40 x 6 mm). 4 tension-only springs (the thread) join 4 points of its near face to panel A's cloth.
            The scripted hold is a small patch of the DISC (--hold centre: the 18 nodes within 6 mm of the axis on its near side, where a
            fingertip presses it through panel A's cloth; Dirichlet keyframes, released at the release frame).
  hands     keyframed triangle colliders from the bake (optional).

  python gen_button.py <name> [--poses ik/poses.npz --asset hand/asset_x] [plan options]
Without --poses the planned poses of plan.py are used directly (the physics-only stage with scripted handles and no hands)."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os
import numpy as np
from scipy.spatial import Delaunay
import plan3 as PL

ap = argparse.ArgumentParser()
ap.add_argument("name")
ap.add_argument("--poses", default=None, help="npz from hand/gen_button_motion.py: stud_T, patch_T [F,4,4] (metres), f_release")
ap.add_argument("--asset", default=None, help="baked hand directory")
ap.add_argument("--frames", type=int, default=-1, help="solver steps (default: the whole plan)")
ap.add_argument("--slit", type=float, default=PL.SLIT, help="cm")
ap.add_argument("--phi", type=float, default=PL.PHI); ap.add_argument("--speed", type=float, default=2.0); ap.add_argument("--m0", type=float, default=0.4); ap.add_argument("--m1", type=float, default=1.6)
ap.add_argument("--frac", type=float, default=0.58, help="fraction of the diameter through the slit when the pinch lets go"); ap.add_argument("--push", type=float, default=0.5); ap.add_argument("--pull", type=float, default=0.4)
ap.add_argument("--entry-x", type=float, default=1.0); ap.add_argument("--slack", type=float, default=0.4); ap.add_argument("--pull-y", type=float, default=1.5); ap.add_argument("--pull-z", type=float, default=3.5)
ap.add_argument("--stop-after", default=None, help="end the plan after this phase (stages)"); ap.add_argument("--pinch", action="store_true", help="the button is held by the left hand's pinch: its only Dirichlet region is the start-up fixation, released at 0.5 s")
ap.add_argument("--no-b", action="store_true", help="no panel B (stage a: the pinch alone)")
ap.add_argument("--no-patch", action="store_true", help="panel B is not held by the right hand's patch")
ap.add_argument("--mu-mem", type=float, default=3000.0, help="N/m"); ap.add_argument("--k-bend", type=float, default=3e-5); ap.add_argument("--t-cloth", type=float, default=0.0005)
ap.add_argument("--rho-cloth", type=float, default=400.0); ap.add_argument("--E-stud", type=float, default=1e8); ap.add_argument("--rho-stud", type=float, default=600.0)
ap.add_argument("--a-back", type=float, default=0.0, help="cm panel A's edge is drawn back along the button's axis during the flatten (so panel A ends in front of panel B)")
ap.add_argument("--thread-k", type=float, default=PL.THREAD_K); ap.add_argument("--thread-len", type=float, default=PL.THREAD, help="cm")
ap.add_argument("--mu-cloth-stud", type=float, default=0.25); ap.add_argument("--mu-cloth", type=float, default=0.3); ap.add_argument("--mu-hand-cloth", type=float, default=0.5); ap.add_argument("--mu-hand-stud", type=float, default=0.8)
ap.add_argument("--kmin", type=int, default=6); ap.add_argument("--inner", type=int, default=30); ap.add_argument("--dt", type=float, default=0.002)
ap.add_argument("--self-collision", action="store_true")
ap.add_argument("--compliant", default="", help="comma list of finger links made force-controlled (fem_spring/compliant_hand.py), e.g. right_thumb")
ap.add_argument("--hands", default="left,right", help="which hands are colliders"); ap.add_argument("--fc-E", type=float, default=5e7); ap.add_argument("--no-rigid-coarse", action="store_true")
ap.add_argument("--edge-freeze", default=None, help="f0,f1: panel A's prescribed edge keeps its frame-f0 position until f1, then moves under the slit before the pulls")
ap.add_argument("--b-yaw", type=float, default=0.0, help="deg: panel B turned about the vertical through its slit (perturbed start)")
ap.add_argument("--b-shift", type=float, default=0.0, help="cm: panel B (and its slit) shifted along x: a perturbed start for the open-loop control")
ap.add_argument("--eps-v", type=float, default=1e-3)
ap.add_argument("--fc-K", type=float, default=2000.0); ap.add_argument("--fc-Fmax", type=float, default=3.0); ap.add_argument("--fc-mu", type=float, default=0.8)
a = ap.parse_args()
if a.asset: a.asset = os.path.abspath(a.asset)
if a.poses: a.poses = os.path.abspath(a.poses)
import sys; sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
HERE = SP.out(os.environ.get("SW_BUTTON_DIR", "button")); AS = os.path.join(HERE, "scene_" + a.name)      # outputs (outside the repository): <name>.json, <name>_meta.json, scene_<name>/
SPRING_BIN = SP.CS_RUN_SPRING; os.makedirs(AS, exist_ok=True)       # (recorded in the meta only; originally button/bin/cs_run_spring2 with --compliant, else an older spring build cs_run_spring)
D_HAT = 2e-4; CM = 0.01; fps = PL.FPS; sub = int(round(1.0 / fps / a.dt))
plan = PL.make_plan(phi=a.phi, m0=a.m0, m1=a.m1, speed=a.speed, frac=a.frac, push=a.push, pull=a.pull, pull_y=a.pull_y, pull_z=a.pull_z, entry_x=a.entry_x, slack=a.slack, stop_after=a.stop_after)
F = len(plan["center"]); f_rel = plan["f_release"]; f_open = plan["f_open"]; PH = {p["name"]: p for p in plan["phases"]}
f_scr = (PH["push"]["end"] + 1) if "push" in PH else F          # scripted twin: the disc patch rides the plan to the end of the push
f_fix = plan["f_fix_end"]


def write_msh(path, V, T):
    with open(path, "w") as f:
        f.write("$MeshFormat\n2.2 0 8\n$EndMeshFormat\n$Nodes\n%d\n" % len(V))
        for i, p in enumerate(V): f.write("%d %.9g %.9g %.9g\n" % (i + 1, *p))
        f.write("$EndNodes\n$Elements\n%d\n" % len(T))
        for i, t in enumerate(T): f.write("%d 4 2 0 1 %d %d %d %d\n" % (i + 1, *(t + 1)))
        f.write("$EndElements\n")


def write_obj(path, V, Fc):
    with open(path, "w") as f:
        for p in V: f.write("v %.9g %.9g %.9g\n" % tuple(p))
        for t in Fc: f.write("f %d %d %d\n" % tuple(int(i) + 1 for i in t))


def tet_surface(T):
    f = np.vstack([T[:, [0, 2, 1]], T[:, [0, 1, 3]], T[:, [0, 3, 2]], T[:, [1, 2, 3]]]); s = np.sort(f, axis=1)
    _, i, c = np.unique(s, axis=0, return_index=True, return_counts=True)
    return f[i[c == 1]]


# ---------------------------------------------------------------- the stud (local coordinates u = W, a = A, v = T; cm)
def stud_mesh():
    g = np.array([-0.8, -0.4, -0.2, 0.0, 0.2, 0.4, 0.8]); pts = [(u, v) for u in g for v in g]
    r1, n1, n2 = 1.4, 24, 32
    pts += [(r1 * np.cos(t), r1 * np.sin(t)) for t in (np.arange(n1) + 0.5) * 2 * np.pi / n1]
    ring0 = len(pts)
    pts += [(PL.DISC_R * np.cos(t), PL.DISC_R * np.sin(t)) for t in np.arange(n2) * 2 * np.pi / n2]
    P2 = np.array(pts); tri = Delaunay(P2).simplices
    e1, e2 = P2[tri[:, 1]] - P2[tri[:, 0]], P2[tri[:, 2]] - P2[tri[:, 0]]; ar = 0.5 * np.abs(e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0]); tri = tri[ar > 1e-9]; ar = ar[ar > 1e-9]
    cen = P2[tri].mean(1); au, av = np.abs(cen[:, 0]), np.abs(cen[:, 1])
    in_shank = (au < PL.SHANK_W / 2) & (av < PL.SHANK_W / 2); in_collar = (au < PL.COLLAR_HALF) & (av < PL.COLLAR_HALF); in_handle = (au < PL.HANDLE_HALF_W) & (av < PL.HANDLE_HALF_T)
    assert abs(ar[in_shank].sum() - PL.SHANK_W ** 2) < 1e-9 and abs(ar[in_collar].sum() - 4 * PL.COLLAR_HALF ** 2) < 1e-9 and abs(ar[in_handle].sum() - 4 * PL.HANDLE_HALF_W * PL.HANDLE_HALF_T) < 1e-9
    poly = 0.5 * n2 * PL.DISC_R ** 2 * np.sin(2 * np.pi / n2); assert abs(ar.sum() - poly) < 1e-9, (ar.sum(), poly)
    # the thread shank: a 4 x 4 mm pillar BONDED to the disc's near face (same tet body, shared vertices), then the disc's 3 layers
    planes = [-PL.DISC_T / 2 - PL.SHANK_L, -PL.DISC_T / 2 - PL.SHANK_L / 2, -PL.DISC_T / 2, -PL.DISC_T / 6, PL.DISC_T / 6, PL.DISC_T / 2]
    masks = [in_shank] * 2 + [np.ones(len(tri), bool)] * 3
    n2d = len(P2); V = []
    for l, y in enumerate(planes):
        Q = P2.copy()
        if l in (len(planes) - 4, len(planes) - 1): Q[ring0:] *= (PL.DISC_R - PL.DISC_CHAMFER) / PL.DISC_R          # chamfered rim on both faces
        V += [[q[0], y, q[1]] for q in Q]
    V = np.array(V); T = []
    for l in range(len(planes) - 1):
        for t in tri[masks[l]]:
            w = sorted(t); b = [l * n2d + i for i in w]; tp = [(l + 1) * n2d + i for i in w]
            T += [[b[0], b[1], b[2], tp[0]], [b[1], b[2], tp[0], tp[1]], [b[2], tp[0], tp[1], tp[2]]]
    T = np.array(T); used = np.unique(T); re = -np.ones(len(V), int); re[used] = np.arange(len(used)); V, T = V[used], re[T]
    vol = np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]]); assert np.abs(vol).min() > 1e-12
    T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
    return V, T


# ---------------------------------------------------------------- cloth panels (world, cm)
def grid(xr, zr, y, h):
    nx, nz = int(round((xr[1] - xr[0]) / h)), int(round((zr[1] - zr[0]) / h))
    V = np.array([[xr[0] + i * h, y, zr[0] + j * h] for i in range(nx + 1) for j in range(nz + 1)]); idx = lambda i, j: i * (nz + 1) + j; Fc = []
    for i in range(nx):
        for j in range(nz):
            q = [idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)]
            Fc += [[q[0], q[1], q[2]], [q[0], q[2], q[3]]] if (i + j) % 2 == 0 else [[q[0], q[1], q[3]], [q[1], q[2], q[3]]]
    return V, np.array(Fc), nx, nz


def compress(V, Fc):
    used = np.unique(Fc); re = -np.ones(len(V), int); re[used] = np.arange(len(used)); return V[used], re[Fc], re


Va, Fa, nxa, nza = grid(PL.A_X, PL.A_Z, PL.YA, PL.H_MESH)
a_anchor = np.where(Va[:, 2] < PL.A_Z[0] + 1e-6)[0]
print("panel A: %d vertices, %d triangles (no hole)" % (len(Va), len(Fa)))

Vb, Fb, nxb, nzb = grid(PL.B_X, PL.B_Z, PL.YB, PL.H_MESH)
on_slit = np.where((np.abs(Vb[:, 0]) < 1e-6) & (np.abs(Vb[:, 2] - PL.ZC) < a.slit / 2 - 1e-6))[0]
dup = {int(v): len(Vb) + k for k, v in enumerate(on_slit)}; Vb = np.vstack([Vb, Vb[on_slit]])
cenx = Vb[Fb].mean(1)[:, 0]
for t in np.where(cenx > 0)[0]: Fb[t] = [dup.get(int(v), int(v)) for v in Fb[t]]
slit_pairs = np.array([[v, dup[int(v)]] for v in on_slit])
b_anchor = np.where((Vb[:, 2] < PL.B_Z[0] + 1e-6) | (Vb[:, 2] > PL.B_Z[1] - 1e-6))[0]
b_patch_ = np.where(np.linalg.norm(Vb - PL.PATCH, axis=1) < PL.PATCH_R)[0]; cy_, sy_ = np.cos(np.radians(a.b_yaw)), np.sin(np.radians(a.b_yaw)); Vb = np.c_[cy_ * Vb[:, 0] - sy_ * (Vb[:, 1] - PL.YB), PL.YB + sy_ * Vb[:, 0] + cy_ * (Vb[:, 1] - PL.YB), Vb[:, 2]] + np.array([a.b_shift, 0.0, 0.0])
b_patch = b_patch_
print("panel B: %d vertices, %d triangles; slit %g cm = %d duplicated vertices; patch %d vertices; anchors %d" % (len(Vb), len(Fb), a.slit, len(on_slit), len(b_patch), len(b_anchor)))

Vs, Ts = stud_mesh()
s_handle = np.where((np.hypot(Vs[:, 0], Vs[:, 2]) < 0.6) & (Vs[:, 1] < 0))[0]; s_disc = np.where(Vs[:, 1] > -PL.DISC_T / 2 - 1e-9)[0]          # the held patch: the centre of the near side (with the pillar)
holes = []
print("button: %d vertices, %d tets (disc + bonded 4 x 4 x %.1f mm thread pillar); held patch %d nodes" % (len(Vs), len(Ts), 10 * PL.SHANK_L, len(s_handle)))

# ---------------------------------------------------------------- poses per frame (cm -> m at the end)
if a.poses:
    z = np.load(a.poses, allow_pickle=True); ST = z["stud_T"].copy(); PT = z["patch_T"].copy(); ST[:, :3, 3] *= 100; PT[:, :3, 3] *= 100
    assert len(ST) >= F, "the IK recording is shorter than the plan (%d frames against %d)" % (len(ST), F)
    ST = ST[:F]; PT = PT[:F]
    np.save(os.path.join(AS, "disc_cmd.npy"), z["stud_T"])                 # the disc pose the pinch is commanded to carry (FK of the wrist), metres
    if a.pinch: ST = np.array([PL.stud_T(plan["center"][f], plan["phi"][f]) for f in range(F)])   # the free button starts at the planned rest pose
else:
    ST = np.array([PL.stud_T(plan["center"][f], plan["phi"][f]) for f in range(F)]); PT = np.array([PL.patch_T(plan["patch"][f]) for f in range(F)])
for f in range(f_scr, F): ST[f] = ST[f_scr - 1]
for f in range(min(f_rel, F), F): PT[f] = PT[f_rel - 1]
Vs0 = Vs @ ST[0, :3, :3].T + ST[0, :3, 3]
kf_handle = np.einsum("fij,nj->fni", ST[:, :3, :3], Vs[s_handle]) + ST[:, None, :3, 3]
rel = np.einsum("fij,jk->fik", PT, np.linalg.inv(PT[0]))
kf_patch = np.einsum("fij,nj->fni", rel[:, :3, :3], Vb[b_patch]) + rel[:, None, :3, 3]
# panel A's prescribed edge rides the stud's rigid motion until the release (ST is frozen after it), then the pull test's offsets are added
edge = plan["a_edge"]
if a.edge_freeze:                                 # hand-over variant: panel A's edge stays put between two frames, then goes under the slit
    e0, e1 = [int(v) for v in a.edge_freeze.split(",")]; edge = edge.copy(); tgt = np.array([0.0, PL.YB - 0.8]); pull0 = PH["pull_1"]["start"] if "pull_1" in PH else F
    for f in range(e0, F):
        w = PL.minjerk((f - e1) / 60.0); edge[f, :2] = edge[e0, :2] * (1 - w) + tgt * w + (plan["a_edge"][f, :2] - plan["a_edge"][min(pull0 - 1, F - 1), :2] if f >= pull0 else 0)
kf_a = Va[a_anchor][None] + (edge - edge[0])[:, None, :]            # panel A's prescribed bottom edge (plan3.make_plan)


np.save(os.path.join(AS, "kf_handle.npy"), (kf_handle * CM).astype(np.float32)); np.save(os.path.join(AS, "kf_patch.npy"), (kf_patch * CM).astype(np.float32))
np.save(os.path.join(AS, "kf_a_anchor.npy"), (kf_a * CM).astype(np.float32))
# the sewing: 4 tension-only cables from the pillar's bottom corners to the panel A vertices in front of them
bot = [int(np.argmin(np.linalg.norm(Vs - np.array([su * PL.SHANK_W / 2, -PL.DISC_T / 2 - PL.SHANK_L, sv * PL.SHANK_W / 2]), axis=1))) for su in (-1, 1) for sv in (-1, 1)]
topn = [int(np.argmin(np.linalg.norm(Vs - np.array([su * PL.SHANK_W / 2, -PL.DISC_T / 2, sv * PL.SHANK_W / 2]), axis=1))) for su in (-1, 1) for sv in (-1, 1)]
springs = []; thread = []
for h in bot:
    j = int(np.argmin(np.linalg.norm(Va - Vs0[h], axis=1))); l = float(np.linalg.norm(Va[j] - Vs0[h])); thread.append((h, j, l))
    springs.append({"a": {"body": "stud", "vertex": h}, "b": {"body": "panel_a", "vertex": j}, "stiffness": a.thread_k, "rest_length": a.thread_len * CM, "damping": 0.05, "mode": "tension"})
print("sewing: pillar bottom vertex -> panel A vertex, initial length mm: %s; tension-only cables, rest %.2f mm, k %g N/m" % ([(h, j, round(10 * l, 2)) for h, j, l in thread], 10 * a.thread_len, a.thread_k))
np.save(os.path.join(AS, "thread_disc_end.npy"), np.array(topn))
write_obj(os.path.join(AS, "panel_a.obj"), Va * CM, Fa); write_obj(os.path.join(AS, "panel_b.obj"), Vb * CM, Fb); write_msh(os.path.join(AS, "stud.msh"), Vs0 * CM, Ts)
P = lambda n: os.path.join(AS, n); kfm = lambda n: {"type": "keyframes", "file": P(n), "substeps": sub}
rel_step = f_rel * sub; scr_step = f_scr * sub; fix_step = f_fix * sub
cb = lambda n, f, dr: {"name": n, "type": "cloth", "file": P(f), "material": "cloth", "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0],
                       "initial_velocity": [0, 0, 0], "thickness": a.t_cloth / 2, "friction": a.mu_cloth, "self_collision": bool(a.self_collision), "dirichlet": dr}
dr_b = [{"select": [int(i) for i in b_anchor]}]
if not a.no_patch: dr_b.append({"select": [int(i) for i in b_patch], "motion": kfm("kf_patch.npy"), "release_frame": rel_step})
bodies = [cb("panel_a", "panel_a.obj", [{"select": [int(i) for i in a_anchor], "motion": kfm("kf_a_anchor.npy")}])] + ([] if a.no_b else [cb("panel_b", "panel_b.obj", dr_b)]) + [
          {"name": "stud", "type": "tet", "file": P("stud.msh"), "material": "stud", "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0],
           "initial_velocity": [0, 0, 0], "thickness": 0.0, "friction": a.mu_cloth_stud, "self_collision": False,
           "dirichlet": [{"select": [int(i) for i in s_handle], "release_frame": fix_step}] if a.pinch else [{"select": [int(i) for i in s_handle], "motion": kfm("kf_handle.npy"), "release_frame": scr_step}]}]
colliders = []; fric = [["panel_a", "stud", a.mu_cloth_stud]] + ([] if a.no_b else [["panel_b", "stud", a.mu_cloth_stud], ["panel_a", "panel_b", a.mu_cloth]])
if a.asset:
    for side in ("left", "right"):
        colliders.append({"name": "hand_" + side, "type": "tri", "file": os.path.join(a.asset, "hand_%s.obj" % side), "thickness": 0.0, "friction": 0.5, "scale": [1, 1, 1], "rotation": [0, 0, 0],
                          "translation": [0, 0, 0], "motion": {"type": "keyframes", "file": os.path.join(a.asset, "hand_%s_kf.npy" % side), "substeps": sub}})
        fric += [["panel_a", "hand_" + side, a.mu_hand_cloth], ["stud", "hand_" + side, a.mu_hand_stud]] + ([] if a.no_b else [["panel_b", "hand_" + side, a.mu_hand_cloth]])
frames = (F - 1) * sub if a.frames < 0 else a.frames
cfg = {
 "_comment": "Button through a buttonhole. Generated by gen_button.py (outside the repository).",
 "simulation": {"dt": a.dt, "frames": frames, "gravity": [0, 0, -9.81], "output_dir": os.path.join(HERE, a.name), "save_bgeo": False, "save_npy": True,
                "save_every": 10, "checkpoint_every": 500, "abort_after_capped_steps": 20},
 "materials": {"cloth": {"model": "cloth_stvk", "mu_mem": a.mu_mem, "nu": 0.3, "density": a.rho_cloth, "thickness": a.t_cloth, "k_bend": a.k_bend},
               "stud": {"model": "NH", "E": a.E_stud, "nu": 0.3, "density": a.rho_stud}, "thread": {"model": "NH", "E": 1e6, "nu": 0.3, "density": 500.0}},
 "springs": springs,
 "bodies": bodies, "colliders": colliders, "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": 0.5}],
 "contact_table": {"exclude": [], "friction": fric},
 "contact": {"enable": True, "d_hat": D_HAT, "epsilon": 1e-3, "K_min": a.kmin, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01,
             "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6,
             "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 10},
             "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "auto", "self_collision_default": False,
             "friction": {"enable": True, "eps_v": a.eps_v, "normal_force": "lambda"}},
 "newton": {"inner_max_iters": a.inner, "increment_velocity_tol": 1e-4, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
 "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-4, "max_iters": 10000, "check_interval": 8, "rigid_coarse": True},
 "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": False},
}
n_fc = 0; fc_meta = None
if a.compliant:
    import sys; sys.path.insert(0, SP.COMMON)
    from String_World.FEM.extensions.bimanual import compliant_hand
    ch = compliant_hand.build(a.asset, os.path.join(AS, "fc"), a.compliant.split(","), K=a.fc_K, F_max=a.fc_Fmax, zeta=1.0, friction=a.fc_mu, mu_hand=0.5, substeps=sub, E=a.fc_E)
    ch.install(cfg, objects=["panel_a", "stud"] + ([] if a.no_b else ["panel_b"]), mu=a.fc_mu)
    n_fc = sum(g["n_vertices"] for g in ch.meta["links"].values()); fc_meta = ch.meta["meta_file"]
    print("force-controlled links:", {k: (g["n_vertices"], "mass %.1f g" % (g["mass"] * 1e3)) for k, g in ch.meta["links"].items()}, "K %g N/m, F_max %g N per link axis" % (a.fc_K, a.fc_Fmax))
keep = ["hand_" + h for h in a.hands.split(",")]
cfg["colliders"] = [c for c in cfg["colliders"] if not c["name"].startswith("hand_") or c["name"] in keep]
used = {b["name"] for b in cfg["bodies"]} | {c["name"] for c in cfg["colliders"]}
cfg["contact_table"]["friction"] = [f for f in cfg["contact_table"]["friction"] if f[0] in used and f[1] in used]
cfg["contact_table"]["exclude"] = [e for e in cfg["contact_table"].get("exclude", []) if e[0] in used and e[1] in used]
if a.no_rigid_coarse: cfg["linear_solver"]["rigid_coarse"] = False
json.dump(cfg, open(os.path.join(HERE, a.name + ".json"), "w"), indent=1)

# ---------------------------------------------------------------- sidecar: the solver's global numbering and everything the analysis / renderer need
# free vertices of every body (bodies in order), then the prescribed ones (a region with a release frame counts as free), then the colliders
names = ["panel_a", "panel_b", "stud"]; nv = [len(Va), 0 if a.no_b else len(Vb), len(Vs)]; pres = [np.zeros(n, bool) for n in nv]
pres[0][a_anchor] = True
if not a.no_b: pres[1][b_anchor] = True
gidx = [np.zeros(n, int) for n in nv]; c = 0
for p_, g in zip(pres, gidx): g[~p_] = c + np.arange((~p_).sum()); c += (~p_).sum()
c += n_fc                                  # the force-controlled links are free bodies after ours
for p_, g in zip(pres, gidx): g[p_] = c + np.arange(p_.sum()); c += p_.sum()
for nm, g in zip(names, gidx): np.save(P(nm + "_gidx.npy"), g)
np.save(P("panel_a_faces.npy"), Fa); np.save(P("panel_b_faces.npy"), Fb); np.save(P("stud_faces.npy"), tet_surface(Ts)); np.save(P("stud_tets.npy"), Ts)
np.save(P("panel_a_rest.npy"), Va * CM); np.save(P("panel_b_rest.npy"), Vb * CM); np.save(P("stud_local.npy"), Vs * CM); np.save(P("stud_rest.npy"), Vs0 * CM)
np.save(P("thread.npy"), np.array([[h, j] for h, j, _ in thread]));  np.save(P("slit_pairs.npy"), slit_pairs); np.save(P("stud_disc.npy"), s_disc); np.save(P("stud_handle.npy"), s_handle); np.save(P("b_patch.npy"), b_patch); np.save(P("a_anchor.npy"), a_anchor)
STm = ST.copy(); STm[:, :3, 3] *= CM; PTm = PT.copy(); PTm[:, :3, 3] *= CM; np.save(P("stud_T.npy"), STm); np.save(P("patch_T.npy"), PTm)
meta = {"name": a.name, "asset": AS, "hand_asset": a.asset, "n_body_vertices": int(sum(nv)) + n_fc, "compliant": a.compliant, "fc_meta": fc_meta, "nv": dict(zip(names, map(int, nv))), "dt": a.dt, "save_every": 10, "fps": fps, "substeps": sub,
        "frames": frames, "f_release": int(f_rel), "release_step": int(rel_step), "f_open": int(f_open), "open_step": int(f_open * sub), "scripted_release_step": int(scr_step), "fix_step": int(fix_step), "pinch": bool(a.pinch), "phases": plan["phases"], "plan": plan["params"], "slit_cm": a.slit, "YA": PL.YA, "YB": PL.YB, "ZC": PL.ZC,
        "patch": not a.no_patch, "thread_k": a.thread_k, "thread_len_m": a.thread_len * CM, "solver": SPRING_BIN, "options": vars(a)}
json.dump(meta, open(os.path.join(HERE, a.name + "_meta.json"), "w"), indent=1)
dl = [(b["name"], len(d["select"]), d.get("release_frame", "never"), "keyframes" if "motion" in d else "fixed") for b in cfg["bodies"] for d in b.get("dirichlet", [])]
print("Dirichlet regions (body, vertices, release step, kind):", dl)
print(a.name, "frames %d = %.1f s; right hand lets go at step %d; phases %s" % (frames, frames * a.dt, rel_step, " ".join("%s:%d" % (p["name"], p["start"] * sub) for p in plan["phases"])))
