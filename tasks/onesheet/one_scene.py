"""One-sheet task: scene geometry (metres; rig frame: z up, table z = 0, robot bases at x = +-0.2667, y = 0) and the scene dict.

A fanned pile of N paper sheets lies on a platform (a static box, top at Z_PLAT). Sheet 0 is the TOP sheet. The pile's near edge
(toward the robot, -y) overhangs the platform's near edge; each lower sheet is set back in +y (S2 for sheet 1: the unknown the policy
must feel; STAG for the others) and shifted FAN_X in +x, which exposes a strip of every lower sheet on the +x side (the right
hand's fingertip holds the pile down on sheet 1's strip, not on the top sheet).
The LEFT hand, palm up, puts its index middle phalanx (axis along +x, at y = Y_P) under the overhang and closes the thumb from above."""
import os
import numpy as np

HM = 0.005                       # sheet mesh size
SW_, SL_ = 0.09, 0.10            # sheet width (x), length (y)
T_SHEET = 0.0003                 # 0.3 mm card-like paper
XI = 5e-5                        # contact half-thickness of a sheet (as the repository's cards); rest pitch = d_hat + 2 xi = 0.3 mm
D_HAT = 2e-4
PITCH0 = 0.00033                 # initial pitch of the pile (settles to 0.30 mm)
Z_PLAT = 0.150
X_P, Y_P = -0.040, 0.340         # pinch point (on the index phalanx axis)
DEPTH = 0.010                    # nominal pinch depth: the top sheet's near edge is this far on the robot side of the phalanx axis
X_LEFT = X_P - 0.015             # top sheet's left edge (the phalanx knuckle and the curled fingers are further left)
FAN_X = 0.006
STAG = 0.015
Y_PLAT0 = Y_P + 0.0135           # platform near edge (index half width 7.7 mm + clearance)
PLAT = dict(x0=-0.085, x1=0.105, y0=Y_PLAT0, y1=0.56)


def sheet_origin(k, s2):
    """(x_left, y_near, z) of sheet k (0 = top) for a pile of N sheets; s2 = set-back of sheet 1 behind the top sheet's near edge."""
    y = Y_P - DEPTH + (0.0 if k == 0 else s2 + (k - 1) * STAG)
    return X_LEFT + k * FAN_X, y


def sheet_mesh():
    nx, ny = int(round(SW_ / HM)), int(round(SL_ / HM)); V = []; F = []
    for i in range(nx + 1):
        for j in range(ny + 1): V.append([i * HM, j * HM, 0.0])
    idx = lambda i, j: i * (ny + 1) + j
    for i in range(nx):
        for j in range(ny):
            a, b, c, d = idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)
            F += [(a, b, c), (a, c, d)] if (i + j) % 2 == 0 else [(a, b, d), (b, c, d)]
    return np.array(V), np.array(F)


def box(x0, x1, y0, y1, z0, z1):
    V = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)], float)
    F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    c = V.mean(0)                                                        # outward orientation
    for t in F:
        n = np.cross(V[t[1]] - V[t[0]], V[t[2]] - V[t[0]])
        if n @ (V[t].mean(0) - c) < 0: t[1], t[2] = t[2], t[1]
    return V, F


def write_obj(path, V, F):
    with open(path, "w") as f:
        for p in V: f.write("v %.9g %.9g %.9g\n" % tuple(p))
        for t in F: f.write("f %d %d %d\n" % tuple(int(i) + 1 for i in t))


def solver_block(kmin=6, inner=30, eps_v=1e-3, rigid_coarse=True, mu_max=0.0):
    c = {"enable": True, "d_hat": D_HAT, "epsilon": 1e-3, "K_min": kmin, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01,
         "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6, "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 10},
         "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "auto", "self_collision_default": False,
         "friction": {"enable": True, "eps_v": eps_v, "normal_force": "lambda"}}
    if mu_max > 0: c["mu_max"] = mu_max
    return {"contact": c,
            "newton": {"inner_max_iters": inner, "increment_velocity_tol": 1e-4, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
            "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-4, "max_iters": 10000, "check_interval": 8, "rigid_coarse": bool(rigid_coarse)},
            "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": False}}


def make_scene(scene_dir, n_sheets=6, s2=0.015, mu_pp=0.25, mu_fp=0.8, mu_plat=0.5, kb=3.7e-3, plate=None, mu_plate=0.5, z_index_top=None, **sol):
    """Scene dict without the hands. plate = None: the pile on the platform. plate = thickness (m): no pile; a fixed plate lies on the
    index phalanx (top face at z_index_top + plate) with friction mu_plate against everything (sensor calibration).
    Returns cfg, info (sheet names, per-sheet vertex positions at t = 0, faces)."""
    os.makedirs(scene_dir, exist_ok=True)
    base = {"move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "initial_velocity": [0, 0, 0]}
    bodies = []; colliders = []; fric = []; info = dict(sheets=[], V0=[], n_sheets=0, s2=s2, mu_pp=mu_pp, mu_fp=mu_fp)
    if plate is None:
        V, F = sheet_mesh(); write_obj(os.path.join(scene_dir, "sheet.obj"), V, F); info["F"] = F
        for k in range(n_sheets):
            x, y = sheet_origin(k, s2); z = Z_PLAT + D_HAT + XI + 5e-5 + (n_sheets - 1 - k) * PITCH0
            bodies.append({"name": "sheet%d" % k, "type": "cloth", "file": os.path.join(scene_dir, "sheet.obj"), "material": "paper", **base, "translation": [x, y, z],
                           "thickness": XI, "friction": mu_pp, "self_collision": False})
            info["sheets"].append("sheet%d" % k); info["V0"].append(V + [x, y, z])
        info["n_sheets"] = n_sheets
        Vp, Fp = box(PLAT["x0"], PLAT["x1"], PLAT["y0"], PLAT["y1"], 0.0, Z_PLAT); write_obj(os.path.join(scene_dir, "platform.obj"), Vp, Fp)
        colliders.append({"name": "platform", "type": "tri", "file": os.path.join(scene_dir, "platform.obj"), "thickness": 0.0, "friction": mu_plat, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0]})
        for i in range(n_sheets):
            fric.append(["sheet%d" % i, "platform", mu_plat])
            for j in range(i + 1, n_sheets): fric.append(["sheet%d" % i, "sheet%d" % j, mu_pp])
    else:
        Vp, Fp = box(X_P - 0.015, X_P + 0.015, Y_P - 0.02, Y_P + 0.015, z_index_top + 2e-4, z_index_top + plate); write_obj(os.path.join(scene_dir, "plate.obj"), Vp, Fp)
        colliders.append({"name": "plate", "type": "tri", "file": os.path.join(scene_dir, "plate.obj"), "thickness": 0.0, "friction": mu_plate, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0]})
    cfg = {"_comment": "Pick exactly one sheet by feel (onesheet/). Generated by one_scene.py + String_World/harness/fem/segments.py, outside the repository.",
           "simulation": {"gravity": [0, 0, -9.81], "abort_after_capped_steps": 20},
           "materials": {"paper": {"model": "cloth_stvk", "mu_mem": 3.46e5, "nu": 0.3, "density": 800.0, "thickness": T_SHEET, "k_bend": kb}},
           "bodies": bodies, "colliders": colliders, "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": 0.5}],
           "contact_table": {"exclude": [], "friction": fric}, **solver_block(**sol)}
    return cfg, info
