"""Pin-tumbler lock: the scene dict without hands (plug, pins, housing, driver springs, the plug's return spring, optional tools)."""
import os
import numpy as np
import lock_mesh as M

MM = M.MM
D_HAT = 2e-4
K_DRV, F_PRE, C_DRV = 20.0, 0.10, 0.3          # driver springs: N/m, preload N, damping N s/m
Z_ANCH = 55 * MM                                # the springs' fixed ends (lock frame z)
K_RET, C_RET = 0.002, 1.5e-3                    # plug return spring N m/rad, dashpot N m s/rad
DENS = dict(plug=1500.0, pin=2000.0, wrench=1200.0, pick=700.0)
O_DEF = (-0.02, 0.38, 0.20)                     # world position of the lock frame's origin when the lock is placed for the robot


def to_world(p, O=None):
    """Lock frame (plug axis +y) -> world. O None: identity (stage 1 runs in the lock frame). Else the lock faces +x: world = O + (-y, x, z)."""
    p = np.asarray(p, float)
    if O is None: return p
    return np.asarray(O, float) + np.stack([-p[..., 1], p[..., 0], p[..., 2]], -1)


def to_lock(p, O=None):
    p = np.asarray(p, float)
    if O is None: return p
    q = p - np.asarray(O, float); return np.stack([q[..., 1], -q[..., 0], q[..., 2]], -1)


def lock_params(seed):
    """The hidden state of a lock: binding offsets d (m; ascending d = binding order), key pin lengths (m), pin friction, return preload."""
    rng = np.random.default_rng(1000 + int(seed))
    d = rng.permutation([0.0, 0.5, 1.0]) * MM
    while True:
        l = np.round(rng.uniform(13.3, 15.0, 3), 1)
        if np.abs(l[:, None] - l[None, :])[np.triu_indices(3, 1)].min() >= 0.5: break
    return dict(seed=int(seed), d=d.tolist(), lengths=(l * MM).tolist(), mu_pin=float(np.round(rng.uniform(0.2, 0.3), 2)), tau_pre=float(np.round(rng.uniform(2.5, 4.0), 1)) * 1e-3)


def solver_block(inner=20, eps_v=3e-4, incr=5e-3, rigid_coarse=False):
    c = {"enable": True, "d_hat": D_HAT, "epsilon": 1e-3, "K_min": 6, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01,
         "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6, "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 10},
         "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "auto", "self_collision_default": False,
         "friction": {"enable": True, "eps_v": eps_v, "normal_force": "lambda"}}
    return {"contact": c,
            "newton": {"inner_max_iters": inner, "increment_velocity_tol": incr, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
            "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-4, "max_iters": 10000, "check_interval": 8, "rigid_coarse": bool(rigid_coarse)},
            "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": False}}


def make_scene(scene_dir, lp, O=None, tools=(), E=5e7, E_pick=1e9, rho_pick=7000.0, pcg_tol=1e-4, mu_plug=0.05, mu_pp=0.1, pick_pose=None, wrench=True, **sol):
    """lp: lock_params(seed). O: world position of the lock frame's origin (front-face centre of the plug).
    tools: subset of ('wrench', 'pick'); pick_pose = world position of the pick tip's top centre at t = 0."""
    os.makedirs(scene_dir, exist_ok=True); W = lambda p: to_world(p, O)
    base = {"move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "initial_velocity": [0, 0, 0], "thickness": 0.0, "self_collision": False, "translation": [0, 0, 0]}
    bodies = []; info = dict(O=(None if O is None else list(map(float, O))), lp=lp, scene_dir=scene_dir, order=[], n={}, mass={})
    def add(name, V, T, mat, mu):
        Vw = W(V); M.write_msh(os.path.join(scene_dir, name + ".msh"), Vw, T); M.write_obj(os.path.join(scene_dir, name + "_surface.obj"), Vw, M.surface_tris(T)); np.save(os.path.join(scene_dir, name + "_rest.npy"), Vw)
        bodies.append({"name": name, "type": "tet", "file": os.path.join(scene_dir, name + ".msh"), "material": mat, **base, "friction": mu})
        info["order"].append(name); info["n"][name] = len(V); info["mass"][name] = float(M.tet_volumes(V, T).sum() * DENS[mat])
    Vp, Tp = M.plug_mesh(); add("plug", Vp, Tp, "plug", 0.3)
    pins = M.pin_meshes(lp["lengths"])
    for nm in sorted(pins): add(nm, *pins[nm], "pin", lp["mu_pin"])
    Vh, Fh = M.housing_mesh(lp["d"]); M.write_obj(os.path.join(scene_dir, "housing.obj"), W(Vh), Fh)
    colliders = [{"name": "housing", "type": "tri", "file": os.path.join(scene_dir, "housing.obj"), "thickness": 0.0, "friction": lp["mu_pin"], "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0]}]
    springs = []; fr = [["plug", "housing", mu_plug]]
    for i in range(M.NPIN):
        top = np.array([0.0, M.PIN_Y[i], M.ZSEAT + 2 * M.GAP0 + lp["lengths"][i] + M.DRV_L]); L0 = Z_ANCH - top[2]
        springs.append({"a": {"body": "dr%d" % i, "nearest": W(top).tolist()}, "b": {"point": W([0.0, M.PIN_Y[i], Z_ANCH]).tolist()}, "stiffness": K_DRV, "rest_length": float(L0 + F_PRE / K_DRV), "damping": C_DRV, "mode": "compression"})
        fr += [["kp%d" % i, "dr%d" % i, mu_pp], ["kp%d" % i, "plug", lp["mu_pin"]], ["dr%d" % i, "plug", lp["mu_pin"]], ["kp%d" % i, "housing", lp["mu_pin"]], ["dr%d" % i, "housing", lp["mu_pin"]]]
    # return spring: angle of the plug's bottom vertex b about +y, relative to the world direction -x: -90 deg at rest, more negative when the plug is turned by the wrench
    th_pre = np.degrees(lp["tau_pre"] / K_RET); ib = int(np.argmin(np.linalg.norm(Vp - np.array([0, 0.023, -0.0182]), axis=1)))
    phi0 = -float(np.degrees(np.arctan2(-Vp[ib, 2], -Vp[ib, 0])))          # angle of b about +y from the direction -x (right-handed): -90 deg for a vertex straight below the axis
    tors = [{"axis": [{"point": W([0, 0, 0]).tolist()}, {"point": W([0, M.LP, 0]).tolist()}], "a": {"point": W([-0.018, 0.023, 0]).tolist()}, "b": {"body": "plug", "vertex": ib},
             "stiffness": K_RET, "rest_angle": phi0 + th_pre, "damping": C_RET, "max_angle": phi0, "limit_stiffness": 1.0}]
    mats = {"plug": {"model": "NH", "E": E, "nu": 0.3, "density": DENS["plug"]}, "pin": {"model": "NH", "E": E, "nu": 0.3, "density": DENS["pin"]}}
    if "wrench" in tools:
        Vw, Tw = M.wrench_mesh(); add("wrench", Vw, Tw, "wrench", 0.5); mats["wrench"] = {"model": "NH", "E": 2e8, "nu": 0.3, "density": DENS["wrench"]}
        fr += [["wrench", "plug", 0.3], ["wrench", "housing", 0.1]]
    if "pick" in tools:
        Vk, Tk = M.pick_mesh(); add("pick", Vk + np.asarray(pick_pose, float), Tk, "pick", 0.5); mats["pick"] = {"model": "NH", "E": E_pick, "nu": 0.3, "density": rho_pick}; info["mass"]["pick"] *= rho_pick / DENS["pick"]
        fr += [["pick", "plug", 0.1], ["pick", "housing", 0.1]] + [["pick", "kp%d" % i, 0.2] for i in range(M.NPIN)]
        if "wrench" in tools: fr.append(["pick", "wrench", 0.1])
    cfg = {"_comment": "Pin-tumbler lock (lockpick/). Generated by lock_scene.py, outside the repository.",
           "simulation": {"gravity": [0, 0, -9.81], "abort_after_capped_steps": 20}, "materials": mats, "bodies": bodies, "colliders": colliders, "planes": [],
           "springs": springs, "torsions": tors, "contact_table": {"exclude": [], "friction": fr}, **solver_block(**sol)}
    cfg["linear_solver"]["rel_tol"] = pcg_tol
    info.update(th_pre=th_pre, k_ret=K_RET, k_drv=K_DRV, f_pre=F_PRE, n_housing=len(Vh), tools=list(tools))
    return cfg, info


def body_slices(info):
    o = 0; out = {}
    for nm in info["order"]: out[nm] = slice(o, o + info["n"][nm]); o += info["n"][nm]
    return out


def truth(X, info, rest=None):
    """Ground truth from one state: plug angle (deg, positive = turned by the wrench), plug shift, pin heights above rest (mm)."""
    sl = body_slices(info); X = to_lock(X[:sum(info["n"][nm] for nm in info["order"])], info["O"]); rest = rest or {nm: to_lock(np.load(os.path.join(info["scene_dir"], nm + "_rest.npy")), info["O"]) for nm in info["order"]}
    Rm, t, _ = M.rigid_fit(X[sl["plug"]], rest["plug"]); ang = np.degrees(np.arctan2(Rm[2, 0], Rm[0, 0]))       # about +y: x axis -> (cos, 0, -sin); wrench direction negative
    out = dict(plug_deg=float(ang), plug_c=((X[sl["plug"]].mean(0) - rest["plug"].mean(0)) / MM).tolist())
    for i in range(M.NPIN):
        for p in ("kp", "dr"): out["%s%d" % (p, i)] = float((X[sl["%s%d" % (p, i)]][:, 2].mean() - rest["%s%d" % (p, i)][:, 2].mean()) / MM)
    return out
