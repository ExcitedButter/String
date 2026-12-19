"""Child-proof cap task: the scene dict without hands (bottle, inner cap, outer cap, the two mechanism springs, solver block)."""
import os
import numpy as np
import cap_mesh as M

D_HAT = 2e-4
K_LIFT, F_PRELOAD, C_LIFT = 400.0, 1.0, 2.0        # lift spring (compression only): stiffness N/m, preload at rest N, damping N s/m
K_RET = 5000.0                                      # retainer (tension only), taut at the rest position
DENS_CAP, DENS_BOTTLE = 900.0, 700.0


def solver_block(inner=30, eps_v=1e-4, incr=1e-3, rigid_coarse=True):
    c = {"enable": True, "d_hat": D_HAT, "epsilon": 1e-3, "K_min": 6, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01,
         "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6, "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 10},
         "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "auto", "self_collision_default": False,
         "friction": {"enable": True, "eps_v": eps_v, "normal_force": "lambda"}}
    return {"contact": c,
            "newton": {"inner_max_iters": inner, "increment_velocity_tol": incr, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
            "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-4, "max_iters": 10000, "check_interval": 8, "rigid_coarse": bool(rigid_coarse)},
            "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": False}}


def f_engage_design(m_outer): return F_PRELOAD + K_LIFT * M.TOOTH_GAP - m_outer * 9.81


def make_scene(scene_dir, xy=(0.0, 0.0), bottle="collider", mu_thread=0.3, mu_caps=0.05, mu_table=0.1, mu_bottle=0.8, E=5e7, knurl=0.0, k_lift=K_LIFT, preload=F_PRELOAD, pre_unscrew=0.0, outer_phase=0.0, **sol):
    """bottle = 'collider' (fixed: a static triangle collider) or 'free' (a tet body standing on the table plane)."""
    os.makedirs(scene_dir, exist_ok=True)
    Vb, Tb = M.bottle_mesh(); Vi, Ti = M.inner_mesh(); Vo, To = M.outer_mesh(knurl)
    tr = [float(xy[0]), float(xy[1]), 0.0]
    base = {"move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "initial_velocity": [0, 0, 0], "thickness": 0.0, "self_collision": False}
    M.write_msh(os.path.join(scene_dir, "inner.msh"), Vi, Ti); M.write_msh(os.path.join(scene_dir, "outer.msh"), Vo, To)
    M.write_obj(os.path.join(scene_dir, "inner_surface.obj"), Vi, M.surface_tris(Ti)); M.write_obj(os.path.join(scene_dir, "outer_surface.obj"), Vo, M.surface_tris(To))
    Sb = M.surface_tris(Tb); M.write_obj(os.path.join(scene_dir, "bottle_surface.obj"), Vb, Sb)
    bodies = [{"name": "inner", "type": "tet", "file": os.path.join(scene_dir, "inner.msh"), "material": "cap", **base, "translation": tr, "friction": mu_thread},
              {"name": "outer", "type": "tet", "file": os.path.join(scene_dir, "outer.msh"), "material": "cap", **base, "translation": tr, "friction": 0.5}]
    colliders = []; info = dict(xy=list(tr[:2]), n_inner=len(Vi), n_outer=len(Vo), n_bottle=0, bottle=bottle, scene_dir=scene_dir,
                                m_inner=float(M.tet_volumes(Vi, Ti).sum() * DENS_CAP), m_outer=float(M.tet_volumes(Vo, To).sum() * DENS_CAP), m_bottle=float(M.tet_volumes(Vb, Tb).sum() * DENS_BOTTLE))
    if bottle == "free":
        zlift = D_HAT + 1e-4                                                       # the bottle starts just above the table plane
        M.write_msh(os.path.join(scene_dir, "bottle.msh"), Vb + [0, 0, zlift], Tb)
        bodies.insert(0, {"name": "bottle", "type": "tet", "file": os.path.join(scene_dir, "bottle.msh"), "material": "bottle", **base, "translation": tr, "friction": mu_bottle})
        info["n_bottle"] = len(Vb); info["zlift"] = zlift
        for b in bodies[1:]: b["translation"] = [tr[0], tr[1], zlift]
    else:
        colliders.append({"name": "bottle", "type": "tri", "file": os.path.join(scene_dir, "bottle_surface.obj"), "thickness": 0.0, "friction": mu_thread, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": tr})
        info["zlift"] = 0.0
    rise = M.LEAD * pre_unscrew / 360.0; info["pre_unscrew"] = pre_unscrew; info["rise0"] = rise      # test option: the cap starts partly unscrewed (turned and raised along the thread)
    for b in bodies:
        if b["name"] in ("inner", "outer"): b["rotation"] = [0, 0, pre_unscrew]; b["translation"] = [b["translation"][0], b["translation"][1], b["translation"][2] + rise]
        if b["name"] == "outer": b["rotation"] = [0, 0, pre_unscrew + outer_phase]      # SWEEP: hidden start, the outer cap turned by outer_phase deg against the inner (dog phase)
    info["outer_phase"] = outer_phase
    zl = info["zlift"]; pa = [tr[0] + M.SPRING_A[0], tr[1] + M.SPRING_A[1], M.SPRING_A[2] + zl + rise]; pb = [tr[0], tr[1], M.SPRING_B[2] + zl + rise]
    springs = [{"a": {"body": "inner", "nearest": pa}, "b": {"body": "outer", "nearest": pb}, "stiffness": k_lift, "rest_length": M.SPRING_D0 + preload / k_lift, "damping": C_LIFT, "mode": "compression"},
               {"a": {"body": "inner", "nearest": pa}, "b": {"body": "outer", "nearest": pb}, "stiffness": K_RET, "rest_length": M.SPRING_D0, "damping": 0.0, "mode": "tension"}]
    fr = [["inner", "bottle", mu_thread], ["outer", "bottle", mu_caps], ["inner", "outer", mu_caps]]
    cfg = {"_comment": "Child-proof cap (childcap/). Generated by cap_scene.py, outside the repository.",
           "simulation": {"gravity": [0, 0, -9.81], "abort_after_capped_steps": 20},
           "materials": {"cap": {"model": "NH", "E": E, "nu": 0.3, "density": DENS_CAP}, "bottle": {"model": "NH", "E": E, "nu": 0.3, "density": DENS_BOTTLE}},
           "bodies": bodies, "colliders": colliders, "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": mu_table}],
           "springs": springs, "contact_table": {"exclude": [], "friction": fr}, **solver_block(**sol)}
    info.update(k_lift=k_lift, preload=preload, f_engage_design=preload + k_lift * M.TOOTH_GAP - info["m_outer"] * 9.81, mu_thread=mu_thread, mu_caps=mu_caps, mu_table=mu_table)
    return cfg, info


def body_slices(info):
    """Vertex ranges of the bodies in x_<step>.npy (bodies in scene order)."""
    o = 0; out = {}
    for nm, n in (("bottle", info["n_bottle"]), ("inner", info["n_inner"]), ("outer", info["n_outer"])):
        if n: out[nm] = slice(o, o + n); o += n
    return out


def rest_meshes(info):
    """Rest vertices of the bodies in world coordinates at t = 0 (for rigid fits)."""
    Vb, _ = M.bottle_mesh(); Vi, _ = M.inner_mesh(); Vo, _ = M.outer_mesh(); t = np.array([info["xy"][0], info["xy"][1], info["zlift"]])
    return {"bottle": Vb + t, "inner": Vi + t, "outer": Vo + t}
