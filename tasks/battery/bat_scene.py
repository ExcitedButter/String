"""Battery task scene dict (no hands): battery, spring plate (4 linear springs), two flexible snap tabs, static compartment colliders.
Hidden start parameters: off (m, compartment offset), yaw (deg), k_scale (spring), lip_scale (tab Young's modulus)."""
import os
import numpy as np
import bat_geom as G
D_HAT = 2e-4
ORIGIN = np.array([-0.05, 0.32, 0.12])       # world position of the compartment frame's origin (plate rest face, floor top); nominal


def solver_block(inner=20, eps_v=3e-4, incr=5e-3, rigid_coarse=False):
    c = {"enable": True, "d_hat": D_HAT, "epsilon": 1e-3, "K_min": 6, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01,
         "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6, "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 10},
         "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "auto", "self_collision_default": False,
         "friction": {"enable": True, "eps_v": eps_v, "normal_force": "lambda"}}
    return {"contact": c,
            "newton": {"inner_max_iters": inner, "increment_velocity_tol": incr, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
            "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-4, "max_iters": 10000, "check_interval": 8, "rigid_coarse": bool(rigid_coarse)},
            "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": False}}


def make_scene(scene_dir, bat_pose, off=(0, 0, 0), yaw=0.0, k_scale=1.0, lip_scale=1.0, mu_bc=0.3, origin=ORIGIN, bat_pts=None, extra=(), **sol):
    """bat_pose = (xm, zc, tilt) in the NOMINAL compartment frame (where the hand/handle puts the battery; it does not move with the
    hidden offset). Round 2: bat_pts (battery vertices in the nominal compartment frame, m) overrides bat_pose; extra = static colliders
    [(name, V, F)] in the NOMINAL compartment frame (e.g. the cradle the robot picks the battery from: a known place, not moved by the
    hidden offset). Returns cfg, info."""
    os.makedirs(scene_dir, exist_ok=True)
    W = lambda P: G.comp_to_world(P, origin, off, yaw)                        # compartment (true) -> world
    Wn = lambda P: G.comp_to_world(P, origin)                                 # nominal compartment -> world (battery start)
    Vb, Tb = G.battery_mesh(); Vp, Tp = G.plate_mesh(); tabs = [G.tab_mesh(s) for s in (1, -1)]
    Bw = Wn(G.battery_pose(Vb, *bat_pose) if bat_pts is None else bat_pts); Pw = W(Vp)
    base = {"move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0], "initial_velocity": [0, 0, 0], "thickness": 0.0, "self_collision": False}
    G.write_msh(os.path.join(scene_dir, "battery.msh"), Bw, Tb); G.write_msh(os.path.join(scene_dir, "plate.msh"), Pw, Tp)
    np.save(os.path.join(scene_dir, "battery_rest_local.npy"), Vb)
    bodies = [{"name": "battery", "type": "tet", "file": os.path.join(scene_dir, "battery.msh"), "material": "battery", **base, "friction": 0.3},
              {"name": "plate", "type": "tet", "file": os.path.join(scene_dir, "plate.msh"), "material": "plate", **base, "friction": 0.1}]
    n_tab = []
    for nm, (Vt, Tt, pin) in zip(("tab_p", "tab_m"), tabs):
        Tw = W(Vt); G.write_msh(os.path.join(scene_dir, nm + ".msh"), Tw, Tt); np.save(os.path.join(scene_dir, nm + "_pin.npy"), np.repeat(Tw[pin][None], 2, 0).astype(np.float32))
        bodies.append({"name": nm, "type": "tet", "file": os.path.join(scene_dir, nm + ".msh"), "material": "lip", **base, "friction": 0.3,
                       "dirichlet": [{"select": [int(i) for i in pin], "motion": {"type": "keyframes", "file": os.path.join(scene_dir, nm + "_pin.npy"), "substeps": 10 ** 7}, "release_frame": 10 ** 8}]})
        n_tab.append(len(Vt))
    Vc, Fc = G.compartment_tris(); G.write_obj(os.path.join(scene_dir, "compartment.obj"), W(Vc), Fc)
    colliders = [{"name": "compartment", "type": "tri", "file": os.path.join(scene_dir, "compartment.obj"), "thickness": 0.0, "friction": 0.3, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0]}]
    for nm, Ve, Fe in extra:
        G.write_obj(os.path.join(scene_dir, nm + ".obj"), Wn(Ve), Fe)
        colliders.append({"name": nm, "type": "tri", "file": os.path.join(scene_dir, nm + ".obj"), "thickness": 0.0, "friction": 0.3, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0]})
    # spring plate: 4 springs from the back-face corner region to world points 40 mm behind (rest length = 40 mm: no preload)
    springs = []; k1 = G.K_TOT * k_scale / 4.0; REACH = 0.04
    for y in (-0.009, 0.009):
        for z in (G.GAP_F + 0.004, G.GAP_F + 0.022):
            a = np.array([G.X_P0 - G.PLATE_T, y, z]); b = a - [REACH, 0, 0]
            springs.append({"a": {"body": "plate", "nearest": W(a[None])[0].tolist()}, "b": {"point": W(b[None])[0].tolist()}, "stiffness": k1, "rest_length": REACH, "damping": 0.2})
    mats = {"battery": {"model": "NH", "E": G.E_BAT, "nu": 0.3, "density": G.DENS_BAT}, "plate": {"model": "NH", "E": G.E_PLATE, "nu": 0.3, "density": G.DENS_PLATE},
            "lip": {"model": "NH", "E": G.E_LIP0 * lip_scale, "nu": 0.3, "density": G.DENS_LIP}}
    excl = [["tab_p", "compartment"], ["tab_m", "compartment"], ["tab_p", "tab_m"], ["plate", "tab_p"], ["plate", "tab_m"]] + [[t, nm] for nm, _, _ in extra for t in ("tab_p", "tab_m", "plate")]
    fr = [["battery", "compartment", mu_bc], ["battery", "tab_p", mu_bc], ["battery", "tab_m", mu_bc], ["battery", "plate", 0.3], ["plate", "compartment", 0.05]]
    cfg = {"_comment": "Battery into compartment (battery/). Generated by bat_scene.py, outside the repository.",
           "simulation": {"gravity": [0, 0, -9.81], "abort_after_capped_steps": 20}, "materials": mats, "bodies": bodies, "colliders": colliders,
           "springs": springs, "contact_table": {"exclude": excl, "friction": fr}, **solver_block(**sol)}
    info = dict(origin=list(map(float, origin)), off=list(map(float, off)), yaw=float(yaw), k_scale=float(k_scale), lip_scale=float(lip_scale), bat_pose=list(map(float, bat_pose)),
                n_battery=len(Vb), n_plate=len(Vp), n_tab=n_tab, m_battery=float(G.tet_volumes(Vb, Tb).sum() * G.DENS_BAT), scene_dir=scene_dir, k_tot=G.K_TOT * k_scale)
    return cfg, info


def slices(info):
    o = 0; out = {}
    for nm, n in (("battery", info["n_battery"]), ("plate", info["n_plate"]), ("tab_p", info["n_tab"][0]), ("tab_m", info["n_tab"][1])): out[nm] = slice(o, o + n); o += n
    return out


def truth(X, info):
    """From one state X [n, 3] (world m): battery pose in the TRUE compartment frame; seated = both end-face centres' axis height within
    1.5 mm of the seated height (below the lips), |y| < 1.2 mm, axis tilt < 2 deg, - end within the plate travel."""
    sl = slices(info); Xb = X[sl["battery"]]; Vb = np.load(os.path.join(info["scene_dir"], "battery_rest_local.npy"))
    c = np.array([0.5 * (G.X_P0 - G.SEAT_C + G.X_W), 0, 0])
    Lc = (Xb - np.asarray(info["origin"]) - np.asarray(info["off"]) - c) @ G.rot_z(info["yaw"]) + c          # world -> true compartment frame
    Rb, tb = G.rigid_fit(Vb, Lc); e_m = tb; e_p = Rb @ [G.L_B, 0, 0] + tb; ax = (e_p - e_m) / np.linalg.norm(e_p - e_m)
    Xp = X[sl["plate"]]; tilt = float(np.degrees(np.arcsin(np.clip(ax[2], -1, 1)))); yaw = float(np.degrees(np.arctan2(ax[1], ax[0])))
    dz = [float(e_m[2] - G.C_Z), float(e_p[2] - G.C_Z)]; dy = [float(e_m[1]), float(e_p[1])]
    seated = bool(max(dz) < 1.5e-3 and max(abs(v) for v in dy) < 1.2e-3 and abs(tilt) < 2.0 and e_p[0] > G.X_W - 2.5e-3)
    tp, tm = X[sl["tab_p"]], X[sl["tab_m"]]
    return dict(seated=seated, minus_end=e_m.tolist(), plus_end=e_p.tolist(), dz_mm=[1e3 * v for v in dz], dy_mm=[1e3 * v for v in dy], tilt=tilt, yaw=yaw,
                plus_gap_to_post_mm=float(1e3 * (G.X_W - e_p[0])))
