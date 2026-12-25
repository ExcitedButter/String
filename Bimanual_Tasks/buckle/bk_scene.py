"""Side-release buckle: the scene dict without hands (male tongue, female housing, two straps, solver block). Units m, world frame."""
import os
import numpy as np
import bk_geom as G
D_HAT = 2e-4
DENS = 500.0
E_F = 5e7
E_M0 = 3.5e7                      # nominal Young's modulus of the male part (its prongs are the springs); hidden factor k_scale multiplies it
STRAP_W, STRAP_NW = 0.016, 2


def solver_block(inner=20, eps_v=3e-4, incr=5e-3, rigid_coarse=False):
    c = {"enable": True, "d_hat": D_HAT, "epsilon": 1e-3, "K_min": 6, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01,
         "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6, "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 10},
         "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "auto", "self_collision_default": False,
         "friction": {"enable": True, "eps_v": eps_v, "normal_force": "lambda"}}
    return {"contact": c,
            "newton": {"inner_max_iters": inner, "increment_velocity_tol": incr, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
            "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-4, "max_iters": 10000, "check_interval": 8, "rigid_coarse": bool(rigid_coarse)},
            "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": False}}


def strap_mesh(p_att, p_anchor, length, bulge_dir=(0, 0, -1.0), nl=14):
    """A ribbon (width along world y = the buckle's thickness; it sags in the vertical plane of the buckle axis, so it puts no roll torque on the part) from the attachment point to the anchor, as a circular-arc-like bulge of the given arc length."""
    p_att, p_anchor = np.asarray(p_att, float), np.asarray(p_anchor, float); chord = np.linalg.norm(p_anchor - p_att); e = (p_anchor - p_att) / chord; b = np.asarray(bulge_dir, float)
    lo, hi = 0.0, 0.8 * length                                      # sine bulge amplitude giving the arc length
    s = np.linspace(0, 1, 400)
    for _ in range(50):
        a = 0.5 * (lo + hi); P = p_att + np.outer(s, p_anchor - p_att) + np.outer(a * np.sin(np.pi * s), b); L = np.linalg.norm(np.diff(P, axis=0), axis=1).sum()
        lo, hi = (a, hi) if L < length else (lo, a)
    P = p_att + np.outer(s, p_anchor - p_att) + np.outer(a * np.sin(np.pi * s), b); cl = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]
    C = np.array([[np.interp(t, cl, P[:, k]) for k in range(3)] for t in np.linspace(0, cl[-1], nl + 1)])
    V = np.array([c + [0, w, 0] for c in C for w in np.linspace(-STRAP_W / 2, STRAP_W / 2, STRAP_NW + 1)]); F = []
    for i in range(nl):
        for j in range(STRAP_NW):
            a0 = i * (STRAP_NW + 1) + j; b0 = a0 + 1; c0 = a0 + STRAP_NW + 1; d0 = c0 + 1; F += [(a0, c0, b0), (b0, c0, d0)]
    return V, np.array(F)


def make_scene(scene_dir, centre, off=(0, 0, 0), pitch=0.0, pivot=(0.05, 0, 0), k_scale=1.0, mu_pp=0.2, straps=True, female_fixed=False, male_x=None, **sol):
    """centre (m): world position of the female frame's origin (nominal). off (m), pitch (deg), pivot (m, relative to centre): the hidden
    pose offset of the female part. k_scale: hidden factor on the male part's Young's modulus (prong stiffness). mu_pp: male-female friction."""
    os.makedirs(scene_dir, exist_ok=True); centre = np.asarray(centre, float); male_x = G.X_M0 if male_x is None else male_x
    Vm, Tm = G.male_mesh(); Vf, Tf = G.female_mesh()
    Wm = G.to_world(Vm, centre, male_x); Wf = G.to_world(Vf, [0, 0, 0], 0.0, off, pitch, pivot[0]) + centre
    base = {"move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0], "initial_velocity": [0, 0, 0], "thickness": 0.0, "self_collision": False}
    G.write_msh(os.path.join(scene_dir, "male.msh"), Wm, Tm); G.write_msh(os.path.join(scene_dir, "female.msh"), Wf, Tf)
    G.write_obj(os.path.join(scene_dir, "male_surface.obj"), Wm, G.surface_tris(Tm)); G.write_obj(os.path.join(scene_dir, "female_surface.obj"), Wf, G.surface_tris(Tf))
    np.save(os.path.join(scene_dir, "male_rest_local.npy"), Vm); np.save(os.path.join(scene_dir, "female_rest_local.npy"), Vf)
    bodies = [{"name": "male", "type": "tet", "file": os.path.join(scene_dir, "male.msh"), "material": "male", **base, "friction": 0.5},
              {"name": "female", "type": "tet", "file": os.path.join(scene_dir, "female.msh"), "material": "female", **base, "friction": 0.5}]
    info = dict(centre=centre.tolist(), off=list(map(float, off)), pitch=float(pitch), pivot=list(map(float, pivot)), k_scale=float(k_scale), n_male=len(Vm), n_female=len(Vf), male_x=float(male_x), scene_dir=scene_dir,
                m_male=float(G.tet_volumes(Vm, Tm).sum() * DENS), m_female=float(G.tet_volumes(Vf, Tf).sum() * DENS), n_strap=0, mu_pp=mu_pp)
    if female_fixed:
        idx = [int(i) for i in np.nonzero(Vf[:, 0] > 0.044)[0]]; np.save(os.path.join(scene_dir, "female_pin.npy"), np.repeat(Wf[idx][None], 2, 0).astype(np.float32))
        bodies[1]["dirichlet"] = [{"select": idx, "motion": {"type": "keyframes", "file": os.path.join(scene_dir, "female_pin.npy"), "substeps": 10 ** 7}, "release_frame": 10 ** 8}]
    springs = []; excl = []; mats = {"male": {"model": "NH", "E": E_M0 * k_scale, "nu": 0.3, "density": DENS}, "female": {"model": "NH", "E": E_F, "nu": 0.3, "density": DENS}}
    if straps:
        mats["webbing"] = {"model": "cloth_stvk", "mu_mem": 2e4, "nu": 0.3, "density": 600.0, "thickness": 1e-3, "k_bend": 2e-5}
        for nm, part, x_att, sgn, length, dist in (("strap_m", "male", male_x - G.L_BASE, -1.0, 0.150, 0.065), ("strap_f", "female", 0.0795, 1.0, 0.110, 0.070)):
            att = np.array([x_att, 0, 0]); anc = att + [sgn * dist, 0, 0]
            if part == "female": att_w = G.to_world(att[None], [0, 0, 0], 0.0, off, pitch, pivot[0])[0] + centre
            else: att_w = G.to_world(att[None], centre)[0]
            anc_w = centre + [anc[0], 0, -0.020]
            V, F = strap_mesh(att_w + [sgn * 0.0015, 0, 0], anc_w, length); G.write_obj(os.path.join(scene_dir, nm + ".obj"), V, F)
            n = len(V); pin = list(range(n - (STRAP_NW + 1), n)); np.save(os.path.join(scene_dir, nm + "_pin.npy"), np.repeat(V[pin][None], 2, 0).astype(np.float32))
            bodies.append({"name": nm, "type": "cloth", "file": os.path.join(scene_dir, nm + ".obj"), "material": "webbing", **base, "friction": 0.3,
                           "dirichlet": [{"select": pin, "motion": {"type": "keyframes", "file": os.path.join(scene_dir, nm + "_pin.npy"), "substeps": 10 ** 7}, "release_frame": 10 ** 8}]})
            for i in range(STRAP_NW + 1): springs.append({"a": {"body": nm, "vertex": i}, "b": {"body": part, "nearest": (V[i] - [sgn * 0.0015, 0, 0]).tolist()}, "stiffness": 3000.0, "damping": 0.5})
            excl += [[nm, "male"], [nm, "female"]]; info["n_strap"] = n
        excl += [["strap_m", "strap_f"]]
    cfg = {"_comment": "Side-release buckle (buckle/). Generated by bk_scene.py, outside the repository.",
           "simulation": {"gravity": [0, 0, -9.81], "abort_after_capped_steps": 20}, "materials": mats, "bodies": bodies, "colliders": [],
           "springs": springs, "contact_table": {"exclude": excl, "friction": [["male", "female", mu_pp]]}, **solver_block(**sol)}
    return cfg, info


def slices(info):
    o = 0; out = {}
    for nm, n in (("male", info["n_male"]), ("female", info["n_female"])): out[nm] = slice(o, o + n); o += n
    if info["n_strap"]: out["strap_m"] = slice(o, o + info["n_strap"]); o += info["n_strap"]; out["strap_f"] = slice(o, o + info["n_strap"])
    return out


def truth(X, info, cache={}):
    """Ground truth from one state X [n, 3] (m): the male part's pose in the FEMALE part's frame (rigid fits of the stiff regions: male
    base, female rear block) and the two prongs' deflections. Returns dict(ins = male origin along the female axis (m; latched about
    -0.001, start X_M0), lat_y, lat_z (m, female local frame: y = width/squeeze, z = thickness), ang (deg, rotation of male vs female),
    defl = (top, bottom) inward deflection (m) of the button tops relative to the male base, engaged = (top, bottom) ears behind the bars)."""
    key = info["scene_dir"]
    if key not in cache:
        Vm = np.load(os.path.join(key, "male_rest_local.npy")); Vf = np.load(os.path.join(key, "female_rest_local.npy"))
        cache[key] = (Vm, Vf, np.nonzero(Vm[:, 0] < -0.002)[0], np.nonzero(Vf[:, 0] > 0.042)[0],
                      [np.nonzero((np.abs(Vm[:, 1] - s * G.BTN_Y) < 1e-6) & (Vm[:, 0] > 0))[0] for s in (1, -1)], [np.nonzero((np.abs(Vm[:, 1] - s * (G.WP + G.EAR_H)) < 1e-6) & (np.abs(Vm[:, 0] - 0.0285) < 1e-6) & (np.abs(Vm[:, 2]) > 0.003))[0] for s in (1, -1)])
    Vm, Vf, bm, bf, btn, ear = cache[key]; sl = slices(info); Xm, Xf = X[sl["male"]], X[sl["female"]]
    Rm, tm = G.rigid_fit(Vm[bm], Xm[bm]); Rf, tf = G.rigid_fit(Vf[bf], Xf[bf])
    Rrel = Rf.T @ Rm; trel = Rf.T @ (tm - tf)                                    # male local -> female local
    Lm = (Xm - tm) @ Rm                                                          # male vertices in the male base's frame
    defl = [float(-s * (Lm[b, 1].mean() - Vm[b, 1].mean())) for b, s in zip(btn, (1, -1))]
    Lf = (Xm - tf) @ Rf                                                          # male vertices in the female frame
    eng = [bool(Lf[e, 0].mean() > G.X_BAR + 0.0015 and abs(Lf[e, 1].mean()) > G.WI - 0.0001) for e in ear]      # ear crest behind the bar's rear face and not yet inside the bar's inner face
    ang = np.degrees(np.arccos(np.clip((np.trace(Rrel) - 1) / 2, -1, 1)))
    return dict(ins=float(trel[0]), lat_y=float(trel[1]), lat_z=float(trel[2]), ang=float(ang), defl=defl, engaged=eng, yaw=float(np.degrees(np.arctan2(Rrel[1, 0], Rrel[0, 0]))),
                male_pos=tm.tolist(), female_pos=tf.tolist())
