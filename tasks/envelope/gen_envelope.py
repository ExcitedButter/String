"""Letter into an envelope: scene for the FEM solver (new research scene, outside the repository).

  python gen_envelope.py <name> --rest                 objects alone (the letter's grip patch held still)
  python gen_envelope.py <name>                        scripted stage: a kinematic capsule (finger stand-in) opens the mouth, the
                                                       letter's grip patch is lowered on a script and released
  python gen_envelope.py <name> --asset asset_<x>      the two Sharpa hands from a bake of gen_env_motion.py (+ soft pads)

Bodies: `envelope` (one cloth mesh: back sheet + flap, front sheet, joined on both short sides and the bottom; self-collision),
`letter` (cloth), in hands mode the soft pads (tets). Prescribed: the envelope's bottom CLAMP is anchored for the whole run;
the letter's grip patch is held until `release_step`. All prescribed regions are 'held free regions', so x_<step>.npy is
numbered: envelope, letter, [pads], then the colliders."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, sys
import numpy as np
import env_common as C
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("name"); ap.add_argument("--asset", default=None); ap.add_argument("--rest", action="store_true")
ap.add_argument("--mem-scale", type=float, default=0.3, help="envelope membrane stiffness relative to paper of its thickness (E 3 GPa)")
ap.add_argument("--kb-env", type=float, default=1.1e-3, help="0.2 mm paper: the card's 3.7e-3 scaled by thickness cubed"); ap.add_argument("--kb-let", type=float, default=3.7e-3)
ap.add_argument("--mu-le", type=float, default=0.25, help="letter-envelope friction"); ap.add_argument("--mu-self", type=float, default=0.3)
ap.add_argument("--mu-hand", type=float, default=0.3); ap.add_argument("--mu-pad", type=float, default=0.8)
ap.add_argument("--pull", type=float, default=0.025, help="scripted: the finger pulls the front lip this far (-y)")
ap.add_argument("--dip", type=float, default=0.010, help="scripted: the fingertip centre goes this far below the lip")
ap.add_argument("--speed", type=float, default=0.048, help="scripted: lowering speed of the letter")
ap.add_argument("--stop-above", type=float, default=0.020, help="scripted: the letter's top edge is this far above the lip at the release")
ap.add_argument("--no-finger", action="store_true")
ap.add_argument("--pads", type=float, default=0.003); ap.add_argument("--pad-E", type=float, default=1e5)
ap.add_argument("--hold-until", type=float, default=-1.0, help="hands: s until which the grip patch rides the right index link (default: the motion's f_free; <0 with --scripted-hold: until the release frame)")
ap.add_argument("--scripted-hold", action="store_true", help="hands: the grip patch rides the hand until the thumb opens (no friction hold)")
ap.add_argument("--fc", action="store_true", help="hands, no pads: the right thumb's distal link is a force-controlled body (fem_spring/compliant_hand.py), index + middle stay rigid")
ap.add_argument("--fmax", type=float, default=0.6); ap.add_argument("--K", type=float, default=400.0); ap.add_argument("--mu-grip", type=float, default=0.8)
ap.add_argument("--eps-v", type=float, default=1e-3); ap.add_argument("--kmin", type=int, default=6); ap.add_argument("--inner", type=int, default=30); ap.add_argument("--mu-max", type=float, default=0.0)
ap.add_argument("--dt", type=float, default=0.002); ap.add_argument("--frames", type=int, default=-1); ap.add_argument("--check-pen", action="store_true"); ap.add_argument("--coarse", action="store_true", help="rigid-mode coarse correction in the preconditioner (slow here: 1.8 ms per PCG iteration)")
a = ap.parse_args()
HERE = SP.out("envelope"); AS = os.path.join(HERE, "scene_" + a.name); os.makedirs(AS, exist_ok=True)
FPS = 50.0; SUB = int(round(1.0 / FPS / a.dt)); D_HAT = 2e-4

E_ = C.envelope_mesh(); Ve, Fe = E_["V"], E_["F"]; C.write_obj(os.path.join(AS, "envelope.obj"), Ve, Fe)
Vl, Fl, Gl = C.letter_mesh(); Vl[:, 1] += C.LETTER_DY0; C.write_obj(os.path.join(AS, "letter.obj"), Vl, Fl)
np.savez(os.path.join(AS, "grids.npz"), back=E_["back"], front=E_["front"], flap=E_["flap"], letter=Gl, Fe=Fe, Fl=Fl, Ve=Ve, Vl=Vl, anchor=E_["anchor"])
grip = np.where((np.abs(Vl[:, 0]) <= 0.0121) & (Vl[:, 2] >= C.LETTER_Z0 + C.LH - 0.0161))[0]
colliders = []; exclude = []; fric = [["envelope", "letter", a.mu_le], ["envelope", "envelope", a.mu_self]]; rec = {}; pad_bodies = []
sm = lambda u: float(np.clip(u, 0, 1)) ** 2 * (3 - 2 * float(np.clip(u, 0, 1)))
travel = (C.LETTER_Z0 + C.LH) - (C.ZL + a.stop_above)

if a.rest:
    frames = 300 if a.frames < 0 else a.frames; nkf = 2 + frames // SUB
    grip_kf = np.repeat(Vl[grip][None], nkf, 0); release = 10 ** 8
elif a.asset is None:
    T0, T_DESC, T_PULL, T_ALIGN = 0.4, 0.8, 1.0, 1.0; t_low0 = T0 + T_DESC + T_PULL + T_ALIGN; t_low = travel / a.speed; t_rel = t_low0 + t_low + 0.2
    T_FALL, T_BACK, T_OUT, T_TAIL = 1.0, 0.2, 1.0, 1.2; total = t_rel + T_FALL + T_BACK + T_OUT + T_TAIL; nkf = int(round(total * FPS)) + 2
    release = int(round(t_rel / a.dt)); frames = (nkf - 2) * SUB if a.frames < 0 else a.frames
    grip_kf = np.empty((nkf, len(grip), 3), np.float32); R_F, PITCH = 0.0075, np.radians(35.0)
    cv, cf = C.capsule(R_F, 0.06); c, s = np.cos(PITCH), np.sin(PITCH); cv = cv @ np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])   # +x -> (c, 0, -s)
    p_in = np.array([-0.045, C.Y_FRONT - C.FLARE + 0.002 + R_F, C.ZL - a.dip]); p_up = p_in + [0, 0, 0.045]; p_open = p_in - [0, a.pull, 0]
    fin_kf = np.empty((nkf, len(cv), 3), np.float32)
    for k in range(nkf):
        t = k / FPS
        grip_kf[k] = Vl[grip] - np.array([0, C.LETTER_DY0 * sm((t - t_low0 + T_ALIGN) / T_ALIGN), travel * min(max((t - t_low0) / t_low, 0.0), 1.0)])
        if t < T0 + T_DESC: p = p_up + sm((t - T0) / T_DESC) * (p_in - p_up)
        elif t < t_rel + T_FALL: p = p_in + sm((t - T0 - T_DESC) / T_PULL) * (p_open - p_in)
        elif t < t_rel + T_FALL + T_BACK: p = p_open                                    # (the finger leaves straight up from the open position: going back first wedges the letter against the back sheet)
        else: p = p_open + sm((t - t_rel - T_FALL - T_BACK) / T_OUT) * (p_up - p_in)
        fin_kf[k] = cv + p
    if not a.no_finger:
        np.save(os.path.join(AS, "finger_kf.npy"), fin_kf); C.write_obj(os.path.join(AS, "finger.obj"), fin_kf[0], cf)
        colliders.append({"name": "finger", "type": "tri", "file": os.path.join(AS, "finger.obj"), "thickness": 0.0, "friction": a.mu_hand, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0],
                          "motion": {"type": "keyframes", "file": os.path.join(AS, "finger_kf.npy"), "substeps": SUB}})
    rec = dict(t_open=T0 + T_DESC + T_PULL, t_low0=t_low0, t_low1=t_low0 + t_low, t_release=t_rel, t_back=t_rel + T_FALL, t_out_end=t_rel + T_FALL + T_BACK + T_OUT, n_finger=int(len(cv)))
else:
    HA = os.path.join(HERE, a.asset); meta = _sw.load_json(os.path.join(HA, "hand_meta.json")); S = meta["scene_cm"]["envelope"]
    nkf = meta["last"] - meta["first"] + 1; assert meta["first"] == 0
    z = np.load(os.path.join(HA, "motion.npz"), allow_pickle=True); BQ = z["body_q"].astype(np.float64); names = [str(n).split("/")[-1] for n in z["body_names"]]
    link = lambda nm, f: (C.quat_R(BQ[f, names.index(nm), 3:7]), BQ[f, names.index(nm), :3] * 0.01)
    f_free, f_rel = int(S["f_free"]), int(S["f_release"])
    # the letter starts where the motion's grasp holds it: its grip patch centre at the recorded pinch centre
    gc = np.array(S["grip_center_cm"]) * 0.01
    Vl[:, 1] += gc[1] - Vl[:, 1].mean(); assert abs((C.LETTER_Z0 + C.LH) * 100 - S["letter_top_cm"]) < 1e-6, "the motion was made for another letter height"
    grip = np.where((np.abs(Vl[:, 0] - gc[0]) <= 0.0121) & (np.abs(Vl[:, 2] - gc[2]) <= 0.0081))[0]; C.write_obj(os.path.join(AS, "letter.obj"), Vl, Fl)
    np.savez(os.path.join(AS, "grids.npz"), back=E_["back"], front=E_["front"], flap=E_["flap"], letter=Gl, Fe=Fe, Fl=Fl, Ve=Ve, Vl=Vl, anchor=E_["anchor"])
    f_closed = int(S["f_closed"]); Rc, pc = link("right_index_DP", f_closed); loc = (Vl[grip] - pc) @ Rc
    grip_kf = np.empty((nkf, len(grip), 3), np.float32)        # still while the pads close on it, then riding the right index link (only used until `release`)
    for k in range(nkf):
        Rk, pk = link("right_index_DP", max(k, f_closed)); grip_kf[k] = loc @ Rk.T + pk
    f_hold = f_rel if a.scripted_hold else (int(round(a.hold_until * FPS)) if a.hold_until >= 0 else f_free)
    release = f_hold * SUB; frames = (nkf - 2) * SUB if a.frames < 0 else a.frames
    for side in ("left", "right"):
        colliders.append({"name": "hand_" + side, "type": "tri", "file": os.path.join(HA, "hand_%s.obj" % side), "thickness": 0.0, "friction": a.mu_hand, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0],
                          "motion": {"type": "keyframes", "file": os.path.join(HA, "hand_%s_kf.npy" % side), "substeps": SUB}})
    if a.scripted_hold: exclude.append(["letter", "hand_right"])
    if a.pads > 0 and not a.scripted_hold and not a.fc:
        # Soft pads: thin tet plates riding the right thumb / index / middle distal links (the face toward the finger is prescribed with
        # the link's recorded rigid motion, the rest is free elastic material). Placed from the motion's record of the pinch at frame 0.
        def box(lx, ly, lz, nx, ny, nz):
            xs, ys, zs = np.linspace(-lx / 2, lx / 2, nx + 1), np.linspace(-ly / 2, ly / 2, ny + 1), np.linspace(-lz / 2, lz / 2, nz + 1)
            V = np.array([[x, y, zz] for x in xs for y in ys for zz in zs]); idx = lambda i, j, k: (i * (ny + 1) + j) * (nz + 1) + k; T = []
            for i in range(nx):
                for j in range(ny):
                    for k in range(nz):
                        cc = [idx(i + p, j + q, k + r) for p in (0, 1) for q in (0, 1) for r in (0, 1)]
                        for u, v in ((4, 6), (6, 2), (2, 3), (3, 1), (1, 5), (5, 4)): T.append([cc[0], cc[u], cc[v], cc[7]])
            T = np.array(T); vol = np.einsum("ij,ij->i", np.cross(V[T[:, 1]] - V[T[:, 0]], V[T[:, 2]] - V[T[:, 0]]), V[T[:, 3]] - V[T[:, 0]]); T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]
            return V, T
        for pd in S["pads"]:          # each: link, centre (cm, world, at frame f_pad: the closed grasp), size (x, z in-plane; thickness along y), side (+1: on the +y side of the letter)
            fp = int(pd["frame"]); V, T = box(pd["size_cm"][0] * 0.01, a.pads, pd["size_cm"][1] * 0.01, 5, 2, 3)
            Vw = V + np.array(pd["center_cm"]) * 0.01 + np.array([0, pd["side"] * (pd["face_cm"] * 0.01 + a.pads / 2), 0])
            Rg, pg = link(pd["link"], fp); Vloc = (Vw - pg) @ Rg
            sel = np.where(np.abs(V[:, 1] - pd["side"] * a.pads / 2) < 1e-9)[0]            # the face glued to the finger (away from the letter)
            kf = np.empty((nkf, len(sel), 3), np.float32)
            for k in range(nkf):
                Rk, pk = link(pd["link"], k); kf[k] = Vloc[sel] @ Rk.T + pk
            Rk, pk = link(pd["link"], 0); V0 = Vloc @ Rk.T + pk
            nm = "pad_" + pd["name"]; C.write_msh(os.path.join(AS, nm + ".msh"), V0, T); np.save(os.path.join(AS, nm + "_kf.npy"), kf); np.save(os.path.join(AS, nm + "_tets.npy"), T)
            pad_bodies.append({"name": nm, "type": "tet", "file": os.path.join(AS, nm + ".msh"), "material": "pad", "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0],
                               "initial_velocity": [0, 0, 0], "thickness": 0.0, "friction": 1.0, "self_collision": False,
                               "dirichlet": [{"select": [int(i) for i in sel], "motion": {"type": "keyframes", "file": os.path.join(AS, nm + "_kf.npy"), "substeps": SUB}, "release_frame": 10 ** 8}]})
            exclude += [[nm, "hand_left"], [nm, "hand_right"]]; fric += [[nm, "letter", a.mu_pad], [nm, "envelope", 0.3]]
        for i in range(len(pad_bodies)):
            for j in range(i + 1, len(pad_bodies)): exclude.append([pad_bodies[i]["name"], pad_bodies[j]["name"]])
    rec = dict(hand_asset=a.asset, f_free=f_free, f_release=f_rel, t_release=f_rel / FPS, t_open=S["f_open"] / FPS, t_low0=S["f_low0"] / FPS, t_low1=S["f_low1"] / FPS, t_back=S["f_back"] / FPS, t_out_end=S["f_out"] / FPS,
               n_pads=[int(open(b["file"]).read().split("$Nodes\n")[1].split("\n")[0]) for b in pad_bodies], pad_names=[b["name"] for b in pad_bodies])
np.save(os.path.join(AS, "grip_kf.npy"), grip_kf.astype(np.float32))
np.save(os.path.join(AS, "anchor_kf.npy"), np.repeat(Ve[E_["anchor"]][None], 2, 0).astype(np.float32))

kfm = lambda f: {"type": "keyframes", "file": os.path.join(AS, f), "substeps": SUB}
base = {"move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0], "initial_velocity": [0, 0, 0]}
bodies = [
 {"name": "envelope", "type": "cloth", "file": os.path.join(AS, "envelope.obj"), "material": "env_paper", **base, "thickness": 0.0, "friction": 0.4, "self_collision": True,
  "dirichlet": [{"select": [int(i) for i in E_["anchor"]], "motion": {"type": "keyframes", "file": os.path.join(AS, "anchor_kf.npy"), "substeps": 10 ** 7}, "release_frame": 10 ** 8}]},
 {"name": "letter", "type": "cloth", "file": os.path.join(AS, "letter.obj"), "material": "letter_paper", **base, "thickness": 0.0, "friction": 0.4, "self_collision": False,
  "dirichlet": [{"select": [int(i) for i in grip], "motion": kfm("grip_kf.npy"), "release_frame": int(release)}]}] + pad_bodies
contact = {"enable": True, "d_hat": D_HAT, "epsilon": 1e-3, "K_min": a.kmin, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01,
           "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6,
           "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 10},
           "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "auto", "self_collision_default": False,
           "friction": {"enable": True, "eps_v": a.eps_v, "normal_force": "lambda"}}
if a.mu_max > 0: contact["mu_max"] = a.mu_max
cfg = {
 "_comment": "Letter into an envelope. Generated by gen_envelope.py (outside the repository).",
 "simulation": {"dt": a.dt, "frames": int(frames), "gravity": [0, 0, -9.81], "output_dir": os.path.join(HERE, a.name), "save_bgeo": False, "save_npy": True,
                "save_every": 10, "checkpoint_every": 500, "abort_after_capped_steps": 20},
 "materials": {"env_paper": {"model": "cloth_stvk", "mu_mem": 1.154e9 * C.T_ENV * a.mem_scale, "nu": 0.3, "density": 800.0, "thickness": C.T_ENV, "k_bend": a.kb_env},
               "letter_paper": {"model": "cloth_stvk", "mu_mem": 3.46e5, "nu": 0.3, "density": 800.0, "thickness": C.T_LET, "k_bend": a.kb_let},
               "pad": {"model": "SNH", "E": a.pad_E, "nu": 0.4, "density": 1000.0, "snh_lambda_reparam": True}},
 "bodies": bodies, "colliders": colliders, "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": 0.5}],
 "contact_table": {"exclude": exclude, "friction": fric},
 "contact": contact,
 "newton": {"inner_max_iters": a.inner, "increment_velocity_tol": 1e-4, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
 "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-4, "max_iters": 10000, "check_interval": 8, "rigid_coarse": bool(a.coarse)},
 "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": bool(a.check_pen)},
}
if a.fc:
    assert a.asset and not a.scripted_hold
    import sys; sys.path.insert(0, SP.COMMON)
    from String_World.FEM.extensions.bimanual import compliant_hand
    ch = compliant_hand.build(HA, os.path.join(AS, "fc"), ["right_thumb"], K=a.K, F_max=a.fmax, zeta=1.0, friction=a.mu_grip, mu_hand=a.mu_hand, substeps=SUB)
    ch.install(cfg, objects=["letter"], mu=a.mu_grip)
    cfg["contact_table"]["friction"] += [["letter", "hand_right", a.mu_grip]] + [[g_["body"], "envelope", a.mu_hand] for g_ in ch.meta["links"].values()]
    cfg["linear_solver"].update(rigid_coarse=True, rigid_coarse_max_rows=3000)      # the stiff link gets the rigid-mode correction, the letter (3825 rows) does not
    rec["fc_meta"] = ch.meta["meta_file"]; rec["fc"] = {k: dict(body=v["body"], n=v["n_vertices"], mass=v["mass"]) for k, v in ch.meta["links"].items()}; rec["F_max"] = a.fmax; rec["K"] = a.K
json.dump(cfg, open(os.path.join(HERE, a.name + ".json"), "w"), indent=1)
json.dump({"n_env": int(len(Ve)), "n_letter": int(len(Vl)), "grip": [int(i) for i in grip], "release_step": int(release), "dt": a.dt, "save_every": 10, "fps": FPS, "substeps": SUB,
           "scene_dir": AS, "total_time": frames * a.dt, "mode": "rest" if a.rest else ("hands" if a.asset else "scripted"), "options": vars(a), **rec}, open(os.path.join(HERE, a.name + "_meta.json"), "w"), indent=1)
print(a.name, "envelope verts", len(Ve), "tris", len(Fe), "| letter verts", len(Vl), "tris", len(Fl), "mass %.1f g" % (C.LW * C.LH * C.T_LET * 800 * 1e3), "| grip patch", len(grip),
      "release step", release, "| frames", frames, "= %.1f s" % (frames * a.dt))
