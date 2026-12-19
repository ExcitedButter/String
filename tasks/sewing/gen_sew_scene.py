#!/usr/bin/env python
"""Sewing scene for the FEM contact solver (spring-enabled build, outside the repository).  Geometry and plan: sew_common.py.
  bodies   panel_a, panel_b   cloth with 4 pre-made eyelets each.  Clamped: the far vertical edge of each (A: y = 28.5, B: y = 47.5) always;
                              the top and bottom edges of both until the pull test (release_frame).  B's far edge moves +y in the pull test.
           needle             stiff tet rod (twin-pointed, eye in the middle).  --hold plan: every node prescribed along the planned path (no hands);
                              --hold scripted: every node rides the holding hand's index_MP link, switching hand at each hand-over; released at the end;
                              --hold contact: prescribed (static) only until the right pads have closed, then free and held by pad friction.
           thread             free tet rod + stopper plate; ONE spring ties its top end to the needle's rim node under the eye.
           pad_*              (with hands) soft tet pads glued to index_MP / thumb_DP of both hands (Dirichlet keyframes on the buried face).
  colliders  hand_left, hand_right (baked keyframes), table plane.
usage: python gen_sew_scene.py <name> [--asset asset_x --hold scripted|contact] [--no-hands] [--frames N] [plan options when there is no asset]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, sys
import numpy as np
import sew_common as S
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--asset", default=None); ap.add_argument("--hold", default="plan", choices=["plan", "scripted", "contact"])
ap.add_argument("--no-hands", action="store_true", help="twin run: same needle keyframes, no hand colliders and no pads")
ap.add_argument("--frames", type=int, default=-1); ap.add_argument("--dt", type=float, default=0.002)
ap.add_argument("--E-thread", type=float, default=3e6); ap.add_argument("--rho-thread", type=float, default=1000.0); ap.add_argument("--E-needle", type=float, default=1e8); ap.add_argument("--rho-needle", type=float, default=500.0)
ap.add_argument("--mu-mem", type=float, default=1500.0); ap.add_argument("--k-bend", type=float, default=3e-5); ap.add_argument("--t-cloth", type=float, default=0.0005); ap.add_argument("--rho-cloth", type=float, default=400.0)
ap.add_argument("--mu-thread-cloth", type=float, default=0.3); ap.add_argument("--mu-needle-cloth", type=float, default=0.2); ap.add_argument("--mu-thread-needle", type=float, default=0.3); ap.add_argument("--mu-cloth", type=float, default=0.3)
ap.add_argument("--mu-pad", type=float, default=1.0); ap.add_argument("--mu-hand", type=float, default=0.5)
ap.add_argument("--spring-k", type=float, default=3000.0); ap.add_argument("--kmin", type=int, default=6); ap.add_argument("--inner", type=int, default=30); ap.add_argument("--rc", action="store_true")
ap.add_argument("--pad-E", type=float, default=1e5); ap.add_argument("--pad-t", type=float, default=0.4); ap.add_argument("--pad-x", type=float, default=2.0); ap.add_argument("--pad-z", type=float, default=1.3); ap.add_argument("--press", type=float, default=0.04)
ap.add_argument("--pads", action="store_true", help="OBSOLETE (user rule: no soft pads); default is no pads"); ap.add_argument("--fc-links", default='["right_thumb", "left_thumb"]'); ap.add_argument("--mu-grip", type=float, default=0.8); ap.add_argument("--F-max", type=float, default=2.0); ap.add_argument("--K-tie", type=float, default=1300.0); ap.add_argument("--vtol", type=float, default=1e-4); ap.add_argument("--solver", default="bin/cs_run_spring"); ap.add_argument("--eye-cap", type=float, default=0.0, help="N: force cap of the eye spring = the most the needle can pull on the thread (a tension limiter)"); ap.add_argument("--core-EA", type=float, default=0.0, help="N: tension-only springs along the thread centre line (an inextensible fibre core): axial stiffness without bending stiffness"); ap.add_argument("--rel-tol", type=float, default=1e-4); ap.add_argument("--th-cell", type=float, default=None, help="cm: thread cell length"); ap.add_argument("--self-collision", action="store_true"); ap.add_argument("--plan", default="{}", help="json dict of plan options (only without --asset)")
a = ap.parse_args()
if a.th_cell: S.TH_CELL = a.th_cell
HERE = SP.out("sewing"); SC = os.path.join(HERE, "scene_" + a.name); os.makedirs(SC, exist_ok=True); CM = 0.01; P = lambda n: os.path.join(SC, n)
if a.asset:
    AS = os.path.join(HERE, a.asset); z = np.load(os.path.join(AS, "motion.npz"), allow_pickle=True); sc = json.loads(str(z["scene"])); popt = sc["plan_options"]
    BQ = z["body_q"].astype(np.float64); bnames = [str(n).split("/")[-1] for n in z["body_names"]]
else:
    popt = json.loads(a.plan); assert a.hold == "plan"
if "pull_extra" in popt: popt["pull_extra"] = tuple(popt["pull_extra"])
S.configure(popt.get("geom")); plan = S.make_plan(**popt); F = len(plan["hold"]); ev = plan["events"]; sub = int(round(1.0 / S.FPS / a.dt)); kfm = lambda n: {"type": "keyframes", "file": P(n), "substeps": sub}
if a.asset: assert len(BQ) == F, (len(BQ), F)
f_rel = ev["f_release"]; f_unc = ev["f_unclamp"]


def quat_R(q):
    x, y, zz, w = q
    return np.array([[1 - 2 * (y * y + zz * zz), 2 * (x * y - zz * w), 2 * (x * zz + y * w)], [2 * (x * y + zz * w), 1 - 2 * (x * x + zz * zz), 2 * (y * zz - x * w)], [2 * (x * zz - y * w), 2 * (y * zz + x * w), 1 - 2 * (x * x + y * y)]])


def ride(Vw_cm, link, f_ref):
    """world points (cm) at frame f_ref rigidly attached to `link`: positions for every frame (cm) [F, n, 3]"""
    b = bnames.index(link); Vl = (Vw_cm - BQ[f_ref, b, :3]) @ quat_R(BQ[f_ref, b, 3:7]); out = np.empty((F, len(Vw_cm), 3))
    for j in range(F): out[j] = Vl @ quat_R(BQ[j, b, 3:7]).T + BQ[j, b, :3]
    return out


# ---------------------------------------------------------------- cloth
Va, Fa, rim_a = S.panel_mesh(S.A_Y, -S.GAPX / 2); Vb, Fb, rim_b = S.panel_mesh(S.B_Y, +S.GAPX / 2)
edge = lambda V, y: np.where(np.abs(V[:, 1] - y) < 1e-6)[0]
tb = lambda V, far: np.setdiff1d(np.where((np.abs(V[:, 2] - S.P_Z[0]) < 1e-6) | (np.abs(V[:, 2] - S.P_Z[1]) < 1e-6))[0], far)
a_far = edge(Va, S.A_Y[0]); b_far = edge(Vb, S.B_Y[1]); a_tb = tb(Va, a_far); b_tb = tb(Vb, b_far)
kf_b = np.repeat(Vb[b_far][None], F, 0); kf_b[:, :, 1] += plan["D"][:, None]; np.save(P("kf_b_far.npy"), (kf_b * CM).astype(np.float32))
S.write_obj(P("panel_a.obj"), Va * CM, Fa); S.write_obj(P("panel_b.obj"), Vb * CM, Fb)
print("panel A %d verts %d tris, panel B %d verts %d tris; clamps: far %d/%d, top+bottom %d/%d (released at frame %d)" % (len(Va), len(Fa), len(Vb), len(Fb), len(a_far), len(b_far), len(a_tb), len(b_tb), f_unc))
# ---------------------------------------------------------------- needle
Vn, Tn, n_eye, n_axis = S.needle_mesh(); Vn0 = Vn + plan["C"][0]
if a.hold == "plan":
    kf_n = Vn[None] + plan["C"][:, None, :]
else:
    kf_n = np.repeat(Vn0[None], F, 0); f0 = ev["f_grasp0"]; link = {"R": "right_index_MP", "L": "left_index_MP"}
    K = ride(Vn0, link["R"], f0); kf_n[f0:] = K[f0:]
    for i in range(0 if plan["options"]["gtest"] else plan["options"]["passes"]):
        fa, fb, s_, v_ = ev["switch%d" % (i + 1)]; K = ride(kf_n[fa], link[v_], fa); kf_n[fa:] = K[fa:]
    dev = np.linalg.norm(kf_n[:f_rel].mean(1) - plan["C"][:f_rel], axis=1).max(); print("needle rides the hands: max deviation of its centre from the plan %.3f mm" % (dev * 10))
kf_n[f_rel:] = kf_n[f_rel - 1]; np.save(P("kf_needle.npy"), (kf_n * CM).astype(np.float32)); S.write_msh(P("needle.msh"), Vn0 * CM, Tn)
n_rel = (ev["f_grasp0"] if a.hold == "contact" else f_rel) * sub
# ---------------------------------------------------------------- thread (hangs straight down from the eye)
bar = (-1, -1, -1)
if S.TOGGLE: Vt, Tt, cl, stop, nk, bar = S.thread_mesh_toggle(plan["options"]["thread_l"])
else: Vt, Tt, cl, stop, nk = S.thread_mesh(plan["options"]["thread_l"])
top = Vn0[n_eye] - [0, 0, 0.1]; Vt0 = Vt + top; S.write_msh(P("thread.msh"), Vt0 * CM, Tt)
L0 = float(np.linalg.norm(Vt0[cl[0]] - Vn0[n_eye])) * CM
springs = [{"a": {"body": "thread", "vertex": int(cl[0])}, "b": {"body": "needle", "vertex": int(n_eye)}, "stiffness": a.spring_k, "rest_length": L0, "damping": 0.02}]
if a.eye_cap > 0: springs[0]["max_force"] = a.eye_cap
if a.core_EA > 0:
    for i0, i1 in zip(cl[:nk], cl[1:nk + 1]):
        l0 = float(np.linalg.norm(Vt0[i0] - Vt0[i1])) * CM
        springs.append({"a": {"body": "thread", "vertex": int(i0)}, "b": {"body": "thread", "vertex": int(i1)}, "stiffness": a.core_EA / l0, "rest_length": l0, "damping": 0.0, "mode": "tension"})
    print("thread core: %d tension-only springs, EA %.0f N (k %.0f N/m each)" % (len(springs) - 1, a.core_EA, a.core_EA / l0))
print("needle %d verts %d tets; thread %d verts %d tets (%d cells + stopper %d nodes), lowest z %.2f cm; eye spring rest %.2f mm" % (len(Vn), len(Tn), len(Vt), len(Tt), nk, len(stop), Vt0[:, 2].min(), L0 * 1e3))
tetb = lambda nm, f, mat, mu, dr: {"name": nm, "type": "tet", "file": P(f), "material": mat, "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0],
                                   "initial_velocity": [0, 0, 0], "thickness": 0.0, "friction": mu, "self_collision": False, "dirichlet": dr}
clb = lambda nm, f, dr: {"name": nm, "type": "cloth", "file": P(f), "material": "cloth", "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0],
                         "initial_velocity": [0, 0, 0], "thickness": a.t_cloth / 2, "friction": a.mu_cloth, "self_collision": bool(a.self_collision), "dirichlet": dr}
ii = lambda s: [int(i) for i in s]
bodies = [clb("panel_a", "panel_a.obj", [{"select": ii(a_far)}, {"select": ii(a_tb), "release_frame": f_unc * sub}]),
          clb("panel_b", "panel_b.obj", [{"select": ii(b_far), "motion": kfm("kf_b_far.npy")}, {"select": ii(b_tb), "release_frame": f_unc * sub}]),
          tetb("needle", "needle.msh", "needle", 0.3, [{"select": list(range(len(Vn))), "motion": kfm("kf_needle.npy"), "release_frame": n_rel}]),
          tetb("thread", "thread.msh", "thread", 0.3, [])]
V0 = {"panel_a": Va, "panel_b": Vb, "needle": Vn0, "thread": Vt0}; order = ["panel_a", "panel_b", "needle", "thread"]
fric = [["thread", "panel_a", a.mu_thread_cloth], ["thread", "panel_b", a.mu_thread_cloth], ["needle", "panel_a", a.mu_needle_cloth], ["needle", "panel_b", a.mu_needle_cloth],
        ["thread", "needle", a.mu_thread_needle], ["panel_a", "panel_b", a.mu_cloth]]
excl = []; colliders = []; pad_info = {}
if a.asset and not a.no_hands:
    PXl = sc["PX"]; g = plan["options"]["gap"]; T = S.NEEDLE_D; pr = a.press
    for side, top_, fc in ((("right", sc["top_right"], ev["f_grasp0"]), ("left", sc["top_left"], ev["switch1"][0])) if a.pads else ()):
        b = bnames.index(side + "_index_MP"); Rm = quat_R(BQ[fc, b, 3:7]); Pm = BQ[fc, b, :3] + Rm @ np.array([PXl, top_, 0.0])
        for nm, link, y0, y1, glue in (("pad_%s_lo" % side[0], side + "_index_MP", g / 2 - T / 2 + pr - a.pad_t, g / 2 - T / 2 + pr, 0), ("pad_%s_up" % side[0], side + "_thumb_DP", g / 2 + T / 2 - pr, g / 2 + T / 2 - pr + a.pad_t, 1)):
            Vp, Tp = S.box_tets(a.pad_x, a.pad_t, a.pad_z, 10, 3, 8); Vp[:, 1] += (y0 + y1) / 2
            kf = ride(Vp @ Rm.T + Pm, link, fc); sel = np.where(np.abs(Vp[:, 1] - (y1 if glue else y0)) < 1e-9)[0]
            S.write_msh(P(nm + ".msh"), kf[0] * CM, Tp); np.save(P(nm + "_kf.npy"), (kf[:, sel] * CM).astype(np.float32)); V0[nm] = kf[0]; order.append(nm)
            bodies.append(tetb(nm, nm + ".msh", "pad", 1.0, [{"select": ii(sel), "motion": kfm(nm + "_kf.npy")}]))
            from scipy.spatial import cKDTree
            print("%s: %d verts, glued %d; start distance to the needle %.2f mm" % (nm, len(Vp), len(sel), cKDTree(Vn0).query(kf[0])[0].min() * 10))
            excl += [[nm, "hand_left"], [nm, "hand_right"], [nm, "thread"], [nm, "panel_a"], [nm, "panel_b"]]; fric.append([nm, "needle", a.mu_pad]); pad_info[nm] = len(Vp)
    pn = [n for n in order if n.startswith("pad_")]; excl += [[p, q] for i_, p in enumerate(pn) for q in pn[i_ + 1:]]
    for side in ("left", "right"):
        colliders.append({"name": "hand_" + side, "type": "tri", "file": os.path.join(AS, "hand_%s.obj" % side), "thickness": 0.0, "friction": a.mu_hand, "scale": [1, 1, 1], "rotation": [0, 0, 0],
                          "translation": [0, 0, 0], "motion": {"type": "keyframes", "file": os.path.join(AS, "hand_%s_kf.npy" % side), "substeps": sub}})
        fric += [[b_, "hand_" + side, a.mu_hand] for b_ in ("thread", "panel_a", "panel_b")] + [["needle", "hand_" + side, 0.3]]
        if a.hold == "scripted": excl.append(["needle", "hand_" + side])
        else: fric[-1][2] = a.mu_grip
frames = (F - 1) * sub if a.frames < 0 else a.frames
cfg = {"_comment": "Sewing two cloth panels (running stitch through pre-made eyelets). Generated by gen_sew_scene.py (outside the repository).",
       "simulation": {"dt": a.dt, "frames": frames, "gravity": [0, 0, -9.81], "output_dir": os.path.join(HERE, a.name), "save_bgeo": False, "save_npy": True, "save_every": 10, "checkpoint_every": 1000, "abort_after_capped_steps": 20},
       "materials": {"cloth": {"model": "cloth_stvk", "mu_mem": a.mu_mem, "nu": 0.3, "density": a.rho_cloth, "thickness": a.t_cloth, "k_bend": a.k_bend},
                     "thread": {"model": "SNH", "E": a.E_thread, "nu": 0.4, "density": a.rho_thread, "snh_lambda_reparam": True},
                     "needle": {"model": "NH", "E": a.E_needle, "nu": 0.3, "density": a.rho_needle}, "pad": {"model": "SNH", "E": a.pad_E, "nu": 0.4, "density": 1000.0, "snh_lambda_reparam": True}},
       "springs": springs, "bodies": bodies, "colliders": colliders, "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": 0.5}], "contact_table": {"exclude": excl, "friction": fric},
       "contact": {"enable": True, "d_hat": 2e-4, "epsilon": 1e-3, "K_min": a.kmin, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01, "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-6,
                   "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 10}, "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5},
                   "inversion_free": "auto", "self_collision_default": False, "friction": {"enable": True, "eps_v": 1e-3, "normal_force": "lambda"}},
       "newton": {"inner_max_iters": a.inner, "increment_velocity_tol": a.vtol, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
       "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": a.rel_tol, "max_iters": 10000, "check_interval": 8, "rigid_coarse": bool(a.rc)},
       "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": False}}
if plan["options"]["gtest"]:
    # the block the needle tip is pushed against: a stiff tet block held by four zero-length springs (200 N/m in all) at its corners
    Vp, Tp = S.box_tets(1.0, 3.0, 3.0, 2, 4, 4); Vp = Vp + [Vn0[:, 0].min() - 0.3 - 0.5, S.HY, plan["C"][0][2]]; S.write_msh(P("plate.msh"), Vp * CM, Tp)
    cfg["materials"]["plate"] = {"model": "NH", "E": 1e7, "nu": 0.3, "density": 500.0}; cfg["bodies"].append(tetb("plate", "plate.msh", "plate", 0.3, [])); V0["plate"] = Vp; order.append("plate")
    for yy in (-1.5, 1.5):
        for zz in (-1.5, 1.5):
            c_ = [float(x) for x in (Vp.mean(0) + [0, yy, zz]) * CM]; cfg["springs"].append({"a": {"body": "plate", "nearest": c_}, "b": {"point": c_}, "stiffness": 50.0, "rest_length": 0.0, "damping": 0.05})
    cfg["contact_table"]["exclude"] += [["plate", "panel_a"], ["plate", "panel_b"], ["plate", "thread"]]
    print("grasp-test block: face %.1f mm beyond the needle tip, 200 N/m" % ((Vn0[:, 0].min() - Vp[:, 0].max()) * 10))
fc = None
if a.hold == "contact":
    # FORCE-CONTROLLED THUMBS (no pads): the thumb distal link of each hand is a stiff tet body of its own shape tied to its IK pose by force-capped springs
    import sys; sys.path.insert(0, SP.COMMON); from String_World.FEM.extensions.bimanual import compliant_hand
    ch = compliant_hand.build(AS, os.path.join(SC, "fc"), json.loads(a.fc_links), K=a.K_tie, F_max=a.F_max, zeta=1.0, friction=a.mu_grip, mu_hand=a.mu_hand, substeps=sub)
    ch.install(cfg, objects=["needle"], mu=a.mu_grip); fc = ch.meta["meta_file"]
    for nm, g_ in ch.meta["links"].items():
        Pm = np.array([[float(x) for x in l.split()[:3]] for l in open(g_["mesh"]).read().split("$Nodes")[1].split("$EndNodes")[0].strip().split("\n")[1:]])[:, 1:] if False else None
        print("compliant link", nm, g_["n_vertices"], "verts, mass %.1f g" % (g_["mass"] * 1e3), "shape error", g_.get("error_mm"))
json.dump(cfg, open(os.path.join(HERE, a.name + ".json"), "w"), indent=1)
np.savez(P("v0.npz"), **{k: v * CM for k, v in V0.items()})
np.savez(P("topo.npz"), Fa=Fa, Fb=Fb, rim_a=np.array(rim_a), rim_b=np.array(rim_b), Tn=Tn, Tt=Tt, cl=cl, stop=stop, nk=nk, bar=np.array(bar), n_eye=n_eye, n_axis=n_axis, a_far=a_far, b_far=b_far, a_tb=a_tb, b_tb=b_tb)
meta = {"name": a.name, "scene": "scene_" + a.name, "asset": a.asset, "hands": bool(a.asset and not a.no_hands), "hold": a.hold, "order": order, "dt": a.dt, "sub": sub, "save_every": 10, "fps": S.FPS, "frames": frames,
        "phases": plan["phases"], "events": {k: (list(v) if isinstance(v, tuple) else v) for k, v in ev.items()}, "X_taut": plan["X_taut"], "plan_options": plan["options"], "needle_release_step": n_rel,
        "unclamp_step": f_unc * sub, "fc_meta": fc, "solver": a.solver, "spring_L0": L0, "options": vars(a)}
json.dump(meta, open(os.path.join(HERE, a.name + "_meta.json"), "w"), indent=1)
print(a.name, "frames %d = %.1f s; needle released at step %d; top/bottom clamps released at step %d; phases:" % (frames, frames * a.dt, n_rel, f_unc * sub), " ".join("%s:%d" % (p["name"], p["start"] * sub) for p in plan["phases"]))
