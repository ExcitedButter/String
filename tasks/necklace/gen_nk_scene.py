#!/usr/bin/env python
"""Necklace on a mannequin neck: scene for the FEM contact solver (new research scene, outside the repository).
  body       necklace   one tet body (cord + two grip tabs + ring + hook), self-collision on (the clasp is contact between its own two ends).
                        The two TAB node groups are Dirichlet regions: fixed where they lie in the tray until the grasp frame, then they ride the
                        hand (--asset: rigidly with the index middle phalanx of the baked motion; --ideal: the planned path), released at f_release.
  colliders  tray, bust (static), hand_left, hand_right (baked keyframes; only with --asset)
usage: python gen_nk_scene.py <name> (--ideal | --asset asset_v1) [--E 5e5] [--rho 3000] [--frames N] ..."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, sys
import numpy as np
import nk_scene as S
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--asset", default=None); ap.add_argument("--ideal", action="store_true")
ap.add_argument("--E", type=float, default=1e6); ap.add_argument("--nu", type=float, default=0.4); ap.add_argument("--rho", type=float, default=2000.0)
ap.add_argument("--mu", type=float, default=0.5, help="necklace on itself (hook on ring)"); ap.add_argument("--mu-tray", type=float, default=0.4); ap.add_argument("--mu-bust", type=float, default=0.5); ap.add_argument("--mu-hand", type=float, default=0.5)
ap.add_argument("--frames", type=int, default=-1); ap.add_argument("--dt", type=float, default=0.002); ap.add_argument("--rc", action="store_true"); ap.add_argument("--rel-tol", type=float, default=1e-4)
ap.add_argument("--inner", type=int, default=30); ap.add_argument("--kmin", type=int, default=6); ap.add_argument("--no-hand-contact", action="store_true"); ap.add_argument("--no-release", action="store_true")
ap.add_argument("--pads", action="store_true", help="hold the tabs by friction between soft pads (thumb tip / index middle phalanx); the tabs are pinned only until the thumb has closed")
ap.add_argument("--pad-E", type=float, default=1e5); ap.add_argument("--pad-t", type=float, default=0.3); ap.add_argument("--press", type=float, default=0.04); ap.add_argument("--clear0", type=float, default=0.04); ap.add_argument("--mu-pad", type=float, default=1.0); ap.add_argument("--pad-rel", type=int, default=-1)
ap.add_argument("--fc", action="store_true", help="NO PADS: the thumb distal links are force-controlled bodies (fem_spring/compliant_hand.py), the index middle phalanx stays rigid; tabs pinned only until the thumb has closed")
ap.add_argument("--fmax", type=float, default=2.0); ap.add_argument("--K", type=float, default=-1.0); ap.add_argument("--mu-fc", type=float, default=0.8); ap.add_argument("--fc-rel", type=int, default=-1)
ap.add_argument("--eps-v", type=float, default=1e-3); ap.add_argument("--restart", default=None, help="<run>:<step> continue from that run's checkpoint (same meshes); earlier frames are linked")
ap.add_argument("--set", nargs="*", default=[], help="layout overrides key=value (cm), e.g. zcar=30")
a = ap.parse_args()
HERE = SP.out("necklace"); p = dict(S.P)
if a.asset:
    AS = os.path.join(HERE, a.asset); meta = _sw.load_json(os.path.join(AS, "hand_meta.json")); sc = meta["scene_cm"]; p = sc["P"]; fps = meta["fps"]; assert meta["first"] == 0
else:
    AS = os.path.join(HERE, "asset_" + a.name); os.makedirs(AS, exist_ok=True); fps = 50.0
    for kv in a.set: k, v = kv.split("="); p[k] = float(v)
tp = S.tab_path(p, fps); sub = int(round(1.0 / fps / a.dt)); nkf = len(tp["CR"]); fg, fr = tp["f_grasp"], tp["f_release"]
V, T, info = S.necklace_mesh(p); W = V + np.array([0, p["yt"] * 0.01, tp["zt"] * 0.01]); S.write_msh(os.path.join(AS, a.name + "_necklace.msh"), W, T)
Vt, Ft, ti = S.tray_mesh(p); S.write_obj(os.path.join(AS, "tray.obj"), Vt, Ft); Vb, Fb = S.bust_mesh(p); S.write_obj(os.path.join(AS, "bust.obj"), Vb, Fb)
def quat_R(q):
    x, y, zz, w = q
    return np.array([[1 - 2 * (y * y + zz * zz), 2 * (x * y - zz * w), 2 * (x * zz + y * w)], [2 * (x * y + zz * w), 1 - 2 * (x * x + zz * zz), 2 * (y * zz - x * w)], [2 * (x * zz - y * w), 2 * (y * zz + x * w), 1 - 2 * (x * x + y * y)]])
dirs = []
if a.asset:
    z = np.load(os.path.join(AS, "motion.npz"), allow_pickle=True); BQ = z["body_q"].astype(np.float64); names = [str(n).split("/")[-1] for n in z["body_names"]]; assert len(BQ) == nkf, (len(BQ), nkf)
for side, ids, Cc in (("L", info["tabL"], tp["CL"]), ("R", info["tabR"], tp["CR"])):
    kf = np.empty((nkf, len(ids), 3), np.float32); X0 = W[ids]
    if a.asset:
        b = names.index(("left" if side == "L" else "right") + "_index_MP"); Vl = (X0 * 100 - BQ[fg, b, :3]) @ quat_R(BQ[fg, b, 3:7])
        for f in range(nkf): kf[f] = X0 if f <= fg else (Vl @ quat_R(BQ[f, b, 3:7]).T + BQ[f, b, :3]) * 0.01
    else:
        for f in range(nkf): kf[f] = X0 + (Cc[max(f, fg)] - Cc[fg]) * 0.01
    fn = os.path.join(AS, "%s_tab%s_kf.npy" % (a.name, side)); np.save(fn, kf)
    d = {"select": [int(i) for i in ids], "motion": {"type": "keyframes", "file": fn, "substeps": sub}}
    if a.fc: d = {"select": [int(i) for i in ids], "release_frame": (a.fc_rel if a.fc_rel >= 0 else fg - 5) * sub}
    elif a.pads: d = {"select": [int(i) for i in ids], "release_frame": (a.pad_rel if a.pad_rel >= 0 else fg - 9) * sub}
    elif not a.no_release: d["release_frame"] = fr * sub
    dirs.append(d)
body = {"name": "necklace", "type": "tet", "file": os.path.join(AS, a.name + "_necklace.msh"), "material": "cord", "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0],
        "initial_velocity": [0, 0, 0], "thickness": 0.0, "friction": a.mu, "self_collision": True, "dirichlet": dirs}
st = lambda nm, mu: {"name": nm, "type": "tri", "file": os.path.join(AS, nm + ".obj"), "thickness": 0.0, "friction": mu, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0]}
colliders = [st("tray", a.mu_tray), st("bust", a.mu_bust)]; fric = [["necklace", "tray", a.mu_tray], ["necklace", "bust", a.mu_bust]]; excl = []; counts = {"necklace": len(W), "tray": len(Vt), "bust": len(Vb)}; order = ["necklace", "tray", "bust"]
if a.asset:
    from scipy.spatial import cKDTree
    for s_ in ("left", "right"):
        c = st("hand_" + s_, a.mu_hand); c["motion"] = {"type": "keyframes", "file": os.path.join(AS, "hand_%s_kf.npy" % s_), "substeps": sub}; colliders.append(c)
        KF = np.load(os.path.join(AS, "hand_%s_kf.npy" % s_), mmap_mode="r"); counts["hand_" + s_] = KF.shape[1]; order.append("hand_" + s_)
        if a.no_hand_contact: excl.append(["necklace", "hand_" + s_])
        else: fric.append(["necklace", "hand_" + s_, a.mu_hand])
        ids = info["tabL"] if s_ == "left" else info["tabR"]; kf = np.load(os.path.join(AS, "%s_tab%s_kf.npy" % (a.name, "L" if s_ == "left" else "R")))
        dm = [cKDTree(np.asarray(KF[f])).query(kf[f])[0].min() for f in range(0, nkf, 5)]
        print("hand_%s: nearest rigid hand vertex to the pinned tab nodes over the motion: min %.2f mm (frame %d); at the grasp frame %.2f mm; to the whole necklace at frame 0: %.2f mm" % (
            s_, min(dm) * 1e3, 5 * int(np.argmin(dm)), cKDTree(np.asarray(KF[fg])).query(kf[fg])[0].min() * 1e3, cKDTree(np.asarray(KF[0])).query(W)[0].min() * 1e3))
pads = []
if a.pads:
    PXc, TOP, Tt, Gc = 1.8, 0.879, 2 * S.SEC["tab"][0] * 100, p["gap"]
    for s_ in ("left", "right"):
        b = names.index(s_ + "_index_MP"); Rm = quat_R(BQ[fg, b, 3:7]); Pm = BQ[fg, b, :3] + Rm @ np.array([PXc, TOP, 0.0])
        for nm, link, y0, y1, glue in (("pad_lo_" + s_, s_ + "_index_MP", Gc / 2 - Tt / 2 - a.clear0 - a.pad_t, Gc / 2 - Tt / 2 - a.clear0, 0), ("pad_up_" + s_, s_ + "_thumb_DP", Gc / 2 + Tt / 2 - 2 * a.press - a.clear0, Gc / 2 + Tt / 2 - 2 * a.press - a.clear0 + a.pad_t, 1)):
            Vp, Tp = S.box_tets(1.4, a.pad_t, 1.3, 8, 3, 8); Vp[:, 1] += (y0 + y1) / 2; bl = names.index(link); Vw = Vp @ Rm.T + Pm; Vl = (Vw - BQ[fg, bl, :3]) @ quat_R(BQ[fg, bl, 3:7]); kf = np.empty((nkf, len(Vp), 3), np.float32)
            for f in range(nkf): kf[f] = (Vl @ quat_R(BQ[f, bl, 3:7]).T + BQ[f, bl, :3]) * 0.01
            selp = np.where(np.abs(Vp[:, 1] - (y1 if glue else y0)) < 1e-9)[0]; S.write_msh(os.path.join(AS, "%s_%s.msh" % (a.name, nm)), kf[0].astype(np.float64), Tp); np.save(os.path.join(AS, "%s_%s_kf.npy" % (a.name, nm)), kf[:, selp])
            pads.append({"name": nm, "type": "tet", "file": os.path.join(AS, "%s_%s.msh" % (a.name, nm)), "material": "pad", "move_to_origin": False, "scale": [1, 1, 1], "rotation": [0, 0, 0], "translation": [0, 0, 0], "initial_velocity": [0, 0, 0],
                         "thickness": 0.0, "friction": 1.0, "self_collision": False, "dirichlet": [{"select": [int(i) for i in selp], "motion": {"type": "keyframes", "file": os.path.join(AS, "%s_%s_kf.npy" % (a.name, nm)), "substeps": sub}}]})
            counts[nm] = len(Vp); fric.append(["necklace", nm, a.mu_pad]); excl += [[nm, c] for c in ("hand_left", "hand_right", "tray", "bust")]
            dd = [cKDTree(kf[f]).query(W)[0].min() for f in range(0, fg + 1)]; print(nm, "to the necklace: frame 0 %.2f mm, min before the grasp frame %.2f mm (frame %d), at the grasp frame %.2f mm" % (dd[0] * 1e3, min(dd) * 1e3, int(np.argmin(dd)), dd[fg] * 1e3))
    pn = [q["name"] for q in pads]; excl += [[pn[i], pn[j]] for i in range(4) for j in range(i + 1, 4)]; order = ["necklace"] + pn + order[1:]
frames = (nkf - 1) * sub if a.frames < 0 else a.frames
cfg = {"_comment": "Necklace onto a mannequin neck, YAM arms + Sharpa hands. Generated by gen_nk_scene.py (outside the repository).",
       "simulation": {"dt": a.dt, "frames": frames, "gravity": [0, 0, -9.81], "output_dir": os.path.join(HERE, a.name), "save_bgeo": False, "save_npy": True, "save_every": 10, "checkpoint_every": 1000, "abort_after_capped_steps": 20},
       "materials": {"cord": {"model": "SNH", "E": a.E, "nu": a.nu, "density": a.rho, "snh_lambda_reparam": True}, "pad": {"model": "SNH", "E": a.pad_E, "nu": 0.4, "density": 1000.0, "snh_lambda_reparam": True}},
       "bodies": [body] + pads, "colliders": colliders, "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": 0.5}], "contact_table": {"exclude": excl, "friction": fric},
       **S.solver(rigid_coarse=a.rc, rel_tol=a.rel_tol, inner=a.inner, K_min=a.kmin, eps_v=a.eps_v)}
nb_all = len(W) + sum(counts[q["name"]] for q in pads); fc_meta = None
if a.fc:
    import sys; sys.path.insert(0, SP.COMMON); from String_World.FEM.extensions.bimanual import compliant_hand
    fcd = os.path.join(AS, "fc_" + a.name); Kfc = a.K if a.K > 0 else a.fmax / 0.0015
    ch = compliant_hand.build(AS, fcd, ["left_thumb", "right_thumb"], K=Kfc, F_max=a.fmax, zeta=1.0, friction=a.mu_fc, mu_hand=a.mu_hand, substeps=sub)
    cfg["contact_table"]["friction"] = [f for f in cfg["contact_table"]["friction"] if not f[1].startswith("hand_")]
    ch.install(cfg, objects=["necklace"], mu=a.mu_fc); cfg["contact_table"]["friction"] += [["necklace", "hand_left", a.mu_hand], ["necklace", "hand_right", a.mu_hand]]
    fc_meta = os.path.join(fcd, "compliant_meta.json"); nb_all = len(W) + sum(int(open(b["file"]).read().split("$Nodes\n")[1].split("\n")[0]) for b in cfg["bodies"][1:])
    cfg["contact_table"]["exclude"] += [[b["name"], c] for b in cfg["bodies"][1:] for c in ("tray", "bust")]
    print("force-controlled thumbs: K %.0f N/m, F_max %.1f N; bodies" % (Kfc, a.fmax), [b["name"] for b in cfg["bodies"]], "colliders", [c["name"] for c in cfg["colliders"]])
if a.restart:
    rr, rs = a.restart.split(":"); rs = int(rs); src = os.path.join(HERE, rr); dst = os.path.join(HERE, a.name); os.makedirs(dst, exist_ok=True)
    cfg["simulation"]["restart"] = {"step": rs, "positions": os.path.join(src, "ckpt_x_%d.npy" % rs), "velocities": os.path.join(src, "ckpt_v_%d.npy" % rs)}
    for f in os.listdir(src):
        m_ = f.split("_")[-1].split(".")[0]
        if (f.startswith("x_") or f.startswith("springs_")) and m_.isdigit() and int(m_) < rs and not os.path.exists(os.path.join(dst, f)): os.symlink(os.path.join(src, f), os.path.join(dst, f))
json.dump(cfg, open(os.path.join(HERE, a.name + ".json"), "w"), indent=1); np.save(os.path.join(HERE, a.name + "_v0.npy"), W)
json.dump({"asset": os.path.relpath(AS, HERE), "P": p, "counts": counts, "order": order, "sub": sub, "dt": a.dt, "save_every": 10, "fps": fps, "phases": tp["phases"], "f_grasp": fg, "f_release": fr,
           "release_step": fr * sub, "n_bodies": nb_all, "pads": bool(a.pads or a.fc), "fc": bool(a.fc), "fc_meta": fc_meta, "pad_release_step": ((a.pad_rel if a.pad_rel >= 0 else fg - 9) * sub) if a.pads else (((a.fc_rel if a.fc_rel >= 0 else fg - 5) * sub) if a.fc else -1), "ideal": not a.asset, "gate": S.GATE_ON, "tray": ti, "options": vars(a)}, open(os.path.join(HERE, a.name + "_meta.json"), "w"), indent=1)
print(a.name, "frames", frames, "= %.1f s; verts %d tets %d; tabs pinned in the tray until frame %d (step %d), ride until frame %d (step %d)" % (frames * a.dt, len(W), len(T), fg, fg * sub, fr, fr * sub))
