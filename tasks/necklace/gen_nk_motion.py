#!/usr/bin/env python
"""Necklace onto a mannequin neck, robot motion (IK only, CPU). Both hands hang from above, index finger pointing down, palm toward the robot;
each pinches one grip tab of the necklace between the thumb tip and the index middle phalanx (tab plane = x-z, clasp toward the other hand).
The tab centres follow nk_scene.tab_path (tray -> lift -> over the neck -> round it -> hook the clasp behind it -> let go -> away).
World coordinates (cm), no mirroring.     python gen_nk_motion.py --out ik_v1 [--set key=value ...]"""
import argparse, json
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[2] / "Rendering/bimanual/common"))
from cord_ik import *
import nk_scene as S
import swpaths as SP                               # common/ is on sys.path (cord_ik)
import trimesh
ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); ap.add_argument("--fps", type=float, default=50.0); ap.add_argument("--set", nargs="*", default=[]); ap.add_argument("--diag", action="store_true"); ap.add_argument("--key-phase", default="back2"); ap.add_argument("--thumb-gap", type=float, default=-1.0, help="cm: commanded thumb-to-index surface gap when closed (default = gap); below the tab thickness it is an over-closure for a force-controlled thumb")
a = ap.parse_args(); p = dict(S.P)
for kv in a.set: k_, v_ = kv.split("="); p[k_] = float(v_)
fps = a.fps; tp = S.tab_path(p, fps); F = len(tp["CR"]); phases = tp["phases"]; ph = {q["name"]: q for q in phases}
bench = YamSharpaBench(device="cpu", with_table=False); HL, HR = Hand(bench, "left"), Hand(bench, "right")
RN = np.c_[[0, 0, -1.0], [0, -1.0, 0], [-1.0, 0, 0]]; assert np.linalg.det(RN) > 0        # index_MP: x (toward the fingertip) -> -z, pad normal -> -y, z -> -x
G, O = p["gap"], p["gap_open"]; Gt = G if a.thumb_gap < 0 else a.thumb_gap; gaps = np.linspace(Gt, O, 15)
def thumb_table(H):
    qb = H.base_q(); H.top = H.mp_top(qb); q_ = qb; tq = []
    for g in gaps:
        q_, s_, gm = H.thumb_pose(q_, g); tq.append(q_[H.k.THUMB].copy()); assert abs(gm - g) < 0.01, (g, gm)
    return qb, np.array(tq)
def hand_q(qb, tq, H, gap):
    gap = Gt + (gap - G) / (O - G) * (O - Gt); q = qb.copy(); q[H.k.THUMB] = [np.interp(gap, gaps, tq[:, j]) for j in range(5)]; return q
P_of = lambda c: np.asarray(c) - (G / 2) * RN[:, 1]            # index top surface: the tab centre sits midway between the rigid surfaces when closed
Q = {}
for side, H, Cc in (("left", HL, tp["CL"]), ("right", HR, tp["CR"])):
    qb, tq = thumb_table(H); fk_ = ph[a.key_phase]["end"]; good = H.arm_key(hand_q(qb, tq, H, tp["gap"][fk_]), P_of(Cc[fk_]), RN, n_starts=24)
    if not good: raise SystemExit(side + ": no key pose")
    qk = max(good, key=lambda s: s.limit_margin).q; print("%s key pose: %d feasible, arm deg %s margin %.0f deg" % (side, len(good), np.round(np.degrees(qk[:6])), np.degrees(max(s.limit_margin for s in good))), flush=True)
    q = np.zeros((F, 28)); q[fk_] = qk
    for f in range(fk_ + 1, F): q[f] = H.arm_track(q[f - 1], hand_q(qb, tq, H, tp["gap"][f]), P_of(Cc[f]), RN).q
    for f in range(fk_ - 1, -1, -1): q[f] = H.arm_track(q[f + 1], hand_q(qb, tq, H, tp["gap"][f]), P_of(Cc[f]), RN).q
    Q[side] = q; print(side, "tracked", flush=True)
joint_q = np.zeros((F, 56)); joint_q[:, :28] = Q["left"]; joint_q[:, 28:] = Q["right"]
body_q = np.zeros((F, bench.model.body_count, 7), dtype=np.float32)
for f in range(F):
    bench.joint_q[:] = joint_q[f]; body_q[f] = np.asarray(bench._fk())
names = ["left_" + n for n in HL.k.joint_names] + ["right_" + n for n in HR.k.joint_names]
scene = dict(units="cm", P=p, thumb_gap=Gt, CR=tp["CR"].tolist(), CL=tp["CL"].tolist(), gapv=tp["gap"].tolist(), f_grasp=tp["f_grasp"], f_release=tp["f_release"], phases=phases, right_phases=phases, options=vars(a))
out = os.path.join(SP.out("necklace"), a.out); os.makedirs(out, exist_ok=True)
np.savez_compressed(os.path.join(out, "motion.npz"), joint_q=joint_q, fps=fps, phase_names=np.array([r["name"] for r in phases]), phase_start=np.array([r["start"] for r in phases]),
                    phase_end=np.array([r["end"] for r in phases]), joint_names=np.array(names), body_q=body_q, body_names=np.array(bench.body_labels), target_left=np.c_[tp["CL"], np.full((F, 3), np.nan), np.zeros(F)],
                    target_right=np.c_[tp["CR"], np.full((F, 3), np.nan), np.zeros(F)], table_exact_cm=np.full(F, np.nan), arm_gap_cm=np.full(F, np.nan), arm_gap_exact_cm=np.full(F, np.nan), thumb_finger_gap_cm=tp["gap"], scene=json.dumps(scene))
print("wrote", os.path.join(out, "motion.npz"))
import time; t0 = time.time()
if not a.diag: raise SystemExit(0)
# ---- diagnostics by FK and the link meshes
Vt, Ft, ti = S.tray_mesh(p); Vb, Fb = S.bust_mesh(p); tray = trimesh.Trimesh(Vt * 100, Ft, process=False); nd = len(Vb) // 1
bust_parts = trimesh.Trimesh(Vb * 100, Fb, process=False).split(only_watertight=False)
from scipy.spatial import cKDTree
tray_t = cKDTree(trimesh.sample.sample_surface(tray, 150000, seed=1)[0]); bust_t = cKDTree(np.vstack([trimesh.sample.sample_surface(mm, 80000, seed=1)[0] for mm in bust_parts]))
def clear(tree, Pts): return float(tree.query(Pts)[0].min())
ev = 5; perr = {s: np.full(F, np.nan) for s in Q}; dtray = {s: np.full(F, np.nan) for s in Q}; dbust = {s: np.full(F, np.nan) for s in Q}; darm = {s: np.full(F, np.nan) for s in Q}; low = {s: np.full(F, np.nan) for s in Q}; gapLR = np.full(F, np.nan)
from scipy.spatial import cKDTree
for f in range(0, F, ev):
    M = {}
    for side, H, Cc in (("left", HL, tp["CL"]), ("right", HR, tp["CR"])):
        q = Q[side][f]; fk = H.k.fk(q); Pp, Rr = H.pinch_frame(q); perr[side][f] = max(np.linalg.norm(Pp - P_of(Cc[f])), 6 * np.abs(Rr - RN).max())
        hand = np.vstack([v[::6] @ fk.R[b].T + fk.p[b] for b, v in H.px.verts.items() if b >= H.k.b("hand_C_MC")]); arm = np.vstack([v[::10] @ fk.R[b].T + fk.p[b] for b, v in H.px.verts.items() if H.k.b("link2") <= b < H.k.b("hand_C_MC")])
        dtray[side][f] = clear(tray_t, hand); dbust[side][f] = clear(bust_t, hand); darm[side][f] = min(clear(bust_t, arm), clear(tray_t, arm)); low[side][f] = min(hand[:, 2].min(), arm[:, 2].min()); M[side] = np.vstack([hand, arm])
    gapLR[f] = cKDTree(M["left"]).query(M["right"])[0].min()
for side in ("left", "right"):
    q = Q[side]; H = HL if side == "left" else HR; vel = np.abs(np.diff(q, axis=0)) * fps; lim = np.minimum(q - H.k.lo, H.k.hi - q)
    for r in phases:
        s = slice(r["start"], r["end"] + 1)
        print("%s %-8s f %4d-%-4d pose err %.3f cm  hand-tray %5.2f  hand-bust %5.2f  arm-(tray,bust) %5.1f  lowest %5.1f  L-R %5.2f cm  arm rate %.2f rad/s  arm margin %5.1f deg" % (
            side[0].upper(), r["name"], r["start"], r["end"], np.nanmax(perr[side][s]), np.nanmin(dtray[side][s]), np.nanmin(dbust[side][s]), np.nanmin(darm[side][s]), np.nanmin(low[side][s]), np.nanmin(gapLR[s]),
            vel[max(r["start"] - 1, 0):r["end"], :6].max(), np.degrees(lim[s, :6].min())))
print("diagnostics %.0f s" % (time.time() - t0))
