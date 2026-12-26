#!/usr/bin/env python
"""Key and lock: joint trajectory of the left YAM arm + Sharpa hand that carries a key (lateral pinch: thumb pad against the radial
side of the index finger's middle phalanx, the other fingers curled), approaches the lock along the keyway axis, inserts the blade
and turns it about the keyway axis. IK on the repository's tool/ik/yam_kin.py; new research script outside the repository.

The key frame is rigidly attached to the hand_wrist link (grasp.py); per frame the six arm joints are solved so that the key frame
follows the planned path (four points on the wrist link: an exact 6-DoF pose constraint). The key poses written out are the
FORWARD KINEMATICS of the solved joints (the key rides the hand, IK error included). The right arm stays parked.
    python gen_key_motion.py --out <dir>"""
import argparse, json, os, sys
import numpy as np
import grasp
from robot_scene import YamSharpaBench
from yam_kin import ArmKin, Point, Posture, Proxies, exact_gap
from hand_points import minjerk, cruise

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True); ap.add_argument("--fps", type=float, default=50.0)
ap.add_argument("--lock-pos", type=float, nargs=3, default=[-9.0, 40.3, 26.0], help="cm: centre of the plug's front face")
ap.add_argument("--yaw", type=float, default=-60.0, help="deg about z of the keyway axis (lock +Y)")
ap.add_argument("--psi0", type=float, default=0.0); ap.add_argument("--turn", type=float, default=95.0); ap.add_argument("--sense", type=float, default=1.0)
ap.add_argument("--depth", type=float, default=3.4); ap.add_argument("--axis-drop", type=float, default=0.03)
ap.add_argument("--start", type=float, default=7.0, help="cm the blade tip starts in front of the plug's face"); ap.add_argument("--pre", type=float, default=1.2)
ap.add_argument("--t-lead", type=float, default=0.5); ap.add_argument("--t-approach", type=float, default=1.4); ap.add_argument("--t-insert", type=float, default=2.0)
ap.add_argument("--t-pause", type=float, default=0.3); ap.add_argument("--t-turn", type=float, default=3.0); ap.add_argument("--t-hold", type=float, default=0.8)
ap.add_argument("--gap", type=float, default=0.03, help="cm between the finger surfaces and the bow's faces")
a = ap.parse_args()
fps = a.fps; os.makedirs(a.out, exist_ok=True)
bench = YamSharpaBench(device="cpu", with_table=False)
kL, kR = ArmKin(bench, "left"), ArmKin(bench, "right"); pl, pr = Proxies(bench, kL), Proxies(bench, kR)
qh, Tk, ginfo = grasp.solve_grasp(kL, pl, gap=a.gap)
yaw = np.radians(a.yaw); Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1.0]]); P0 = np.array(a.lock_pos)


def key_pose(y_tip, psi_deg):
    c, s = np.cos(np.radians(psi_deg)), np.sin(np.radians(psi_deg)); M = np.eye(4)
    M[:3, :3] = Rz @ np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]]); M[:3, 3] = P0 + Rz @ np.array([0, y_tip, -a.axis_drop]); return M


LOC = [np.array(v, float) for v in ((0, 0, 0), (8, 0, 0), (0, 8, 0), (0, 0, 8))]
Tki = np.linalg.inv(Tk)


def terms(Mk, q_prev=None, w=0.03):
    Mw = Mk @ Tki
    t = [Point("hand_wrist", tuple(l), tuple(Mw[:3, 3] + Mw[:3, :3] @ l), w=1.0) for l in LOC]
    wv = np.r_[np.full(6, w), np.zeros(kL.n_q - 6)]; t.append(Posture(q_prev if q_prev is not None else qh, wv)); return t


# the planned key path
segs = [("lead", a.t_lead, lambda u: (-a.start, a.psi0)), ("approach", a.t_approach, lambda u: (-a.start + minjerk(u) * (a.start - a.pre), a.psi0)),
        ("insert", a.t_insert, lambda u: (-a.pre + cruise(u) * (a.pre + a.depth), a.psi0)), ("pause", a.t_pause, lambda u: (a.depth, a.psi0)),
        ("turn", a.t_turn, lambda u: (a.depth, a.psi0 + a.sense * a.turn * minjerk(u))), ("hold", a.t_hold, lambda u: (a.depth, a.psi0 + a.sense * a.turn))]
plan = [(-a.start, a.psi0)]; phases = []
for nm, T, fn in segs:
    n = int(round(T * fps)); phases.append(dict(name=nm, start=len(plan), end=len(plan) + n - 1)); plan += [fn((i + 1) / n) for i in range(n)]
phases[0]["start"] = 0; F = len(plan)

# key pose: solved in the middle of the turn (multi-start), tracked outward to both ends of the path
i_mid = phases[4]["start"] + (phases[4]["end"] - phases[4]["start"]) // 2
sols = kL.solve_multi(qh, kL.ARM, terms(key_pose(*plan[i_mid]), None, 0.01), n_starts=40, seed=0)
good = [s for s in sols if s.pos_err < 0.05]
if not good: raise SystemExit("no arm pose for the key in the middle of the turn (best %.2f cm)" % min(s.pos_err for s in sols))
best = max(good, key=lambda s: s.limit_margin); print("mid-turn key pose: %d/%d exact, margin %.1f deg, arm %s" % (len(good), len(sols), np.degrees(best.limit_margin), np.round(np.degrees(best.q[:6]))))
Q = np.zeros((F, kL.n_q)); q = best.q.copy()
for _ in range(30): q = kL.solve(q, kL.ARM, terms(key_pose(*plan[i_mid]), q)).q
Q[i_mid] = q
for rng in (range(i_mid + 1, F), range(i_mid - 1, -1, -1)):
    q = Q[i_mid].copy()
    for f in rng: q = kL.solve(q, kL.ARM, terms(key_pose(*plan[f]), q)).q; Q[f] = q
qR = np.zeros(kR.n_q)
joint_q = np.zeros((F, 56)); joint_q[:, :28] = Q; joint_q[:, 28:] = qR

# ---- diagnostics and the key's poses by forward kinematics
bw = kL.b("hand_wrist"); key_T = np.zeros((F, 4, 4)); err = np.zeros(F); table = np.zeros(F); gapLR = np.full(F, np.nan); lock_cl = np.zeros(F); lock_who = [""] * F
# the lock's body as boxes in the lock frame (cm): housing block around the plug and the bolt guide, with 1 mm of wall added
BOX = np.array([[-5.4, -0.1, -3.4], [4.8, 5.4, 3.4]])
fkR = kR.fk(qR)
for f in range(F):
    fk = kL.fk(Q[f]); Mw = np.eye(4); Mw[:3, :3] = fk.R[bw]; Mw[:3, 3] = fk.p[bw]; Mk = Mw @ Tk; key_T[f] = Mk; Mp = key_pose(*plan[f])
    err[f] = max(np.linalg.norm(Mk[:3, 3] - Mp[:3, 3]), np.linalg.norm((Mk[:3, :3] - Mp[:3, :3]) @ [0, -9.5, 0]))      # cm at the tip and at the bow's end
    table[f] = min(pl.exact_table(fk), pr.exact_table(fkR))
    if f % 5 == 0:
        gapLR[f] = exact_gap(pl, fk, pr, fkR); worst = 1e9
        for b, v in pl.verts.items():
            if b < kL.b("link2"): continue
            P = ((v[::3] @ fk.R[b].T + fk.p[b]) - P0) @ Rz; d = np.maximum(np.maximum(BOX[0] - P, P - BOX[1]), 0); dist = np.linalg.norm(d, axis=1)
            inside = (dist == 0); dist[inside] = -np.minimum(P - BOX[0], BOX[1] - P)[inside].min(1)
            if dist.min() < worst: worst = dist.min(); lock_who[f] = kL.names[b]
        lock_cl[f] = worst
    else: lock_cl[f] = np.nan
vel = np.abs(np.diff(Q[:, :6], axis=0)) * fps; lim = np.minimum(Q[:, :6] - kL.lo[:6], kL.hi[:6] - Q[:, :6])
rep = []
for p in phases:
    sl = slice(p["start"], p["end"] + 1); i = np.nanargmin(lock_cl[sl]) + p["start"]
    r = dict(name=p["name"], start=p["start"], end=p["end"], ik_err_cm=float(err[sl].max()), table_cm=float(table[sl].min()), arm_margin_deg=float(np.degrees(lim[sl].min())),
             arm_rate=float(vel[max(p["start"] - 1, 0):p["end"]].max()) if p["end"] > 0 else 0.0, lock_clear_cm=float(np.nanmin(lock_cl[sl])), lock_nearest=lock_who[i], hands_gap_cm=float(np.nanmin(gapLR[sl])))
    rep.append(r); print("%-9s %4d-%-4d ik %.4f cm  table %5.1f cm  arm margin %5.1f deg  rate %.2f rad/s  nearest to the lock body: %s %.2f cm  L-R gap %.1f cm" % (
        r["name"], r["start"], r["end"], r["ik_err_cm"], r["table_cm"], r["arm_margin_deg"], r["arm_rate"], r["lock_nearest"], r["lock_clear_cm"], r["hands_gap_cm"]))
print("arm joints (deg) at start / inserted / turned:", np.round(np.degrees(Q[0, :6])), np.round(np.degrees(Q[phases[3]["end"], :6])), np.round(np.degrees(Q[-1, :6])))
body_q = np.zeros((F, bench.model.body_count, 7), dtype=np.float32)
for f in range(F): bench.joint_q[:] = joint_q[f]; body_q[f] = np.asarray(bench._fk())
names = ["left_" + n for n in kL.joint_names] + ["right_" + n for n in kR.joint_names]
scene = dict(units="cm", keylock=dict(lock_pos=a.lock_pos, yaw=a.yaw, psi0=a.psi0, turn=a.turn, sense=a.sense, depth=a.depth, axis_drop=a.axis_drop, key_in_wrist=Tk.tolist(), grasp=ginfo, fps=fps),
             left_phases=phases, right_phases=[dict(name="parked", start=0, end=F - 1)], options=vars(a), report=rep)
nan7 = np.full((F, 7), np.nan)
np.savez_compressed(os.path.join(a.out, "motion.npz"), joint_q=joint_q, fps=float(fps), phase_names=np.array([p["name"] for p in phases]), phase_start=np.array([p["start"] for p in phases]),
                    phase_end=np.array([p["end"] for p in phases]), joint_names=np.array(names), body_q=body_q, body_names=np.array(bench.body_labels), target_left=nan7, target_right=nan7,
                    table_exact_cm=table, arm_gap_cm=gapLR, arm_gap_exact_cm=gapLR, thumb_finger_gap_cm=np.full(F, np.nan), scene=json.dumps(scene))
KT = key_T.copy(); KT[:, :3, 3] *= 0.01; np.save(os.path.join(a.out, "key_poses.npy"), KT)       # metres, for gen_keylock.py --poses
json.dump(dict(phases=rep, grasp=ginfo), open(os.path.join(a.out, "report.json"), "w"), indent=1)
print("wrote %s: %d frames = %.1f s" % (os.path.join(a.out, "motion.npz"), F, F / fps))
