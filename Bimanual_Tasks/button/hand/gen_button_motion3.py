#!/usr/bin/env python
"""VERSION 3: the button is held by a real two-finger pinch (no scripted hold). Joint trajectories of the two YAM arms + Sharpa hands.

LEFT hand (btn_kin3): thumb pad on the disc's far face 13 mm toward the trailing rim, index on the near side resting on the trailing
rim's near edge and on the thread pillar (through panel A's strip). Phases (plan3):
  settle   the hand comes in 6 mm along the disc's axis and the thumb closes (the button is fixed for the first 0.5 s only)
  tilt     the pinched button is turned 55 deg about the vertical and brought to the slit
  pass     pushed edge-first through the slit until `frac` of its diameter is through (the slit's lip reaches the thumb)
  open     the thumb opens;  back: the hand slides out along the disc's plane;  repos: the index fingertip goes to the trailing rim
  push     the index fingertip pushes the trailing rim's edge along the disc's plane until the whole disc is through
  withdraw the hand backs off
RIGHT hand: the force-controlled pinch on panel B above the slit (as in version 2), released at `withdraw`.
Written out: motion.npz (for the bake and the renderer) and poses.npz: disc_cmd [F,4,4] = the disc pose the pinch is commanded to carry
(FK of the wrist; metres), patch_T, f_open, f_release.
    python gen_button_motion3.py --out <dir> [plan options]"""
import argparse, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [HERE, os.path.dirname(HERE)]
import btn_kin3 as K
import grasp
import plan3 as PL
from robot_scene import YamSharpaBench
from yam_kin import exact_gap

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--phi", type=float, default=PL.PHI); ap.add_argument("--speed", type=float, default=2.0); ap.add_argument("--m0", type=float, default=0.4); ap.add_argument("--m1", type=float, default=1.6)
ap.add_argument("--frac", type=float, default=0.58); ap.add_argument("--push", type=float, default=0.5); ap.add_argument("--pull", type=float, default=0.4)
ap.add_argument("--entry-x", type=float, default=1.0); ap.add_argument("--slack", type=float, default=0.4); ap.add_argument("--pull-y", type=float, default=1.5); ap.add_argument("--pull-z", type=float, default=3.5)
ap.add_argument("--stop-after", default=None)
ap.add_argument("--gap-cloth", type=float, default=-0.125); ap.add_argument("--cloth-thick", type=float, default=0.05); ap.add_argument("--patch-near", type=float, default=0.19)
ap.add_argument("--gamma", type=float, default=255.0); ap.add_argument("--thumb-open", type=float, default=25.0)
ap.add_argument("--approach", type=float, default=0.6, help="cm the left hand comes in along the disc's axis during the first 0.4 s")
ap.add_argument("--back", type=float, default=5.0, help="cm the left hand slides out along the disc's plane after the thumb has opened")
ap.add_argument("--back-a", type=float, default=0.6, help="cm toward the robot at the same time"); ap.add_argument("--tip-gap", type=float, default=0.3, help="cm between the fingertip and the rim when the push starts")
ap.add_argument("--push-over", type=float, default=0.0, help="cm the fingertip is commanded into the rim during the push")
ap.add_argument("--right-back", type=float, default=5.0)
ap.add_argument("--push-rim", default=None, help=".npy: the trailing rim point (cm) MEASURED in a previous run after the thumb opened; the fingertip push starts there and goes --push-len cm along the planned leading direction")
ap.add_argument("--push-len", type=float, default=3.2)
ap.add_argument("--push-meas", default=None, help=".npz (R, t in cm): the button pose MEASURED in a previous run before the push; the fingertip is aimed along the measured disc plane (W) at the measured trailing rim and pushes --push-len cm along it")
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True); fps = PL.FPS
plan = PL.make_plan(phi=a.phi, m0=a.m0, m1=a.m1, speed=a.speed, frac=a.frac, push=a.push, pull=a.pull, pull_y=a.pull_y, pull_z=a.pull_z, entry_x=a.entry_x, slack=a.slack, stop_after=a.stop_after)
F = len(plan["center"]); f_open = plan["f_open"]; f_rel = plan["f_release"]; phases = plan["phases"]; P = {p["name"]: p for p in phases}
bench = YamSharpaBench(device="cpu", with_table=False)
H = K.Hands3(bench, gap_cloth=a.gap_cloth, cloth_thick=a.cloth_thick, gamma=a.gamma)
kL, kR = H.kL, H.kR
print("left pinch: calibration %s; thumb commanded %.2f mm into the far face, reaches W = %.1f mm; index tip at W = %.1f mm, %.1f mm behind the near face; rest of the hand %.1f mm from the disc" % (
    H.calib, H.thumb_press * 10, H.thumb_reach_w * 10, H.index_tip_w * 10, -(H.index_tip_a + PL.DISC_T / 2) * 10, H.rest_clear * 10))
qLo = grasp.open_thumb(kL, H.qL, a.thumb_open); qRo = np.zeros(kR.n_q); qRo[6:] = H.signs * grasp.open_thumb(kL, H.qc_left, a.thumb_open)[6:]
uph = lambda f, nm: PL.minjerk((f - P[nm]["start"] + 1) / (P[nm]["end"] - P[nm]["start"] + 1)) if nm in P else 0.0
MD = [PL.stud_T(plan["center"][f], plan["phi"][f]) for f in range(F)]                       # the planned disc pose

# ---- LEFT: wrist targets per frame = (frame fixed in the wrist, its world pose)
tgtL = []; openL = np.zeros(F)
for f in range(F):
    M = MD[f].copy()
    if f < f_open:
        M[:3, 3] -= a.approach * (1 - PL.minjerk(f / 20.0)) * M[:3, 1]; tgtL.append((H.stud_in_wristL, M)); openL[f] = 1.0 - PL.minjerk((f - 8) / 17.0)
    elif "back" in P and f <= P["back"]["end"]:
        M[:3, 3] += -a.back * uph(f, "back") * M[:3, 0] - a.back_a * uph(f, "back") * M[:3, 1]; tgtL.append((H.stud_in_wristL, M)); openL[f] = uph(f, "open") if f <= P["open"]["end"] else 1.0
    elif f <= P["open"]["end"]:
        tgtL.append((H.stud_in_wristL, M)); openL[f] = uph(f, "open")
    else:
        # the pusher frame (origin = the index fingertip's apex, W = its direction) at the trailing rim's edge, on the disc's mid-plane
        Mp = M.copy(); Mp[:3, 3] = M[:3, 3] - PL.DISC_R * M[:3, 0]
        if a.push_meas:
            zm = np.load(a.push_meas); Mp = K.T4(zm["R"], zm["t"] - PL.DISC_R * zm["R"][:, 0]); up_ = PL.cruise((f - P["push"]["start"] + 1) / (P["push"]["end"] - P["push"]["start"] + 1)) if f >= P["push"]["start"] else 0.0
            Mp[:3, 3] += a.push_len * min(up_, 1.0) * Mp[:3, 0]; M = Mp
        elif a.push_rim:
            Mp = PL.stud_T(plan["center"][f_open], plan["phi"][f_open]); up_ = PL.cruise((f - P["push"]["start"] + 1) / (P["push"]["end"] - P["push"]["start"] + 1)) if f >= P["push"]["start"] else 0.0
            Mp[:3, 3] = np.load(a.push_rim) + a.push_len * min(up_, 1.0) * Mp[:3, 0]; M = Mp
        if f <= P["repos"]["end"]: Mp[:3, 3] -= a.tip_gap * M[:3, 0]
        elif "push" in P and f <= P["push"]["end"]: Mp[:3, 3] -= (a.tip_gap * (1 - PL.minjerk((f - P["push"]["start"] + 1) / 10.0)) - a.push_over) * M[:3, 0]
        else: Mp[:3, 3] -= (a.back * uph(f, "withdraw") - a.push_over) * M[:3, 0]
        tgtL.append((H.push_in_wrist, Mp)); openL[f] = 1.0
QL = np.zeros((F, kL.n_q)); i_key = (P["tilt"]["end"] + P["pass"]["end"]) // 2 if "pass" in P else P["tilt"]["end"]
sols = kL.solve_multi(H.qL.copy(), kL.ARM, H.terms_frame(tgtL[i_key][0], tgtL[i_key][1], H.qL, 0.01), n_starts=40, seed=0); good = [s for s in sols if s.pos_err < 0.05]
if not good: raise SystemExit("left: no arm pose at the key frame")
q = max(good, key=lambda s: s.limit_margin).q.copy(); print("L key pose (frame %d): %d exact, margin %.1f deg" % (i_key, len(good), np.degrees(max(s.limit_margin for s in good))))
for _ in range(30): q = kL.solve(q, kL.ARM, H.terms_frame(tgtL[i_key][0], tgtL[i_key][1], q)).q
QL[i_key] = q
f_sw = (P["back"]["end"] + 1) if "repos" in P else F                                          # first frame of the pusher frame
for rng in (range(i_key + 1, min(f_sw, F)), range(i_key - 1, -1, -1)):
    q = QL[i_key].copy()
    for f in rng:
        q[6:] = H.qL[6:] + openL[f] * (qLo[6:] - H.qL[6:]); q = kL.solve(q, kL.ARM, H.terms_frame(tgtL[f][0], tgtL[f][1], q)).q; QL[f] = q
QL[i_key][6:] = H.qL[6:] + openL[i_key] * (qLo[6:] - H.qL[6:])
if f_sw < F:
    # the repositioning is a joint-space move from the end of 'back' to the pusher pose at the end of 'repos'; then tracking
    q0 = QL[f_sw - 1].copy(); fe = P["repos"]["end"]; q1 = q0.copy()
    for _ in range(200): q1 = kL.solve(q1, kL.ARM, H.terms_frame(tgtL[fe][0], tgtL[fe][1], q1)).q
    for f in range(f_sw, fe + 1): QL[f] = q0 + uph(f, "repos") * (q1 - q0)
    q = q1.copy()
    for f in range(fe + 1, F): q = kL.solve(q, kL.ARM, H.terms_frame(tgtL[f][0], tgtL[f][1], q)).q; QL[f] = q

# ---- RIGHT: the panel B pinch
MP = [PL.patch_T(plan["patch"][f]) for f in range(F)]; g = np.radians(a.gamma); fdir = np.array([np.sin(g), 0.0, -np.cos(g)]); openR = np.zeros(F)
for f in range(F):
    MP[f][:3, 3] += a.patch_near * MP[f][:3, 2]
    if f < 25: openR[f] = 1.0 - PL.minjerk((f - 5) / 20.0)
    if f >= f_rel:
        uo = PL.minjerk((f - f_rel + 1) / 20.0); ur = PL.minjerk((f - f_rel - 15) / 40.0); openR[f] = uo
        MP[f] = MP[f_rel - 1].copy(); MP[f][:3, 3] += 0.15 * uo * MP[f][:3, 2] - a.right_back * ur * fdir
goodR, solsR = H.key("R", MP[0], n_starts=40)
if not goodR: raise SystemExit("right: no arm pose")
q = max(goodR, key=lambda s: s.limit_margin).q.copy(); QR = np.zeros((F, kR.n_q))
for f in range(F):
    q[6:] = H.qR[6:] + openR[f] * (qRo[6:] - H.qR[6:]); q = H.track("R", MP[f], q, iters=30 if f == 0 else 1); QR[f] = q
joint_q = np.zeros((F, 56)); joint_q[:, :28] = QL; joint_q[:, 28:] = QR

# ---- forward kinematics and diagnostics
bw = H.bw; disc_cmd = np.zeros((F, 4, 4)); patch_T = np.zeros((F, 4, 4)); errL = np.zeros(F); table = np.zeros(F); gapLR = np.full(F, np.nan)
for f in range(F):
    fl, fr = kL.fk(QL[f]), kR.fk(QR[f]); Mw = K.T4(fl.R[bw], fl.p[bw]); disc_cmd[f] = Mw @ H.stud_in_wristL; patch_T[f] = H.held_pose("R", QR[f])
    Mt = Mw @ tgtL[f][0]; errL[f] = max(np.linalg.norm(Mt[:3, 3] - tgtL[f][1][:3, 3]), np.linalg.norm((Mt[:3, :3] - tgtL[f][1][:3, :3]) @ [5.0, 0, 0]))
    table[f] = min(H.pL.exact_table(fl), H.pR.exact_table(fr))
    if f % 5 == 0: gapLR[f] = exact_gap(H.pL, fl, H.pR, fr)
vel = np.abs(np.diff(joint_q, axis=0)) * fps; lo = np.concatenate([kL.lo, kR.lo]); hi = np.concatenate([kL.hi, kR.hi]); lim = np.minimum(joint_q - lo, hi - joint_q); rep = []
for p in phases:
    sl = slice(p["start"], p["end"] + 1); v = vel[max(p["start"] - 1, 0):p["end"]]
    r = dict(name=p["name"], start=p["start"], end=p["end"], ik_err_L_cm=float(errL[sl].max()), table_cm=float(table[sl].min()), hands_gap_cm=float(np.nanmin(gapLR[sl])) if np.isfinite(gapLR[sl]).any() else float("nan"),
             arm_rate_L=float(v[:, :6].max()), arm_rate_R=float(v[:, 28:34].max()), arm_margin_L_deg=float(np.degrees(lim[sl][:, :6].min())), arm_margin_R_deg=float(np.degrees(lim[sl][:, 28:34].min())))
    rep.append(r)
    print("%-8s %4d-%-4d ik L %.4f cm | table %5.1f cm | L-R gap %5.2f cm | arm rate L %.2f R %.2f rad/s | arm margin L %5.1f R %5.1f deg" % (r["name"], r["start"], r["end"], r["ik_err_L_cm"], r["table_cm"], r["hands_gap_cm"], r["arm_rate_L"], r["arm_rate_R"], r["arm_margin_L_deg"], r["arm_margin_R_deg"]))
body_q = np.zeros((F, bench.model.body_count, 7), dtype=np.float32)
for f in range(F): bench.joint_q[:] = joint_q[f]; body_q[f] = np.asarray(bench._fk())
names = ["left_" + n for n in kL.joint_names] + ["right_" + n for n in kR.joint_names]
scene = dict(units="cm", button=dict(plan=plan["params"], f_open=int(f_open), f_release=int(f_rel), calib=H.calib, thumb_press_cm=H.thumb_press, fps=fps), left_phases=phases, right_phases=phases, options=vars(a), report=rep)
nan7 = np.full((F, 7), np.nan)
np.savez_compressed(os.path.join(a.out, "motion.npz"), joint_q=joint_q, fps=float(fps), phase_names=np.array([p["name"] for p in phases]), phase_start=np.array([p["start"] for p in phases]),
                    phase_end=np.array([p["end"] for p in phases]), joint_names=np.array(names), body_q=body_q, body_names=np.array(bench.body_labels), target_left=nan7, target_right=nan7,
                    table_exact_cm=table, arm_gap_cm=gapLR, arm_gap_exact_cm=gapLR, thumb_finger_gap_cm=np.full(F, np.nan), scene=json.dumps(scene))
DC = disc_cmd.copy(); DC[:, :3, 3] *= 0.01; PT = patch_T.copy(); PT[:, :3, 3] *= 0.01
np.savez(os.path.join(a.out, "poses.npz"), stud_T=DC, patch_T=PT, f_release=int(f_rel), f_open=int(f_open))
json.dump(dict(phases=rep), open(os.path.join(a.out, "report.json"), "w"), indent=1)
print("wrote %s: %d frames = %.1f s" % (os.path.join(a.out, "motion.npz"), F, F / fps))
