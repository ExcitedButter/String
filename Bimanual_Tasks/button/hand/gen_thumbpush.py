#!/usr/bin/env python
"""THUMB-PUSH finish (as people do it): pg1's motion through frame 175 (two-finger pinch pass, 55 % of the rim through). Then, with the
LEFT hand only (the right hand keeps its force-controlled pinch on panel B until frame 336):
  176-190  the left thumb opens (the button springs back a little and stays caught in the slit, lying on the left index)
  191-215  the hand moves back along the button's plane and turns onto it: it now holds the pose "pinch, but --shift cm behind", taken
           from the button pose MEASURED after a thumb release (--meas npz R, t in cm); the index stays under the button's near face as a rail
  216-230  the thumb closes again, now BEHIND the trailing rim (its tip --tipgap cm short of the rim), a little deeper than the pinch
  231-335  the hand advances along the button's plane by shift + --push cm: the thumb TIP pushes the trailing rim through the slit
  336-375  the thumb opens and the hand backs out (the right hand lets go of panel B); then the pull tests
  python gen_thumbpush.py --out <dir> --meas hand/meas_pg1_2000.npz"""
import argparse, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [HERE, os.path.dirname(HERE)]
os.environ.setdefault("BTN_PINCH_X", "-1.7"); os.environ.setdefault("BTN_THICK", "0.25")
import btn_kin as K1, btn_kin3 as K3, grasp, plan3 as PL
from robot_scene import YamSharpaBench
from yam_kin import exact_gap
ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True); ap.add_argument("--base", default=os.path.join(HERE, "ik_p7")); ap.add_argument("--meas", required=True)
ap.add_argument("--tipgap", type=float, default=0.3); ap.add_argument("--push", type=float, default=2.4, help="cm the rim is pushed beyond where it was measured")
ap.add_argument("--deeper", type=float, default=6.0, help="deg more thumb flexion than in the pinch while pushing"); ap.add_argument("--thumb-open", type=float, default=25.0)
ap.add_argument("--rail", type=float, default=0.0, help="cm the hand is moved toward the far side for the push (index rail pressed on)"); ap.add_argument("--back", type=float, default=5.0)
a = ap.parse_args(); os.makedirs(a.out, exist_ok=True); fps = PL.FPS
base = np.load(os.path.join(a.base, "motion.npz"), allow_pickle=True); Q0 = base["joint_q"].copy(); F = len(Q0)
bench = YamSharpaBench(device="cpu", with_table=False); H = K3.Hands3(bench, gap_cloth=-0.125, cloth_thick=0.05); kL, kR = H.kL, H.kR; bw = H.bw
mj = PL.minjerk; u = lambda f, f0, f1: float(mj((f - f0 + 1) / (f1 - f0 + 1)))
QL = Q0[:, :28].copy(); QR = Q0[:, 28:].copy(); J = kL.jidx
qc = H.qL.copy(); qo = grasp.open_thumb(kL, H.qL, a.thumb_open); qp = H.qL.copy(); qp[J["thumb_CMC_FE"]] = min(qp[J["thumb_CMC_FE"]] + np.radians(a.deeper), kL.hi[J["thumb_CMC_FE"]] - 0.03)
zm = np.load(a.meas); Rm, tm = zm["R"], zm["t"]
# the thumb's tip along W in the disc frame the hand carries (pinch pose): the farthest thumb point toward +W near the far face
fk = kL.fk(H.qL); Mw = K1.T4(fk.R[bw], fk.p[bw]); D = Mw @ H.stud_in_wristL
Pt = np.vstack([(v @ fk.R[b].T + fk.p[b] - D[:3, 3]) @ D[:3, :3] for b, v in H.pL.verts.items() if kL.names[b] in ("thumb_DP", "thumb_elastomer")]); tipW = float(Pt[:, 0].max())
shift = tipW + PL.DISC_R + a.tipgap; print("thumb tip at W = %.1f mm in the carried disc frame -> the hand goes %.1f mm back along the measured button plane" % (tipW * 10, shift * 10))
def target(s, rail=0.0):
    M = K1.T4(Rm, tm - s * Rm[:, 0] + rail * Rm[:, 1]); return M
q = QL[175].copy(); f_cmd = kL.fk(q); Mc = K1.T4(f_cmd.R[bw], f_cmd.p[bw]) @ H.stud_in_wristL        # the pose the pinch carried at the end of the pass
def blend(Ma, Mb, w):
    # translation linear; rotation about the axis between the two frames
    Rr = Ma[:3, :3].T @ Mb[:3, :3]; ang = np.arccos(np.clip((np.trace(Rr) - 1) / 2, -1, 1)); M = np.eye(4)
    if ang < 1e-9: M[:3, :3] = Ma[:3, :3]
    else:
        ax = np.array([Rr[2, 1] - Rr[1, 2], Rr[0, 2] - Rr[2, 0], Rr[1, 0] - Rr[0, 1]]) / (2 * np.sin(ang)); M[:3, :3] = Ma[:3, :3] @ K1.rot_axis(ax, w * ang)
    M[:3, 3] = Ma[:3, 3] + w * (Mb[:3, 3] - Ma[:3, 3]); return M
for f in range(176, F):
    if f <= 190: M = Mc; hs = qc + u(f, 176, 190) * (qo - qc)
    elif f <= 215: M = blend(Mc, target(shift), u(f, 191, 215)); hs = qo
    elif f <= 230: M = target(shift, a.rail * u(f, 216, 230)); hs = qo + u(f, 216, 230) * (qp - qo)
    elif f <= 335: M = target(shift - (shift + a.push) * PL.cruise((f - 230) / 105.0), a.rail); hs = qp
    else: w = u(f, 336, 350); hs = qp + w * (qo - qp); M = target(-a.push + a.back * u(f, 345, 375), a.rail); M[:3, 3] -= 0.6 * u(f, 345, 375) * Rm[:, 1]
    q[6:] = hs[6:]; q = kL.solve(q, kL.ARM, H.terms_frame(H.stud_in_wristL, M, q)).q; QL[f] = q
joint_q = np.c_[QL, QR]
disc_cmd = np.zeros((F, 4, 4)); patch_T = np.zeros((F, 4, 4)); gap = np.full(F, np.nan); err = np.zeros(F)
for f in range(F):
    fl, fr = kL.fk(QL[f]), kR.fk(QR[f]); disc_cmd[f] = K1.T4(fl.R[bw], fl.p[bw]) @ H.stud_in_wristL; patch_T[f] = H.held_pose("R", QR[f])
    if f % 5 == 0 and f >= 170: gap[f] = exact_gap(H.pL, fl, H.pR, fr)
vel = np.abs(np.diff(joint_q, axis=0)) * fps; lo = np.concatenate([kL.lo, kR.lo]); hi = np.concatenate([kL.hi, kR.hi]); lim = np.minimum(joint_q - lo, hi - joint_q)
for f0, f1, nm in ((176, 190, "thumb opens"), (191, 215, "hand back + onto the plane"), (216, 230, "thumb closes behind the rim"), (231, 335, "thumb tip pushes"), (336, 375, "release, back out")):
    print("%-28s %3d-%3d | L-R gap %5.2f cm | arm rate L %.2f rad/s | arm margin L %5.1f deg" % (nm, f0, f1, np.nanmin(gap[f0:f1 + 1]), vel[f0 - 1:f1, :6].max(), np.degrees(lim[f0:f1 + 1, :6].min())))
body_q = np.zeros((F, bench.model.body_count, 7), dtype=np.float32)
for f in range(F): bench.joint_q[:] = joint_q[f]; body_q[f] = np.asarray(bench._fk())
sc = json.loads(str(base["scene"])); sc["thumbpush"] = dict(options=vars(a), shift_cm=shift)
np.savez_compressed(os.path.join(a.out, "motion.npz"), **{k: base[k] for k in base.files if k not in ("joint_q", "body_q", "scene")}, joint_q=joint_q, body_q=body_q, scene=json.dumps(sc))
DC = disc_cmd.copy(); DC[:, :3, 3] *= 0.01; PT = patch_T.copy(); PT[:, :3, 3] *= 0.01
np.savez(os.path.join(a.out, "poses.npz"), stud_T=DC, patch_T=PT, f_release=336, f_open=176)
print("first differing frame from the base:", int(np.argmax(np.abs(joint_q - Q0).max(1) > 1e-9)), "| wrote", a.out)
