"""Version 3 kinematics: the LEFT hand holds the one-piece button by a real two-finger pinch on its TRAILING part (cm).

  thumb pad on the disc's FAR face, 13 mm from the centre toward the trailing rim (a force-controlled link in the simulation,
  commanded PRESS cm into the face);
  index finger on the NEAR side, pointing toward the leading side: its radial side rests on the trailing rim's near edge (directly)
  and on the thread pillar's bottom (through panel A's strip of cloth), i.e. it is tilted about 11 deg to the disc, and its distal
  phalanx runs on behind the pillar, away from the disc, where it does not block the slit's lip.
Three contact regions: rim edge, pillar, thumb between them. The disc frame (plan3: columns W = leading direction, A = axis toward the
far side, T = up; origin = disc centre) is rigid in the hand_wrist link; calibrated on the link meshes."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [HERE, os.path.dirname(HERE)]
import btn_kin as K1
import grasp
import plan3 as PL
from btn_kin import T4, Rz, rot_axis, LOC, patch_pose

PINCH_X = float(os.environ.get('BTN_PINCH_X', -1.3))            # the thumb pad's centre on the disc, along W (cm)
RIM_CLEAR, PILLAR_CLEAR, PRESS = 0.05, 0.10, 0.25


class Hands3(K1.Hands):
    def __init__(self, bench, pinch_z=0.0, verbose=False, **kw):
        super().__init__(bench, **kw)
        k = self.kL; bw = self.bw
        q, Tg, self.infoL = grasp.solve_grasp(k, self.pL, float(os.environ.get('BTN_THICK', 0.39)), gap=0.0, verbose=False); self.qL = q
        fk = k.fk(q); G = T4(fk.R[bw], fk.p[bw]) @ Tg                                    # grasp frame in the world (arm at zero)
        H = {k.names[b]: (v @ fk.R[b].T + fk.p[b] - G[:3, 3]) @ G[:3, :3] for b, v in self.pL.verts.items() if b >= bw}
        idx = np.vstack([H[n] for n in ("index_PP", "index_MP", "index_DP", "index_elastomer")]); thb = np.vstack([H[n] for n in ("thumb_DP", "thumb_elastomer")])
        f = self.f_left; lat = np.cross([0, 0, 1.0], f)
        a_face = -PL.DISC_T / 2; a_pil = a_face - PL.SHANK_L

        def disc_in_grasp(ta, beta):
            # disc axes in grasp coordinates before the tilt: W = f, A = Z, T = W x A ... (W, A, T) right-handed: T = W x A
            W0 = f; A0 = np.array([0, 0, 1.0]); T0 = np.cross(W0, A0); Rb = rot_axis(T0, beta)
            R = Rb @ np.c_[W0, A0, T0]; o = -R @ np.array([PINCH_X, ta, pinch_z])          # the grasp origin is the disc point (PINCH_X, ta, pinch_z)
            return T4(R, o)

        def errs(ta, beta):
            D = disc_in_grasp(ta, beta); P = (idx - D[:3, 3]) @ D[:3, :3]
            rim = (np.abs(P[:, 2]) < 0.6) & (P[:, 0] > -PL.DISC_R - 0.1) & (P[:, 0] < -PL.DISC_R + 0.4); pil = (np.abs(P[:, 0]) < 0.25) & (np.abs(P[:, 2]) < 0.25)
            return (a_face - RIM_CLEAR) - P[rim, 1].max(), (a_pil - PILLAR_CLEAR) - P[pil, 1].max()
        ta, beta = 0.0, np.radians(11.0)
        for it in range(30):                                   # 2 x 2 Newton with finite differences
            e = np.array(errs(ta, beta))
            if np.abs(e).max() < 2e-4: break
            J = np.c_[(np.array(errs(ta + 1e-3, beta)) - e) / 1e-3, (np.array(errs(ta, beta + 1e-3)) - e) / 1e-3]
            dx = np.linalg.solve(J, -e); ta += float(np.clip(dx[0], -0.3, 0.3)); beta += float(np.clip(dx[1], -0.1, 0.1))
        e1, e2 = errs(ta, beta)
        self.calib = dict(ta=float(ta), beta_deg=float(np.degrees(beta)), rim_err=float(e1), pillar_err=float(e2), iters=it)
        D = disc_in_grasp(ta, beta); self.stud_in_wristL = Tg @ D
        # report: the thumb pad against the far face, and what else of the hand is near the disc
        Pt = (thb - D[:3, 3]) @ D[:3, :3]; on = (np.hypot(Pt[:, 0], Pt[:, 2]) < PL.DISC_R)
        Pi_ = (idx - D[:3, 3]) @ D[:3, :3]
        if verbose: print('calib', self.calib, '| thumb W %.2f..%.2f a %.2f..%.2f T %.2f..%.2f | index W %.2f..%.2f a %.2f..%.2f T %.2f..%.2f' % (*[v for c in (0, 1, 2) for v in (Pt[:, c].min(), Pt[:, c].max())], *[v for c in (0, 1, 2) for v in (Pi_[:, c].min(), Pi_[:, c].max())]))
        self.thumb_press = float(PL.DISC_T / 2 - Pt[on, 1].min()); self.thumb_reach_w = float(Pt[on & (Pt[:, 1] < PL.DISC_T / 2 + 0.3), 0].max()) if (on & (Pt[:, 1] < PL.DISC_T / 2 + 0.3)).any() else float('nan')
        Pi = (idx - D[:3, 3]) @ D[:3, :3]; self.index_tip_w = float(Pi[:, 0].max()); self.index_tip_a = float(Pi[np.argmax(Pi[:, 0]), 1])
        rest = np.vstack([v for n, v in H.items() if not n.startswith(("index_", "thumb_DP", "thumb_el"))]); Pr = (rest - D[:3, 3]) @ D[:3, :3]
        r = np.hypot(Pr[:, 0], Pr[:, 2]) - PL.DISC_R; a = np.abs(Pr[:, 1]) - PL.DISC_T / 2
        self.rest_clear = float(np.where((r < 0) & (a < 0), np.maximum(r, a), np.hypot(np.maximum(r, 0), np.maximum(a, 0))).min())
        self.rest_max_w = float(Pr[:, 0].max())
        # the thumb's commanded press is set by the grasp opening; shift the thumb target by re-solving is not needed: PRESS is reported
        # pusher: the index fingertip's apex and direction in the wrist frame (the pinch shape with the thumb open)
        bd = k.b("index_DP"); d = fk.R[bd][:, 0]; Pd = np.vstack([v @ fk.R[b].T + fk.p[b] for b, v in self.pL.verts.items() if k.names[b] in ("index_DP", "index_elastomer")])
        apex = Pd[int(np.argmax(Pd @ d))]; Mw = T4(fk.R[bw], fk.p[bw]); Dw = Mw @ self.stud_in_wristL
        Tax = Dw[:3, 2] - d * (Dw[:3, 2] @ d); Tax /= np.linalg.norm(Tax); Aax = np.cross(Tax, d)        # frame with W = d (the fingertip direction), T as in the pinch
        self.push_in_wrist = np.linalg.inv(Mw) @ T4(np.c_[d, Aax, Tax], apex)                              # a frame at the apex: columns W, A, T

    def terms_frame(self, X_in_wrist, M_obj, q_prev, w=0.03):
        k = self.kL; Mw = M_obj @ np.linalg.inv(X_in_wrist)
        t = [K1.Point("hand_wrist", tuple(l), tuple(Mw[:3, 3] + Mw[:3, :3] @ l), w=1.0) for l in LOC]
        t.append(K1.Posture(q_prev, np.r_[np.full(6, w), np.zeros(k.n_q - 6)])); return t
