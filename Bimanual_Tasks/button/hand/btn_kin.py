"""Shared kinematics of the button task (cm, rig frame): the stud's and the cloth patch's frames, the two scripted grasps, pose -> arm IK.

Scene frame: the slit's centre C on panel B, the panels' normal N = Rz(psi) y ("far": away from the robot), right = Rz(psi) x, up = z.
Stud frame: origin = the disc's centre, A = its axis (from the handle to the disc), T = the handle's thickness direction (pinch normal,
from the index's side toward the thumb), W = A x T."""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import grasp
from yam_kin import ArmKin, Proxies, Point, Posture, hand_mirror_signs

# the stud along its axis, behind the disc's centre plane (cm)
DISC_R, DISC_T = 2.0, 0.6
SHANK, COLLAR, GAPA, HANDLE = 0.8, 0.3, 0.25, 3.0
A_PANEL = DISC_T / 2 + SHANK + COLLAR + GAPA / 2                 # panel A's plane behind the disc centre
A_HANDLE0 = DISC_T / 2 + SHANK + 2 * COLLAR + GAPA              # where the handle starts
GRIP_BACK = 2.0                                                  # the grasp centre is this far behind the handle's start
L_GRASP = A_HANDLE0 + GRIP_BACK
BETA = np.radians(-10.0)                                         # the handle's direction in the grasp plane (explore2.py: the hand protrudes least, 1.42 cm)
LOC = [np.array(v, float) for v in ((0, 0, 0), (8, 0, 0), (0, 8, 0), (0, 0, 8))]


def Rz(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg)); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_axis(axis, ang):
    a = np.asarray(axis, float); a = a / np.linalg.norm(a); K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


def T4(R, p):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = p; return M


def stud_pose(center, alpha_deg, roll_deg):
    """World pose of the stud frame (columns W, A, T). alpha: yaw of the axis from +y toward -x (deg); roll about the axis: T from +z."""
    A = Rz(alpha_deg) @ np.array([0, 1.0, 0]); T = rot_axis(A, np.radians(roll_deg)) @ np.array([0, 0, 1.0]); W = np.cross(A, T)
    return T4(np.c_[W, A, T], np.asarray(center, float))


class Hands:
    def __init__(self, bench, gap_stud=0.05, gap_cloth=0.05, cloth_thick=0.1, curl=1.35, gamma=255.0, side=-1.0, verbose=False):
        self.bench = bench; self.kL, self.kR = ArmKin(bench, "left"), ArmKin(bench, "right"); self.pL, self.pR = Proxies(bench, self.kL), Proxies(bench, self.kR)
        kL, kR = self.kL, self.kR; self.signs = hand_mirror_signs(kL, kR); bw = kL.b("hand_wrist"); self.bw = bw
        # left hand: the stud's handle
        self.qL, TgL, self.infoL = grasp.solve_grasp(kL, self.pL, 0.8, gap=gap_stud, curl=curl, verbose=verbose)
        cb, sb = np.cos(BETA), np.sin(BETA)
        G_S = T4(np.array([[cb, sb, 0], [-sb, cb, 0], [0, 0, 1.0]]), [0, 0, 0]) @ T4(np.eye(3), [0, L_GRASP, 0])
        # grasp frame <- stud frame: stud W = (cb, -sb, 0), A = (sb, cb, 0) in grasp coordinates; the stud origin is L_GRASP ahead along A
        G_S = np.eye(4); G_S[:3, :3] = np.c_[[cb, -sb, 0], [sb, cb, 0], [0, 0, 1.0]]; G_S[:3, 3] = L_GRASP * np.array([sb, cb, 0])
        self.stud_in_wristL = TgL @ G_S
        # right hand: the mirror image of the left hand's thin pinch; its grasp frame = the mirrored one with X negated (proper frame)
        qc, TgC, self.infoR = grasp.solve_grasp(kL, self.pL, cloth_thick, gap=gap_cloth, curl=curl, verbose=verbose)
        self.qR = np.zeros(kR.n_q); self.qR[6:] = self.signs * qc[6:]; self.qc_left = qc
        fl, fr = kL.fk(qc), kR.fk(self.qR); Mx = np.diag([-1.0, 1, 1])
        Gl = T4(fl.R[bw], fl.p[bw]) @ TgC                                   # left grasp frame in the world (arm at zero)
        c_r = Mx @ (Gl[:3, 3] - fl.p[bw]) + fr.p[kR.b("hand_wrist")]
        Rr = np.c_[-(Mx @ Gl[:3, 0]), Mx @ Gl[:3, 1], Mx @ Gl[:3, 2]]
        bwr = kR.b("hand_wrist"); self.bwr = bwr
        self.grasp_in_wristR = T4(fr.R[bwr].T @ Rr, fr.R[bwr].T @ (c_r - fr.p[bwr]))
        # the index finger's direction in the right grasp frame (the left one's with X negated)
        P = np.vstack([(v @ fl.R[b].T + fl.p[b] - Gl[:3, 3]) @ Gl[:3, :3] for b, v in self.pL.verts.items() if kL.names[b] in ("index_MP", "index_DP")])
        _, _, vt = np.linalg.svd(P[:, :2] - P[:, :2].mean(0)); f = vt[0]; f = f if f[1] > 0 else -f
        self.f_right = np.array([-f[0], f[1], 0.0]); self.f_left = np.array([f[0], f[1], 0.0])
        # the patch frame P on panel B (origin = the pinch centre on the cloth, columns: right, up, toward the robot) and the right grasp
        # frame in it: the index finger points along gamma (deg from 'down' toward 'right'), the thumb is toward the robot (side +1) or
        # on the far side (side -1). explore4.py: only side -1 with gamma 240..270 (index pointing left, thumb behind the panel) is reachable.
        g = np.radians(gamma); fdir = np.array([np.sin(g), -np.cos(g), 0.0]); zg = np.array([0, 0, 1.0]) * side; lat = np.cross(zg, fdir)
        fr3 = self.f_right; lat_g = np.cross([0, 0, 1.0], fr3)
        Rg = np.c_[fdir, lat, zg] @ np.c_[fr3, lat_g, [0, 0, 1.0]].T          # grasp axes in patch coordinates
        self.patch_in_graspR = T4(Rg.T, [0, 0, 0])
        self.patch_in_wristR = self.grasp_in_wristR @ self.patch_in_graspR

    # ---- world pose of a held frame -> the wrist's four tracking points
    def terms(self, side, M_obj, q_prev, w=0.03):
        k = self.kL if side == "L" else self.kR; X = self.stud_in_wristL if side == "L" else self.patch_in_wristR
        Mw = M_obj @ np.linalg.inv(X)
        t = [Point("hand_wrist", tuple(l), tuple(Mw[:3, 3] + Mw[:3, :3] @ l), w=1.0) for l in LOC]
        wv = np.r_[np.full(6, w), np.zeros(k.n_q - 6)]; t.append(Posture(q_prev, wv)); return t

    def q0(self, side):
        return (self.qL if side == "L" else self.qR).copy()

    def key(self, side, M_obj, n_starts=40, seed=0, tol=0.05):
        k = self.kL if side == "L" else self.kR
        sols = k.solve_multi(self.q0(side), k.ARM, self.terms(side, M_obj, self.q0(side), 0.01), n_starts=n_starts, seed=seed)
        good = [s for s in sols if s.pos_err < tol]
        return good, sols

    def track(self, side, M_obj, q, iters=1):
        k = self.kL if side == "L" else self.kR
        for _ in range(iters): q = k.solve(q, k.ARM, self.terms(side, M_obj, q)).q
        return q

    def held_pose(self, side, q):
        """World pose (cm) of the held frame by forward kinematics."""
        k = self.kL if side == "L" else self.kR; fk = k.fk(q); b = k.b("hand_wrist")
        return T4(fk.R[b], fk.p[b]) @ (self.stud_in_wristL if side == "L" else self.patch_in_wristR)


def patch_pose(center, psi_deg):
    """World pose of the patch frame: columns right, up, toward the robot."""
    R = Rz(psi_deg); return T4(np.c_[R @ [1.0, 0, 0], [0, 0, 1.0], -(R @ [0, 1.0, 0])], np.asarray(center, float))
