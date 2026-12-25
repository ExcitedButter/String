"""Thread-a-needle: shared IK pieces (cm, rig frame). New research code outside the repository, on the repository's tool/ik/yam_kin.py.
The PINCH FRAME of a hand is its index middle phalanx (index_MP): local x toward the fingertip, +y out of the pad, z across the finger.
The pinch point is PP = (PX, top of the phalanx, 0) in that frame; the thumb's pad closes on it from +y."""
import sys, os, json, numpy as np
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[3]))
from String_World import paths as SP
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool")]
from robot_scene import YamSharpaBench
from yam_kin import ArmKin, Proxies, Point, Posture, Above, Axis
from hand_points import THUMB_GRIP, PAD_N, DIP_TIES
PX = 1.8
POSE_PTS = [(0, 0, 0), (6, 0, 0), (0, 6, 0), (0, 0, 6)]


class Hand:
    def __init__(self, bench, side):
        self.side = side; self.k = k = ArmKin(bench, side); self.px = Proxies(bench, k); self.MP = k.b("index_MP")
        self.names = {b: k.names[b].split("/")[-1] for b in self.px.verts}

    def base_q(self, curl=1.4, index_fe=0.66, index_aa=0.2, thumb=(108, 18, 8, 18, 2), mcp=1.5, index_pip=0.0):
        k = self.k; q = np.zeros(k.n_q); q[k.jidx["index_MCP_FE"]] = index_fe; q[k.jidx["index_MCP_AA"]] = index_aa; q[k.THUMB] = np.radians(thumb)
        for f in ("middle", "ring", "pinky"):
            q[k.jidx[f + "_MCP_FE"]] = mcp; q[k.jidx[f + "_PIP"]] = curl; q[k.jidx[f + "_DIP"]] = 0.6 * curl
        q[k.jidx["index_PIP"]] = index_pip; q[k.jidx["index_DIP"]] = 0.6 * index_pip
        return q

    def local_verts(self, q, pred):
        """mesh vertices of the links whose name satisfies pred, in the pinch (index_MP) frame"""
        fk = self.k.fk(q); R, p = fk.R[self.MP], fk.p[self.MP]
        return np.vstack([((v @ fk.R[b].T + fk.p[b]) - p) @ R for b, v in self.px.verts.items() if pred(self.names[b])])

    def mp_top(self, q, half=0.5):
        V = self.local_verts(q, lambda n: n == "index_MP"); s = (np.abs(V[:, 0] - PX) < half) & (np.abs(V[:, 2]) < 0.45)
        return V[s, 1].max()

    def thumb_low(self, q, half=0.5):
        V = self.local_verts(q, lambda n: n in ("thumb_DP", "thumb_elastomer")); s = (np.abs(V[:, 0] - PX) < half) & (np.abs(V[:, 2]) < 0.45)
        return V[s, 1].min() if s.any() else np.nan

    def thumb_pose(self, q, gap, lat=0.0, along=0.0, iters=12, w_axis=0.3, verbose=False):
        """thumb joints such that the lowest thumb surface over the pinch point is `gap` cm above the phalanx top (mesh-calibrated)"""
        k = self.k; q = q.copy(); top = self.mp_top(q); off = 0.0
        for it in range(iters):
            fk = k.fk(q); R, p = fk.R[self.MP], fk.p[self.MP]
            tgt = p + R @ np.array([PX + along, top + gap + off, lat])
            terms = [Point("thumb_DP", THUMB_GRIP, tuple(tgt), w=1.0), Axis("thumb_DP", PAD_N, tuple(-R[:, 1]), w=w_axis), Posture(q, 0.01)]
            s = k.solve(q, k.THUMB, terms); q = s.q
            g = self.thumb_low(q) - top
            if verbose: print("   it %d pos %.3f axis %.1f deg, measured gap %.3f" % (it, s.pos_err, s.axis_err, g))
            if not np.isfinite(g): off -= 0.2; continue
            if abs(g - gap) < 0.002: break
            off += gap - g
        return q, s, g

    def pose_terms(self, P, R, w=3.0):
        """index_MP frame: pinch point (PX, top, 0) at world P (cm), axes = columns of R"""
        o = np.array([PX, self.top, 0.0])
        return [Point("index_MP", tuple(o + np.array(c, float)), tuple(np.asarray(P) + R @ np.array(c, float)), w=w) for c in POSE_PTS]

    def pinch_frame(self, q):
        fk = self.k.fk(q); R = fk.R[self.MP]; return fk.p[self.MP] + R @ np.array([PX, self.top, 0.0]), R

    def arm_key(self, qh, P, R, n_starts=40, seed=1):
        k = self.k; q0 = qh.copy()
        sols = k.solve_multi(q0, k.ARM, self.pose_terms(P, R) + [Posture(q0, 0.002)], n_starts=n_starts, seed=seed)
        return [s for s in sols if s.pos_err < 0.05]

    def arm_track(self, q_prev, qh, P, R, w=0.05):
        q0 = q_prev.copy(); q0[6:] = qh[6:]
        return self.k.solve(q0, self.k.ARM, self.pose_terms(P, R) + [Posture(q_prev, w)])
