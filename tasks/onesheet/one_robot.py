"""One-sheet task: the two YAM arms + Sharpa hands as a command interface for the closed loop (IK + FK + collider keyframes, CPU).

Commands (cm, world): LEFT hand, palm up: Pl = the pinch point on the index middle phalanx's top surface (phalanx along +x), `gap` =
thumb surface above the phalanx top, `lat` = the thumb's offset across the phalanx toward the robot (-y).
RIGHT hand, palm down: Pr = lowest point of the index fingertip (finger pointing +y, pitched down).
`move(n, ...)` interpolates the commands over n frames (50 fps), solves the arms by IK frame by frame and returns the hand collider
vertices per frame ({side: [n, nv, 3] m}) for String_World.harness.fem.segments.SegmentRunner.append. The joint trajectory is kept for the renderer."""
import json, os, sys
import numpy as np
from one_ik import *                                   # noqa: F401,F403
from hand_points import minjerk, cruise
sys.path.insert(0, os.path.join(FEM, "tool"))
from bake_hand_motion import cluster, quat_R

RL = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float).T          # left index_MP frame: x -> +x, pad normal -> +z, z -> -y
GAPS = [-0.25, -0.15, -0.05, 0.05, 0.15, 0.3, 0.6, 1.0, 1.4]
LATS = [-0.2, 0.0, 0.2, 0.4, 0.6, 0.8, 1.0, 1.2, 1.4, 1.6]


def hand_meshes(bench, cell_tip=0.22, cell_palm=0.55, cell=0.36):
    """The bake's hand collider meshes (tool/bake_hand_motion.py): per side V (cm, link frames), F, owner body, link ranges."""
    m = bench.model; names = [str(n) for n in bench.body_labels]
    sb = m.shape_body.numpy(); ss = m.shape_scale.numpy(); sx = m.shape_transform.numpy(); out = {}
    for side in ("left", "right"):
        Vs, Fs, owner, off, ranges = [], [], [], 0, {}
        for i in range(m.shape_count):
            link = names[sb[i]].split("/")[-1]
            if not link.startswith(side + "_") or not any(t in link for t in ("hand_C_MC", "thumb_", "index_", "middle_", "ring_", "pinky_")): continue
            src = m.shape_source[i]
            V = np.asarray(src.vertices, dtype=np.float64) * ss[i]; F = np.asarray(src.indices, dtype=np.int64).reshape(-1, 3)
            V = V @ quat_R(sx[i][3:7]).T + sx[i][:3]
            c = cell_tip if ("elastomer" in link or link.endswith("_DP")) else (cell_palm if "C_MC" in link else cell)
            Vd, Fd = cluster(V, F, c); ranges[link] = [off, off + len(Vd)]; Vs.append(Vd); Fs.append(Fd + off); owner += [int(sb[i])] * len(Vd); off += len(Vd)
        out[side] = dict(V=np.vstack(Vs), F=np.vstack(Fs), owner=np.array(owner), links=ranges)
    return out


class Robot:
    def __init__(self, fps=50.0, pitch_r=50.0, verbose=True):
        self.fps = fps; self.bench = bench = YamSharpaBench(device="cpu", with_table=False)
        self.HL, self.HR = Hand(bench, "left"), Hand(bench, "right"); self.mesh = hand_meshes(bench)
        HL, HR = self.HL, self.HR
        self.qbL = HL.base_q(); HL.top = HL.mp_top(self.qbL)
        # the baked (clustered) phalanx collider is what the sheets touch: its top over the pinch point
        m = self.mesh["left"]; lo, hi = m["links"]["left_index_MP"]; V = m["V"][lo:hi]; s = (V[:, 0] > 0.4) & (V[:, 0] < 2.8) & (np.abs(V[:, 2]) < 0.6)
        self.top_baked = float(V[s, 1].max()); self.mp_halfwidth = float(np.abs(V[np.abs(V[:, 0] - PX) < 0.5, 2]).max())
        # thumb table: joints over (gap, lat), mesh-calibrated
        from scipy.interpolate import RegularGridInterpolator
        TB = np.zeros((len(GAPS), len(LATS), 5)); err = 0.0; q = self.qbL
        for i in range(len(GAPS) - 1, -1, -1):
            q, _, _ = HL.thumb_pose(q, GAPS[i], lat=LATS[1]); qq = q
            for j in list(range(1, len(LATS))) + [0]:
                qq, s_, gm = HL.thumb_pose(q if j == 0 else qq, GAPS[i], lat=LATS[j]); TB[i, j] = qq[HL.k.THUMB]; err = max(err, abs(gm - GAPS[i]))
        self.thumb_tab = RegularGridInterpolator((np.array(GAPS), np.array(LATS)), TB, bounds_error=False, fill_value=None); self.thumb_tab_err = err
        # right hand: palm down, index pointing +y, pitched down
        p = np.radians(pitch_r); xl = np.array([0, np.cos(p), -np.sin(p)]); yl = np.array([0, -np.sin(p), -np.cos(p)]); self.RR = np.c_[xl, yl, np.cross(xl, yl)]
        self.qbR = HR.base_q(index_fe=0.3, thumb=(108, 18, 60, 0, 80)); HR.top = 0.0
        self.Q = []; self.cmd = None; self.qL = self.qR = None; self.cmd_log = []
        if verbose: print("robot: index phalanx top %.3f cm (full mesh), %.3f (baked collider), half width %.2f; thumb table gap error %.4f cm" % (HL.top, self.top_baked, self.mp_halfwidth, err), flush=True)

    # ---- hand shapes and arm IK
    def left_hand(self, gap, lat):
        q = self.qbL.copy(); q[self.HL.k.THUMB] = self.thumb_tab([[np.clip(gap, GAPS[0], GAPS[-1]), np.clip(lat, LATS[0], LATS[-1])]])[0]; return q

    def _right_target(self, Pr): return np.asarray(Pr, float) + self.r_off

    def start(self, Pl, gap, lat, Pr):
        """Key poses (multi-start) at the first command; returns the initial frame's keyframes."""
        HL, HR = self.HL, self.HR
        good = HL.arm_key(self.left_hand(gap, lat), np.asarray(Pl, float), RL, n_starts=24)
        if not good: raise SystemExit("left hand: no key pose at %s" % (Pl,))
        self.qL = max(good, key=lambda s: s.limit_margin).q
        self.r_off = np.zeros(3)
        for it in range(4):                          # calibrate: the fingertip's lowest mesh point (baked collider) at Pr
            good = HR.arm_key(self.qbR, self._right_target(Pr), self.RR, n_starts=24, link="index_DP", o=FINGER_TIP)
            if not good: raise SystemExit("right hand: no key pose at %s" % (Pr,))
            qR = max(good, key=lambda s: s.limit_margin).q; low = self.right_tip_low(qR); self.r_off += np.asarray(Pr, float) - low
            if np.abs(np.asarray(Pr, float) - low).max() < 0.003: break
        self.qR = qR; self.cmd = dict(Pl=np.asarray(Pl, float), gap=float(gap), lat=float(lat), Pr=np.asarray(Pr, float))
        mg = lambda k, q: np.degrees(np.minimum(q[:6] - k.lo[:6], k.hi[:6] - q[:6]).min())
        print("key poses: left arm deg %s margin %.0f deg; right arm deg %s margin %.0f deg; right tip offset %s cm" % (np.round(np.degrees(self.qL[:6])), mg(HL.k, self.qL), np.round(np.degrees(self.qR[:6])), mg(HR.k, self.qR), np.round(self.r_off, 2)), flush=True)
        self.Q.append(np.r_[self.qL, self.qR]); self.cmd_log.append(dict(self.cmd))
        return self.bake([self.Q[-1]])

    def right_tip_low(self, q):
        m = self.mesh["right"]; fk = self.HR.k.fk(q); P = []
        for ln in ("right_index_DP", "right_index_elastomer"):
            if ln not in m["links"]: continue
            lo, hi = m["links"][ln]; b = self.HR.k.b(ln[6:]); P.append(m["V"][lo:hi] @ fk.R[b].T + fk.p[b])
        P = np.vstack(P); zm = P[:, 2].min(); c = P[P[:, 2] < zm + 0.05].mean(0); return np.array([c[0], c[1], zm])     # centre of the lowest 0.5 mm band, at the lowest height

    def move(self, n, Pl=None, gap=None, lat=None, Pr=None, prof=cruise):
        """n frames from the current command to the given one (None = unchanged). Returns keyframes {side: [n, nv, 3] m}."""
        c0 = self.cmd; c1 = dict(Pl=c0["Pl"] if Pl is None else np.asarray(Pl, float), gap=c0["gap"] if gap is None else float(gap), lat=c0["lat"] if lat is None else float(lat),
                                 Pr=c0["Pr"] if Pr is None else np.asarray(Pr, float))
        new = []
        for i in range(1, n + 1):
            u = float(prof(i / n)); c = {k: c0[k] + u * (c1[k] - c0[k]) for k in c0}
            qh = self.left_hand(c["gap"], c["lat"]); sL = self.HL.arm_track(self.qL, qh, c["Pl"], RL); self.qL = sL.q
            if Pr is not None:
                sR = self.HR.arm_track(self.qR, self.qbR, self._right_target(c["Pr"]), self.RR, link="index_DP", o=FINGER_TIP); self.qR = sR.q
            new.append(np.r_[self.qL, self.qR]); self.cmd_log.append(c)
        self.cmd = c1; self.Q += new
        return self.bake(new)

    # ---- FK -> collider vertices
    def bake(self, Qs):
        out = {s: np.empty((len(Qs), len(self.mesh[s]["V"]), 3), np.float32) for s in self.mesh}
        for f, q in enumerate(Qs):
            self.bench.joint_q[:] = q; bq = np.asarray(self.bench._fk()).astype(np.float64)
            for s, m in self.mesh.items():
                X = np.empty_like(m["V"])
                for b in np.unique(m["owner"]):
                    k = m["owner"] == b; X[k] = m["V"][k] @ quat_R(bq[b, 3:7]).T + bq[b, :3]
                out[s][f] = (X * 0.01).astype(np.float32)
        return out

    def hand_mesh(self): return {s: dict(F=m["F"], links=m["links"]) for s, m in self.mesh.items()}

    def save_motion(self, path, extra=None):
        Q = np.array(self.Q); body_q = np.zeros((len(Q), self.bench.model.body_count, 7), np.float32)
        for f in range(len(Q)):
            self.bench.joint_q[:] = Q[f]; body_q[f] = np.asarray(self.bench._fk())
        names = ["left_" + n for n in self.HL.k.joint_names] + ["right_" + n for n in self.HR.k.joint_names]
        cl = self.cmd_log
        np.savez_compressed(path, joint_q=Q, fps=float(self.fps), body_q=body_q, body_names=np.array(self.bench.body_labels), joint_names=np.array(names),
                            cmd_Pl=np.array([c["Pl"] for c in cl]), cmd_gap=np.array([c["gap"] for c in cl]), cmd_lat=np.array([c["lat"] for c in cl]), cmd_Pr=np.array([c["Pr"] for c in cl]),
                            scene=json.dumps(extra or {}))

    def checks(self, q56=None):
        """Clearances of a pose by the baked hand meshes (cm): lowest hand point, left-right gap."""
        from scipy.spatial import cKDTree
        K = self.bake([self.Q[-1] if q56 is None else q56]); L, R_ = K["left"][0] * 100, K["right"][0] * 100
        return dict(left_low=float(L[:, 2].min()), right_low=float(R_[:, 2].min()), gap=float(cKDTree(L).query(R_)[0].min()))
