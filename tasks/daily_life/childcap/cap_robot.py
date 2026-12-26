"""Child-proof cap task: the two YAM arms + Sharpa hands as a command interface for the closed loop (IK + FK + collider keyframes, CPU).

RIGHT hand (cap hand), from above: thumb at 270 deg (robot side), index and middle at 270 +- 160 deg on the outer cap's skirt.
  command: P (cm) = point of the grasp axis at the height of the fingertip band, phi (deg) = rotation of the whole hand about the
  vertical axis through P (counter-clockwise from above = unscrewing), rd = {thumb, index, middle}: gap (cm) between the fingertip's
  surface and a cylinder of the cap's radius around that axis (negative = commanded into the cap; the force-controlled link stops).
LEFT hand (bottle hand), from the side: thumb on the bottle flat facing 240 deg, index over middle on the opposite flat.
  command: Loff (cm) = translation of the hand from its grasp pose, ld = {thumb, index, middle}: gap to the bottle's surface.
The finger joints come from mesh-calibrated tables (gap -> joints, hand base fixed); the arms are solved frame by frame.
`move(n, ...)` returns the baked hand collider vertices per frame ({side: [n, nv, 3] m}) for String_World.harness.fem.segments.SegmentRunner.append."""
import os; os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")
import json, sys
import numpy as np
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[3]))
from String_World import paths as SP
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool")]
from robot_scene import YamSharpaBench                     # noqa: E402
from yam_kin import ArmKin, Proxies, Point, Posture, Axis  # noqa: E402
from hand_points import THUMB_GRIP, PAD_N, FINGER_TIP, minjerk, cruise   # noqa: E402,F401
from bake_hand_motion import cluster, quat_R               # noqa: E402
import cap_mesh as M                                       # noqa: E402
from keys import BX, BY, ZG, RO, RBOT, A_R, A_L, Z_L, POSE_PTS, e_r, rotz   # noqa: E402
HERE = os.path.dirname(os.path.abspath(__file__))
FING = ("thumb", "index", "middle")
GAPS = [-0.5, -0.4, -0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.45, 0.6, 0.8, 1.0, 1.25, 1.5]
TP = dict(thumb=THUMB_GRIP, index=FINGER_TIP, middle=FINGER_TIP)
GRASP_DZ = -0.6        # cm: the cap hand grasps this much BELOW its key pose, so that all three fingertips sit on the skirt's side wall
THUMB_IP = 35.0        # deg: the cap hand's thumb is flexed at its last joint; straight, its pad's bulge (near the joint) rests on the cap's top rim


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
    def __init__(self, fps=50.0, verbose=True):
        self.fps = fps; self.bench = bench = YamSharpaBench(device="cpu", with_table=False)
        self.k = {"left": ArmKin(bench, "left"), "right": ArmKin(bench, "right")}; self.px = {s: Proxies(bench, k) for s, k in self.k.items()}
        self.names = {s: {b: self.k[s].names[b].split("/")[-1] for b in self.px[s].verts} for s in self.k}
        self.mesh = hand_meshes(bench)
        ky = np.load(os.path.join(HERE, "keys.npz")); self.qkey = {"right": ky["q_right"].copy(), "left": ky["q_left"].copy()}; self.rot_lim = (float(ky["rot_lo"]), float(ky["rot_hi"]))
        self.C0 = np.array([BX, BY, ZG]); self.W0 = {}
        for s in ("left", "right"):
            fk = self.k[s].fk(self.qkey[s]); b = self.k[s].b("hand_C_MC"); self.W0[s] = [fk.point(b, p) for p in POSE_PTS]
        self.fj = {s: {"thumb": list(self.k[s].THUMB), **{f: [self.k[s].jidx[f + "_" + j] for j in ("MCP_FE", "MCP_AA", "PIP", "DIP")] for f in ("index", "middle")}} for s in self.k}
        self.tab = {}; self.tab_err = {}
        for s, ang, zz, shape in (("right", A_R, {f: ZG for f in FING}, "cap"), ("left", A_L, Z_L, "bottle")):
            for f in FING: self.tab[s, f], self.tab_err[s, f] = self._table(s, f, ang[f], zz[f], shape)
        self.Q = []; self.cmd = None; self.q = {}; self.cmd_log = []
        if verbose: print("robot: finger tables built, worst gap calibration error (cm):", {"%s_%s" % k_: round(v, 4) for k_, v in self.tab_err.items()}, "| right-hand rotation range %d..%d deg" % self.rot_lim, flush=True)

    # ---------------------------------------------------------------- geometry of the fingertip against the object
    def tip_gap(self, side, q, f, shape):
        """Smallest distance (cm) of the finger's distal link (+ elastomer) from the object's surface (negative = inside), key hand pose."""
        k = self.k[side]; fk = k.fk(q); best = 99.0
        for b, v in self.px[side].verts.items():
            if self.names[side][b] not in (f + "_DP", f + "_elastomer"): continue
            W = v @ fk.R[b].T + fk.p[b]; r = np.hypot(W[:, 0] - BX, W[:, 1] - BY)
            if shape == "cap": m = (W[:, 2] > 100 * M.Z_SK0 - GRASP_DZ) & (W[:, 2] < 100 * M.Z_OP1 - GRASP_DZ); d = r - RO      # the cap as it stands relative to the key pose when the hand is at its grasp height
            else: m = W[:, 2] < 100 * M.Z_BODY; d = r - 100 * M.octagon_r(np.arctan2(W[:, 1] - BY, W[:, 0] - BX))
            if m.any(): best = min(best, float(d[m].min()))
        return best

    def _table(self, side, f, ang, z, shape):
        k = self.k[side]; R0 = RO if shape == "cap" else RBOT; jj = self.fj[side][f]; er = e_r(ang); c = np.array([BX, BY, z])
        vars_ = jj[:-1]                                                           # fingers: the DIP follows the PIP (tie); thumb: the IP joint is prescribed
        q_start = self.qkey[side].copy()
        if f == "thumb" and side == "right": q_start[jj[-1]] = np.radians(THUMB_IP); z = z - 0.3
        elif f == "thumb": vars_ = jj
        c = np.array([BX, BY, z])
        def solve(q, gap, off):
            for it in range(12):
                s = k.solve(q, vars_, [Point(f + "_DP", TP[f], tuple(c + (R0 + gap + off) * er), w=1.0), Axis(f + "_DP", PAD_N, tuple(-er), w=0.3), Posture(q, 0.02)]); q = s.q
                g = self.tip_gap(side, q, f, shape)
                if abs(g - gap) < 0.002: break
                off += gap - g
            return q, off, abs(g - gap)
        i0 = GAPS.index(0.0); T = np.zeros((len(GAPS), len(jj))); err = 0.0
        q, off, e = solve(q_start, 0.0, 0.0); T[i0] = q[jj]; err = max(err, e); q0, off0 = q, off
        for rng in (range(i0 + 1, len(GAPS)), range(i0 - 1, -1, -1)):
            q, off = q0.copy(), off0
            for i in rng: q, off, e = solve(q, GAPS[i], off); T[i] = q[jj]; err = max(err, e)
        return T, err

    def hand_q(self, side, d):
        q = self.qkey[side].copy()
        for f in FING:
            T = self.tab[side, f]; g = float(np.clip(d[f], GAPS[0], GAPS[-1]))
            q[self.fj[side][f]] = [np.interp(g, GAPS, T[:, c]) for c in range(T.shape[1])]
        return q

    # ---------------------------------------------------------------- arm IK
    def _targets(self, side, c):
        if side == "right":
            R = rotz(np.radians(c["phi"])); return [np.asarray(c["P"], float) + R @ (w - self.C0) for w in self.W0["right"]]
        return [w + np.asarray(c["Loff"], float) for w in self.W0["left"]]

    def _solve(self, side, c, q_prev, w=0.05):
        k = self.k[side]; q0 = q_prev.copy(); qh = self.hand_q(side, c["rd"] if side == "right" else c["ld"]); q0[6:] = qh[6:]
        s = k.solve(q0, k.ARM, [Point("hand_C_MC", p, tuple(t), w=3.0) for p, t in zip(POSE_PTS, self._targets(side, c))] + [Posture(q_prev, w)])
        return s

    def start(self, **cmd):
        """Reach the first command from the key poses by tracking (not recorded); returns the initial frame's keyframes."""
        c1 = self._norm(cmd, dict(P=self.C0.copy(), phi=0.0, rd={f: 0.0 for f in FING}, Loff=np.zeros(3), ld={f: 0.0 for f in FING}))
        c0 = dict(P=self.C0.copy(), phi=0.0, rd=c1["rd"], Loff=np.zeros(3), ld=c1["ld"]); self.q = {s: self.qkey[s].copy() for s in self.k}; worst = 0.0
        for i in range(1, 41):
            c = self._lerp(c0, c1, i / 40.0)
            for s in self.k: sol = self._solve(s, c, self.q[s]); self.q[s] = sol.q; worst = max(worst, sol.pos_err)
        self.cmd = c1; self.Q.append(np.r_[self.q["left"], self.q["right"]]); self.cmd_log.append(self._flat(c1)); self.start_err = worst
        return self.bake([self.Q[-1]])

    @staticmethod
    def _norm(cmd, base):
        c = {k_: (dict(v) if isinstance(v, dict) else np.array(v, float) if isinstance(v, np.ndarray) else v) for k_, v in base.items()}
        for k_, v in cmd.items():
            if v is None: continue
            if k_ in ("rd", "ld"): c[k_].update({f: float(x) for f, x in v.items()})
            elif k_ == "phi": c[k_] = float(v)
            else: c[k_] = np.asarray(v, float)
        return c

    @staticmethod
    def _lerp(c0, c1, u):
        return dict(P=c0["P"] + u * (c1["P"] - c0["P"]), phi=c0["phi"] + u * (c1["phi"] - c0["phi"]), Loff=c0["Loff"] + u * (c1["Loff"] - c0["Loff"]),
                    rd={f: c0["rd"][f] + u * (c1["rd"][f] - c0["rd"][f]) for f in FING}, ld={f: c0["ld"][f] + u * (c1["ld"][f] - c0["ld"][f]) for f in FING})

    @staticmethod
    def _flat(c): return dict(P=np.asarray(c["P"]).tolist(), phi=float(c["phi"]), Loff=np.asarray(c["Loff"]).tolist(), rd=dict(c["rd"]), ld=dict(c["ld"]))

    def move(self, n, prof=cruise, helix=0.0, **cmd):
        """n frames from the current command to the given one (missing = unchanged). helix (cm per degree): P_z follows phi along the
        way (used to follow the thread's lead) IN ADDITION to the interpolated P. Returns keyframes {side: [n, nv, 3] m}."""
        c0 = self.cmd; c1 = self._norm(cmd, c0); new = []; self.last_err = 0.0
        if helix: c1["P"] = c1["P"] + np.array([0, 0, helix * (c1["phi"] - c0["phi"])])
        moving_l = np.abs(c1["Loff"] - c0["Loff"]).max() > 0 or any(abs(c1["ld"][f] - c0["ld"][f]) > 0 for f in FING)
        for i in range(1, n + 1):
            c = self._lerp(c0, c1, float(prof(i / n)))
            sol = self._solve("right", c, self.q["right"]); self.q["right"] = sol.q; self.last_err = max(self.last_err, sol.pos_err)
            if moving_l: sol = self._solve("left", c, self.q["left"]); self.q["left"] = sol.q; self.last_err = max(self.last_err, sol.pos_err)
            new.append(np.r_[self.q["left"], self.q["right"]]); self.cmd_log.append(self._flat(c))
        self.cmd = c1; self.Q += new
        return self.bake(new)

    def margins(self):
        return {s: float(np.degrees(np.minimum(self.q[s][:6] - self.k[s].lo[:6], self.k[s].hi[:6] - self.q[s][:6]).min())) for s in self.k}

    # ---------------------------------------------------------------- FK -> collider vertices
    def bake(self, Qs):
        out = {s: np.empty((len(Qs), len(self.mesh[s]["V"]), 3), np.float32) for s in self.mesh}
        for f, q in enumerate(Qs):
            self.bench.joint_q[:] = q; bq = np.asarray(self.bench._fk()).astype(np.float64)
            for s, m in self.mesh.items():
                X = np.empty_like(m["V"])
                for b in np.unique(m["owner"]):
                    kk = m["owner"] == b; X[kk] = m["V"][kk] @ quat_R(bq[b, 3:7]).T + bq[b, :3]
                out[s][f] = (X * 0.01).astype(np.float32)
        return out

    def hand_mesh(self): return {s: dict(F=m["F"], links=m["links"]) for s, m in self.mesh.items()}

    def save_motion(self, path, extra=None):
        Q = np.array(self.Q); body_q = np.zeros((len(Q), self.bench.model.body_count, 7), np.float32)
        for f in range(len(Q)):
            self.bench.joint_q[:] = Q[f]; body_q[f] = np.asarray(self.bench._fk())
        names = ["left_" + n for n in self.k["left"].joint_names] + ["right_" + n for n in self.k["right"].joint_names]
        np.savez_compressed(path, joint_q=Q, fps=float(self.fps), body_q=body_q, body_names=np.array(self.bench.body_labels), joint_names=np.array(names),
                            cmd=json.dumps(self.cmd_log), scene=json.dumps(extra or {}))

    def clearances(self, q56=None, zlift=0.0):
        """Mesh clearances (cm) of a pose: left-right hand gap, lowest hand point, and the rigid (non-fingertip) links' distance from the
        bottle body / the outer cap at its seated height."""
        from scipy.spatial import cKDTree
        K = self.bake([self.Q[-1] if q56 is None else q56]); out = {}
        L, R_ = K["left"][0] * 100, K["right"][0] * 100; out["hands_gap"] = float(cKDTree(L).query(R_)[0].min()); out["low_left"] = float(L[:, 2].min()); out["low_right"] = float(R_[:, 2].min())
        for s, X in (("left", L), ("right", R_)):
            rigid = np.ones(len(X), bool)
            for ln, (lo, hi) in self.mesh[s]["links"].items():
                if any(ln == "%s_%s_%s" % (s, f, e) for f in FING for e in ("DP", "elastomer")): rigid[lo:hi] = False
            W = X[rigid]; r = np.hypot(W[:, 0] - BX, W[:, 1] - BY); th = np.arctan2(W[:, 1] - BY, W[:, 0] - BX)
            body = W[:, 2] < 100 * M.Z_BODY + 0.3; cap = (W[:, 2] > 100 * M.Z_SK0 - 0.3 + zlift) & (W[:, 2] < 100 * M.Z_OP1 + 0.3 + zlift)
            out["rigid_%s_to_bottle" % s] = float((r - 100 * M.octagon_r(th))[body].min()) if body.any() else 99.0
            out["rigid_%s_to_cap" % s] = float((r - RO)[cap].min()) if cap.any() else 99.0
        return out
