"""Lock-picking task: the two YAM arms + Sharpa hands as a command interface for the closed loop (IK + FK + collider keyframes, CPU).

RIGHT hand (pick hand): fixed grasp posture (index and middle fingers under the pick's handle slab, thumb on top); the whole hand only
  TRANSLATES. command T (cm, world) = translation from the key pose (pick tip under pin 1 at the travel height), th (cm) = gap between
  the thumb's lowest point and the slab's top (negative = commanded into the slab; the force-controlled thumb link stops).
LEFT hand (wrench hand): fixed posture, index finger out (pointing +x +y, pad down); the hand only translates.
  command Lw (cm, world) = translation from the key pose (index pad 3 mm above the nominal top of the wrench handle).
`move(n, ...)` returns the baked hand collider vertices per frame ({side: [n, nv, 3] m}) for String_World.harness.fem.segments.SegmentRunner.append."""
import os; os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")
import json, sys
import numpy as np
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[2]))
from String_World import paths as SP
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool")]
from robot_scene import YamSharpaBench                     # noqa: E402
from yam_kin import ArmKin, Proxies, Point, Posture, Axis, exact_gap  # noqa: E402
from hand_points import THUMB_GRIP, PAD_N, minjerk, cruise   # noqa: E402,F401
from bake_hand_motion import cluster, quat_R               # noqa: E402
import keys as KY                                          # noqa: E402
HERE = os.path.dirname(os.path.abspath(__file__))
GAPS = [-0.4, -0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.35, 0.5, 0.7, 1.0]
POSE_PTS = KY.POSE_PTS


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
        self.mesh = hand_meshes(bench)
        ky = np.load(os.path.join(HERE, "keys.npz")); self.qkey = {"right": ky["q_right"].copy(), "left": ky["q_left"].copy()}
        self.W0 = {}
        for s in ("left", "right"):
            fk = self.k[s].fk(self.qkey[s]); b = self.k[s].b("hand_C_MC"); self.W0[s] = [fk.point(b, p) for p in POSE_PTS]
        self.tj = list(self.k["right"].THUMB); self.tab, self.tab_err = self._thumb_table()
        self.Q = []; self.cmd = None; self.q = {}; self.cmd_log = []
        if verbose: print("robot: thumb table built, worst gap calibration error %.4f cm" % self.tab_err, flush=True)

    def _thumb_low(self, q):
        k = self.k["right"]; P = KY.link_pts(k, self.px["right"], q, ("thumb_DP", "thumb_elastomer")); P = P[np.abs(P[:, 1] - KY.O[1]) < 1.3]
        return float(P[:, 2].min())

    def _thumb_table(self):
        k = self.k["right"]; q0 = self.qkey["right"].copy(); fk = k.fk(q0); p0 = fk.point(k.b("thumb_DP"), THUMB_GRIP); T = np.zeros((len(GAPS), 5)); err = 0.0
        def solve(q, gap, off):
            for it in range(12):
                s = k.solve(q, self.tj, [Point("thumb_DP", THUMB_GRIP, (p0[0], p0[1], p0[2] + gap + off), w=1.0), Axis("thumb_DP", PAD_N, (0, 0, -1), w=0.15), Posture(q, 0.02)]); q = s.q
                g = self._thumb_low(q) - KY.ZT
                if abs(g - gap) < 0.002: break
                off += gap - g
            return q, off, abs(g - gap)
        i0 = GAPS.index(0.0); T[i0] = q0[self.tj]
        for rng in (range(i0 + 1, len(GAPS)), range(i0 - 1, -1, -1)):
            q, off = q0.copy(), 0.0
            for i in rng: q, off, e = solve(q, GAPS[i], off); T[i] = q[self.tj]; err = max(err, e)
        return T, err

    def hand_q(self, side, c):
        q = self.qkey[side].copy()
        if side == "right":
            g = float(np.clip(c["th"], GAPS[0], GAPS[-1])); q[self.tj] = [np.interp(g, GAPS, self.tab[:, j]) for j in range(5)]
        return q

    def _solve(self, side, c, q_prev, w=0.05):
        k = self.k[side]; q0 = q_prev.copy(); qh = self.hand_q(side, c); q0[6:] = qh[6:]; d = np.asarray(c["T"] if side == "right" else c["Lw"], float)
        return k.solve(q0, k.ARM, [Point("hand_C_MC", p, tuple(t + d), w=3.0) for p, t in zip(POSE_PTS, self.W0[side])] + [Posture(q_prev, w)])

    @staticmethod
    def _norm(cmd, base):
        c = dict(T=np.array(base["T"], float), Lw=np.array(base["Lw"], float), th=float(base["th"]))
        for k_, v in cmd.items():
            if v is None: continue
            c[k_] = float(v) if k_ == "th" else np.asarray(v, float)
        return c

    @staticmethod
    def _lerp(c0, c1, u): return dict(T=c0["T"] + u * (c1["T"] - c0["T"]), Lw=c0["Lw"] + u * (c1["Lw"] - c0["Lw"]), th=c0["th"] + u * (c1["th"] - c0["th"]))

    @staticmethod
    def _flat(c): return dict(T=np.asarray(c["T"]).tolist(), Lw=np.asarray(c["Lw"]).tolist(), th=float(c["th"]))

    def start(self, **cmd):
        """Reach the first command from the key poses by tracking (not recorded); returns the initial frame's keyframes."""
        z = dict(T=np.zeros(3), Lw=np.zeros(3), th=0.0); c1 = self._norm(cmd, z); c0 = dict(z, th=c1["th"]); self.q = {s: self.qkey[s].copy() for s in self.k}; worst = 0.0
        for i in range(1, 41):
            c = self._lerp(c0, c1, i / 40.0)
            for s in self.k: sol = self._solve(s, c, self.q[s]); self.q[s] = sol.q; worst = max(worst, sol.pos_err)
        self.cmd = c1; self.Q.append(np.r_[self.q["left"], self.q["right"]]); self.cmd_log.append(self._flat(c1)); self.start_err = worst
        return self.bake([self.Q[-1]])

    def move(self, n, prof=cruise, path=None, **cmd):
        """n frames from the current command to the given one (missing = unchanged). path(u) -> dict of command overrides along the way
        (used for the wrench finger's arc). Returns keyframes {side: [n, nv, 3] m}."""
        c0 = self.cmd; c1 = self._norm(cmd, c0); new = []; self.last_err = 0.0
        if path is not None: c1 = self._norm(path(1.0), c1)
        mv = {"right": np.abs(c1["T"] - c0["T"]).max() > 0 or c1["th"] != c0["th"], "left": np.abs(c1["Lw"] - c0["Lw"]).max() > 0 or path is not None}
        for i in range(1, n + 1):
            u = float(prof(i / n)); c = self._lerp(c0, c1, u)
            if path is not None: c = self._norm(path(u), c)
            for s in ("right", "left"):
                if mv[s]: sol = self._solve(s, c, self.q[s]); self.q[s] = sol.q; self.last_err = max(self.last_err, sol.pos_err)
            new.append(np.r_[self.q["left"], self.q["right"]]); self.cmd_log.append(self._flat(c))
        self.cmd = c1; self.Q += new
        return self.bake(new)

    def margins(self):
        return {s: float(np.degrees(np.minimum(self.q[s][:6] - self.k[s].lo[:6], self.k[s].hi[:6] - self.q[s][:6]).min())) for s in self.k}

    def hands_gap(self): return float(exact_gap(self.px["left"], self.k["left"].fk(self.q["left"]), self.px["right"], self.k["right"].fk(self.q["right"])))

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
