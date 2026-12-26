"""Card pyramid with colliding hands: the two YAM arms + Sharpa hands as a command interface (IK + FK + collider keyframes, CPU).

GRIP FRAME of a hand = a frame on its index distal link (index_DP): origin at the pad surface point (PX, top, 0) of the link,
axes = columns of R: [finger direction (DP local x), pad normal (DP local y, out of the pad toward the card), DP local z].
Command per hand: P (cm, world) = where the grip origin goes, R = world directions of the grip axes, gap (cm) = the thumb pad's
lowest surface over the grip point, measured along the pad normal from the index pad surface (negative = commanded into the
index; with a card between them the force-controlled links stop on the card).
The finger joints are a mesh-calibrated thumb table (gap -> thumb joints, fixed index/middle/ring/pinky shape); the arm is solved
frame by frame. `move(n, left=dict(P=, R=, gap=), right=...)` interpolates (P linear, R slerp, gap linear) and returns the baked
hand collider vertices per frame ({side: [n, nv, 3] m}) for String_World.harness.fem.segments.SegmentRunner.append."""
import os; os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")
import json, sys
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[3]))
from String_World import paths as SP
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool")]
from robot_scene import YamSharpaBench                     # noqa: E402
from yam_kin import ArmKin, Proxies, Point, Posture, Axis, Above  # noqa: E402
from hand_points import THUMB_GRIP, PAD_N, minjerk, cruise  # noqa: E402,F401
from bake_hand_motion import cluster, quat_R               # noqa: E402

PX = 1.7                       # cm: nominal grip point along the index DP (link frame x; the elastomer spans 0.72..2.72, the tip is at 2.76)
THUMB_WIDE = True               # calibrate the thumb gap against the card plane (see thumb_low)
ALONG = 0.0                   # cm: the thumb presses this far from the index contact along the finger (toward the card edge): a lever that holds the card's weight moment
PITCH = np.radians(6.0)        # the DP is pitched this much tip-toward-the-card relative to the grip frame (keeps the rigid MP off the card)
RG = np.array([[np.cos(PITCH), -np.sin(PITCH), 0], [np.sin(PITCH), np.cos(PITCH), 0], [0, 0, 1.0]])   # columns: grip axes in DP coordinates
GAPS = [-0.4, -0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.35, 0.5, 0.75, 1.0, 1.4, 1.8]
POSE_PTS = [(0, 0, 0), (4, 0, 0), (0, 4, 0), (0, 0, 4)]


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
    def __init__(self, fps=50.0, index_fe=0.8, index_pip=0.7, curl=1.45, mcp=1.5, verbose=True):
        self.fps = fps; self.bench = bench = YamSharpaBench(device="cpu", with_table=False)
        self.k = {s: ArmKin(bench, s) for s in ("left", "right")}; self.px = {s: Proxies(bench, k) for s, k in self.k.items()}
        self.names = {s: {b: self.k[s].names[b].split("/")[-1] for b in self.px[s].verts} for s in self.k}
        self.mesh = hand_meshes(bench)
        self.qb, self.top, self.tab, self.tab_err = {}, {}, {}, {}
        for s in self.k:
            k = self.k[s]; q = np.zeros(k.n_q)
            q[k.jidx["index_MCP_FE"]] = index_fe; q[k.jidx["index_PIP"]] = index_pip; q[k.jidx["index_DIP"]] = 0.0
            for f in ("middle", "ring", "pinky"):
                q[k.jidx[f + "_MCP_FE"]] = mcp; q[k.jidx[f + "_PIP"]] = curl; q[k.jidx[f + "_DIP"]] = 0.6 * curl
            q[k.THUMB] = np.radians([108, 18, 8, 18, 2])
            self.qb[s] = q; self.top[s] = self._dp_top(s, q)
            self._thumb_table(s)
        self.Q = []; self.cmd = {}; self.q = {}; self.cmd_log = []
        if verbose: print("robot: index DP pad top %s cm; thumb table worst gap error %s cm; worst thumb contact offset from the index contact %.3f cm" % ({s: round(v, 3) for s, v in self.top.items()}, {s: round(v, 4) for s, v in self.tab_err.items()}, getattr(self, "_thumb_xz_err", -1)), flush=True)

    # ---------------------------------------------------------------- mesh helpers (cm)
    def link_verts(self, s, q, pred, frame=None):
        k = self.k[s]; fk = k.fk(q)
        W = np.vstack([v @ fk.R[b].T + fk.p[b] for b, v in self.px[s].verts.items() if pred(self.names[s][b])])
        if frame is None: return W
        b = k.b(frame); return (W - fk.p[b]) @ fk.R[b]

    def _dp_top(self, s, q, half=0.4):
        """the pad's contact point = the highest point (along the grip frame's pad normal) of the DP + elastomer; returns its height and
        stores the grip origin (DP coordinates) and its grip-frame x (PXg)"""
        V = self.link_verts(s, q, lambda n: n in ("index_DP", "index_elastomer"), "index_DP"); Vg = V @ RG
        m = np.abs(Vg[:, 2]) < 0.4; i = np.argmax(np.where(m, Vg[:, 1], -9)); top = float(Vg[i, 1])
        self._o = getattr(self, "_o", {}); self._o[s] = RG @ np.array([Vg[i, 0], top, 0.0]); self._pxg = getattr(self, "_pxg", {}); self._pxg[s] = float(Vg[i, 0])
        return top

    def thumb_low(self, s, q, half=0.4, along=0.0, lat=0.0):
        """lowest point of the thumb (DP + elastomer) along the grip's pad normal over the CARD's region near the grip (the card is a
        plane; its edge lies ~0.85 cm behind the grip point along the finger): the thumb's first contact with the card, not just over
        the index pad (a tilted thumb touches first elsewhere: runs f0_c3/one_c3g had the thumb 2-3 mm deeper than meant)"""
        V = self.link_verts(s, q, lambda n: n in ("thumb_DP", "thumb_elastomer"), "index_DP") @ RG
        if THUMB_WIDE:
            m = (V[:, 0] > self._pxg[s] - 0.75) & (V[:, 0] < self._pxg[s] + 2.5) & (np.abs(V[:, 2]) < 2.0)
            return float(V[m, 1].min()) if m.any() else np.nan
        m = (np.abs(V[:, 0] - self._pxg[s] - along) < half) & (np.abs(V[:, 2] - lat) < 0.4)
        return float(V[m, 1].min()) if m.any() else np.nan

    def thumb_contact(self, s, q):
        """(x', z', y'_low) in the grip frame of the thumb's first contact with the card plane: the mean of its lowest vertices (within
        0.3 mm of the lowest) over the card region; y' measured from the index pad top"""
        V = self.link_verts(s, q, lambda n: n in ("thumb_DP", "thumb_elastomer"), "index_DP") @ RG
        m = (V[:, 0] > self._pxg[s] - 0.75) & (V[:, 0] < self._pxg[s] + 2.5) & (np.abs(V[:, 2]) < 2.0)
        if not m.any(): return None
        W = V[m]; lo = W[:, 1].min(); c = W[W[:, 1] < lo + 0.03]
        return float(c[:, 0].mean()), float(c[:, 2].mean()), float(lo - self.top[s])

    def _thumb_pose(self, s, q, gap, iters=24, w_axis=0.3):
        """thumb joints such that the thumb's FIRST CONTACT with the card plane lies right over the index pad's contact point (x' = PXg,
        z' = 0) at `gap` from the index pad (earlier versions only set the gap: the tilted thumb then touched the card 6-8 mm away from
        the index contact, the two forces formed a couple and the card rolled/swung in the pinch)"""
        k = self.k[s]; q = q.copy(); top = self.top[s]; off = np.array([ALONG, 0.0, 0.0]); b = k.b("index_DP"); g = np.nan
        for it in range(iters):
            fk = k.fk(q); R, p = fk.R[b] @ RG, fk.p[b]
            tgt = p + R @ np.array([self._pxg[s] + off[0], top + gap + off[1], off[2]])
            sol = k.solve(q, k.THUMB, [Point("thumb_DP", THUMB_GRIP, tuple(tgt), w=1.0), Axis("thumb_DP", PAD_N, tuple(-R[:, 1]), w=w_axis), Posture(q, 0.01)])
            q = sol.q; c = self.thumb_contact(s, q)
            if c is None: off[1] -= 0.2; continue
            xc, zc, g = c
            e = np.array([self._pxg[s] - xc, gap - g, -zc])
            if np.abs(e).max() < 0.003: break
            off += 0.8 * e
        self._thumb_xz_err = max(getattr(self, "_thumb_xz_err", 0.0), abs(self._pxg[s] - xc), abs(zc)) if c is not None else 99.0
        return q, g

    def _thumb_table(self, s):
        TB = np.zeros((len(GAPS), 5)); err = 0.0; q = self.qb[s]
        for i in range(len(GAPS) - 1, -1, -1):
            q, g = self._thumb_pose(s, q, GAPS[i]); TB[i] = q[self.k[s].THUMB]; err = max(err, abs(g - GAPS[i]) if np.isfinite(g) else 99.0)
        self.tab[s] = TB; self.tab_err[s] = err

    def hand_q(self, s, gap):
        q = self.qb[s].copy(); g = float(np.clip(gap, GAPS[0], GAPS[-1]))
        q[self.k[s].THUMB] = np.array([np.interp(g, GAPS, self.tab[s][:, j]) for j in range(5)]); return q

    # ---------------------------------------------------------------- arm IK on the grip frame
    def origin(self, s): return self._o[s]

    def pose_terms(self, s, P, R, w=3.0):
        o = self.origin(s); return [Point("index_DP", tuple(o + RG @ np.array(c, float)), tuple(np.asarray(P) + R @ np.array(c, float)), w=w) for c in POSE_PTS]

    def key(self, s, P, R, gap, n_starts=40, seed=1, q_ref=None):
        k = self.k[s]; qh = self.hand_q(s, gap); q0 = qh.copy()
        if q_ref is not None: q0[:6] = q_ref[:6]
        sols = k.solve_multi(q0, k.ARM, self.pose_terms(s, P, R) + [Posture(q0, 0.002)], n_starts=n_starts, seed=seed)
        good = [x for x in sols if x.pos_err < 0.05]
        if not good: return None
        if q_ref is not None: return min(good, key=lambda x: np.abs(x.q[:6] - q_ref[:6]).max())
        return max(good, key=lambda x: x.limit_margin)

    def track(self, s, q_prev, P, R, gap, w=0.05):
        q0 = self.hand_q(s, gap); q0[:6] = q_prev[:6]
        return self.k[s].solve(q0, self.k[s].ARM, self.pose_terms(s, P, R) + [Posture(q_prev, w)])

    def grip_pose(self, s, q):
        fk = self.k[s].fk(q); b = self.k[s].b("index_DP"); R = fk.R[b]; return fk.p[b] + R @ self.origin(s), R @ RG

    # ---------------------------------------------------------------- episode interface
    def start(self, cmds, q_seed=None):
        """cmds: {side: dict(P, R, gap)}: key poses (multi-start) for the first frame; returns its keyframes."""
        for s, c in cmds.items():
            sol = self.key(s, c["P"], c["R"], c["gap"], q_ref=None if q_seed is None else q_seed.get(s))
            if sol is None: raise SystemExit("%s hand: no key pose at %s" % (s, c["P"]))
            self.q[s] = sol.q; self.cmd[s] = dict(P=np.asarray(c["P"], float), R=np.asarray(c["R"], float), gap=float(c["gap"]))
            k = self.k[s]; print("key pose %s: arm deg %s, margin %.0f deg" % (s, np.round(np.degrees(sol.q[:6])), np.degrees(sol.limit_margin)), flush=True)
        self.Q.append(np.r_[self.q["left"], self.q["right"]]); self.cmd_log.append(self._snap())
        return self.bake([self.Q[-1]])

    def _snap(self): return {s: dict(P=c["P"].tolist(), R=c["R"].tolist(), gap=c["gap"]) for s, c in self.cmd.items()}

    def plan(self, n, prof=cruise, **targets):
        """The commands of n frames (no IK): {side: [(P, R, gap)] * n}."""
        out = {}
        for s in self.cmd:
            c0 = self.cmd[s]; t = targets.get(s) or {}
            c1 = dict(P=np.asarray(t.get("P", c0["P"]), float), R=np.asarray(t.get("R", c0["R"]), float), gap=float(t.get("gap", c0["gap"])))
            sl = Slerp([0, 1], Rotation.from_matrix(np.stack([c0["R"], c1["R"]]))); seq = []
            for i in range(1, n + 1):
                u = float(prof(i / n)); seq.append((c0["P"] + u * (c1["P"] - c0["P"]), sl([u]).as_matrix()[0], c0["gap"] + u * (c1["gap"] - c0["gap"])))
            out[s] = (seq, c1)
        return out

    def move_joint(self, n, prof=minjerk, **targets):
        """free motion in JOINT space: the target pose is solved by multi-start IK (the solution closest to the current joints),
        the joints are interpolated; avoids the branch flips of frame-by-frame Cartesian tracking over long transits"""
        pl = self.plan(n, prof, **targets); qa = {s: self.q[s].copy() for s in self.cmd}; qb = {}; worst = 0.0
        for s in self.cmd:
            P, R, g = pl[s][0][-1]
            if np.allclose(P, self.cmd[s]["P"]) and np.allclose(R, self.cmd[s]["R"]) and abs(g - self.cmd[s]["gap"]) < 1e-9: qb[s] = qa[s].copy(); continue
            sol = self.key(s, P, R, g, n_starts=40, q_ref=qa[s]) or self.key(s, P, R, g, n_starts=40, seed=7)
            if sol is None:
                print("  move_joint: %s hand cannot reach %s, stays" % (s, np.round(P, 2)), flush=True); qb[s] = qa[s].copy(); pl[s] = ([(self.cmd[s]["P"], self.cmd[s]["R"], g)] * n, dict(self.cmd[s], gap=g)); continue
            qb[s] = sol.q; worst = max(worst, sol.pos_err)
        new = []
        for i in range(n):
            u = float(prof((i + 1) / n)); row = []
            for s in ("left", "right"):
                q = qa[s] + u * (qb[s] - qa[s]); q[6:] = self.hand_q(s, pl[s][0][i][2])[6:]; row.append(q)
            self.q = {"left": row[0], "right": row[1]}; new.append(np.r_[row[0], row[1]])
            self.cmd_log.append({s: dict(P=pl[s][0][i][0].tolist(), R=pl[s][0][i][1].tolist(), gap=pl[s][0][i][2]) for s in self.cmd})
        for s in self.cmd: self.cmd[s] = pl[s][1]
        self.Q += new; self.last_err = worst
        return self.bake(new)

    def move(self, n, prof=cruise, **targets):
        pl = self.plan(n, prof, **targets); new = []; worst = 0.0
        for i in range(n):
            for s in self.cmd:
                P, R, g = pl[s][0][i]; sol = self.track(s, self.q[s], P, R, g); self.q[s] = sol.q; worst = max(worst, sol.pos_err)
            new.append(np.r_[self.q["left"], self.q["right"]])
            self.cmd_log.append({s: dict(P=pl[s][0][i][0].tolist(), R=pl[s][0][i][1].tolist(), gap=pl[s][0][i][2]) for s in self.cmd})
        for s in self.cmd: self.cmd[s] = pl[s][1]
        self.Q += new; self.last_err = worst
        return self.bake(new)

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
