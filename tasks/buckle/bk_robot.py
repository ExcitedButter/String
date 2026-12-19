"""Buckle task: the two YAM arms + Sharpa hands as a command interface for the closed loop (IK + FK + collider keyframes, CPU).

Both hands hold their part the same way (the Jenga pattern): index and middle UNDER the part (pads up, carrying the weight), thumb on TOP
(pad down); the fingers point away from the robot (+y), yawed 20 deg toward the centre. Squeeze direction = world z.
  command per hand: PL / PR (cm) = translation of the hand from its key pose; ld / rd = {thumb, index, middle}: gap (cm) between the
  fingertip's surface and the part's wall plane (z = CZ +- W at the key pose; negative = commanded into the wall, the force-controlled
  link stops). The finger joints come from mesh-calibrated tables (gap -> joints, hand base fixed); the arms are solved frame by frame.
HIDDEN: the right hand's true pose = commanded pose moved by a rigid offset (translation `off` cm + pitch about world y) that the policy
does not know (the female part starts moved by the same offset): the two parts are misaligned by an amount the policy has to feel."""
import os; os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")
import json, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool")]
from robot_scene import YamSharpaBench                     # noqa: E402
from yam_kin import ArmKin, Proxies, Point, Posture, Axis  # noqa: E402
from hand_points import THUMB_GRIP, PAD_N, FINGER_TIP, minjerk, cruise   # noqa: E402,F401
from bake_hand_motion import cluster, quat_R               # noqa: E402
import bk_geom as G                                        # noqa: E402
HERE = os.path.dirname(os.path.abspath(__file__))
FING = ("thumb", "index", "middle")
SGN = dict(thumb=1.0, index=-1.0, middle=-1.0)             # side of the part (world z) each finger is on
CX, CY, CZ = 0.0, 32.0, 16.0                               # cm: world position of the female frame's origin (mouth centre)
W = 100 * G.WO
GAPS = [-0.6, -0.5, -0.4, -0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.45, 0.6, 0.8, 1.0, 1.25, 1.5]
TP = dict(thumb=THUMB_GRIP, index=FINGER_TIP, middle=FINGER_TIP)
POSE_PTS = [(0, 0, 0), (6, 0, 0), (0, 6, 0), (0, 0, 6)]
PSI = 20.0
DXT = {"left": dict(thumb=0.55, index=0.48, middle=0.48), "right": dict(thumb=-0.55, index=-0.48, middle=-0.48)}   # cm: IK target offset so that the pad's FOOTPRINT is centred at FX
DYT = dict(thumb=0.6, index=0.5, middle=0.5)             # cm: so that the pads cover the middle of the part's thickness
CURL = dict(ring_MCP_FE=0.75, ring_PIP=0.75, ring_DIP=0.5, pinky_MCP_FE=0.75, pinky_PIP=0.75, pinky_DIP=0.5)   # fraction of the flexion limit: ring and pinky are folded away
PIVOT = np.array([CX + 5.0, CY, CZ])                       # cm: the hidden pitch is about the world-y axis through this point
FX = {"left": {f: CX + 100 * (G.X_M0 + G.XL[f]) for f in FING}, "right": {f: CX + 100 * G.XR[f] for f in FING}}   # finger x at the key poses


def hand_meshes(bench, cell_tip=0.22, cell_palm=0.55, cell=0.36):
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


def make_keys(bench, k, verbose=True):
    """Key poses: the child-cap task's right-hand grasp (thumb against index + middle), turned so that the thumb is on top and the fingers
    point +y (yawed PSI), at the right hand's place; the left hand is its mirror image."""
    sys.path.insert(0, SP.task_dir("childcap")); import cap_mesh as M
    ky = np.load(os.path.join(SP.task_dir("childcap"), "keys.npz")); qc = ky["q_right"]; Cc = np.array([0.0, 32.0, 100 * M.Z_OP1 - 0.9])
    kr, kl = k["right"], k["left"]; fk = kr.fk(qc); W0 = [fk.point(kr.b("hand_C_MC"), p) for p in POSE_PTS]
    c, s = np.cos(np.radians(PSI)), np.sin(np.radians(PSI)); Q = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ np.array([[-1.0, 0, 0], [0, 0, -1.0], [0, -1.0, 0]])
    Cr = np.array([0.5 * (FX["right"]["index"] + FX["right"]["middle"]), CY, CZ]); tg = [Cr + Q @ (w - Cc) for w in W0]
    sols = [s_ for s_ in kr.solve_multi(qc, kr.ARM, [Point("hand_C_MC", p, tuple(t), w=3.0) for p, t in zip(POSE_PTS, tg)] + [Posture(qc, 0.001)], n_starts=30, seed=2) if s_.pos_err < 0.02]
    qr = max(sols, key=lambda s_: s_.limit_margin).q
    # second stage: the uncrossed finger assignment of this task (middle = inner finger), arm and fingers together
    terms = []
    for f in FING: terms += [Point(f + "_DP", TP[f], (FX["right"][f] + DXT["right"][f], CY + DYT[f], CZ + SGN[f] * W), w=1.0), Axis(f + "_DP", PAD_N, (0, 0, -SGN[f]), w=0.3)]
    vars_ = list(kr.ARM) + list(kr.THUMB) + [kr.jidx[f + "_" + j] for f in ("index", "middle") for j in ("MCP_FE", "MCP_AA", "PIP")]
    s2 = kr.solve(qr, vars_, terms + [Posture(qr, 0.01)]); print("keys: second stage pos_err %.3f axis_err %.0f margin %.1f" % (s2.pos_err, s2.axis_err, np.degrees(s2.limit_margin)), flush=True); qr = s2.q
    # left = mirror image (x -> -x about the plane x = 0), then moved to the left hand's place
    fr = kr.fk(qr); Cl = np.array([0.5 * (FX["left"]["index"] + FX["left"]["middle"]), CY, CZ]); terms = []
    for f in FING:
        for loc in (TP[f], (0.0, 0.0, 0.0)):
            p = fr.point(kr.b(f + "_DP"), loc); terms.append(Point(f + "_DP", loc, (-(p[0] - Cr[0]) + Cl[0], p[1], p[2]), w=3.0))
    q0 = qr.copy(); q0[0] = -qr[0]
    sl = kl.solve_multi(q0, kl.ARM, terms + [Posture(q0, 0.001)], n_starts=40, seed=3); sl = [s_ for s_ in sl if s_.pos_err < 0.05] or sl[:1]
    ql = max(sl, key=lambda s_: s_.limit_margin)
    if verbose: print("keys: right margin %.1f deg; left pos_err %.3f cm margin %.1f deg" % (np.degrees(max(s_.limit_margin for s_ in sols)), ql.pos_err, np.degrees(ql.limit_margin)), flush=True)
    return qr, ql.q


class Robot:
    def __init__(self, fps=50.0, verbose=True, off=(0, 0, 0), pitch=0.0):
        self.fps = fps; self.bench = bench = YamSharpaBench(device="cpu", with_table=False)
        self.k = {"left": ArmKin(bench, "left"), "right": ArmKin(bench, "right")}; self.px = {s: Proxies(bench, k) for s, k in self.k.items()}
        self.names = {s: {b: self.k[s].names[b].split("/")[-1] for b in self.px[s].verts} for s in self.k}
        self.mesh = hand_meshes(bench); self.off = np.asarray(off, float); self.pitch = float(pitch); self.Ry = G.rot_y(pitch)
        kp = os.path.join(HERE, "keys.npz")
        if not os.path.exists(kp): qr, ql = make_keys(bench, self.k, verbose); np.savez(kp, q_right=qr, q_left=ql)
        ky = np.load(kp); self.qkey = {"right": ky["q_right"].copy(), "left": ky["q_left"].copy()}
        for s in self.k:
            k = self.k[s]
            for jn, fr in CURL.items(): j = k.jidx[jn]; self.qkey[s][j] = fr * (k.hi[j] if abs(k.hi[j]) > abs(k.lo[j]) else k.lo[j])
        self.W0 = {}
        for s in ("left", "right"):
            fk = self.k[s].fk(self.qkey[s]); b = self.k[s].b("hand_C_MC"); self.W0[s] = [fk.point(b, p) for p in POSE_PTS]
        self.fj = {s: {"thumb": list(self.k[s].THUMB), **{f: [self.k[s].jidx[f + "_" + j] for j in ("MCP_FE", "MCP_AA", "PIP", "DIP")] for f in ("index", "middle")}} for s in self.k}
        self.tab = {}; self.tab_err = {}
        tp = os.path.join(HERE, "tables.npz")
        if os.path.exists(tp):
            z = np.load(tp)
            for s in self.k:
                for f in FING: self.tab[s, f] = z["%s_%s" % (s, f)]; self.tab_err[s, f] = float(z["err_%s_%s" % (s, f)])
        else:
            for s in self.k:
                for f in FING: self.tab[s, f], self.tab_err[s, f] = self._table(s, f)
            np.savez(tp, **{"%s_%s" % k_: v for k_, v in self.tab.items()}, **{"err_%s_%s" % k_: v for k_, v in self.tab_err.items()})
        self.Q = []; self.cmd = None; self.q = {}; self.cmd_log = []
        if verbose: print("robot: finger tables, worst gap calibration error (cm):", {"%s_%s" % k_: round(v, 4) for k_, v in self.tab_err.items()}, flush=True)

    # ---------------------------------------------------------------- fingertip against the wall plane
    def tip_verts(self, side, q, f):
        k = self.k[side]; fk = k.fk(q); out = []
        for b, v in self.px[side].verts.items():
            if self.names[side][b] in (f + "_DP", f + "_elastomer"): out.append(v @ fk.R[b].T + fk.p[b])
        return np.vstack(out)

    def tip_gap(self, side, q, f):
        """Smallest distance (cm) of the finger's distal link (+ elastomer) from its wall plane over the part's thickness (key hand pose)."""
        Wd = self.tip_verts(side, q, f); m = np.abs(Wd[:, 1] - CY) < 0.95
        return float((SGN[f] * (Wd[m, 2] - CZ) - W).min()) if m.any() else 99.0

    def _table(self, side, f):
        k = self.k[side]; jj = self.fj[side][f]; vars_ = jj if f == "thumb" else jj[:-1]; x = FX[side][f]; s = SGN[f]
        def solve(q, gap, off):
            for it in range(14):
                sol = k.solve(q, vars_, [Point(f + "_DP", TP[f], (x + DXT[side][f], CY + DYT[f], CZ + s * (W + gap + off)), w=1.0), Axis(f + "_DP", PAD_N, (0, 0, -s), w=0.3), Posture(q, 0.02)]); q = sol.q
                g = self.tip_gap(side, q, f)
                if abs(g - gap) < 0.002: break
                off += gap - g
            return q, off, abs(g - gap)
        i0 = GAPS.index(0.0); T = np.zeros((len(GAPS), len(jj))); err = 0.0
        q, off, e = solve(self.qkey[side].copy(), 0.0, 0.0); T[i0] = q[jj]; err = max(err, e); q0, off0 = q, off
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
    def hidden(self, p):
        """The right hand's (and the female part's) hidden rigid offset applied to a world point (cm)."""
        return (np.asarray(p, float) - PIVOT) @ self.Ry.T + PIVOT + self.off

    def _targets(self, side, c):
        if side == "right": return [self.hidden(w + np.asarray(c["PR"], float)) for w in self.W0["right"]]
        return [w + np.asarray(c["PL"], float) for w in self.W0["left"]]

    def _solve(self, side, c, q_prev, w=0.05):
        k = self.k[side]; q0 = q_prev.copy(); qh = self.hand_q(side, c["rd"] if side == "right" else c["ld"]); q0[6:] = qh[6:]
        return k.solve(q0, k.ARM, [Point("hand_C_MC", p, tuple(t), w=3.0) for p, t in zip(POSE_PTS, self._targets(side, c))] + [Posture(q_prev, w)])

    def start(self, **cmd):
        c1 = self._norm(cmd, dict(PR=np.zeros(3), PL=np.zeros(3), rd={f: 0.0 for f in FING}, ld={f: 0.0 for f in FING}))
        c0 = dict(PR=np.zeros(3), PL=np.zeros(3), rd=c1["rd"], ld=c1["ld"]); self.q = {s: self.qkey[s].copy() for s in self.k}; worst = 0.0
        for i in range(1, 41):
            c = self._lerp(c0, c1, i / 40.0)
            for s in self.k: sol = self._solve(s, c, self.q[s]); self.q[s] = sol.q; worst = max(worst, sol.pos_err)
        self.cmd = c1; self.Q.append(np.r_[self.q["left"], self.q["right"]]); self.cmd_log.append(self._flat(c1)); self.start_err = worst
        return self.bake([self.Q[-1]])

    @staticmethod
    def _norm(cmd, base):
        c = {k_: (dict(v) if isinstance(v, dict) else np.array(v, float)) for k_, v in base.items()}
        for k_, v in cmd.items():
            if v is None: continue
            if k_ in ("rd", "ld"): c[k_].update({f: float(x) for f, x in v.items()})
            else: c[k_] = np.asarray(v, float)
        return c

    @staticmethod
    def _lerp(c0, c1, u):
        return dict(PR=c0["PR"] + u * (c1["PR"] - c0["PR"]), PL=c0["PL"] + u * (c1["PL"] - c0["PL"]),
                    rd={f: c0["rd"][f] + u * (c1["rd"][f] - c0["rd"][f]) for f in FING}, ld={f: c0["ld"][f] + u * (c1["ld"][f] - c0["ld"][f]) for f in FING})

    @staticmethod
    def _flat(c): return dict(PR=np.asarray(c["PR"]).tolist(), PL=np.asarray(c["PL"]).tolist(), rd=dict(c["rd"]), ld=dict(c["ld"]))

    def move(self, n, prof=cruise, **cmd):
        """n frames from the current command to the given one (missing = unchanged). Returns keyframes {side: [n, nv, 3] m}."""
        c0 = self.cmd; c1 = self._norm(cmd, c0); new = []; self.last_err = 0.0
        mv = {"left": np.abs(c1["PL"] - c0["PL"]).max() > 0 or any(abs(c1["ld"][f] - c0["ld"][f]) > 0 for f in FING),
              "right": np.abs(c1["PR"] - c0["PR"]).max() > 0 or any(abs(c1["rd"][f] - c0["rd"][f]) > 0 for f in FING)}
        for i in range(1, n + 1):
            c = self._lerp(c0, c1, float(prof(i / n)))
            for s in ("left", "right"):
                if mv[s]: sol = self._solve(s, c, self.q[s]); self.q[s] = sol.q; self.last_err = max(self.last_err, sol.pos_err)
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

    def clearances(self, boxes):
        """Smallest distance (cm, negative = inside) of the hands' RIGID links (everything but the three fingertips) from axis-aligned
        boxes [(lo, hi)] (cm), the two hands' gap, per hand."""
        from scipy.spatial import cKDTree
        K = self.bake([self.Q[-1]]); out = {}; L, R_ = K["left"][0] * 100, K["right"][0] * 100; out["hands_gap"] = float(cKDTree(L).query(R_)[0].min())
        for s, X in (("left", L), ("right", R_)):
            rigid = np.ones(len(X), bool)
            for ln, (lo, hi) in self.mesh[s]["links"].items():
                if any(ln == "%s_%s_%s" % (s, f, e) for f in FING for e in ("DP", "elastomer")): rigid[lo:hi] = False
            Wd = X[rigid]; d = 99.0
            for lo, hi in boxes: d = min(d, float(np.maximum(np.asarray(lo) - Wd, Wd - np.asarray(hi)).max(1).min()))
            out["rigid_%s" % s] = d
        return out


if __name__ == "__main__":
    np.set_printoptions(precision=2, suppress=True, linewidth=200)
    rb = Robot()
    for s in ("left", "right"):
        q = rb.hand_q(s, {f: 0.0 for f in FING}); qq = rb.qkey[s].copy(); qq[6:] = q[6:]
        for f in FING:
            Wd = rb.tip_verts(s, qq, f); near = SGN[f] * (Wd[:, 2] - CZ) - W < 0.3; m = near & (np.abs(Wd[:, 1] - CY) < 0.95)
            print(s, f, "target x %.2f | tip-link verts within 3 mm of the wall plane: x %.2f..%.2f (over the thickness: %.2f..%.2f), y %.2f..%.2f | gap %.3f | whole link y %.2f..%.2f z %.2f..%.2f" % (
                FX[s][f], Wd[near, 0].min(), Wd[near, 0].max(), Wd[m, 0].min(), Wd[m, 0].max(), Wd[near, 1].min() - CY, Wd[near, 1].max() - CY, rb.tip_gap(s, qq, f), Wd[:, 1].min() - CY, Wd[:, 1].max() - CY, Wd[:, 2].min() - CZ, Wd[:, 2].max() - CZ))
    kf = rb.start(PR=[0, 0, 0], PL=[0, 0, 0], rd=dict(thumb=0.9, index=0.03, middle=0.03), ld=dict(thumb=0.9, index=0.03, middle=0.03))
    def boxes():
        xm = CX + 100 * G.X_M0 + rb.cmd["PL"][0]; zl, zr = CZ + rb.cmd["PL"][2], CZ + rb.cmd["PR"][2]
        return [((xm - 100 * G.L_BASE, CY - 0.95, zl - 2.05), (xm, CY + 0.95, zl + 2.05)), ((CX, CY - 0.95, zr - 2.05), (CX + 7.95, CY + 0.95, zr + 2.05))]
    boxes_ = boxes
    print("start err %.3f margins %s clearances %s" % (rb.start_err, rb.margins(), rb.clearances(boxes_())))
    for nm, cmd in (("lift", dict(PR=[0, 0, 2.5], PL=[0, 0, 2.5])), ("insert", dict(PL=[4.6, 0, 2.5])), ("regrasp", dict(PR=[-2.05, 0, 2.5])), ("pull", dict(PL=[-2, 0, 2.5])), ("lat", dict(PR=[-2.05, 0.5, 3.0]))):
        rb.move(10, **cmd); print(nm, "err %.3f margins %s clearances %s" % (rb.last_err, {k_: round(v, 1) for k_, v in rb.margins().items()}, {k_: round(v, 2) for k_, v in rb.clearances(boxes_()).items()}))
