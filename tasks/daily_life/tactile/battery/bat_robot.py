"""Battery task: both YAM arms + Sharpa hands as the command interface of the closed loop (IK + FK + collider keyframes, CPU).
v2 (bimanual): the LEFT hand holds the battery box by its vertical handle (bat_box.py): thumb on the handle's -x face, index over middle
on its +x face (squeeze = world x). Left command: L = dict(lx, ly, lz) mm = translation of the left hand from its key pose (the key pose
grips the handle with the box at its NOMINAL pose), ld = {thumb, index, middle}: gap (cm) between the fingertip and its handle face plane.

GRASP: from above, fingers pointing down, on the battery's equator: thumb on the -y side (robot side), index (+x, toward the + end) and
middle (-x) on the +y side; squeeze direction = world y. Battery-local x (from the - end) of the contacts: XT (thumb), XT +- DXF.
COMMAND (nominal compartment frame, mm / deg): B = dict(px, py, pz, tilt, yaw) = the pose the battery WOULD have if it sat in the hand as
at the key pose: its - end bottom corner (battery-local (0, 0, -R_B)) at (px, py, pz), + end raised by `tilt` (about y), `yaw` about z.
The hand moves rigidly with that pose (key pose: battery seated, B = KEY_B). rd = {thumb, index, middle}: gap (cm) between the
fingertip's surface and the battery's cylinder at the key pose (negative = commanded into the battery; the force-controlled link stops).
The finger joints come from mesh-calibrated tables (gap -> joints, hand base fixed); the arm is solved frame by frame (4 points of the
palm, as childcap/cap_robot.py). `move(n, ...)` returns the baked right-hand collider vertices per frame for String_World.harness.fem.segments.SegmentRunner."""
import os; os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")
import json, sys
import numpy as np
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[4]))
from String_World import paths as SP
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool")]
from robot_scene import YamSharpaBench                     # noqa: E402
from yam_kin import ArmKin, Proxies, Point, Posture, Axis  # noqa: E402
from hand_points import THUMB_GRIP, PAD_N, FINGER_TIP, TIP_DIR, minjerk, cruise   # noqa: E402,F401
from bake_hand_motion import cluster, quat_R               # noqa: E402
import bat_geom as G                                       # noqa: E402
HERE = os.path.dirname(os.path.abspath(__file__)); RDIR = os.path.join(HERE, "robot")
FING = ("thumb", "index", "middle")
ORIGIN_CM = np.array([-5.0, 32.0, 12.0])                   # world (cm) of the nominal compartment frame's origin (= bat_scene.ORIGIN)
KEY_B = dict(px=-3.0, py=0.0, pz=0.4, tilt=0.0, yaw=0.0)  # battery seated
XT, DXF = 40.0, 10.0                                       # mm, battery-local x of the thumb contact; index at XT + DXF, middle at XT - DXF
XL = dict(thumb=XT, index=XT + DXF, middle=XT - DXF)
SIDE = dict(thumb=-1.0, index=1.0, middle=1.0)             # side (world y) of the battery each fingertip is on
DZT = dict(thumb=0.45, index=0.0, middle=0.0)              # cm: IK target height above the battery axis (the thumb's grip point sits 4.5 mm higher so that its tip clears the V walls)
GAPS = [-0.6, -0.5, -0.4, -0.3, -0.2, -0.1, 0.0, 0.1, 0.2, 0.3, 0.45, 0.6, 0.8, 1.0, 1.25, 1.5]
TP = dict(thumb=THUMB_GRIP, index=FINGER_TIP, middle=FINGER_TIP)
POSE_PTS = [(0, 0, 0), (6, 0, 0), (0, 6, 0), (0, 0, 6)]
CURL = dict(ring_MCP_FE=0.8, ring_PIP=0.8, ring_DIP=0.6, pinky_MCP_FE=0.8, pinky_PIP=0.8, pinky_DIP=0.6)   # ring + pinky folded away
mm = 1e-3
import bat_box as BX                                       # noqa: E402
L_SIDE = dict(thumb=-1.0, index=1.0, middle=1.0)           # left hand: side (world x) of the handle each fingertip is on
L_DZ = dict(thumb=0.0, index=11.0, middle=-11.0)           # mm: grip heights relative to the handle grip centre
Z_GRIP = -40.0                                             # mm (box frame): handle grip centre height


def rot_y(deg): return G.rot_y(deg)
def rot_z(deg): return G.rot_z(deg)


def bat_T(B):
    """Battery-local (m) -> nominal compartment frame (m): x_c = R x_l + t."""
    R = rot_z(B["yaw"]) @ rot_y(-B["tilt"]); t = np.array([B["px"], B["py"], B["pz"]]) * mm - R @ np.array([0, 0, -G.R_B])
    return R, t


def hand_T(B):
    """Rigid motion (compartment frame, m) taking the key battery pose to the commanded one: x' = R x + t."""
    Rk, tk = bat_T(KEY_B); Rb, tb = bat_T(B); R = Rb @ Rk.T; return R, tb - R @ tk


def c2w(P): return 100.0 * np.asarray(P) + ORIGIN_CM            # compartment m -> world cm (nominal)
def w2c(W): return (np.asarray(W) - ORIGIN_CM) / 100.0


ZC_W = c2w([0, 0, G.C_Z])[2]                                      # world z (cm) of the battery axis at the key pose
YC_W = ORIGIN_CM[1]
def xl2w(xl): return c2w(bat_T(KEY_B)[0] @ [xl * mm, 0, 0] + bat_T(KEY_B)[1])[0]


def hand_meshes(bench, side="right", cell_tip=0.22, cell_palm=0.55, cell=0.36):
    m = bench.model; names = [str(n) for n in bench.body_labels]
    sb = m.shape_body.numpy(); ss = m.shape_scale.numpy(); sx = m.shape_transform.numpy()
    Vs, Fs, owner, off, ranges = [], [], [], 0, {}
    for i in range(m.shape_count):
        link = names[sb[i]].split("/")[-1]
        if not link.startswith(side + "_") or not any(t in link for t in ("hand_C_MC", "thumb_", "index_", "middle_", "ring_", "pinky_")): continue
        src = m.shape_source[i]
        V = np.asarray(src.vertices, dtype=np.float64) * ss[i]; F = np.asarray(src.indices, dtype=np.int64).reshape(-1, 3)
        V = V @ quat_R(sx[i][3:7]).T + sx[i][:3]
        c = cell_tip if ("elastomer" in link or link.endswith("_DP")) else (cell_palm if "C_MC" in link else cell)
        Vd, Fd = cluster(V, F, c); ranges[link] = [off, off + len(Vd)]; Vs.append(Vd); Fs.append(Fd + off); owner += [int(sb[i])] * len(Vd); off += len(Vd)
    return {side: dict(V=np.vstack(Vs), F=np.vstack(Fs), owner=np.array(owner), links=ranges)}


def make_keys(bench, k, verbose=True):
    """Key pose of the right hand: the child-cap grasp (thumb against index + middle, fingers pointing down) re-solved onto the battery's
    equator (arm + finger joints together), ring and pinky folded."""
    ky = np.load(os.path.join(SP.task_dir("childcap"), "keys.npz")); q0 = ky["q_right"].copy()
    for jn, fr in CURL.items(): j = k.jidx[jn]; q0[j] = fr * (k.hi[j] if abs(k.hi[j]) > abs(k.lo[j]) else k.lo[j])
    terms = []
    for f in FING:
        tgt = (xl2w(XL[f]), YC_W + SIDE[f] * 100 * G.R_B, ZC_W + DZT[f])
        terms += [Point(f + "_DP", TP[f], tgt, w=1.0), Axis(f + "_DP", PAD_N, (0, -SIDE[f], 0), w=0.3), Axis(f + "_DP", TIP_DIR, (0, 0, -1), w=0.1)]
    vars_ = list(k.ARM) + list(k.THUMB) + [k.jidx[f + "_" + j] for f in ("index", "middle") for j in ("MCP_FE", "MCP_AA", "PIP")]
    sols = [s for s in k.solve_multi(q0, vars_, terms + [Posture(q0, 0.01)], n_starts=12, seed=1) if s.pos_err < 0.1]
    best = max(sols, key=lambda s: s.limit_margin - 0.01 * s.axis_err)
    if verbose: print("keys: %d solutions; kept pos_err %.3f cm axis_err %.1f deg margin %.1f deg" % (len(sols), best.pos_err, best.axis_err, np.degrees(best.limit_margin)), flush=True)
    return best.q


def make_keys_left(bench, k, verbose=True):
    """Key pose of the left hand on the handle (box at its nominal pose): solved from the child-cap bottle hand (side grip) with the
    squeeze turned to world x; among the collision-free solutions the one with the smallest pad-normal error."""
    ky = np.load(os.path.join(SP.task_dir("childcap"), "keys.npz")); q0 = ky["q_left"].copy()
    xm, xp = BX.handle_faces(); terms = []
    for f in FING:
        x = xm if L_SIDE[f] < 0 else xp; tgt = c2w([x, 0.0, (Z_GRIP + L_DZ[f]) * mm])
        terms += [Point(f + "_DP", TP[f], tuple(tgt), w=1.0), Axis(f + "_DP", PAD_N, (-L_SIDE[f], 0, 0), w=0.3)]
    vars_ = list(k.ARM) + list(k.THUMB) + [k.jidx[f + "_" + j] for f in ("index", "middle") for j in ("MCP_FE", "MCP_AA", "PIP")]
    sols = [s_ for s_ in k.solve_multi(q0, vars_, terms + [Posture(q0, 0.005)], n_starts=40, seed=2) if s_.pos_err < 0.1]
    px = Proxies(bench, k); nm = {b: k.names[b].split("/")[-1] for b in px.verts}; Vb, Tb, _ = BX.box_mesh(); from scipy.spatial import cKDTree; tr = cKDTree(c2w(Vb))
    best = None
    for s_ in sorted(sols, key=lambda s_: s_.axis_err):
        fk = k.fk(s_.q); worst = 99.0
        for b, v in px.verts.items():
            if nm[b] in ("base", "link1", "link2") or any(nm[b].startswith(t) for t in ("thumb_DP", "thumb_el", "index_DP", "index_el", "middle_DP", "middle_el")): continue
            worst = min(worst, float(tr.query(v @ fk.R[b].T + fk.p[b])[0].min()))
        if verbose: print("  left key candidate: axis_err %.0f margin %.1f deg rigid-to-box %.2f cm" % (s_.axis_err, np.degrees(s_.limit_margin), worst), flush=True)
        if worst > 0.35: best = s_; break
    best = best or sols[0]
    if verbose: print("left key: pos_err %.3f axis_err %.0f" % (best.pos_err, best.axis_err), flush=True)
    return best.q


class Robot:
    def __init__(self, fps=50.0, verbose=True):
        os.makedirs(RDIR, exist_ok=True)
        self.fps = fps; self.bench = bench = YamSharpaBench(device="cpu", with_table=False)
        self.k = {"left": ArmKin(bench, "left"), "right": ArmKin(bench, "right")}; self.px = {s_: Proxies(bench, self.k[s_]) for s_ in self.k}
        self.names = {s_: {b: self.k[s_].names[b].split("/")[-1] for b in self.px[s_].verts} for s_ in self.k}
        self.mesh = {**hand_meshes(bench, "left"), **hand_meshes(bench, "right")}; k = self.k["right"]
        kp = os.path.join(RDIR, "keys.npz")
        if not os.path.exists(kp): np.savez(kp, q_right=make_keys(bench, k, verbose))
        self.qkey = np.load(kp)["q_right"].copy()
        kpl = os.path.join(RDIR, "keys_left.npz")
        if not os.path.exists(kpl): np.savez(kpl, q_left=make_keys_left(bench, self.k["left"], verbose))
        self.qkey_l = np.load(kpl)["q_left"].copy(); kl = self.k["left"]
        for jn, fr in CURL.items():
            j = k.jidx[jn]; self.qkey[j] = fr * (k.hi[j] if abs(k.hi[j]) > abs(k.lo[j]) else k.lo[j])
            j = kl.jidx[jn]; self.qkey_l[j] = fr * (kl.hi[j] if abs(kl.hi[j]) > abs(kl.lo[j]) else kl.lo[j])
        fkl = kl.fk(self.qkey_l); self.W0L = [fkl.point(kl.b("hand_C_MC"), p) for p in POSE_PTS]
        self.fjl = {"thumb": list(kl.THUMB), **{f: [kl.jidx[f + "_" + j] for j in ("MCP_FE", "MCP_AA", "PIP", "DIP")] for f in ("index", "middle")}}
        fk = k.fk(self.qkey); b = k.b("hand_C_MC"); self.W0 = [fk.point(b, p) for p in POSE_PTS]
        self.fj = {"thumb": list(k.THUMB), **{f: [k.jidx[f + "_" + j] for j in ("MCP_FE", "MCP_AA", "PIP", "DIP")] for f in ("index", "middle")}}
        tp = os.path.join(RDIR, "tables.npz"); self.tab, self.tab_err = {}, {}
        if os.path.exists(tp):
            z = np.load(tp)
            for f in FING: self.tab[f] = z[f]; self.tab_err[f] = float(z["err_" + f])
        else:
            for f in FING: self.tab[f], self.tab_err[f] = self._table(f)
            np.savez(tp, **self.tab, **{"err_" + f: v for f, v in self.tab_err.items()})
        tpl = os.path.join(RDIR, "tables_left.npz"); self.tabl, self.tabl_err = {}, {}
        if os.path.exists(tpl):
            z = np.load(tpl)
            for f in FING: self.tabl[f] = z[f]; self.tabl_err[f] = float(z["err_" + f])
        else:
            for f in FING: self.tabl[f], self.tabl_err[f] = self._table_left(f)
            np.savez(tpl, **self.tabl, **{"err_" + f: v for f, v in self.tabl_err.items()})
        self.Q = []; self.cmd = None; self.q = None; self.ql = None; self.cmd_log = []
        if verbose: print("robot: finger tables, worst gap calibration error (cm): right", {f: round(v, 4) for f, v in self.tab_err.items()}, "left", {f: round(v, 4) for f, v in self.tabl_err.items()}, flush=True)

    # ---------------------------------------------------------------- fingertip against the battery cylinder (key pose)
    def tip_verts(self, q, f):
        k = self.k["right"]; fk = k.fk(q); out = []
        for b, v in self.px["right"].verts.items():
            if self.names["right"][b] in (f + "_DP", f + "_elastomer"): out.append(v @ fk.R[b].T + fk.p[b])
        return np.vstack(out)

    def tip_gap(self, q, f):
        W = self.tip_verts(q, f); return float((np.hypot(W[:, 1] - YC_W, W[:, 2] - ZC_W) - 100 * G.R_B).min())

    def _table(self, f):
        k = self.k["right"]; jj = self.fj[f]; vars_ = jj if f == "thumb" else jj[:-1]
        x = xl2w(XL[f]); s = SIDE[f]
        def solve(q, gap, off):
            for it in range(14):
                sol = k.solve(q, vars_, [Point(f + "_DP", TP[f], (x, YC_W + s * (100 * G.R_B + gap + off), ZC_W + DZT[f]), w=1.0), Axis(f + "_DP", PAD_N, (0, -s, 0), w=0.3), Posture(q, 0.02)]); q = sol.q
                g = self.tip_gap(q, f)
                if abs(g - gap) < 0.002: break
                off += gap - g
            return q, off, abs(g - gap)
        i0 = GAPS.index(0.0); T = np.zeros((len(GAPS), len(jj))); err = 0.0
        q, off, e = solve(self.qkey.copy(), 0.0, 0.0); T[i0] = q[jj]; err = max(err, e); q0, off0 = q, off
        for rng in (range(i0 + 1, len(GAPS)), range(i0 - 1, -1, -1)):
            q, off = q0.copy(), off0
            for i in rng: q, off, e = solve(q, GAPS[i], off); T[i] = q[jj]; err = max(err, e)
        return T, err

    def tip_verts_left(self, q, f):
        k = self.k["left"]; fk = k.fk(q); out = []
        for b, v in self.px["left"].verts.items():
            if self.names["left"][b] in (f + "_DP", f + "_elastomer"): out.append(v @ fk.R[b].T + fk.p[b])
        return np.vstack(out)

    def tip_gap_left(self, q, f):
        """Distance (cm) of the left fingertip from its handle face plane (box at the nominal pose), over the face's y-z extent."""
        W = w2c(self.tip_verts_left(q, f)); xm, xp = BX.handle_faces(); s_ = L_SIDE[f]
        m = (W[:, 1] > BX.YH0 - 2 * mm) & (W[:, 1] < BX.YH1 + 2 * mm) & (W[:, 2] < BX.ZB) & (W[:, 2] > BX.ZH0)
        d = (W[:, 0] - xp) if s_ > 0 else (xm - W[:, 0])
        return float(100 * d[m].min()) if m.any() else 99.0

    def _table_left(self, f):
        k = self.k["left"]; jj = self.fjl[f]; vars_ = jj if f == "thumb" else jj[:-1]; xm, xp = BX.handle_faces(); s_ = L_SIDE[f]
        def solve(q, gap, off):
            for it in range(14):
                x = (xp + (gap + off) / 100.0) if s_ > 0 else (xm - (gap + off) / 100.0)
                sol = k.solve(q, vars_, [Point(f + "_DP", TP[f], tuple(c2w([x, 0.0, (Z_GRIP + L_DZ[f]) * mm])), w=1.0), Axis(f + "_DP", PAD_N, (-s_, 0, 0), w=0.3), Posture(q, 0.02)]); q = sol.q
                g = self.tip_gap_left(q, f)
                if abs(g - gap) < 0.002: break
                off += gap - g
            return q, off, abs(g - gap)
        i0 = GAPS.index(0.0); T = np.zeros((len(GAPS), len(jj))); err = 0.0
        q, off, e = solve(self.qkey_l.copy(), 0.0, 0.0); T[i0] = q[jj]; err = max(err, e); q0, off0 = q, off
        for rng in (range(i0 + 1, len(GAPS)), range(i0 - 1, -1, -1)):
            q, off = q0.copy(), off0
            for i in rng: q, off, e = solve(q, GAPS[i], off); T[i] = q[jj]; err = max(err, e)
        return T, err

    def hand_q_left(self, d):
        q = self.qkey_l.copy()
        for f in FING:
            T = self.tabl[f]; g = float(np.clip(d[f], GAPS[0], GAPS[-1]))
            q[self.fjl[f]] = [np.interp(g, GAPS, T[:, c]) for c in range(T.shape[1])]
        return q

    def hand_q(self, d):
        q = self.qkey.copy()
        for f in FING:
            T = self.tab[f]; g = float(np.clip(d[f], GAPS[0], GAPS[-1]))
            q[self.fj[f]] = [np.interp(g, GAPS, T[:, c]) for c in range(T.shape[1])]
        return q

    # ---------------------------------------------------------------- arm IK
    def _targets(self, c):
        R, t = hand_T(c["B"]); return [c2w(R @ w2c(w) + t) for w in self.W0]

    def _solve(self, c, q_prev, w=0.05):
        k = self.k["right"]; q0 = q_prev.copy(); qh = self.hand_q(c["rd"]); q0[6:] = qh[6:]
        return k.solve(q0, k.ARM, [Point("hand_C_MC", p, tuple(t), w=3.0) for p, t in zip(POSE_PTS, self._targets(c))] + [Posture(q_prev, w)])

    def _solve_left(self, c, q_prev, w=0.05):
        k = self.k["left"]; q0 = q_prev.copy(); qh = self.hand_q_left(c["ld"]); q0[6:] = qh[6:]; d = np.array([c["L"]["lx"], c["L"]["ly"], c["L"]["lz"]]) / 10.0
        return k.solve(q0, k.ARM, [Point("hand_C_MC", p, tuple(t + d), w=3.0) for p, t in zip(POSE_PTS, self.W0L)] + [Posture(q_prev, w)])

    @staticmethod
    def _norm(cmd, base):
        c = dict(B=dict(base["B"]), rd=dict(base["rd"]), L=dict(base.get("L", dict(lx=0.0, ly=0.0, lz=0.0))), ld=dict(base.get("ld", {f: 0.0 for f in FING})))
        for k_, v in cmd.items():
            if v is None: continue
            if k_ in ("rd", "ld"): c[k_].update({f: float(x) for f, x in v.items()})
            elif k_ in ("B", "L"): c[k_].update({n: float(x) for n, x in v.items()})
            elif k_ in ("lx", "ly", "lz"): c["L"][k_] = float(v)
            else: c["B"][k_] = float(v)                    # px=..., tilt=... directly
        return c

    @staticmethod
    def _lerp(c0, c1, u):
        return dict(B={n: c0["B"][n] + u * (c1["B"][n] - c0["B"][n]) for n in c0["B"]}, rd={f: c0["rd"][f] + u * (c1["rd"][f] - c0["rd"][f]) for f in FING},
                    L={n: c0["L"][n] + u * (c1["L"][n] - c0["L"][n]) for n in c0["L"]}, ld={f: c0["ld"][f] + u * (c1["ld"][f] - c0["ld"][f]) for f in FING})

    @staticmethod
    def _flat(c): return dict(B=dict(c["B"]), rd=dict(c["rd"]), L=dict(c["L"]), ld=dict(c["ld"]))

    def start(self, **cmd):
        """Reach the first command from the key poses by tracking (not recorded); returns the initial frame's keyframes."""
        c1 = self._norm(cmd, dict(B=KEY_B, rd={f: 0.0 for f in FING})); c0 = dict(B=dict(KEY_B), rd=c1["rd"], L=dict(lx=0.0, ly=0.0, lz=0.0), ld=c1["ld"])
        self.q = self.qkey.copy(); self.ql = self.qkey_l.copy(); worst = 0.0
        for i in range(1, 41):
            c = self._lerp(c0, c1, i / 40.0); sol = self._solve(c, self.q); self.q = sol.q; worst = max(worst, sol.pos_err)
            sol = self._solve_left(c, self.ql); self.ql = sol.q; worst = max(worst, sol.pos_err)
        self.cmd = c1; self.Q.append(np.r_[self.ql, self.q]); self.cmd_log.append(self._flat(c1)); self.start_err = worst
        return self.bake([self.Q[-1]])

    def move(self, n, prof=cruise, **cmd):
        """n frames from the current command to the given one (missing = unchanged). Returns keyframes {"right": [n, nv, 3] m}."""
        c0 = self.cmd; c1 = self._norm(cmd, c0); new = []; self.last_err = 0.0
        mvr = c1["B"] != c0["B"] or c1["rd"] != c0["rd"]; mvl = c1["L"] != c0["L"] or c1["ld"] != c0["ld"]
        for i in range(1, n + 1):
            c = self._lerp(c0, c1, float(prof(i / n)))
            if mvr: sol = self._solve(c, self.q); self.q = sol.q; self.last_err = max(self.last_err, sol.pos_err)
            if mvl: sol = self._solve_left(c, self.ql); self.ql = sol.q; self.last_err = max(self.last_err, sol.pos_err)
            new.append(np.r_[self.ql, self.q]); self.cmd_log.append(self._flat(c))
        self.cmd = c1; self.Q += new
        return self.bake(new)

    def margins(self):
        k = self.k["right"]; kl = self.k["left"]
        return min(float(np.degrees(np.minimum(self.q[:6] - k.lo[:6], k.hi[:6] - self.q[:6]).min())), float(np.degrees(np.minimum(self.ql[:6] - kl.lo[:6], kl.hi[:6] - self.ql[:6]).min())))

    # ---------------------------------------------------------------- FK -> collider vertices
    def bake(self, Qs):
        out = {s_: np.empty((len(Qs), len(m["V"]), 3), np.float32) for s_, m in self.mesh.items()}
        for f, q in enumerate(Qs):
            self.bench.joint_q[:] = q; bq = np.asarray(self.bench._fk()).astype(np.float64)
            for s_, m in self.mesh.items():
                X = np.empty_like(m["V"])
                for b in np.unique(m["owner"]):
                    kk = m["owner"] == b; X[kk] = m["V"][kk] @ quat_R(bq[b, 3:7]).T + bq[b, :3]
                out[s_][f] = (X * 0.01).astype(np.float32)
        return out

    def hand_mesh(self): return {s_: dict(F=m["F"], links=m["links"]) for s_, m in self.mesh.items()}

    def save_motion(self, path, extra=None):
        Q = np.array(self.Q); body_q = np.zeros((len(Q), self.bench.model.body_count, 7), np.float32)
        for f in range(len(Q)):
            self.bench.joint_q[:] = Q[f]; body_q[f] = np.asarray(self.bench._fk())
        names = ["left_" + n for n in self.k["left"].joint_names] + ["right_" + n for n in self.k["right"].joint_names]
        np.savez_compressed(path, joint_q=Q, fps=float(self.fps), body_q=body_q, body_names=np.array(self.bench.body_labels), joint_names=np.array(names),
                            cmd=json.dumps(self.cmd_log), scene=json.dumps(extra or {}))

    def rigid_mask(self, side="right"):
        X = self.mesh[side]; rigid = np.ones(len(X["V"]), bool)
        for ln, (lo, hi) in X["links"].items():
            if any(ln == "%s_%s_%s" % (side, f, e) for f in FING for e in ("DP", "elastomer")): rigid[lo:hi] = False
        return rigid

    def left_clearances(self, box_off=(0, 0, 0)):
        """mm: the left hand's rigid links from the box (nominal pose + box_off m), its fingertips' gaps to the handle faces, the two hands' gap."""
        from scipy.spatial import cKDTree
        K = self.bake([self.Q[-1]]); L = w2c(100 * K["left"][0].astype(np.float64)) - np.asarray(box_off); Rr = w2c(100 * K["right"][0].astype(np.float64)) - np.asarray(box_off)
        if not hasattr(self, "_boxtree"): Vb, Tb, _ = BX.box_mesh(); self._boxtree = cKDTree(Vb)
        rig = self.rigid_mask("left")
        return dict(left_rigid_to_box=float(1e3 * self._boxtree.query(L[rig])[0].min()), left_tips_to_box=float(1e3 * self._boxtree.query(L[~rig])[0].min()), hands_gap=float(1e3 * cKDTree(L).query(Rr)[0].min()),
                    left_lowest_world_cm=float(100 * K["left"][0][:, 2].min()))

    def clearances(self, B_bat=None, cradle=None):
        """Mesh clearances (mm) of the current frame: the hand's RIGID links (all but the three fingertips) from the battery (at the
        commanded pose, or B_bat) and from the compartment's V walls (nominal frame); lowest point of the fingertips above the V walls."""
        K = self.bake([self.Q[-1]])["right"][0].astype(np.float64); C = w2c(100 * K); rig = self.rigid_mask()
        R, t = bat_T(B_bat or self.cmd["B"]); L = (C - t) @ R                      # into the battery's frame
        inx = (L[:, 0] > -2 * mm) & (L[:, 0] < G.L_B + 2 * mm); d_b = np.hypot(L[:, 1], L[:, 2]) - G.R_B
        out = dict(rigid_to_battery=float(1e3 * d_b[rig & inx].min()) if (rig & inx).any() else 99.0, tips_to_battery=float(1e3 * d_b[~rig & inx].min()))
        for nm, off in (("comp", np.zeros(3)),) + ((("cradle", np.array([cradle[0], cradle[1], 0.0]) * mm),) if cradle is not None else ()):
            P = C - off; m = (P[:, 0] > G.X_P0 - G.PLATE_T - G.PLATE_TRAVEL - 4 * mm) & (P[:, 0] < G.X_W + 6 * mm)
            out[nm + "_v_rigid"] = float(1e3 * G.v_gap(P[m & rig])) if (m & rig).any() else 99.0
            out[nm + "_v_tips"] = float(1e3 * G.v_gap(P[m & ~rig])) if (m & ~rig).any() else 99.0
        return out


if __name__ == "__main__":
    np.set_printoptions(precision=2, suppress=True, linewidth=200)
    rb = Robot()
    q = rb.hand_q({f: 0.0 for f in FING}); qq = rb.qkey.copy(); qq[6:] = q[6:]
    for f in FING:
        W = rb.tip_verts(qq, f); d = np.hypot(W[:, 1] - YC_W, W[:, 2] - ZC_W) - 100 * G.R_B; near = d < 0.1
        print("%s: gap %.3f cm | verts within 1 mm of the battery: x %.2f..%.2f (target %.2f) z %.2f..%.2f (axis %.2f) | link x %.2f..%.2f, z min %.2f cm (floor %.2f, V wall top %.2f)" % (
            f, rb.tip_gap(qq, f), W[near, 0].min(), W[near, 0].max(), xl2w(XL[f]), W[near, 2].min(), W[near, 2].max(), ZC_W, W[:, 0].min(), W[:, 0].max(), W[:, 2].min(), ORIGIN_CM[2], ORIGIN_CM[2] + 100 * G.RAIL_H))
    fk = rb.k["right"].fk(qq)
    for f in FING: print(f, "pad normal", np.round(fk.direction(rb.k["right"].b(f + "_DP"), PAD_N), 2), "tip dir", np.round(fk.direction(rb.k["right"].b(f + "_DP"), TIP_DIR), 2))
    print("tabs x (world cm): %.2f..%.2f" % (c2w([G.TAB_X[0], 0, 0])[0], c2w([G.TAB_X[1], 0, 0])[0]))
    kf = rb.start(B=KEY_B, rd=dict(thumb=0.05, index=0.05, middle=0.05)); print("start err %.3f margin %.1f clear %s" % (rb.start_err, rb.margins(), rb.clearances()))
