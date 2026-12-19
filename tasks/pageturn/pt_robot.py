"""Page turn, closed loop: the two YAM arms + Sharpa hands as a command interface (IK + FK + collider keyframes, CPU).
Modelled on onesheet/one_robot.py; the IK is that of gen_pg_motion.py (HarpHand tracking: arms only, the palm's orientation held).

Commands (cm, world):
  Pr  = lowest point of the RIGHT index fingertip (finger pitched down, pointing at the spine)
  Pl  = (x of the LEFT middle finger's axis, y of its tip end, z of its underside): palm up, the finger straight, pointing +y
  ifl = flexion (rad) of the left index finger's knuckle: palm up, flexing RAISES the index (the catching finger, on the -x side of the middle)
move(n, ...) interpolates the commands over n frames (50 fps) and returns the hand collider vertices per frame for SegmentRunner.append."""
import argparse, json, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool"), os.path.dirname(os.path.abspath(__file__))]
import gen_harp_motion as G
from robot_scene import YamSharpaBench
from yam_kin import ArmKin, hand_mirror_signs
from hand_points import FINGER_TIP, minjerk, cruise
from bake_hand_motion import cluster, quat_R
import pg_common as C

HANDPARTS = ("hand_C_MC", "thumb_", "index_", "middle_", "ring_", "pinky_")


def hand_meshes(bench, cell_tip=0.22, cell_palm=0.55, cell=0.36):
    """The bake's hand collider meshes (tool/bake_hand_motion.py): per side V (cm, link frames), F, owner body, link ranges."""
    m = bench.model; names = [str(n) for n in bench.body_labels]
    sb = m.shape_body.numpy(); ss = m.shape_scale.numpy(); sx = m.shape_transform.numpy(); out = {}
    for side in ("left", "right"):
        Vs, Fs, owner, off, ranges = [], [], [], 0, {}
        for i in range(m.shape_count):
            link = names[sb[i]].split("/")[-1]
            if not link.startswith(side + "_") or not any(t in link for t in HANDPARTS): continue
            src = m.shape_source[i]
            V = np.asarray(src.vertices, dtype=np.float64) * ss[i]; F = np.asarray(src.indices, dtype=np.int64).reshape(-1, 3)
            V = V @ quat_R(sx[i][3:7]).T + sx[i][:3]
            c = cell_tip if ("elastomer" in link or link.endswith("_DP")) else (cell_palm if "C_MC" in link else cell)
            Vd, Fd = cluster(V, F, c); ranges[link] = [off, off + len(Vd)]; Vs.append(Vd); Fs.append(Fd + off); owner += [int(sb[i])] * len(Vd); off += len(Vd)
        out[side] = dict(V=np.vstack(Vs), F=np.vstack(Fs), owner=np.array(owner), links=ranges)
    return out


def _mk(tip, pad, curl, rest):
    return argparse.Namespace(w_tip=0.6, w_pad=0.6, w_shape=0.02, elbow_x=-100.0, wrist_x=-100.0, thumb_clear=0.0, table_gap=0.5, board_gap=0.0, curl_ready=curl, curl_rest=rest,
                              thumb=[0.2, 0.2, 0.3], starts=24, margin_deg=8.0, w_anchor=0.2, w_hold=0.2, tip_dir=tip, pad_dir_vec=pad)


class Robot:
    def __init__(self, fps=50.0, pitch=70.0, ifl0=0.45, lpitch=4.0, verbose=True):
        self.fps = fps; self.bench = bench = YamSharpaBench(device="cpu", with_table=False); self.mesh = hand_meshes(bench)
        c, s = np.cos(np.radians(pitch)), np.sin(np.radians(pitch))
        signs = hand_mirror_signs(ArmKin(bench, "left"), ArmKin(bench, "right"))
        lp = np.radians(lpitch)   # the left fingers point slightly UP, so a leaf lying across the finger rests on its (sensed) tip link
        self.HL = G.HarpHand(bench, "left", _mk([0, np.cos(lp), np.sin(lp)], [0, -np.sin(lp), np.cos(lp)], 0.05, 1.3), None, finger="middle")
        self.HR = G.HarpHand(bench, "right", _mk([c, 0, -s], [-s, 0, -c], 0.25, 1.3), None, signs, finger="index")
        k = self.HL.kin; self.j_ifl = k.jidx["index_MCP_FE"]
        for jn in ("index_PIP", "index_DIP"): self.HL.q_shape[k.jidx[jn]] = 0.0
        self.HL.q_shape[self.j_ifl] = ifl0
        self.Q = []; self.cmd = None; self.cmd_log = []; self.qL = self.qR = None; self.oL = self.oR = None; self.verbose = verbose

    # ---- link points (world, cm) from the BAKED collider meshes
    def pts(self, side, q, prefix):
        hd = self.HL if side == "left" else self.HR; m = self.mesh[side]; fk = hd.kin.fk(q); P = []
        for ln, (lo, hi) in m["links"].items():
            nm = ln[len(side) + 1:]
            if any(nm.startswith(p) for p in prefix): b = hd.kin.b(nm); P.append(m["V"][lo:hi] @ fk.R[b].T + fk.p[b])
        return np.vstack(P)

    def _tip(self, hd, q, link):
        return hd.kin.fk(q).point(hd.kin.b(link), FINGER_TIP)       # solver frame = world for both hands (targets of the right hand are mirrored by hd.world)

    def _tr(self, Pr): return np.array([-(Pr[0] - self.oR[0]), Pr[1] - self.oR[1], Pr[2] - self.oR[2]])      # right hand task frame: x mirrored
    def _tl(self, Pl): return np.asarray(Pl, float) - self.oL

    def _measure(self):
        """Offsets of the commanded surface points from the tracked fingertip points, from the baked meshes at the current poses."""
        P = self.pts("right", self.qR, ("index_DP", "index_elastomer")); t = self._tip(self.HR, self.qR, "index_DP"); low = P[P[:, 2] < P[:, 2].min() + 0.05].mean(0)
        oR = np.array([low[0] - t[0], low[1] - t[1], P[:, 2].min() - t[2]])
        M = self.pts("left", self.qL, ("middle_",)); t = self._tip(self.HL, self.qL, "middle_DP"); inb = M[M[:, 1] > M[:, 1].max() - 6.5]
        tipl = M[M[:, 1] > M[:, 1].max() - 2.7]
        oL = np.array([0.5 * (inb[:, 0].min() + inb[:, 0].max()) - t[0], M[:, 1].max() - t[1], tipl[:, 2].min() - t[2]])
        return oR, oL

    def start(self, Pr, Pl, ifl):
        self.oR = np.zeros(3); self.oL = np.zeros(3); Pr = np.asarray(Pr, float); Pl = np.asarray(Pl, float)
        self.HL.q_shape[self.j_ifl] = ifl
        self.qL = self.HL.key_pose(self._tl(Pl), "L key pose"); self.qR = self.HR.key_pose(self._tr(Pr), "R key pose")
        for it in range(5):
            oR, oL = self._measure(); self.oR, self.oL = oR, oL
            for _ in range(25): self.qL = self.HL.track(self._tl(Pl), self.qL.copy()); self.qR = self.HR.track(self._tr(Pr), self.qR.copy())
        self.cmd = dict(Pr=Pr, Pl=Pl, ifl=float(ifl)); g = self.geom()
        if self.verbose: print("robot start: right tip lowest %s (cmd %s); left middle x %.2f tip y %.2f underside %.2f top %.2f; index x %.2f, underside over the book %.2f..%.2f, tip y %.2f; arms deg L %s R %s" % (
            np.round(g["r_low"], 3), Pr, g["m_x"], g["m_tip_y"], g["m_bot"], g["m_top"], g["i_x"], g["i_bot_near"], g["i_bot_tip"], g["i_tip_y"], np.round(np.degrees(self.qL[:6])), np.round(np.degrees(self.qR[:6]))), flush=True)
        self.Q.append(np.r_[self.qL, self.qR]); self.cmd_log.append(dict(self.cmd))
        return self.bake([self.Q[-1]])

    def geom(self):
        P = self.pts("right", self.qR, ("index_DP", "index_elastomer")); low = P[P[:, 2] < P[:, 2].min() + 0.05].mean(0); low[2] = P[:, 2].min()
        M = self.pts("left", self.qL, ("middle_",)); inb = M[M[:, 1] > M[:, 1].max() - 6.5]; I = self.pts("left", self.qL, ("index_",)); y0 = C.Y0 * 100
        ib = I[I[:, 1] > y0 - 0.3]; near = ib[ib[:, 1] < y0 + 1.0] if len(ib) else ib; tip = I[I[:, 1] > I[:, 1].max() - 1.5]
        O = np.vstack([self.pts("left", self.qL, ("hand_C_MC", "thumb_", "ring_", "pinky_"))])
        return dict(r_low=low, m_x=0.5 * (inb[:, 0].min() + inb[:, 0].max()), m_tip_y=M[:, 1].max(), m_bot=inb[:, 2].min(), m_top=inb[:, 2].max(), i_x=0.5 * (tip[:, 0].min() + tip[:, 0].max()),
                    i_bot_near=near[:, 2].min() if len(near) else np.nan, i_bot_tip=tip[:, 2].min(), i_top_tip=tip[:, 2].max(), i_tip_y=I[:, 1].max(), rest_ymax=O[:, 1].max(), rest_zmin=O[:, 2].min(),
                    lmargin=float(np.degrees(np.minimum(self.qL[:6] - self.HL.kin.lo[:6], self.HL.kin.hi[:6] - self.qL[:6]).min())), rmargin=float(np.degrees(np.minimum(self.qR[:6] - self.HR.kin.lo[:6], self.HR.kin.hi[:6] - self.qR[:6]).min())))

    def move(self, n, Pr=None, Pl=None, ifl=None, prof=cruise):
        c0 = self.cmd; c1 = dict(Pr=c0["Pr"] if Pr is None else np.asarray(Pr, float), Pl=c0["Pl"] if Pl is None else np.asarray(Pl, float), ifl=c0["ifl"] if ifl is None else float(ifl)); new = []
        for i in range(1, n + 1):
            u = float(prof(i / n)); c = {k: c0[k] + u * (c1[k] - c0[k]) for k in c0}
            if Pr is not None: self.qR = self.HR.track(self._tr(c["Pr"]), self.qR.copy())
            if Pl is not None or ifl is not None:
                q = self.qL.copy(); q[self.j_ifl] = c["ifl"]; self.HL.q_shape[self.j_ifl] = c["ifl"]; self.qL = self.HL.track(self._tl(c["Pl"]), q)
            new.append(np.r_[self.qL, self.qR]); self.cmd_log.append(c)
        self.cmd = c1; self.Q += new
        return self.bake(new)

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
        cl = self.cmd_log
        np.savez_compressed(path, joint_q=Q, fps=float(self.fps), body_q=body_q, body_names=np.array(self.bench.body_labels),
                            cmd_Pr=np.array([c["Pr"] for c in cl]), cmd_Pl=np.array([c["Pl"] for c in cl]), cmd_ifl=np.array([c["ifl"] for c in cl]), scene=json.dumps(extra or {}))
