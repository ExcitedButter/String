"""Exact link-mesh geometry of the two YAM + Sharpa arms for planning (cm, world): FK from joint_q, per-link meshes,
signed distances (winding number, warp, CPU) between left and right links, and distances to the string."""
import os, sys
import numpy as np
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[3]))
from String_World import paths as SP
sys.path.insert(0, SP.COMMON)
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "ik")] + [SP.COMMON]   # pencheck
os.environ["CUDA_VISIBLE_DEVICES"] = ""
import warp as wp
wp.config.quiet = True
import pencheck as pc
from robot_scene import YamSharpaBench
from yam_kin import ArmKin, Point, Axis, Posture, _xform
from hand_points import FINGER_TIP, TIP_DIR, PAD_N


class Geo:
    def __init__(self, from_link="link4"):
        self.bench = b = YamSharpaBench(device="cpu", with_table=False)
        self.kin = {s: ArmKin(b, s) for s in ("left", "right")}
        m = b.model; sb = m.shape_body.numpy(); st = m.shape_transform.numpy(); sc = m.shape_scale.numpy()
        self.links = {}   # (side, name) -> dict(b, V, F, mesh, S)
        for s, k in self.kin.items():
            mine = {gb: bb for bb, gb in k.global_body.items()}; b0 = k.b(from_link)
            acc = {}
            for i, src in enumerate(m.shape_source):
                if src is None or not hasattr(src, "vertices") or int(sb[i]) not in mine: continue
                bb = mine[int(sb[i])]
                if bb < b0: continue
                T = _xform(st[i]); V = np.asarray(src.vertices, float) * sc[i] @ T[:3, :3].T + T[:3, 3]
                F = np.asarray(src.indices, np.int64).reshape(-1, 3)
                if bb in acc: Vo, Fo = acc[bb]; acc[bb] = (np.vstack([Vo, V]), np.vstack([Fo, F + len(Vo)]))
                else: acc[bb] = (V, F)
            for bb, (V, F) in acc.items():
                name = k.names[bb] if hasattr(k, "names") else str(bb)
                F = pc.orient(V, F)
                rng = np.random.default_rng(bb); S = V if len(V) <= 1500 else V[rng.choice(len(V), 1500, replace=False)]
                self.links[(s, name)] = dict(b=bb, V=V, F=F, mesh=pc.make_mesh(V, F), S=S, lo=V.min(0), hi=V.max(0))

    def fk(self, q56):
        return {"left": self.kin["left"].fk(q56[:28]), "right": self.kin["right"].fk(q56[28:])}

    def world(self, fk, key, pts=None):
        L = self.links[key]; f = fk[key[0]]; P = L["S"] if pts is None else pts
        return P @ f.R[L["b"]].T + f.p[L["b"]]

    def aabb(self, fk, key):
        L = self.links[key]; f = fk[key[0]]; R, p = f.R[L["b"]], f.p[L["b"]]
        c = 0.5 * (L["lo"] + L["hi"]); h = 0.5 * (L["hi"] - L["lo"]); cw = R @ c + p; hw = np.abs(R) @ h
        return cw - hw, cw + hw

    def sd_points(self, fk, key, P, max_d=3.0):
        """signed distance (cm, negative inside) of world points P to link key."""
        L = self.links[key]; f = fk[key[0]]; R, p = f.R[L["b"]], f.p[L["b"]]
        return pc.signed_dist(L["mesh"], (np.asarray(P) - p) @ R, max_d)

    def hand_hand(self, fk, pad=1.0, filt=None, max_d=3.0):
        """smallest signed distance (cm) between any left and any right link (vertex samples of each into the other's mesh);
        returns (d, left link, right link)."""
        Ls = [k for k in self.links if k[0] == "left" and (filt is None or filt(k))]; Rs = [k for k in self.links if k[0] == "right" and (filt is None or filt(k))]
        bb = {k: self.aabb(fk, k) for k in Ls + Rs}; best = (max_d, "", "")
        for a in Ls:
            for c in Rs:
                la, ha = bb[a]; lc, hc = bb[c]
                if np.any(la - pad > hc) or np.any(lc - pad > ha): continue
                d1 = self.sd_points(fk, c, self.world(fk, a), max_d).min(); d2 = self.sd_points(fk, a, self.world(fk, c), max_d).min()
                d = min(d1, d2)
                if d < best[0]: best = (float(d), a[1], c[1])
        return best

    def to_points(self, fk, P, side, filt=None, max_d=3.0):
        """smallest signed distance (cm) from world points P (e.g. the string, cm) to the links of one side: (d, link)."""
        best = (max_d, "")
        lo_p, hi_p = P.min(0), P.max(0)
        for k in self.links:
            if k[0] != side or (filt is not None and not filt(k)): continue
            la, ha = self.aabb(fk, k)
            if np.any(la - max_d > hi_p) or np.any(lo_p - max_d > ha): continue
            sel = np.all((P > la - max_d) & (P < ha + max_d), 1)
            if not sel.any(): continue
            d = self.sd_points(fk, k, P[sel], max_d).min()
            if d < best[0]: best = (float(d), k[1])
        return best
