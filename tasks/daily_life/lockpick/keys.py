"""Key poses of the two hands for the lock task (CPU IK, run once; cached in keys.npz). World frame, cm.
RIGHT (pick hand): index and middle fingers side by side under the pick's handle slab, pointing +y (toward the lock), pads up; thumb on top.
LEFT (wrench hand): index finger pointing +x, pad down, on the end of the wrench handle; the other fingers curled away."""
import os; os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")
import sys, numpy as np
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[3]))
from String_World import paths as SP
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool")]
from robot_scene import YamSharpaBench
from yam_kin import ArmKin, Proxies, Point, Posture, Above, Axis, hand_mirror_signs
from hand_points import THUMB_GRIP, PAD_N, FINGER_TIP, TIP_DIR, DIP_TIES
import lock_mesh as M
HERE = os.path.dirname(os.path.abspath(__file__))
O = np.array([-2.0, 38.0, 20.0])                        # lock frame origin (cm): front-face centre of the plug
def to_world(p):                                         # lock frame (axis +y, x sideways) -> world: the lock faces +x (toward the right hand)
    p = np.asarray(p, float); return O + np.stack([-p[..., 1], p[..., 0], p[..., 2]], -1)
# ---- pick in the hand at the KEY pose: tip top centre at lock (0, PIN_Y[1], traverse height)
Z_TRAV = 0.12                                            # cm (lock z) of the pick tip's top while it travels under the pins
TIP0 = to_world([0.0, 100 * M.PIN_Y[1], Z_TRAV])
ZB = TIP0[2] - 100 * (M.PK_HOOK + M.PK_BH + 0.5 * (M.PK_HH - M.PK_BH)); ZT = ZB + 100 * M.PK_HH       # slab bottom / top
XH1 = TIP0[0] + 100 * M.PK_BL; XH0 = XH1 + 100 * M.PK_HL                                               # slab front (near the lock) / back, world x
YI = 0.75                                                # lateral positions of index (+) / middle (-) under the slab
TIP_IN, TH_BACK = 0.9, 1.7                               # fingertip pad point behind the slab front; thumb pad behind the fingertips
# ---- wrench contact point (top of the handle bar), lock frame x = -4.6 cm
WC = to_world([-4.6, 100 * 0.5 * (M.W_Y0 + M.W_Y1), 100 * M.W_HZ1])
POSE_PTS = [(0, 0, 0), (6, 0, 0), (0, 6, 0), (0, 0, 6)]
L_PAD = (1.5, 0.5, 0.0)                                  # the wrench finger touches the handle with the flat middle of its pad (not the rounded tip: that pushes the wrench along the keyway)
FJ = lambda k, fs: [k.jidx[f + "_" + j] for f in fs for j in ("MCP_FE", "MCP_AA", "PIP")]


def curl(k, q, fingers, c, sg):
    for f in fingers:
        for jn, v in ((f + "_MCP_FE", c), (f + "_PIP", c), (f + "_DIP", 0.6 * c)): q[k.jidx[jn]] = sg[k.jidx[jn] - 6] * v
    return q


def link_pts(k, px, q, links):
    fk = k.fk(q); return np.vstack([v @ fk.R[b].T + fk.p[b] for b, v in px.verts.items() if k.names[b].split("/")[-1] in links])


if __name__ == "__main__":
    np.set_printoptions(precision=2, suppress=True, linewidth=220)
    bench = YamSharpaBench(device="cpu", with_table=False); out = {}
    kl, kr = ArmKin(bench, "left"), ArmKin(bench, "right"); sg = hand_mirror_signs(kl, kr)
    # ------------------------------------------------ right: pick grasp
    k = kr; px = Proxies(bench, k)
    q0 = np.zeros(k.n_q); curl(k, q0, ("ring", "pinky"), 1.4, sg); xf = XH1 + TIP_IN
    def terms(off, q_prev=None):
        wsh = np.r_[np.zeros(6), np.full(k.n_q - 6, 0.02)]
        for f in ("index", "middle"): wsh[k.jidx[f + "_PIP"]] = 0.3; wsh[k.jidx[f + "_MCP_AA"]] = 0.3
        t = [Point("index_DP", FINGER_TIP, (xf, O[1] + YI, ZB + off[0]), w=1.0), Point("middle_DP", FINGER_TIP, (xf, O[1] - YI, ZB + off[1]), w=1.0), Point("thumb_DP", THUMB_GRIP, (xf + TH_BACK, O[1], ZT + off[2]), w=1.0),
             Axis("index_DP", PAD_N, (0, 0, 1), w=0.5), Axis("middle_DP", PAD_N, (0, 0, 1), w=0.5), Axis("index_DP", TIP_DIR, (-np.cos(off[3]), 0, -np.sin(off[3])), w=1.0), Axis("middle_DP", TIP_DIR, (-np.cos(off[3]), 0, -np.sin(off[3])), w=1.0),
             Axis("thumb_DP", PAD_N, (0, 0, -1), w=0.15), Posture(q0, wsh)]
        if q_prev is not None: t.append(Posture(q_prev, 0.2))
        return t
    vars_ = list(k.ARM) + list(k.THUMB) + FJ(k, ("index", "middle")); off = np.zeros(4)
    sols = k.solve_multi(q0, vars_, terms(off), ties=DIP_TIES, n_starts=40, seed=3); good = [s for s in sols if s.pos_err < 0.3]
    s = min(good, key=lambda s: s.axis_err); q = s.q; print("right: %d/%d feasible; pos %.2f axis %.0f" % (len(good), len(sols), s.pos_err, s.axis_err))
    # calibrate by the meshes: tops of the two supporting fingers at the slab's bottom and level along it, lowest point of the thumb tip at its top
    span = XH0 - XH1
    for it in range(20):
        for _ in range(3): q = k.solve(q, vars_, terms(off, q), ties=DIP_TIES).q
        e = []; sl = []
        for f, sy in (("index", 1), ("middle", -1)):
            P = link_pts(k, px, q, (f + "_DP", f + "_elastomer", f + "_MP", f + "_PP")); P = P[(P[:, 0] > XH1 - 0.1) & (P[:, 0] < XH0 + 0.1) & (np.abs(P[:, 1] - O[1]) < 1.3)]
            zt_ = P[P[:, 0] < XH1 + 0.35 * span][:, 2].max(); zb_ = P[P[:, 0] > XH1 + 0.5 * span][:, 2].max(); e.append(ZB - max(zt_, zb_)); sl.append((zb_ - zt_) / (0.5 * span))
        P = link_pts(k, px, q, ("thumb_DP", "thumb_elastomer")); P = P[np.abs(P[:, 1] - O[1]) < 1.3]; e.append(ZT - P[:, 2].min()); slm = float(np.mean(sl))
        off = off + np.array(e + [-0.7 * slm])
        if np.abs(e).max() < 0.003 and abs(slm) * span < 0.006: break
    rep = k.report(q, terms(off), list(k.ARM))
    print("RIGHT kept: surface errors %s cm, level within %.3f cm, after %d rounds, offsets %s, arm %s margin %.1f deg" % (np.round(e, 4), abs(slm) * span, it + 1, np.round(off, 3), np.round(np.degrees(q[:6])), np.degrees(rep.limit_margin)))
    for f in ("index", "middle"):
        for ln in ("_DP", "_MP", "_PP"):
            P = link_pts(k, px, q, (f + ln,) + ((f + "_elastomer",) if ln == "_DP" else ())); print("   %s%s: x %.2f..%.2f y %.2f..%.2f top z %.3f (slab bottom %.3f, slab x %.2f..%.2f)" % (f, ln, P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 1].max(), P[:, 2].max(), ZB, XH1, XH0))
    P = link_pts(k, px, q, ("thumb_DP", "thumb_elastomer")); print("   thumb tip: x %.2f..%.2f y %.2f..%.2f bottom z %.3f (slab top %.3f)" % (P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 1].max(), P[:, 2].min(), ZT))
    fkr = k.fk(q); allp = np.vstack([v @ fkr.R[b].T + fkr.p[b] for b, v in px.verts.items()]); print("   whole right arm+hand: min x %.2f (lock face at %.1f)" % (allp[:, 0].min(), O[0]))
    out.update(q_right=q, off_right=off); pxr = px
    # ------------------------------------------------ left: wrench finger (pointing diagonally +x +y, pad down)
    k = kl; px = Proxies(bench, k); q0 = np.zeros(k.n_q); curl(k, q0, ("middle", "ring", "pinky"), 1.45, np.ones(k.n_q - 6)); q0[k.jidx["thumb_CMC_FE"]] = 0.3
    def lterms(offl, q_prev=None):
        wsh = np.r_[np.zeros(6), np.full(k.n_q - 6, 0.05)]
        t = [Point("index_DP", L_PAD, tuple(WC + [0, 0, offl]), w=1.0), Axis("index_DP", PAD_N, (0, 0, -1), w=0.5), Axis("index_DP", TIP_DIR, (0.7071, 0.7071, 0), w=0.6), Posture(q0, wsh)]
        if q_prev is not None: t.append(Posture(q_prev, 0.2))
        return t
    lvars = list(k.ARM) + FJ(k, ("index",))
    sols = k.solve_multi(q0, lvars, lterms(0.3), ties=DIP_TIES, n_starts=40, seed=5); good = [s for s in sols if s.pos_err < 0.2 and s.axis_err < 25]
    def arc(q0_, upto=96):
        b = k.b("hand_C_MC"); fk = k.fk(q0_); W0 = [fk.point(b, p) for p in POSE_PTS]; q = q0_.copy(); r0 = np.array([WC[1] - O[1], WC[2] + 0.75 - O[2]]); ok = 0; mm = 99.0; gap = 99.0; hb = 99.0
        for deg in range(3, upto + 1, 3):
            a = np.radians(deg); d = np.array([0.0, r0[0] * np.cos(a) - r0[1] * np.sin(a) - r0[0], r0[0] * np.sin(a) + r0[1] * np.cos(a) - r0[1]])
            sol = k.solve(q, k.ARM, [Point("hand_C_MC", p, tuple(w + d), w=3.0) for p, w in zip(POSE_PTS, W0)] + [Posture(q, 0.05)]); q = sol.q
            if sol.pos_err > 0.03 or np.degrees(sol.limit_margin) < 2.0: break
            ok = deg; mm = min(mm, np.degrees(sol.limit_margin)); fk2 = k.fk(q); Pl = np.vstack([v @ fk2.R[b_].T + fk2.p[b_] for b_, v in px.verts.items()])
            inb = (Pl[:, 0] < O[0]) & (Pl[:, 0] > O[0] - 5.0)          # housing block: x from the face to 5 cm behind, +-2.8 cm about the axis
            if inb.any(): hb = min(hb, float(np.maximum(np.abs(Pl[inb, 1] - O[1]), np.abs(Pl[inb, 2] - O[2])).min() - 2.8))
        return ok, mm, hb, q
    cands = []
    for s in sorted(good, key=lambda s: s.axis_err):
        if any(np.abs(s.q - c[1]).max() < 0.05 for c in cands): continue
        ok, mm, hb, _ = arc(s.q); print("   left cand: pos %.2f axis %.0f arc %d deg (min margin %.0f deg, clearance to the housing block %.2f cm) arm %s" % (s.pos_err, s.axis_err, ok, mm, hb, np.round(np.degrees(s.q[:6]))))
        cands.append((ok + mm + 3 * min(hb, 1.0), s.q))
    q = max(cands, key=lambda c: c[0])[1]; offl = 0.3
    for it in range(12):
        for _ in range(3): q = k.solve(q, lvars, lterms(offl, q), ties=DIP_TIES).q
        P = link_pts(k, px, q, ("index_DP", "index_elastomer")); P = P[np.abs(P[:, 0] - WC[0]) < 0.3]; e = (WC[2] + 0.3) - P[:, 2].min(); offl += e      # key pose: 3 mm above the handle
        if abs(e) < 0.003: break
    ok, mm, hb, qe = arc(q)
    P = link_pts(k, px, q, ("index_DP", "index_elastomer")); print("LEFT kept: surface error %.4f, index tip link x %.2f..%.2f y %.2f..%.2f bottom z %.3f (handle top %.3f; bar x %.2f..%.2f), arc %d deg, min margin %.0f deg, housing clearance %.2f cm, arm %s" % (
        e, P[:, 0].min(), P[:, 0].max(), P[:, 1].min(), P[:, 1].max(), P[:, 2].min(), WC[2], O[0] - 100 * M.W_Y1, O[0] - 100 * M.W_Y0, ok, mm, hb, np.round(np.degrees(q[:6]))))
    from yam_kin import exact_gap
    print("   gap between the arms/hands: key poses %.2f cm, left at the end of the arc %.2f cm" % (exact_gap(px, k.fk(q), pxr, fkr), exact_gap(px, k.fk(qe), pxr, fkr)))
    out.update(q_left=q, off_left=offl)
    destination = os.path.join(SP.out("lockpick", "inputs"), "keys.npz")
    np.savez(destination, **out)
    with np.load(os.path.join(SP.task_dir("lockpick"), "keys.npz"), allow_pickle=False) as original:
        if set(original.files) != set(out):
            raise ValueError("Key pose set changed")
        for key, value in out.items():
            np.testing.assert_allclose(value, original[key], rtol=1e-6, atol=1e-7)
    print("Checked regenerated poses", destination)
