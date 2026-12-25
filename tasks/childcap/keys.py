"""Key poses of the two hands (CPU IK, run once; results cached in keys.npz).
RIGHT (cap hand): thumb at 270 deg (robot side) and index / middle at 270 +- 160 deg on the outer cap's skirt, hand from above;
among the collision-free candidates the one with the widest rotation range about the cap axis is kept.
LEFT (bottle hand): thumb on the bottle flat facing 240 deg, index over middle on the opposite flat (60 deg)."""
import os; os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")
import sys, numpy as np
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[2]))
from String_World import paths as SP
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool")]
from robot_scene import YamSharpaBench
from yam_kin import ArmKin, Proxies, Point, Posture, Above, Axis
from hand_points import THUMB_GRIP, PAD_N, FINGER_TIP
import cap_mesh as M
BX, BY = 0.0, 32.0
ZG = 100 * M.Z_OP1 - 0.9; ZT = 100 * M.Z_OP1; RO = 100 * M.R_OUT; RBOT = 100 * M.AF / 2; ZL = 4.5; DZL = 1.1
A_R = dict(thumb=270.0, index=270.0 + 160.0, middle=270.0 - 160.0)
A_L = dict(thumb=240.0, index=60.0, middle=60.0); Z_L = dict(thumb=ZL, index=ZL + DZL, middle=ZL - DZL)
POSE_PTS = [(0, 0, 0), (6, 0, 0), (0, 6, 0), (0, 0, 6)]
def e_r(a): return np.array([np.cos(np.radians(a)), np.sin(np.radians(a)), 0.0])
def rotz(a): c, s = np.cos(a), np.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
FJN = lambda k, fs: list(k.THUMB) + [k.jidx[f + "_" + j] for f in fs for j in ("MCP_FE", "MCP_AA", "PIP")]

if __name__ == "__main__":
    np.set_printoptions(precision=2, suppress=True, linewidth=220)
    bench = YamSharpaBench(device="cpu", with_table=False); out = {}
    # ------------------------------------------------ right
    k = ArmKin(bench, "right"); px = Proxies(bench, k); names = {b: k.names[b].split("/")[-1] for b in px.verts}; C = np.array([BX, BY, ZG])
    q0 = np.zeros(k.n_q); tp = dict(thumb=THUMB_GRIP, index=FINGER_TIP, middle=FINGER_TIP)
    terms = [Axis("hand_wrist", (0, 0, 1), (0, 0, -1), w=0.5), Posture(q0, 0.005)]
    for f, a in A_R.items(): terms += [Point(f + "_DP", tp[f], tuple(C + RO * e_r(a)), w=1.0), Axis(f + "_DP", PAD_N, tuple(-e_r(a)), w=0.3)]
    sols = [s for s in k.solve_multi(q0, list(k.ARM) + FJN(k, ("index", "middle")), terms, n_starts=40, seed=1) if s.pos_err < 0.1]
    def clear_r(q):
        fk = k.fk(q); worst = 99
        for b, v in px.verts.items():
            if any(names[b].startswith(t) for t in ("thumb_DP", "thumb_el", "index_DP", "index_el", "middle_DP", "middle_el")): continue
            W = v @ fk.R[b].T + fk.p[b]; r = np.hypot(W[:, 0] - BX, W[:, 1] - BY); below = W[:, 2] < ZT + 0.3
            if below.any() and r[below].min() - RO < worst: worst = r[below].min() - RO; clear_r.who = names[b]
        return worst
    def rot_range(q0_):
        b = k.b("hand_C_MC"); fk = k.fk(q0_); W0 = [fk.point(b, p) for p in POSE_PTS]; lim = {}
        for sgn in (1, -1):
            q = q0_.copy(); lim[sgn] = 0
            for deg in range(5, 181, 5):
                R = rotz(np.radians(sgn * deg)); s = k.solve(q, k.ARM, [Point("hand_C_MC", p, tuple(C + R @ (w - C)), w=3.0) for p, w in zip(POSE_PTS, W0)] + [Posture(q, 0.05)]); q = s.q
                if s.pos_err > 0.02 or np.degrees(s.limit_margin) < 2.0: break
                lim[sgn] = sgn * deg
        return lim[-1], lim[1]
    best = None; seen = []
    for s in sorted(sols, key=lambda s: s.axis_err):
        if any(np.abs(s.q - t).max() < 0.05 for t in seen): continue
        seen.append(s.q); cl = clear_r(s.q)
        print("  right raw: axis_err %.0f clear %.2f (%s)" % (s.axis_err, cl, clear_r.who))
        if cl < 0.25: continue
        lo, hi = rot_range(s.q); fk = k.fk(s.q)
        print("right candidate: axis_err %.0f clear %.1f cm rotation range %d..%d deg hand z %s arm %s" % (s.axis_err, cl, lo, hi, fk.R[k.b("hand_wrist")][:, 2], np.round(np.degrees(s.q[:6]))))
        if best is None or hi - lo > best[1] - best[0] + 5: best = (lo, hi, s.q)
    out.update(q_right=best[2], rot_lo=best[0], rot_hi=best[1]); print("RIGHT kept: range %d..%d" % best[:2])
    # ------------------------------------------------ left
    k = ArmKin(bench, "left"); px = Proxies(bench, k); names = {b: k.names[b].split("/")[-1] for b in px.verts}
    q0 = np.zeros(k.n_q); terms = [Posture(q0, 0.005)]
    for f, a in A_L.items(): terms += [Point(f + "_DP", tp[f], tuple(np.array([BX, BY, Z_L[f]]) + RBOT * e_r(a)), w=1.0), Axis(f + "_DP", PAD_N, tuple(-e_r(a)), w=0.3)]
    sols = [s for s in k.solve_multi(q0, list(k.ARM) + FJN(k, ("index", "middle")), terms, n_starts=40, seed=1) if s.pos_err < 0.1]
    def clear_l(q):
        fk = k.fk(q); worst = 99; low = 99
        for b, v in px.verts.items():
            if names[b] in ("base", "link1", "link2", "link3", "link4", "link5"): continue
            W = v @ fk.R[b].T + fk.p[b]; low = min(low, W[:, 2].min())
            if any(names[b].startswith(t) for t in ("thumb_DP", "thumb_el", "index_DP", "index_el", "middle_DP", "middle_el")): continue
            r = np.hypot(W[:, 0] - BX, W[:, 1] - BY); below = W[:, 2] < 100 * M.Z_BODY + 0.3
            d = r - 100 * M.octagon_r(np.arctan2(W[:, 1] - BY, W[:, 0] - BX))
            if below.any() and d[below].min() < worst: worst = d[below].min(); clear_l.who = names[b]
        return worst, low
    best = None; seen = []
    for s in sorted(sols, key=lambda s: s.axis_err):
        if any(np.abs(s.q - t).max() < 0.05 for t in seen): continue
        seen.append(s.q); cl, low = clear_l(s.q); fk = k.fk(s.q)
        print("left candidate (%s): axis_err %.0f clear %.2f cm lowest %.1f cm margin %.1f deg hand z %s arm %s" % (clear_l.who, s.axis_err, cl, low, np.degrees(s.limit_margin), fk.R[k.b("hand_wrist")][:, 2], np.round(np.degrees(s.q[:6]))))
        sc = min(cl, low - 0.5, 1.0) - 0.01 * s.axis_err
        if best is None or sc > best[0]: best = (sc, s.q)
    out.update(q_left=best[1]); print("LEFT kept score %.2f" % best[0])
    destination = os.path.join(SP.out("childcap", "inputs"), "keys.npz")
    np.savez(destination, **out)
    with np.load(os.path.join(SP.task_dir("childcap"), "keys.npz"), allow_pickle=False) as original:
        if set(original.files) != set(out):
            raise ValueError("Key pose set changed")
        for key, value in out.items():
            np.testing.assert_allclose(value, original[key], rtol=1e-6, atol=1e-7)
    print("Checked regenerated poses", destination)
