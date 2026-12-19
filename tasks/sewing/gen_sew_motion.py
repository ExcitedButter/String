#!/usr/bin/env python
"""Sewing, robot motion (IK only, CPU): both hands follow the plan of sew_common.make_plan.  Each hand, palm up, holds its own half of the
twin-pointed needle between a pad on the index middle phalanx (below) and the thumb pad (above); the needle lies along the index finger,
which points at the cloth.  World coordinates (cm).     python gen_sew_motion.py --out ik_h1 [--plan '{"slack": 0.6}']"""
import argparse, json
from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[2] / "Rendering/bimanual/common"))
from cord_ik import *
import sew_common as S
import swpaths as SP                               # common/ is on sys.path (cord_ik)
ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); ap.add_argument("--plan", default="{}"); a = ap.parse_args()
popt = json.loads(a.plan); S.configure(popt.get("geom")); plan = S.make_plan(**popt); o = plan["options"]; F = len(plan["hold"]); fps = S.FPS; G, O = o["gap"], o["gap_open"]
bench = YamSharpaBench(device="cpu", with_table=False); H = {"R": Hand(bench, "right"), "L": Hand(bench, "left")}
ROT = {"R": np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]], float).T, "L": np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float).T}      # index_MP x toward the cloth, pad normal up
QQ = {}; rep = {}; CROSS = o["grasp"] == "cross"; RN = S.NEEDLE_D / 2


class HandX(Hand):
    """cross grasp: the needle lies ACROSS the index and middle middle phalanges (two rigid supports, the middle finger nearer the cloth) and the
    thumb presses on it between them.  self.o = the thumb's contact point on the needle's lower face, in the index_MP frame."""
    def pose_terms(self, P, R, w=3.0):
        return [Point("index_MP", tuple(self.o + np.array(c, float)), tuple(np.asarray(P) + R @ np.array(c, float)), w=w) for c in POSE_PTS]
    def pinch_frame(self, q):
        fk = self.k.fk(q); R = fk.R[self.MP]; return fk.p[self.MP] + R @ self.o, R
    def top_at(self, q, links, x0, z0, rad=0.3):
        V = self.local_verts(q, lambda n: n in links); s_ = np.hypot(V[:, 0] - x0, V[:, 2] - z0) < rad; return V[s_, 1].max() if s_.any() else np.nan
    def low_at(self, q, x0, z0, rad=0.45):
        V = self.local_verts(q, lambda n: n in ("thumb_DP", "thumb_elastomer")); s_ = np.hypot(V[:, 0] - x0, V[:, 2] - z0) < rad; return V[s_, 1].min() if s_.any() else np.nan
    def thumb_x(self, q, gap, iters=14):
        """thumb joints: its lowest surface over the contact point is `gap` cm above the support plane (mesh-calibrated)"""
        k = self.k; q = q.copy(); off = 0.0
        for it in range(iters):
            fk = k.fk(q); R, p = fk.R[self.MP], fk.p[self.MP]; tgt = p + R @ (self.o + [0, gap + off, 0])
            s_ = k.solve(q, k.THUMB, [Point("thumb_DP", THUMB_GRIP, tuple(tgt), w=1.0), Axis("thumb_DP", PAD_N, tuple(-R[:, 1]), w=0.3), Posture(q, 0.01)]); q = s_.q
            g = self.low_at(q, self.o[0], self.o[2]) - self.o[1]
            if not np.isfinite(g): off -= 0.2; continue
            if abs(g - gap) < 0.002: break
            off += gap - g
        return q, s_, g


if CROSS:
    H = {"R": HandX(bench, "right"), "L": HandX(bench, "left")}; a_ = np.radians(o["yaw"]); ca, sa = np.cos(a_), np.sin(a_)
    UP = 1.0 if o["palm"] == "up" else -1.0          # palm down: the two finger supports are ABOVE the needle and the thumb presses up from below (the slack thread hangs clear of the fingers)
    ROT = {s_: np.c_[xl_, [0, 0, UP], np.cross(xl_, [0, 0, UP])] for s_, xl_ in (("R", np.array([-ca, sa, 0.0])), ("L", np.array([ca, sa, 0.0])))}
    for s in ("R", "L"): assert np.linalg.det(ROT[s]) > 0.99 and abs((ROT[s] @ np.array([0, 0, 1.0]))[0]) > 0     # columns: finger axis (toward the cloth and +y), pad normal up, across
for s in ("R", "L"):
    h = H[s]; Rm = ROT[s]
    if CROSS:
        k = h.k; qb = h.base_q(index_aa=0.0); xi = o["xi"]
        def with_mid(fe, qb=qb, k=k):
            q = qb.copy(); q[k.jidx["middle_MCP_FE"]] = fe; q[k.jidx["middle_PIP"]] = 0.0; q[k.jidx["middle_DIP"]] = 0.0; q[k.jidx["middle_MCP_AA"]] = 0.0; return q
        Vm = h.local_verts(with_mid(0.66), lambda n: n == "middle_MP"); zm = float(np.median(Vm[Vm[:, 1] > Vm[:, 1].max() - 0.05, 2]))
        xm = xi + UP * abs(zm) / np.tan(a_); hi_ = h.top_at(qb, ("index_MP",), xi, 0.0); lo_f, hi_f = 0.3, 1.2
        for _ in range(30):
            mid = 0.5 * (lo_f + hi_f)
            if h.top_at(with_mid(mid), ("middle_MP",), xm, zm) < hi_: lo_f = mid
            else: hi_f = mid
        qb = with_mid(hi_f); hi_ = h.top_at(qb, ("index_MP",), xi, 0.0); hm_ = h.top_at(qb, ("middle_MP",), xm, zm)
        h.o = np.array([0.5 * (xi + xm), hi_, 0.5 * zm]); h.top = hi_
        print(s, "cross grasp: index ridge at local x %.2f z 0, middle ridge at x %.2f z %.2f (MCP flexion %.1f deg), tops %.3f / %.3f cm, thumb point %s; supports %.1f mm apart along the needle" % (
            xi, xm, zm, np.degrees(hi_f), hi_, hm_, np.round(h.o, 2), 10 * abs(zm) / sa), flush=True)
        BASE = RN + o["clr"]; Gc = 2 * RN + o["clr"] - o["over"]; G_ = Gc; gaps = np.linspace(Gc, O, 11); thq = []; q_ = qb
        for g in gaps:
            q_, s_, gm = h.thumb_x(q_, g); thq.append(q_[h.k.THUMB].copy()); assert abs(gm - g) < 0.02, (g, gm, s_.pos_err)
        thq = np.array(thq)
        def hand_q(gap, qb=qb, thq=thq, gaps=gaps, h=h, Gc=Gc):
            gap = Gc + (gap - G) * (O - Gc) / (O - G)                                   # the plan's gap G..O is mapped onto closed..open
            q = qb.copy(); q[h.k.THUMB] = [np.interp(gap, gaps, thq[:, j]) for j in range(5)]; return q
        P_of = lambda c, Rm=Rm, BASE=BASE: np.asarray(c) - BASE * Rm[:, 1]
        # mesh check: which rigid hand parts are inside the needle's box at the grasp (needle centre at -P along world x from the thumb point)
        qg = hand_q(G); Pw = np.zeros(3); sgn = 1.0 if s == "R" else -1.0
        Vall = {n: h.local_verts(qg, lambda m, n=n: m == n) for n in set(h.names.values())}; worst = []
        for n, Vl in Vall.items():
            W = (Vl - h.o) @ Rm.T; xn = W[:, 0] * sgn + o["pinch"]                        # along the needle from its centre (outward positive), world y, z relative to the lower face centre
            hgt = W[:, 2] * UP                                                              # height above the support plane, along the pad normal
            ins = (np.abs(xn) < S.NEEDLE_L / 2) & (np.abs(W[:, 1]) < RN) & (hgt > BASE - RN) & (hgt < BASE + RN)
            if ins.any() and not n.startswith("thumb_DP") and n != "thumb_elastomer": worst.append((n, float((hgt[ins] - (BASE - RN)).max()), int(ins.sum())))
        print(s, "rigid hand vertices inside the needle box at the grasp (link, depth cm above the lower face, count):", worst or "none", flush=True)
    else:
        qb = h.base_q(); h.top = h.mp_top(qb)
        if o["tip_touch"]:
            def tip_h(pip):
                q = h.base_q(index_pip=pip); V = h.local_verts(q, lambda n: n in ("index_DP", "index_elastomer")); sl = np.abs(V[:, 2]) < 0.3
                return V[sl, 1].max() - h.mp_top(q), V[sl][np.argmax(V[sl, 1]), 0]
            lo_, hi_ = 0.0, 0.8
            for _ in range(30):
                mid = 0.5 * (lo_ + hi_)
                if tip_h(mid)[0] < 0: lo_ = mid
                else: hi_ = mid
            qb = h.base_q(index_pip=hi_); h.top = h.mp_top(qb); print(s, "index PIP %.1f deg: fingertip pad top %.3f cm above the phalanx top, at local x %.2f cm" % (np.degrees(hi_), *tip_h(hi_)), flush=True)
        gaps = np.linspace(G, O, 11); thq = []; q_ = qb
        for g in gaps:
            q_, s_, gm = h.thumb_pose(q_, g); thq.append(q_[h.k.THUMB].copy()); assert abs(gm - g) < 0.01, (g, gm)
        thq = np.array(thq)
        def hand_q(gap, qb=qb, thq=thq, gaps=gaps, h=h):
            q = qb.copy(); q[h.k.THUMB] = [np.interp(gap, gaps, thq[:, j]) for j in range(5)]; return q
        BASE = G / 2 if o["base"] is None else o["base"]; P_of = lambda c, Rm=Rm, BASE=BASE: np.asarray(c) - BASE * Rm[:, 1]      # index top this far below the needle axis
    Xs = plan["X" + s]; Gs = plan["G" + s]
    fk_ = next((p for p in plan["phases"] if p["name"] == "push2"), plan["phases"][3])["start"]
    good = h.arm_key(hand_q(Gs[fk_]), P_of(Xs[fk_]), Rm, n_starts=24)
    if not good: raise SystemExit(s + ": no key pose")
    qk = max(good, key=lambda z: z.limit_margin).q; print(s, "key pose: %d feasible, arm deg %s" % (len(good), np.round(np.degrees(qk[:6]))), flush=True)
    Q = np.zeros((F, 28)); Q[fk_] = qk
    for f in range(fk_ + 1, F): Q[f] = h.arm_track(Q[f - 1], hand_q(Gs[f]), P_of(Xs[f]), Rm).q
    for f in range(fk_ - 1, -1, -1): Q[f] = h.arm_track(Q[f + 1], hand_q(Gs[f]), P_of(Xs[f]), Rm).q
    QQ[s] = Q
    # diagnostics by FK and the link meshes
    perr = np.full(F, np.nan); table = np.full(F, np.nan); cloth = np.full(F, np.nan)
    for f in range(0, F, 4):
        fk = h.k.fk(Q[f]); Pp, Rr = h.pinch_frame(Q[f]); perr[f] = max(np.linalg.norm(Pp - P_of(Xs[f])), 6 * np.abs(Rr - Rm).max())
        M = np.vstack([v[::3] @ fk.R[b].T + fk.p[b] for b, v in h.px.verts.items() if b >= h.k.b("link2")]); table[f] = M[:, 2].min()
        inp = (M[:, 1] > S.A_Y[0]) & (M[:, 1] < S.B_Y[1]) & (M[:, 2] < S.P_Z[1]); cloth[f] = (M[inp, 0] * (1 if s == "R" else -1)).min() if inp.any() else np.nan
    vel = np.abs(np.diff(Q, axis=0)) * fps; lim = np.minimum(Q - h.k.lo, h.k.hi - Q)
    for p in plan["phases"]:
        sl = slice(p["start"], p["end"] + 1)
        print("%s %-8s f %4d-%-4d pose err %.3f cm  lowest %5.1f cm  robot to the cloth plane %5.2f cm  arm rate %.2f rad/s  arm margin %5.1f deg" % (
            s, p["name"], p["start"], p["end"], np.nanmax(perr[sl]) if np.isfinite(perr[sl]).any() else np.nan, np.nanmin(table[sl]) if np.isfinite(table[sl]).any() else np.nan,
            np.nanmin(cloth[sl]) if np.isfinite(cloth[sl]).any() else np.nan, vel[max(p["start"] - 1, 0):p["end"], :6].max(), np.degrees(lim[sl, :6].min())), flush=True)
    rep[s] = dict(pose_err_max=float(np.nanmax(perr)), cloth_min=float(np.nanmin(cloth)), table_min=float(np.nanmin(table)), rate_max=float(vel[:, :6].max()), margin_min_deg=float(np.degrees(lim[:, :6].min())))
print(json.dumps(rep))
joint_q = np.zeros((F, 56)); joint_q[:, :28] = QQ["L"]; joint_q[:, 28:] = QQ["R"]
body_q = np.zeros((F, bench.model.body_count, 7), dtype=np.float32)
for f in range(F):
    bench.joint_q[:] = joint_q[f]; body_q[f] = np.asarray(bench._fk())
names = ["left_" + n for n in H["L"].k.joint_names] + ["right_" + n for n in H["R"].k.joint_names]; ph = plan["phases"]
scene = dict(units="cm", plan_options={k: (list(v) if isinstance(v, tuple) else v) for k, v in o.items()}, PX=PX, grasp_link="index_MP", top_right=H["R"].top, top_left=H["L"].top, report=rep, right_phases=ph, left_phases=ph)
out = os.path.join(SP.out("sewing"), a.out); os.makedirs(out, exist_ok=True); nanF = np.full(F, np.nan)
np.savez_compressed(os.path.join(out, "motion.npz"), joint_q=joint_q, fps=float(fps), phase_names=np.array([p["name"] for p in ph]), phase_start=np.array([p["start"] for p in ph]), phase_end=np.array([p["end"] for p in ph]),
                    joint_names=np.array(names), body_q=body_q, body_names=np.array(bench.body_labels), target_left=np.c_[plan["XL"], np.full((F, 3), np.nan), np.zeros(F)], target_right=np.c_[plan["XR"], np.full((F, 3), np.nan), np.zeros(F)],
                    table_exact_cm=nanF, arm_gap_cm=nanF, arm_gap_exact_cm=nanF, thumb_finger_gap_cm=plan["GR"], scene=json.dumps(scene))
print("wrote", os.path.join(out, "motion.npz"), F, "frames")
