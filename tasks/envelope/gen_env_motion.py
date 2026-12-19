#!/usr/bin/env python
"""Letter into an envelope: joint trajectory of the two YAM arms with Sharpa hands, by IK (new research script outside the
repository, built on the repository's tool/ik; modelled on the Jenga generator).

The envelope stands on its closed long edge with the mouth up (env_common.py). LEFT hand: the index finger, pointing +x and
pitched down, dips into the mouth behind the front lip and pulls the lip toward the robot (-y): the mouth gapes. RIGHT hand:
holds the letter (hanging in the x-z plane) near its top edge between the index + middle fingers (robot side) and the thumb
(far side), lowers it into the mouth, opens the thumb (the letter drops), and withdraws upward. Then the left finger lets the
lip go and leaves.

    python gen_env_motion.py --out ik_v1
"""
import argparse, json, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool"), os.path.dirname(os.path.abspath(__file__))]
import gen_harp_motion as G
from robot_scene import YamSharpaBench
from yam_kin import Above, ArmKin, Axis, Point, Posture, hand_mirror_signs, exact_gap
from hand_points import FINGER_TIP, THUMB_GRIP, TIP_DIR, PAD_N, DIP_TIES, FINGERS, CAP, PALM, minjerk, cruise
import env_common as C

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True); ap.add_argument("--fps", type=float, default=50.0)
ap.add_argument("--pitch", type=float, default=35.0, help="deg the left index points below horizontal")
ap.add_argument("--tip-x", type=float, default=-5.5, help="cm: world x of the left index pad point")
ap.add_argument("--dip", type=float, default=1.7, help="cm the lowest point of the left index goes below the lip")
ap.add_argument("--behind", type=float, default=0.2, help="cm the left index's front surface starts behind the flared lip's edge")
ap.add_argument("--pull", type=float, default=2.5, help="cm the left index pulls the front lip toward the robot")
ap.add_argument("--park", type=float, default=4.5, help="cm above the dipped position where the left index waits")
ap.add_argument("--grip-tip", type=float, default=-7.0, help="cm: task-frame x of the right fingertips' pad points (world x = minus this): the letter is held near its right end, so that the curled ring and little fingers and the palm stay beyond the letter's and the envelope's right edge")
ap.add_argument("--grip-below", type=float, default=1.2, help="cm the pinch centre is below the letter's top edge")
ap.add_argument("--thumb-back", type=float, default=1.9); ap.add_argument("--clear", type=float, default=0.12, help="cm the rigid finger surfaces keep from the letter plane (the soft pads fill it)")
ap.add_argument("--press", type=float, default=0.02, help="cm each soft pad is pressed into the letter's contact surface"); ap.add_argument("--open", type=float, default=1.2)
ap.add_argument("--stop-above", type=float, default=3.8, help="cm the letter's top edge is above the lip when the thumb opens")
ap.add_argument("--speed", type=float, default=4.0, help="cm/s lowering speed"); ap.add_argument("--rise", type=float, default=7.0)
ap.add_argument("--pre-gap", type=float, default=0.08); ap.add_argument("--t-lead", type=float, default=0.6); ap.add_argument("--t-free", type=float, default=0.5, help="s after which the letter's grip patch is no longer prescribed")
ap.add_argument("--t-align", type=float, default=1.0); ap.add_argument("--t-desc", type=float, default=1.0); ap.add_argument("--t-pull", type=float, default=1.0); ap.add_argument("--t-open", type=float, default=0.5)
ap.add_argument("--t-fall", type=float, default=0.9); ap.add_argument("--t-rise", type=float, default=1.4); ap.add_argument("--t-back", type=float, default=0.8); ap.add_argument("--t-up", type=float, default=1.5)
ap.add_argument("--tail", type=float, default=1.5); ap.add_argument("--curl-rest", type=float, default=1.5); ap.add_argument("--tilt", type=float, default=-90.0, help="deg: -90 = the fingers behind the letter (+y), pads facing the robot, the thumb in front")
ap.add_argument("--keys-only", action="store_true")
ap.add_argument("--fc", action="store_true", help="no pads: the rigid index + middle are commanded to just touch the letter (--touch from its mid-plane), the thumb (a force-controlled link in the scene) is commanded --over past the plane")
ap.add_argument("--touch", type=float, default=0.035, help="cm: rigid finger surfaces from the letter's mid-plane when closed (contact starts at half thickness + d_hat = 0.035)")
ap.add_argument("--over", type=float, default=0.25, help="cm the thumb's surface is commanded past the letter's mid-plane")
a = ap.parse_args()
cm = 100.0; YL, ZLIP = C.LETTER_Y * cm, C.ZL * cm; fps = a.fps
pt = np.radians(a.pitch)
AL = argparse.Namespace(w_tip=0.6, w_pad=0.6, w_shape=0.02, elbow_x=15.0, wrist_x=10.0, thumb_clear=0.0, table_gap=1.0, board_gap=0.0, curl_ready=0.1, curl_rest=a.curl_rest,
                        thumb=[0.2, 0.2, 0.3], starts=24, margin_deg=8.0, w_anchor=0.2, w_hold=0.2, tip_dir=[np.cos(pt), 0.0, -np.sin(pt)], pad_dir_vec=[0.0, -1.0, 0.0])
AR = argparse.Namespace(**{**vars(AL), "tip_dir": [1.0, 0.0, 0.0]})
bench = YamSharpaBench(device="cpu", with_table=False)
signs = hand_mirror_signs(ArmKin(bench, "left"), ArmKin(bench, "right"))
HL = G.HarpHand(bench, "left", AL, None); HR = G.HarpHand(bench, "right", AR, None, signs)
Y_I, Y_M = 1.02, -1.03
OFF = np.zeros(4)        # right pinch: offsets (cm) of the index, middle, thumb targets along the pad normal, then the fingers' yaw correction (rad)


def link_points(hd, q, links, task=True):
    k = hd.kin; fk = k.fk(q)
    P = np.vstack([v @ fk.R[b].T + fk.p[b] for b, v in hd.px.verts.items() if k.names[b].split("/")[-1] in links])
    return hd.world(P) if (hd.right and task) else P


# ---- right hand: the pinch on the letter (task frame = the left hand's frame; world x = -task x) ----------------------------------
def pinch_vars(hd):
    k = hd.kin
    return list(k.ARM) + list(k.THUMB) + [k.jidx[f + j] for f in ("index", "middle") for j in ("_MCP_FE", "_MCP_AA", "_PIP")]


def pinch_shape(hd):
    q = np.zeros(hd.kin.n_q)
    for f in ("ring", "pinky"): hd.set_curl(q, f, a.curl_rest)
    return q


def grasp_points(Cc, d_f, d_t):
    """Cc = (fingertip pad x, letter plane y, pinch centre z). Fingers d_f in front of the plane (robot side for tilt +90), thumb d_t behind."""
    tl = np.radians(a.tilt); cs, sn = np.cos(tl), np.sin(tl); c0 = np.array([0.0, Cc[1], Cc[2]])
    Rx = np.array([[1, 0, 0], [0, cs, -sn], [0, sn, cs]]).T
    rot = lambda p: c0 + Rx @ (np.array(p) - c0)
    I = rot([Cc[0], Cc[1] + Y_I, Cc[2] - d_f]); Mi = rot([Cc[0], Cc[1] + Y_M, Cc[2] - d_f]); Tm = rot([Cc[0] - a.thumb_back, Cc[1], Cc[2] + d_t])
    return I, Mi, Tm, Rx @ np.array([0.0, 0.0, 1.0])


def pinch_terms(hd, Cc, d_t, q_prev=None, w_anchor=0.2, d_f=None):
    k = hd.kin; I, Mi, Tm, n = grasp_points(Cc, a.clear if d_f is None else d_f, d_t); o = OFF
    tipd = np.cos(o[3]) * np.array([1.0, 0, 0]) + np.sin(o[3]) * n
    I = I + o[0] * n; Mi = Mi + o[1] * n; Tm = Tm + o[2] * n
    wsh = np.r_[np.zeros(6), np.full(k.n_q - 6, 0.02)]
    for f in ("index", "middle"): wsh[k.jidx[f + "_PIP"]] = 0.3; wsh[k.jidx[f + "_MCP_AA"]] = 0.3
    t = [Point("index_DP", FINGER_TIP, tuple(hd.world(I)), w=1.0), Point("middle_DP", FINGER_TIP, tuple(hd.world(Mi)), w=1.0),
         Point("thumb_DP", THUMB_GRIP, tuple(hd.world(Tm)), w=1.0),
         Axis("index_DP", PAD_N, tuple(hd.world(n)), w=0.5), Axis("middle_DP", PAD_N, tuple(hd.world(n)), w=0.5),
         Axis("index_DP", TIP_DIR, tuple(hd.world(tipd)), w=1.0), Axis("middle_DP", TIP_DIR, tuple(hd.world(tipd)), w=1.0), Axis("thumb_DP", PAD_N, tuple(hd.world(-n)), w=0.15), Posture(pinch_shape(hd), wsh)]
    for f in FINGERS: t += [Above(f + "_DP", c, (0, 0, 1), 1.0, w=5.0) for c in CAP]
    t += [Above("hand_C_MC", c, (0, 0, 1), 1.0, w=5.0) for c in PALM]
    if q_prev is not None: t.append(Posture(q_prev, w_anchor))
    return t


def surfaces(hd, q, Cc):
    """Signed distances (cm) of the real surfaces from the letter plane along the pad normal n (fingers: negative side; thumb: positive)."""
    _, _, _, n = grasp_points(Cc, 0, 0); res = {}
    for f in ("index", "middle"):
        P = link_points(hd, q, (f + "_DP", f + "_elastomer")); s = (P - np.array([0, Cc[1], Cc[2]])) @ n
        res[f] = s.max(); res[f + "_tip"] = s[P[:, 0] > Cc[0] - 0.9].max(); res[f + "_base"] = s[P[:, 0] < Cc[0] - 1.5].max()
    P = link_points(hd, q, ("thumb_DP", "thumb_elastomer")); res["thumb"] = ((P - np.array([0, Cc[1], Cc[2]])) @ n).min()
    return res


def calibrate(hd, Cc, q_near):
    global OFF
    k = hd.kin; OFF = np.zeros(4); q = q_near.copy()
    for it in range(14):
        for _ in range(3): q = k.solve(q, pinch_vars(hd), pinch_terms(hd, Cc, a.clear, q), ties=DIP_TIES).q
        s = surfaces(hd, q, Cc)
        e = [-a.clear - s["index"], -a.clear - s["middle"], a.clear - s["thumb"]]
        sl = np.mean([(s[f + "_tip"] - s[f + "_base"]) / 1.5 for f in ("index", "middle")])
        OFF = OFF + np.array(e + [-0.7 * sl])
        if np.abs(e).max() < 0.003 and abs(sl) * 2.0 < 0.01: break
    print("  right pinch calibrated: surface errors index %.3f middle %.3f thumb %.3f cm, pad slope %.3f cm over 2 cm, %d rounds; offsets %s yaw %.2f deg" % (*e, sl * 2.0, it + 1, np.round(OFF[:3], 2), np.degrees(OFF[3])))
    return q


def pinch_key(hd, Cc, q_near, label):
    k = hd.kin; q0 = q_near.copy()
    for f in ("ring", "pinky"): hd.set_curl(q0, f, a.curl_rest)
    for f in ("index", "middle"): hd.set_curl(q0, f, 0.05)
    sols = k.solve_multi(q0, pinch_vars(hd), pinch_terms(hd, Cc, a.clear), ties=DIP_TIES, n_starts=40, seed=3)
    good = [s for s in sols if s.pos_err < 0.3 and s.hinge < 0.1 and s.axis_err < 35]
    if not good:
        bb = min(sols, key=lambda s: s.pos_err); raise SystemExit("%s: no feasible grasp pose (best pos %.2f cm axis %.0f deg)" % (label, bb.pos_err, bb.axis_err))
    s = min(good, key=lambda s: np.abs(s.q[:6] - q_near[:6]).sum() + 0.05 * s.axis_err + 5.0 * max(0.0, np.radians(12) - s.limit_margin)); q = s.q
    for _ in range(40):
        qn = k.solve(q, pinch_vars(hd), pinch_terms(hd, Cc, a.clear, q), ties=DIP_TIES).q
        if np.abs(qn - q).max() < 1e-6: break
        q = qn
    r = k.report(q, pinch_terms(hd, Cc, a.clear), pinch_vars(hd))
    print("%s: %d/%d feasible; pos %.2f cm axis %.0f deg margin %.0f deg; arm %s" % (label, len(good), len(sols), r.pos_err, r.axis_err, np.degrees(r.limit_margin), np.round(np.degrees(q[:6]))))
    return q


# ---- key poses --------------------------------------------------------------------------------------------------------------------
y_front_plan = (C.Y_FRONT - C.FLARE) * cm + a.behind                     # the left index's front surface (min y below the lip level)
T_in = np.array([a.tip_x, y_front_plan + 0.2, ZLIP - a.dip + 0.9])       # first guess of the pad-point target; corrected by the mesh below
qL = HL.key_pose(T_in, "left index, in the mouth")
for it in range(6):
    P = link_points(HL, qL, ("index_DP", "index_elastomer", "index_MP")); below = P[P[:, 2] < ZLIP]
    e = np.array([0.0, y_front_plan - below[:, 1].min(), (ZLIP - a.dip) - P[:, 2].min()]); T_in = T_in + e
    for _ in range(30): qL = HL.track(T_in, qL)
    if np.abs(e).max() < 0.005: break
P = link_points(HL, qL, ("index_DP", "index_elastomer", "index_MP", "index_PP")); below = P[P[:, 2] < ZLIP]
print("  left index in the mouth: pad target %s; below the lip: x %.1f..%.1f, y %.2f..%.2f (lip edge at %.2f, back sheet %.2f), lowest z %.2f (lip %.2f); err %.3f cm" % (
    np.round(T_in, 2), below[:, 0].min(), below[:, 0].max(), below[:, 1].min(), below[:, 1].max(), (C.Y_FRONT - C.FLARE) * cm, C.Y_BACK * cm, P[:, 2].min(), ZLIP, np.abs(e).max()))
Pall = np.vstack([v @ HL.kin.fk(qL).R[b].T + HL.kin.fk(qL).p[b] for b, v in HL.px.verts.items()])
seam = Pall[(Pall[:, 0] < -C.W / 2 * cm + 1.0) & (np.abs(Pall[:, 1] - YL) < 3.0)]
print("  left hand near the envelope's left seam (x < %.1f, |y - yc| < 3): lowest z %.2f (lip %.2f)" % (-C.W / 2 * cm + 1.0, seam[:, 2].min() if len(seam) else np.nan, ZLIP))
finger_back_y = below[:, 1].max()
T_open = T_in - [0, a.pull, 0]; T_park = T_in + [0, 0, a.park]

HR.palm_axes = None
zc0 = (C.LETTER_Z0 + C.LH) * cm - a.grip_below; zc1 = ZLIP + a.stop_above - a.grip_below
C0 = np.array([a.grip_tip, YL, zc0]); C1 = np.array([a.grip_tip, YL, zc1]); Cm = 0.5 * (C0 + C1); Cw = C0 + [0, C.LETTER_DY0 * cm, 0]      # Cw: where the letter waits, behind the insertion plane
q_seed = HR.key_pose(np.array([a.grip_tip - 3.0, YL - 1.0, Cm[2]]), "right hand seed (poke pose)")
qR = pinch_key(HR, Cm, q_seed, "right pinch (uncalibrated, mid height)")
qR = calibrate(HR, Cm, qR)
s = surfaces(HR, qR, Cm); print("  surfaces from the letter plane: index %.3f middle %.3f thumb %.3f cm" % (s["index"], s["middle"], s["thumb"]))


def pinch_track_to(q, Ca, Cb, da, db, T, prof, fa=None, fb=None):
    n = max(int(round(T * fps)), 1); qs = []; fa = a.clear if fa is None else fa; fb = a.clear if fb is None else fb
    for i in range(1, n + 1):
        u = prof(i / n); Cc = Ca + u * (Cb - Ca); d = da + u * (db - da)
        q = HR.kin.solve(q.copy(), pinch_vars(HR), pinch_terms(HR, Cc, d, q, 0.2, fa + u * (fb - fa)), ties=DIP_TIES).q; qs.append(q.copy())
    return q, qs


qR0, _ = pinch_track_to(qR, Cm, C0, a.clear, a.clear, 1.0, minjerk); qR0, _ = pinch_track_to(qR0, C0, Cw, a.clear, a.clear, 0.6, minjerk)
for _ in range(30): qR0 = HR.kin.solve(qR0.copy(), pinch_vars(HR), pinch_terms(HR, Cw, a.clear, qR0, 0.2), ties=DIP_TIES).q
s0 = surfaces(HR, qR0, Cw); print("  at the start height: index %.3f middle %.3f thumb %.3f cm; arm %s" % (s0["index"], s0["middle"], s0["thumb"], np.round(np.degrees(qR0[:6]))))
lowR = lambda q: np.vstack([v @ HR.kin.fk(q).R[b].T + HR.kin.fk(q).p[b] for b, v in HR.px.verts.items() if HR.kin.names[b].split("/")[-1].split("_")[0] in ("index", "middle", "thumb", "ring", "pinky", "hand")])[:, 2].min()
if a.keys_only:
    q1, _ = pinch_track_to(qR, Cm, C1, a.clear, a.clear, 1.0, minjerk); s1 = surfaces(HR, q1, C1)
    print("  at the release height: index %.3f middle %.3f thumb %.3f cm; lowest hand point z %.2f (lip %.2f); arm %s" % (s1["index"], s1["middle"], s1["thumb"], lowR(q1), ZLIP, np.round(np.degrees(q1[:6]))))
    fl, fr = HL.kin.fk(qL), HR.kin.fk(q1); print("  hand-to-hand mesh gap at the release pose: %.2f cm" % exact_gap(HL.px, fl, HR.px, fr)); raise SystemExit

# ---- the schedule -----------------------------------------------------------------------------------------------------------------
Q = {"L": [], "R": []}; phases = {"L": [], "R": []}


def emit(h, name, qs):
    f0 = len(Q[h]); Q[h] += [q.copy() for q in qs]
    if len(qs): phases[h].append(dict(name=name, start=f0, end=len(Q[h]) - 1))


def left_track(name, P0, P1, T, prof, q):
    n = max(int(round(T * fps)), 1); qs = []
    for i in range(1, n + 1): q = HL.track(P0 + prof(i / n) * (P1 - P0), q.copy()); qs.append(q.copy())
    emit("L", name, qs); return q


qLp = qL.copy()
for i in range(1, 41): qLp = HL.track(T_in + (i / 40) * (T_park - T_in), qLp.copy())
nlead = int(round(a.t_lead * fps))
emit("L", "lead", [qLp] * nlead)
# the right hand starts with its pads --pre-gap clear of the letter (no contact in the first state) and closes on it; the letter's grip patch is held in place meanwhile
DF, DT = (a.touch, -a.over) if a.fc else (a.clear, a.clear)          # closed grasp: finger and thumb surface distances from the letter's mid-plane
pg = DF + a.pre_gap; qRp, _ = pinch_track_to(qR0, Cw, Cw, a.clear, pg, 0.4, minjerk, a.clear, pg)
emit("R", "pre", [qRp] * 3); qR0, qs = pinch_track_to(qRp, Cw, Cw, pg, DT, 0.3, cruise, pg, DF); emit("R", "close", qs); f_closed = len(Q["R"]) - 1
assert f_closed < int(round(a.t_free * fps)) <= nlead, "the grip patch must be freed after the pads have closed and before the hand moves"
emit("R", "lead", [qR0] * (nlead - len(Q["R"])))
q = left_track("descend", T_park, T_in, a.t_desc, minjerk, qLp)
q = left_track("pull", T_in, T_open, a.t_pull, cruise, q); qL_open = q.copy()
f_open = len(Q["L"])
Pl = np.vstack([v @ HL.kin.fk(qL_open).R[b].T + HL.kin.fk(qL_open).p[b] for b, v in HL.px.verts.items()]); inx = Pl[(Pl[:, 0] > -C.LW / 2 * cm - 0.5) & (Pl[:, 2] > ZLIP - 9.0)]
print("  left hand with the mouth open: largest y within the letter's x range %.2f cm (the letter's plane %.2f): clearance %.2f cm" % (inx[:, 1].max(), YL, YL - inx[:, 1].max()))
emit("R", "hold", [qR0] * (f_open + int(round(0.2 * fps)) - len(Q["R"])))
f_low0 = len(Q["R"])
qr, qs = pinch_track_to(qR0, Cw, C0, DT, DT, a.t_align, minjerk, DF, DF); emit("R", "align", qs)
f_low0 = len(Q["R"])
qr, qs = pinch_track_to(qr, C0, C1, DT, DT, (zc0 - zc1) / a.speed, cruise, DF, DF); emit("R", "lower", qs)
f_low1 = len(Q["R"])
qr, qs = pinch_track_to(qr, C1, C1, DT, DT, 0.3, cruise, DF, DF); emit("R", "settle", qs)
f_release = len(Q["R"])
qr, qs = pinch_track_to(qr, C1, C1, DT, a.open, a.t_open, cruise, DF, DF); emit("R", "open", qs)
emit("R", "wait", [qr] * int(round(a.t_fall * fps)))
C2 = C1 + [0, 0, a.rise]
qr, qs = pinch_track_to(qr, C1, C2, a.open, a.open, a.t_rise, minjerk, DF, DF); emit("R", "rise", qs)
f_back = len(Q["R"]) - int(round(0.5 * a.t_rise * fps))
emit("L", "hold_open", [qL_open] * (f_back - len(Q["L"])))
# the finger leaves straight up from the open position (going back first wedges the letter against the back sheet); the lip slides off it
q = left_track("up", T_open, T_open + [0, 0, a.park], a.t_up, cruise, qL_open)
f_out = len(Q["L"])
F = max(len(Q["L"]), len(Q["R"])) + int(round(a.tail * fps))
for h, qq in (("L", q), ("R", qr)):
    if F > len(Q[h]): emit(h, "tail", [qq] * (F - len(Q[h])))
joint_q = np.zeros((F, 56)); joint_q[:, :28] = np.array(Q["L"]); joint_q[:, 28:] = np.array(Q["R"])
print("%d frames = %.1f s; f_open %d f_low0 %d f_low1 %d f_release %d f_back %d f_out %d" % (F, F / fps, f_open, f_low0, f_low1, f_release, f_back, f_out))

# ---- diagnostics ------------------------------------------------------------------------------------------------------------------
kL, kR = HL.kin, HR.kin; pl, pr = HL.px, HR.px
table = np.full(F, np.nan); gap_x = np.full(F, np.nan)
for f in range(0, F, 2):
    fl, fr = kL.fk(joint_q[f, :28]), kR.fk(joint_q[f, 28:]); table[f] = min(pl.exact_table(fl), pr.exact_table(fr))
    if f % 10 == 0: gap_x[f] = exact_gap(pl, fl, pr, fr)
vel = np.abs(np.diff(joint_q, axis=0)) * fps
lo = np.concatenate([kL.lo, kR.lo]); hi = np.concatenate([kL.hi, kR.hi]); lim = np.minimum(joint_q - lo, hi - joint_q)
for h in "LR":
    cols = np.r_[0:6] if h == "L" else np.r_[28:34]
    for p in phases[h]:
        if p["name"] in ("hold", "lead", "tail", "wait", "hold_open"): continue
        sl = slice(p["start"], p["end"] + 1)
        print("%s %-8s %5d-%-5d table %5.1f cm  hand gap %5.2f cm  arm rad/s %.2f  arm margin %5.1f deg" % (h, p["name"], p["start"], p["end"], np.nanmin(table[sl]), np.nanmin(gap_x[sl]) if np.isfinite(gap_x[sl]).any() else np.nan,
              vel[max(p["start"] - 1, 0):p["end"], cols].max(), np.degrees(lim[sl][:, cols].min())))
print("lowest table clearance %.2f cm; smallest hand-to-hand gap %.2f cm; peak joint rate %.2f rad/s; right hand lowest point at release z %.2f (lip %.2f)" % (np.nanmin(table), np.nanmin(gap_x), vel.max(), lowR(joint_q[f_release, 28:]), ZLIP))

body_q = np.zeros((F, bench.model.body_count, 7), dtype=np.float32)
for f in range(F):
    bench.joint_q[:] = joint_q[f]; body_q[f] = np.asarray(bench._fk())
names = ["left_" + n for n in kL.joint_names] + ["right_" + n for n in kR.joint_names]
YW = YL + C.LETTER_DY0 * cm
face = (C.T_LET / 2 + 2e-4) * cm - a.press                    # the pads' free faces: this far from the letter's mid-plane (contact starts at half thickness + d_hat)
wx = lambda x: -x                                             # right hand: task x -> world x
Ip, Mp, _, n_pad = grasp_points(C0 - [1.3, 0, 0], 0.0, 0.0); _, _, Tp, _ = grasp_points(C0, 0.0, 0.0); sf = int(np.sign(-n_pad[1]))      # fingers on the +y side when their pads face -y
pads = [dict(name="index", link="right_index_DP", center_cm=[wx(Ip[0]), YW, Ip[2]], size_cm=[2.2, 1.4], side=sf, face_cm=face, frame=f_closed),
        dict(name="middle", link="right_middle_DP", center_cm=[wx(Mp[0]), YW, Mp[2]], size_cm=[2.2, 1.4], side=sf, face_cm=face, frame=f_closed),
        dict(name="thumb", link="right_thumb_DP", center_cm=[wx(Tp[0]), YW, Tp[2]], size_cm=[1.6, 3.0], side=-sf, face_cm=face, frame=f_closed)]
env = dict(yc=YL, z_lip=ZLIP, letter_top_cm=(C.LETTER_Z0 + C.LH) * cm, f_closed=f_closed, f_free=int(round(a.t_free * fps)), f_open=f_open, f_low0=f_low0, f_low1=f_low1, f_release=f_release, f_back=f_back, f_out=f_out,
           grip_center_cm=[wx(a.grip_tip - 1.5), YW, zc0], pads=[] if a.fc else pads, fc=bool(a.fc), touch_cm=a.touch, over_cm=a.over, left_target_in=T_in.tolist(), left_target_open=T_open.tolist(), finger_back_y=float(finger_back_y), fps=fps)
scene = dict(units="cm", envelope=env, left_phases=phases["L"], right_phases=phases["R"], options=vars(a))
os.makedirs(a.out, exist_ok=True); ph = phases["L"]; nan7 = np.full((F, 7), np.nan)
np.savez_compressed(os.path.join(a.out, "motion.npz"), joint_q=joint_q, fps=float(fps), phase_names=np.array([p["name"] for p in ph]),
                    phase_start=np.array([p["start"] for p in ph]), phase_end=np.array([p["end"] for p in ph]), joint_names=np.array(names),
                    body_q=body_q, body_names=np.array(bench.body_labels), target_left=nan7, target_right=nan7,
                    table_exact_cm=table, arm_gap_cm=gap_x, arm_gap_exact_cm=gap_x, thumb_finger_gap_cm=np.full(F, np.nan), scene=json.dumps(scene))
print("wrote", os.path.join(a.out, "motion.npz"))
