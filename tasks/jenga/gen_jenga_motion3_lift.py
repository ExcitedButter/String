#!/usr/bin/env python
"""[render_audit copy of jenga/hand/gen_jenga_motion3.py; ONLY change: --park-lift / --t-lift (a straight lift of the open hand before
the joint-space park move), to keep the hand above the tabletop.]
Jenga, poke and pull: one Sharpa index finger pokes a block part of the way out of the tower, the other hand pinches the
protruding end between thumb and index, pulls it out, carries it toward the robot and lets go. IK only; new research script
outside the repository, built on the repository's tool/ik.

Frames: every target is written in the left hand's task frame and mirrored (x -> -x) for the right hand. The tower stands at
x = 0, y = --tower-y; blocks of the even layers run along x. For a block poked by hand A, the other hand B pinches it.

    python gen_jenga_motion2.py --out <dir> --pokes "8:L,6:R,10:L,12:R"
"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool")]
import gen_harp_motion as G
from robot_scene import YamSharpaBench
from yam_kin import Above, ArmKin, Axis, Point, Posture, hand_mirror_signs, exact_gap
from hand_points import FINGER_TIP, THUMB_GRIP, TIP_DIR, PAD_N, DIP_TIES, FINGERS, CAP, PALM, minjerk, cruise

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True); ap.add_argument("--fps", type=float, default=50.0)
ap.add_argument("--scale", type=float, default=1.8); ap.add_argument("--tower-y", type=float, default=46.0); ap.add_argument("--gap-z", type=float, default=0.03)
ap.add_argument("--pokes", default="8:L,6:R,10:L,12:R", help="layer:poking hand, in order; even layers, the middle block; the other hand pulls")
ap.add_argument("--depth", type=float, default=5.5); ap.add_argument("--speed", type=float, default=2.5)
ap.add_argument("--park", type=float, default=8.0, help="cm the poking fingertip waits in front of the end face"); ap.add_argument("--pre", type=float, default=0.5)
ap.add_argument("--tip-ahead", type=float, default=0.46)
ap.add_argument("--grip-in", type=float, default=4.6, help="cm from the protruding end to the supporting fingertips"); ap.add_argument("--open", type=float, default=1.5, help="cm the open thumb is above the block")
ap.add_argument("--thumb-back", type=float, default=2.4, help="cm the thumb pad is behind the fingertips"); ap.add_argument("--under", type=float, default=0.02, help="cm the supporting fingers are below the bottom face when holding")
ap.add_argument("--below", type=float, default=0.6, help="cm the fingers are below the bottom face while approaching")
ap.add_argument("--settled", default=None, help="json {layer: [bottom z, top z] cm} of the middle blocks after the tower has settled (from a run); default: the nominal stacking heights")
ap.add_argument("--tip-deg", type=float, default=65.0); ap.add_argument("--t-tip", type=float, default=1.2)
ap.add_argument("--squeeze", type=float, default=0.03, help="cm the closed thumb is pressed into the top face")
ap.add_argument("--pre-out", type=float, default=6.0, help="cm outside the pinch point where the open hand starts its approach")
ap.add_argument("--pull", type=float, default=10.5, help="cm the block is pulled along its axis"); ap.add_argument("--pull-speed", type=float, default=3.0)
ap.add_argument("--carry-y", type=float, default=-11.0, help="cm the block is carried toward the robot before the release"); ap.add_argument("--drop-z", type=float, default=16.0)
ap.add_argument("--t-move", type=float, default=1.6); ap.add_argument("--t-approach", type=float, default=1.0); ap.add_argument("--t-retract", type=float, default=1.4)
ap.add_argument("--t-joint", type=float, default=1.8, help="s of the joint-space moves between the poking and the pinching posture")
ap.add_argument("--t-advance", type=float, default=1.4); ap.add_argument("--t-close", type=float, default=0.8); ap.add_argument("--t-hold", type=float, default=0.3)
ap.add_argument("--t-carry", type=float, default=2.2); ap.add_argument("--t-open", type=float, default=0.6); ap.add_argument("--t-clear", type=float, default=0.8)
ap.add_argument("--lead", type=float, default=1.0); ap.add_argument("--tail", type=float, default=2.0)
ap.add_argument("--park-lift", type=float, default=0.0, help="render_audit: cm the open hand rises straight up after levelling, before the joint-space move to its park posture (table clearance)")
ap.add_argument("--t-lift", type=float, default=0.8)
ap.add_argument("--curl", type=float, default=0.1); ap.add_argument("--curl-rest", type=float, default=1.5)
a = ap.parse_args()
A = argparse.Namespace(w_tip=0.6, w_pad=0.6, w_shape=0.02, elbow_x=15.0, wrist_x=12.0, thumb_clear=0.0, table_gap=1.0, board_gap=0.0,
                       curl_ready=a.curl, curl_rest=a.curl_rest, thumb=[0.2, 0.2, 0.3], starts=24, margin_deg=8.0, w_anchor=0.2, w_hold=0.2,
                       tip_dir=[1.0, 0, 0], pad_dir_vec=[0.0, -1.0, 0.0])
L, W, H = 7.5 * a.scale, 2.5 * a.scale, 1.5 * a.scale
SET = {int(k): v for k, v in _sw.load_json(a.settled).items()} if a.settled else {}
zbt = lambda l: tuple(SET[l]) if l in SET else (0.02 + a.gap_z + l * (H + a.gap_z), 0.02 + a.gap_z + l * (H + a.gap_z) + H)      # the block's bottom and top (cm)
zc = lambda l: 0.5 * sum(zbt(l))
HB = [H]            # the height of the block being grasped
face = -L / 2; fps = a.fps; ty = a.tower_y
other = {"L": "R", "R": "L"}
pokes = [(int(s.split(":")[0]), s.split(":")[1]) for s in a.pokes.split(",")]

bench = YamSharpaBench(device="cpu", with_table=False)
signs = hand_mirror_signs(ArmKin(bench, "left"), ArmKin(bench, "right"))
hands = {"L": G.HarpHand(bench, "left", A, None), "R": G.HarpHand(bench, "right", A, None, signs)}


def pinch_vars(hd):
    k = hd.kin
    return list(k.ARM) + list(k.THUMB) + [k.jidx[f + j] for f in ("index", "middle") for j in ("_MCP_FE", "_MCP_AA", "_PIP")]


def pinch_shape(hd):
    q = np.zeros(hd.kin.n_q)
    for f in ("ring", "pinky"): hd.set_curl(q, f, a.curl_rest)
    return q


OFF = {}      # per hand: z offsets (cm) of the index, middle and thumb targets, then the fingers' pitch correction (rad), from calibrate()
Y_I, Y_M = 1.02, -1.03          # the two supporting fingers' lateral positions under the block (cm from its axis)


def grasp_points(C, drop, lift, tilt):
    """Task-frame targets. C = (fingertip x, block axis y, block bottom z). The index and middle fingers lie under the block, `drop` cm
    below its bottom face; the thumb pad is `lift` cm above its top face (negative = pressed in). `tilt` (rad) rolls the whole grasp
    about the block's axis, toward the robot, to tip the block off the fingers."""
    c0 = np.array([0.0, C[1], C[2] + HB[0] / 2]); cs, sn = np.cos(tilt), np.sin(tilt)
    Rx = np.array([[1, 0, 0], [0, cs, sn], [0, -sn, cs]])            # +z -> (0, sin, cos)... rolled so that the pads face (0, -sin, cos)
    Rx = np.array([[1, 0, 0], [0, cs, -sn], [0, sn, cs]]).T
    rot = lambda p: c0 + Rx @ (np.array(p) - c0)
    I = rot([C[0], C[1] + Y_I, C[2] - drop]); Mi = rot([C[0], C[1] + Y_M, C[2] - drop]); Tm = rot([C[0] - a.thumb_back, C[1], C[2] + HB[0] + lift])
    n = Rx @ np.array([0.0, 0.0, 1.0])
    return I, Mi, Tm, n


def pinch_terms(hd, C, drop, lift, tilt=0.0, q_prev=None, w_anchor=0.2):
    k = hd.kin; I, Mi, Tm, n = grasp_points(C, drop, lift, tilt); o = OFF.get(hd.side, np.zeros(4)); tipd = (np.cos(o[3]), 0.0, np.sin(o[3]))
    I = I + o[0] * n; Mi = Mi + o[1] * n; Tm = Tm + o[2] * n
    wsh = np.r_[np.zeros(6), np.full(k.n_q - 6, 0.02)]
    for f in ("index", "middle"): wsh[k.jidx[f + "_PIP"]] = 0.3; wsh[k.jidx[f + "_MCP_AA"]] = 0.3           # straight, unspread supporting fingers
    t = [Point("index_DP", FINGER_TIP, tuple(hd.world(I)), w=1.0), Point("middle_DP", FINGER_TIP, tuple(hd.world(Mi)), w=1.0),
         Point("thumb_DP", THUMB_GRIP, tuple(hd.world(Tm)), w=1.0),
         Axis("index_DP", PAD_N, tuple(hd.world(n)), w=0.5), Axis("middle_DP", PAD_N, tuple(hd.world(n)), w=0.5),
         Axis("index_DP", TIP_DIR, tuple(hd.world(tipd)), w=1.0), Axis("middle_DP", TIP_DIR, tuple(hd.world(tipd)), w=1.0), Axis("thumb_DP", PAD_N, tuple(hd.world(-n)), w=0.15), Posture(pinch_shape(hd), wsh)]
    for f in FINGERS: t += [Above(f + "_DP", c, (0, 0, 1), 1.0, w=5.0) for c in CAP]
    t += [Above("hand_C_MC", c, (0, 0, 1), 1.0, w=5.0) for c in PALM]
    if q_prev is not None: t.append(Posture(q_prev, w_anchor))
    return t


def link_points(hd, q, links, task=True):
    k = hd.kin; fk = k.fk(q)
    P = np.vstack([v @ fk.R[b].T + fk.p[b] for b, v in hd.px.verts.items() if k.names[b].split("/")[-1] in links])
    return hd.world(P) if (hd.right and task) else P


def calibrate(hd, C, drop, lift, q_near):
    """Shift the three targets along z, and pitch the two supporting fingers, until the hand's actual surfaces are where the plan
    says: the top of each supporting finger `drop` below the bottom face AND level along the block (measured near the fingertip
    and near the block's end), the lowest point of the thumb's tip `lift` above the top face."""
    k = hd.kin; OFF[hd.side] = np.zeros(4); q = q_near.copy(); x_end = face - a.depth; span = a.grip_in
    for it in range(14):
        for _ in range(3): q = k.solve(q, pinch_vars(hd), pinch_terms(hd, C, drop, lift, 0.0, q), ties=DIP_TIES).q
        e = []; slope = []
        for f in ("index", "middle"):
            P = link_points(hd, q, (f + "_DP", f + "_elastomer", f + "_MP", f + "_PP")); P = P[P[:, 0] > x_end - 0.1]      # the part under the block
            z_tip = P[P[:, 0] > x_end + 0.6 * span][:, 2].max(); z_base = P[P[:, 0] < x_end + 0.4 * span][:, 2].max()
            e.append((C[2] - drop) - max(z_tip, z_base)); slope.append((z_tip - z_base) / (0.6 * span))
        P = link_points(hd, q, ("thumb_DP", "thumb_elastomer")); e.append((C[2] + HB[0] + lift) - P[:, 2].min())
        sl = float(np.mean(slope))
        OFF[hd.side] = OFF[hd.side] + np.array(e + [-0.7 * sl])
        if np.abs(e).max() < 0.003 and abs(sl) * span < 0.004: break
    print("  calibrated %s: surface errors index %.3f middle %.3f thumb %.3f cm, finger tops level within %.3f cm, after %d rounds; z offsets %s pitch %.2f deg" % (
        hd.side, *e, abs(sl) * span, it + 1, np.round(OFF[hd.side][:3], 2), np.degrees(OFF[hd.side][3])))
    return q


def pinch_key(hd, C, drop, lift, q_near, label):
    k = hd.kin; q0 = q_near.copy()
    for f in ("ring", "pinky"): hd.set_curl(q0, f, a.curl_rest)
    for f in ("index", "middle"): hd.set_curl(q0, f, 0.05)
    sols = k.solve_multi(q0, pinch_vars(hd), pinch_terms(hd, C, drop, lift), ties=DIP_TIES, n_starts=40, seed=3)
    good = [s for s in sols if s.pos_err < 0.3 and s.hinge < 0.1 and s.axis_err < 25]
    if not good:
        bb = min(sols, key=lambda s: s.pos_err); raise SystemExit("%s: no feasible grasp pose (best pos %.2f cm axis %.0f deg)" % (label, bb.pos_err, bb.axis_err))
    s = min(good, key=lambda s: np.abs(s.q[:6] - q_near[:6]).sum() + 0.05 * s.axis_err)
    q = s.q
    for _ in range(40):
        qn = k.solve(q, pinch_vars(hd), pinch_terms(hd, C, drop, lift, 0.0, q), ties=DIP_TIES).q
        if np.abs(qn - q).max() < 1e-6: break
        q = qn
    r = k.report(q, pinch_terms(hd, C, drop, lift), pinch_vars(hd))
    print("%s: %d/%d feasible; pos %.2f cm axis %.0f deg; arm %s (was %s)" % (label, len(good), len(sols), r.pos_err, r.axis_err, np.round(np.degrees(q[:6])), np.round(np.degrees(q_near[:6]))))
    return q


# ---- sequential generation: the two hands' joint vectors frame by frame -------------------------------------------------------
Q = {"L": [], "R": []}; phases = {"L": [], "R": []}; tgt = {"L": [], "R": []}; recs = []
parkP = lambda l: np.array([face - a.park, ty, zc(l)])
first = {h: next((l for l, hh in pokes if hh == h), pokes[0][0]) for h in "LR"}
q = {}
for h in "LR":
    if h == "R": hands["R"].palm_axes = hands["L"].palm_axes
    near = np.array([face - 4.0, ty, zc(first[h])])                   # solve the key pose close to the tower (roomy there), then back off to the park point
    q[h] = hands[h].key_pose(near, "%s hand, near the face" % h)
    for i in range(1, 41): q[h] = hands[h].track(near + (i / 40) * (parkP(first[h]) - near), q[h].copy())
    print("  parked: arm", np.round(np.degrees(q[h][:6])))
P_now = {h: parkP(first[h]) for h in "LR"}                   # the poking fingertip target each hand is parked at


def emit(h, name, qs, targets=None):
    f0 = len(Q[h]); Q[h] += list(qs); tgt[h] += list(targets) if targets is not None else [np.full(3, np.nan)] * len(qs)
    if len(qs): phases[h].append(dict(name=name, start=f0, end=len(Q[h]) - 1))


def pad(h, n_to, name="hold"):
    n = n_to - len(Q[h])
    if n > 0: emit(h, name, [q[h].copy()] * n)


def poke_track(h, name, P0, P1, T, prof):
    hd = hands[h]; n = max(int(round(T * fps)), 1); qs = []; ts = []
    for i in range(1, n + 1):
        P = P0 + prof(i / n) * (P1 - P0); q[h] = hd.track(P, q[h].copy()); qs.append(q[h].copy()); ts.append(hd.world(P))
    emit(h, name, qs, ts); P_now[h] = P1


def joint_move(h, name, q1, T):
    n = int(round(T * fps)); q0 = q[h].copy(); qs = [q0 + minjerk(i / n) * (q1 - q0) for i in range(1, n + 1)]
    emit(h, name, qs); q[h] = q1.copy()


def pinch_track(h, name, S0, S1, T, prof):
    """S = (C, drop, lift, tilt), interpolated."""
    hd = hands[h]; n = max(int(round(T * fps)), 1); qs = []; ts = []
    for i in range(1, n + 1):
        u = prof(i / n); C = S0[0] + u * (S1[0] - S0[0]); dr, lf, tl = (S0[j] + u * (S1[j] - S0[j]) for j in (1, 2, 3))
        q[h] = hd.kin.solve(q[h].copy(), pinch_vars(hd), pinch_terms(hd, C, dr, lf, tl, q[h], 0.2), ties=DIP_TIES).q; qs.append(q[h].copy()); ts.append(hd.world(C))
    emit(h, name, qs, ts)
    return S1


for h in "LR": emit(h, "lead", [q[h].copy()] * int(round(a.lead * fps)))
for n, (l, h) in enumerate(pokes):
    b = other[h]; z = zc(l); print("block %d: layer %d, %s pokes, %s pulls" % (n, l, h, b), flush=True)
    pad(b, len(Q[h])); pad(h, len(Q[b]))
    # --- the poke
    Ph = parkP(l); P_pre = np.array([face - a.pre - a.tip_ahead, ty, z]); P_end = np.array([face + a.depth - a.tip_ahead, ty, z])
    f_start = len(Q[h])
    poke_track(h, "move_%d" % n, P_now[h], Ph, a.t_move, minjerk)
    poke_track(h, "approach_%d" % n, Ph, P_pre, a.t_approach, minjerk)
    f_c = len(Q[h]) + int(round(a.pre / a.speed * fps))
    poke_track(h, "push_%d" % n, P_pre, P_end, (a.depth + a.pre) / a.speed, cruise)
    f_pushed = len(Q[h])
    poke_track(h, "retract_%d" % n, P_end, Ph, a.t_retract, minjerk)
    # --- the pull, by the other hand: it starts when the push ends. In b's task frame the block's end is at face - depth.
    pad(b, f_pushed)
    zb, zt = zbt(l); HB[0] = zt - zb; xg = face - a.depth + a.grip_in
    C_pre = np.array([xg - a.pre_out, ty, zb]); C_g = np.array([xg, ty, zb]); C_out = C_g - [a.pull, 0, 0]
    n_prev = sum(1 for r in recs if r["pull_hand"] == b)                       # each hand drops its blocks at separate spots
    C_drop = np.array([C_out[0], ty + a.carry_y - 5.5 * n_prev, a.drop_z]); C_clear = C_drop - [3.0, 0, 0]
    q_park = q[b].copy(); OFF.pop(hands[b].side, None)
    q_g0 = pinch_key(hands[b], C_g, a.under, -a.squeeze, q[b], "  %s grasp (uncalibrated)" % b)
    q_g = calibrate(hands[b], C_g, a.under, -a.squeeze, q_g0)
    S_pre = (C_pre, a.below, a.open, 0.0)                      # open: fingers well below the block, thumb well above
    q_pre = q_g.copy()
    for _ in range(60): q_pre = hands[b].kin.solve(q_pre, pinch_vars(hands[b]), pinch_terms(hands[b], *S_pre, q_pre), ties=DIP_TIES).q
    joint_move(b, "topinch_%d" % n, q_pre, a.t_joint)
    S = pinch_track(b, "advance_%d" % n, S_pre, (C_g, a.below, a.open, 0.0), a.t_advance, minjerk)
    S = pinch_track(b, "close_%d" % n, S, (C_g, a.under, -a.squeeze, 0.0), a.t_close, cruise)
    f_grip = len(Q[b])
    S = pinch_track(b, "grip_%d" % n, S, S, a.t_hold, cruise)
    S = pinch_track(b, "pull_%d" % n, S, (C_out, a.under, -a.squeeze, 0.0), a.pull / a.pull_speed, cruise)
    f_out = len(Q[b])
    S = pinch_track(b, "carry_%d" % n, S, (C_drop, a.under, -a.squeeze, 0.0), a.t_carry, minjerk)
    S = pinch_track(b, "settle_%d" % n, S, S, a.t_hold, cruise)
    f_rel = len(Q[b])
    S = pinch_track(b, "open_%d" % n, S, (C_drop, a.under, a.open, 0.0), a.t_open, cruise)
    S = pinch_track(b, "tip_%d" % n, S, (C_drop, a.under, a.open, np.radians(a.tip_deg)), a.t_tip, minjerk)
    S = pinch_track(b, "level_%d" % n, S, (C_drop, a.under, a.open, 0.0), a.t_tip, minjerk)
    if a.park_lift > 0:                                         # render_audit: lift waypoint, so the joint-space park move stays above the table
        S = pinch_track(b, "lift_%d" % n, S, (C_drop + np.array([0.0, 0.0, a.park_lift]), a.under, a.open, 0.0), a.t_lift, minjerk)
    joint_move(b, "topark_%d" % n, q_park, a.t_joint)
    recs.append(dict(layer=l, poke_hand=h, pull_hand=b, f_start=f_start, f_contact=f_c, f_pushed=f_pushed, f_grip=f_grip, f_out=f_out, f_release=f_rel, f_done=len(Q[b]),
                     block_center_cm=[0.0, ty, z], grasp=dict(tip_x=float(xg), y=float(ty), zb=float(zb), zt=float(zt), y_index=Y_I, y_middle=Y_M, thumb_back=a.thumb_back, under=a.under, squeeze=a.squeeze), dir=[1.0 if h == "L" else -1.0, 0.0, 0.0], drop_cm=hands[b].world(C_drop + [L / 2 - a.grip_in, 0, 0]).tolist()))
F = max(len(Q["L"]), len(Q["R"])) + int(round(a.tail * fps))
for h in "LR": pad(h, F)
joint_q = np.zeros((F, 56)); joint_q[:, :28] = np.array(Q["L"]); joint_q[:, 28:] = np.array(Q["R"])
print("%d frames = %.1f s" % (F, F / fps))

# ---- diagnostics ---------------------------------------------------------------------------------------------------------------
kL, kR = hands["L"].kin, hands["R"].kin; pl, pr = hands["L"].px, hands["R"].px
table = np.full(F, np.nan); gap_x = np.full(F, np.nan); err = {h: np.full(F, np.nan) for h in "LR"}
for f in range(0, F, 2):
    fl, fr = kL.fk(joint_q[f, :28]), kR.fk(joint_q[f, 28:])
    table[f] = min(pl.exact_table(fl), pr.exact_table(fr))
    if f % 10 == 0: gap_x[f] = exact_gap(pl, fl, pr, fr)
    for h, k_, fk_ in (("L", kL, fl), ("R", kR, fr)):
        ph = next((p for p in phases[h] if p["start"] <= f <= p["end"]), None); T_ = tgt[h][f]
        if ph is None or not np.isfinite(T_[0]): continue
        kind = ph["name"].split("_")[0]
        if kind in ("move", "approach", "push", "retract"): err[h][f] = np.linalg.norm(fk_.point(k_.b("index_DP"), FINGER_TIP) - T_)
        else:   # pinch: the midpoint of the two pads against the pinch centre
            pass
vel = np.abs(np.diff(joint_q, axis=0)) * fps
lo = np.concatenate([kL.lo, kR.lo]); hi = np.concatenate([kL.hi, kR.hi]); lim = np.minimum(joint_q - lo, hi - joint_q)
for h in "LR":
    cols = np.r_[0:6] if h == "L" else np.r_[28:34]
    for p in phases[h]:
        if p["name"] in ("hold", "lead"): continue
        sl = slice(p["start"], p["end"] + 1); e = err[h][sl]
        print("%s %-11s %5d-%-5d ik %s cm  table %5.1f cm  arm rad/s %.2f  arm margin %5.1f deg" % (h, p["name"], p["start"], p["end"], ("%.3f" % np.nanmax(e)) if np.isfinite(e).any() else "  -  ",
              np.nanmin(table[sl]), vel[max(p["start"] - 1, 0):p["end"], cols].max(), np.degrees(lim[sl][:, cols].min())))
print("lowest table clearance %.2f cm; smallest hand-to-hand gap %.2f cm; peak joint rate %.2f rad/s" % (np.nanmin(table), np.nanmin(gap_x), vel.max()))

body_q = np.zeros((F, bench.model.body_count, 7), dtype=np.float32)
for f in range(F):
    bench.joint_q[:] = joint_q[f]; body_q[f] = np.asarray(bench._fk())
names = ["left_" + n for n in kL.joint_names] + ["right_" + n for n in kR.joint_names]
scene = dict(units="cm", jenga=dict(scale=a.scale, block_cm=[L, W, H], tower_y=ty, gap_z=a.gap_z, blocks=recs, fps=fps), left_phases=phases["L"], right_phases=phases["R"], options=vars(a))
os.makedirs(a.out, exist_ok=True); ph = phases["L"]
T7 = {h: np.c_[np.array(tgt[h] + [np.full(3, np.nan)] * (F - len(tgt[h]))), np.full((F, 3), np.nan), np.zeros(F)] for h in "LR"}
np.savez_compressed(os.path.join(a.out, "motion.npz"), joint_q=joint_q, fps=float(fps), phase_names=np.array([p["name"] for p in ph]),
                    phase_start=np.array([p["start"] for p in ph]), phase_end=np.array([p["end"] for p in ph]), joint_names=np.array(names),
                    body_q=body_q, body_names=np.array(bench.body_labels), target_left=T7["L"], target_right=T7["R"],
                    table_exact_cm=table, arm_gap_cm=gap_x, arm_gap_exact_cm=gap_x, thumb_finger_gap_cm=np.full(F, np.nan), scene=json.dumps(scene))
print("wrote", os.path.join(a.out, "motion.npz"))
