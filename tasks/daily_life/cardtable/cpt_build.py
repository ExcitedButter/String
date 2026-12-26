#!/usr/bin/env python
"""Card pyramid ON THE TABLE, cards picked from the TABLE EDGE (cardpyr_table/; derived from cardpyr_hands/cp_build6.py).

Scene: the table is a box collider (top z = 0) whose NEAR edge (toward the robot) runs along x at y = --ye. No racks, stands,
pedestals; no card vertex is fixed or scripted at any time. Each card starts lying flat on the table with its long side edge
overhanging the table edge by --overhang cm. The hands are real colliders (every link a kinematic triangle collider); the thumb
and index distal links of both hands are force-controlled bodies (fem_spring/compliant_hand.py), no pads, no added geometry.

Pickup (per hand): index under the overhang, thumb on top, pinch 0.8 cm in from the edge at --hg cm from the card's foot (short
edge); then RAISE: the hand turns the card up about its foot edge, which stays on the table (the table carries the weight moment,
the pinch never holds a flat card's weight moment: lying cards held flat rolled 17-39 deg in cardpyr_hands), to the pre-place
lean; then lift straight up, carry (pure translation), lower until the fingertips feel the table (closed) or by the nominal
height (open), lean to the partner (closed: until the fingertip force across the card rises; open: the nominal angle), release.
  python cpt_build.py <name> --ops one|f0 --mode closed|open [--du cm] [--dry] [--branch SRC:PHASE --replay-touch SRC]
--du: true offset of each lying card along its own length (toward its top), unknown to both policies."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, math, os, shutil, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import cpt_paths as CPT                                                 # paths (runs/logs root, solver binary); puts common/ on sys.path
ap = argparse.ArgumentParser()
ap.add_argument("name"); ap.add_argument("--ops", default="f0"); ap.add_argument("--mode", default="closed", choices=["closed", "open"])
ap.add_argument("--branch", default=None); ap.add_argument("--replay-touch", default=None)
ap.add_argument("--du", type=float, default=0.0, help="cm, true card offset along its length (unknown to the policy)")
ap.add_argument("--dz", type=float, default=0.0, help="cm, true table height offset (unknown to the policy)")
ap.add_argument("--K", type=float, default=1000.0); ap.add_argument("--fmax", type=float, default=6.0)
ap.add_argument("--index-bias", type=float, default=0.0); ap.add_argument("--squeeze", type=float, default=0.4)
ap.add_argument("--f-touch", type=float, default=0.08); ap.add_argument("--f-touch-step", type=float, default=0.25); ap.add_argument("--touch-confirm", type=int, default=2)
ap.add_argument("--lean-tactile", type=int, default=1); ap.add_argument("--f-lean", type=float, default=0.06); ap.add_argument("--dlean", type=float, default=0.5); ap.add_argument("--lean-max", type=float, default=2.5)
ap.add_argument("--dlow", type=float, default=0.1); ap.add_argument("--pre-up", type=float, default=0.8); ap.add_argument("--pre-tilt", type=float, default=3.0)
ap.add_argument("--eps-v", type=float, default=1e-4); ap.add_argument("--eps-v-move", type=float, default=3e-4)
ap.add_argument("--inner", type=int, default=16); ap.add_argument("--rel-tol", type=float, default=1e-7); ap.add_argument("--rel-tol-move", type=float, default=1e-6)
ap.add_argument("--kmin", type=int, default=2); ap.add_argument("--normal", default="lambda"); ap.add_argument("--newton-tol", type=float, default=1e-4)
ap.add_argument("--tscale", type=float, default=0.5); ap.add_argument("--watch", type=float, default=3.0)
ap.add_argument("--solver", default="cs_run_ckpt"); ap.add_argument("--dry", action="store_true"); ap.add_argument("--check-every", type=int, default=4)
ap.add_argument("--hg", type=float, default=4.0, help="cm: grip point up the card from its foot"); ap.add_argument("--din", type=float, default=0.7)
ap.add_argument("--ye", type=float, default=24.0, help="cm: y of the table's near edge"); ap.add_argument("--overhang", type=float, default=2.6)
ap.add_argument("--xpick", type=float, default=18.0, help="cm: |x| of the pinch point at the pickup"); ap.add_argument("--xc", type=float, default=0.0); ap.add_argument("--yc", type=float, default=30.0)
ap.add_argument("--dyb", type=float, default=0.0, help="cm: card B of the frame stands this much further +y than A (stagger)")
ap.add_argument("--mu-table", type=float, default=0.8); ap.add_argument("--raise-n", type=int, default=10); ap.add_argument("--lift", type=float, default=3.0)
ap.add_argument("--settle-n", type=int, default=10); ap.add_argument("--carry-mode", default="spline", choices=["spline", "steps"]); ap.add_argument("--carry-n", type=int, default=180); ap.add_argument("--lean-comp", type=float, default=0.0, help="deg: extra hand rotation compensating the measured lag of the card in the raise (calibration known in advance)"); ap.add_argument("--open-back", type=float, default=0.03); ap.add_argument("--theta", type=float, default=25.0, help="deg: lean of each frame card from the vertical")
a = ap.parse_args()
import cp_geom as G
import cp_scene as S
from cp_robot import Robot, cruise, minjerk
from String_World.harness.fem import segments as TL
from String_World.solvers.FEM.extensions.bimanual import compliant_hand as CH
from scipy.spatial.transform import Rotation

G.DIN = a.din; G.THETA = math.radians(a.theta)
RUN = os.path.join(CPT.ROOT, "runs", a.name); os.makedirs(RUN, exist_ok=True)
FACE, BETA = G.GRIP["face"], G.GRIP["beta"]
s_, c_ = math.sin(G.THETA), math.cos(G.THETA)
T90 = math.radians(90.0)

# ---------------------------------------------------------------- the house (final poses on the table) and the lying cards
fr0 = G.frame_cards(a.xc, 0.0, yc=a.yc)
fr0["B"] = (fr0["B"][0] + np.array([0, a.dyb, 0]), fr0["B"][1])
CARDS = {"A0": ("left", fr0["A"]), "B0": ("right", fr0["B"])}           # name: side, final pose
OPS = {"one": [("left", "A0")], "f0": [("left", "A0"), ("right", "B0")]}
LEAN = {"one": True, "f0": True}
in_scene = [nm for _, nm in OPS[a.ops.split(",")[0]]]
CARDS = {nm: c for nm, c in CARDS.items() if nm in in_scene}

def with_hg(fn, *x, **k):
    old = G.HG; G.HG = a.hg
    try: return fn(*x, **k)
    finally: G.HG = old

def grip_card(nm, o, Rc, squeeze=0.0):
    side = CARDS[nm][0]; P, R = with_hg(G.grip_from_card, side, o, Rc, FACE[side], BETA[side]); return P + squeeze * R[:, 1], R

def lying(nm):
    """nominal lying pose: index face down, v = +y (held long edge at -y overhanging the table edge by --overhang)"""
    side = CARDS[nm][0]; sx = -1.0 if side == "left" else 1.0
    gy = a.ye - a.overhang + G.DIN
    return with_hg(G.lying_pose, side, (sx * a.xpick, gy), 0.0, t=T90)

nominal, true = {}, {}
for nm in CARDS:
    o, Rc = lying(nm); nominal[nm] = (o, Rc); true[nm] = (o + a.du * Rc[:, 0] + np.array([0, 0, a.dz]), Rc)
TABLE = G.abox(-63.5, 63.5, a.ye, 68.1, -5.0, 0.0 + a.dz)
boxes = {"table": TABLE}
if a.ops.split(",")[0] == "one":                                       # stage one: a FIXED stand-in slab where B0 would stand
    boxes["partner"] = G.card_slab(*G.frame_cards(a.xc, 0.0, yc=a.yc)["B"], thick=0.1, side=+1)

EPS = [a.eps_v]; REL = [a.rel_tol]

def make_cfg():
    cfg, info = S.make_scene(os.path.join(RUN, "scene"), {nm: true[nm] for nm in CARDS}, boxes, mu_table=a.mu_table, plane=False, eps_v=EPS[0], inner=a.inner,
                             rel_tol=REL[0], kmin=a.kmin, normal=a.normal, newton_tol=a.newton_tol)
    make_cfg.info = info; return cfg

def post(cfg, ch):
    fr = cfg["contact_table"]["friction"]
    for nm in make_cfg.info["cards"]: fr += [[nm, "hand_left", 0.8], [nm, "hand_right", 0.8]]

# ---------------------------------------------------------------- robot, runner
rb = Robot()
G_OPEN = 1.4; GAP_TOUCH = 2 * G.PAD_OFF; sq = 0.5 * a.squeeze + a.index_bias
fingers = [f"{s}_{f}" for s in ("left", "right") for f in ("thumb", "index")]
SIG, EV, PH = [], [], []
TARE = {}
def hor(v): v = np.array([v[0], v[1], 0.0]); return v / max(np.linalg.norm(v), 1e-9)
def _park(s):
    sx = -1.0 if s == "left" else 1.0
    o, Rc = with_hg(G.lying_pose, s, (sx * a.xpick, a.ye - a.overhang + G.DIN), 0.0, t=T90)
    P, R = with_hg(G.grip_from_card, s, o, Rc, FACE[s], BETA[s])
    return dict(P=P - 5.0 * hor(R[:, 0]) + np.array([0, 0, 7.0]), R=R, gap=G_OPEN)
PARK = {s: _park(s) for s in ("left", "right")}
kf0 = rb.start({s: dict(PARK[s]) for s in ("left", "right")})
runner = TL.SegmentRunner(RUN, rb.hand_mesh(), fingers, make_cfg, objects=list(CARDS), mu=0.8,
                          fc=dict(K=a.K, F_max=a.fmax, friction=0.8, mu_hand=0.8), post_install=post, solver=CPT.solver(a.solver), restore_contacts=True)
make_cfg(); runner.append(kf0)

REPLAY = {}
if a.replay_touch:
    for ln in open(os.path.join(CPT.ROOT, "logs", a.replay_touch + ".log")):
        if '"kind": "touch"' in ln or '"kind": "lean_contact"' in ln:
            e = json.loads(ln.split("EVENT", 1)[1]); REPLAY.setdefault((e["kind"], e["op"], e["side"]), e.get("lowered_mm", e.get("deg")))
    print("replaying decisions", REPLAY, flush=True)
BR = None
if a.branch:
    bsrc, bphase = a.branch.split(":", 1); BR = dict(src=os.path.join(CPT.ROOT, "runs", bsrc), phase=bphase, done=False)

def event(**kw):
    kw["t"] = runner.step * runner.dt; EV.append(kw); print("  EVENT", json.dumps(kw), flush=True)

def _attach():
    import glob as _g, re as _re
    st = runner.end_step; sd = os.path.join(BR["src"], "sim")
    if not os.path.exists(os.path.join(sd, "ckpt_x_%d.npy" % st)): raise SystemExit("branch: no checkpoint at step %d in %s" % (st, sd))
    for f in _g.glob(os.path.join(sd, "*.npy")):
        m = [int(t) for t in _re.findall(r"_(\d+)\.npy$", f)]
        if m and m[0] <= st: shutil.copy(f, os.path.join(runner.sim, os.path.basename(f)))
    csrc = os.path.join(sd, "ckpt_contact_%d.bin" % st)
    if os.path.exists(csrc): shutil.copy(csrc, os.path.join(runner.sim, os.path.basename(csrc))); print("restored branch contact state", csrc, flush=True)
    else: print("branch source has no contact checkpoint: first resumed step starts cold", flush=True)
    shutil.copy(os.path.join(sd, "resolved_config.json"), os.path.join(runner.sim, "resolved_config.json"))
    runner._write_asset(); runner.step = st; runner.seg = 1000
    os.makedirs(runner.fcdir, exist_ok=True); shutil.copy(os.path.join(BR["src"], "asset", "fc", "compliant_meta.json"), runner.meta_file)
    al = runner.signals(0, st)
    for L in al: TARE[L] = al[L]["force"][(al[L]["steps"] > 60) & (al[L]["steps"] <= 100)].mean(0)
    event(kind="branch", src=a.branch, step=st, tare={L: v.tolist() for L, v in TARE.items()})
    # the branch step itself is a segment boundary: its springs file was overwritten by the source's next restart (differs by
    # up to ~1.6 N per link from what the source's policy read), so the reference readings stop one saved step before it
    SIG.append(al); return runner.signals(st - 150, st - runner.save_every)

MOVE_PHASES = (":settle", ":steady")
from scipy.interpolate import CubicSpline
def spline_move(n, way):
    """ONE smooth motion through Cartesian waypoints: way = {side: [(P, R), ...]}; each waypoint solved by multi-start IK nearest to
    the previous joints, a natural cubic spline through the arm joints in a path parameter u, and u = minjerk(t) over the whole move
    (piecewise moves with a stop at each waypoint shook a held card: Newton capped at 64 iterations, lean jumping 19-38 deg, one_c1)"""
    qa = {s: rb.q[s].copy() for s in rb.cmd}; spl = {}; worst = 0.0
    for s, pts in way.items():
        qs = [qa[s][:6]]; qp = qa[s]
        for P, R in pts:
            sol = rb.key(s, P, R, rb.cmd[s]["gap"], n_starts=40, q_ref=qp) or rb.key(s, P, R, rb.cmd[s]["gap"], n_starts=40, seed=7)
            if sol is None: raise SystemExit("spline_move: %s cannot reach %s" % (s, np.round(P, 2)))
            qs.append(sol.q[:6]); qp = sol.q; worst = max(worst, sol.pos_err)
        spl[s] = CubicSpline(np.linspace(0, 1, len(qs)), np.array(qs), bc_type="natural")
    new = []
    for i in range(1, n + 1):
        u = float(minjerk(i / n)); row = []
        for s in ("left", "right"):
            q = qa[s].copy()
            if s in spl: q[:6] = spl[s](u)
            row.append(q)
        rb.q = {"left": row[0], "right": row[1]}; new.append(np.r_[row[0], row[1]])
        rb.cmd_log.append({s: dict(P=rb.grip_pose(s, rb.q[s])[0].tolist(), R=rb.grip_pose(s, rb.q[s])[1].tolist(), gap=rb.cmd[s]["gap"]) for s in rb.cmd})
    for s, pts in way.items(): rb.cmd[s] = dict(P=np.asarray(pts[-1][0], float), R=np.asarray(pts[-1][1], float), gap=rb.cmd[s]["gap"])
    rb.Q += new; rb.last_err = worst
    return rb.bake(new)

def seg(phase, n, prof=cruise, run=True, joint=False, way=None, **targets):
    if not any(phase.endswith(k) for k in (":lower", ":lean", ":dwell", ":watch")) and phase != "still": n = max(4, int(round(n * a.tscale)))
    f0 = len(rb.Q); kf = (spline_move(n, way) if way is not None else (rb.move_joint(n, prof=prof, **targets) if joint else rb.move(n, prof=prof, **targets))); PH.append((phase, f0, len(rb.Q) - 1)); runner.append(kf)
    if rb.last_err > 0.05: print("  WARNING: IK error %.3f cm in phase %s" % (rb.last_err, phase), flush=True)
    if BR is not None and not BR["done"]:
        if phase != BR["phase"]: return None
        BR["done"] = True; return _attach()
    if a.dry or not run: return None
    mv = phase.endswith(MOVE_PHASES)                                   # pinch + raise + carry segments: soft friction, looser PCG
    EPS[0] = a.eps_v_move if mv else a.eps_v; REL[0] = a.rel_tol_move if mv else a.rel_tol
    sg = runner.run(); SIG.append(sg); return sg

def hand_force(sig, s, last=3):
    f = np.zeros(3)
    for fn in ("thumb", "index"):
        L = f"{s}_{fn}_tip"; d = sig[L]; f += -(d["force"][-last:].mean(0) - TARE[L])
    return f

def tgt(P, R=None, gap=None):
    d = dict(P=P)
    if R is not None: d["R"] = R
    if gap is not None: d["gap"] = gap
    return d

def rot_about_foot(o, Rc, deg):
    """rotate a frame card about its foot line (y axis through its origin); + = leaning further toward its partner"""
    sgn = 1.0 if Rc[0, 0] > 0 else -1.0
    Rx = Rotation.from_rotvec(np.radians(deg) * sgn * np.array([0.0, 1.0, 0])).as_matrix()
    return o, Rx @ Rc

t_start = time.time()
seg("still", 10)
if not a.dry and BR is None:
    al = TL.concat(SIG)
    for L in al: TARE[L] = al[L]["force"][-4:].mean(0)
    event(kind="tare", tare={L: v.tolist() for L, v in TARE.items()})

for op in a.ops.split(","):
    pairs = OPS[op]; ACT = [s for s, _ in pairs]; CN = {s: nm for s, nm in pairs}; idle = [s for s in ("left", "right") if s not in ACT]
    PH.append(("op_" + op, len(rb.Q), len(rb.Q)))
    # -------------------------------------------------------- approach under the overhang and pinch (index below, thumb on top)
    Gp = {s: grip_card(CN[s], *nominal[CN[s]]) for s in ACT}
    back = {s: 4.0 * hor(Gp[s][1][:, 0]) for s in ACT}
    seg(op + ":transit", 60, minjerk, run=False, **{s: tgt(Gp[s][0] - back[s] - 0.25 * Gp[s][1][:, 1] + np.array([0, 0, 3.0]), R=Gp[s][1], gap=G_OPEN) for s in ACT})
    seg(op + ":descend", 25, minjerk, run=False, **{s: tgt(Gp[s][0] - back[s] - 0.25 * Gp[s][1][:, 1]) for s in ACT})   # down in front of the table edge
    seg(op + ":approach", 40, minjerk, run=False, **{s: tgt(Gp[s][0] - 0.25 * Gp[s][1][:, 1]) for s in ACT})            # index in under the overhang
    seg(op + ":rise", 15, minjerk, run=False, **{s: tgt(Gp[s][0], gap=0.5) for s in ACT})
    seg(op + ":close", 15, minjerk, run=False, **{s: tgt(Gp[s][0], gap=GAP_TOUCH) for s in ACT})
    seg(op + ":squeeze", 15, minjerk, run=False, **{s: tgt(Gp[s][0] + sq * Gp[s][1][:, 1], gap=GAP_TOUCH - a.squeeze) for s in ACT})
    sg = seg(op + ":settle", a.settle_n)
    if not a.dry and sg is not None:
        for s in ACT:
            f = {fn: -(sg[f"{s}_{fn}_tip"]["force"][-3:].mean(0) - TARE[f"{s}_{fn}_tip"]) for fn in ("thumb", "index")}
            event(kind="pinch", op=op, side=s, card=CN[s], thumb_N=f["thumb"].tolist(), index_N=f["index"].tolist())
    # -------------------------------------------------------- RAISE about the foot edge (stays on the table) to the pre-place lean
    prep = {}
    for s in ACT:
        o, Rc = CARDS[CN[s]][1]
        if LEAN[op]: o, Rc = rot_about_foot(o, Rc, -(a.pre_tilt + a.lean_comp))   # lean_comp: the card lags the hand by ~3 deg in the raise (one_c1/f0_c1, known in advance)
        prep[s] = (o + np.array([0, 0, a.pre_up]), Rc)
    rais = {}
    for s in ACT:
        o, Rc = nominal[CN[s]]; u0 = Rc[:, 0]; u1 = prep[s][1][:, 0]; ax = Rc[:, 1]
        phi = math.atan2(np.cross(u0, u1) @ ax, u0 @ u1); rais[s] = (o, ax, phi)
    P_sq = {s: rb.cmd[s]["P"].copy() for s in ACT}; R_sq = {s: rb.cmd[s]["R"].copy() for s in ACT}
    for k in range(1, a.raise_n + 1):
        tg = {}
        for s in ACT:
            o, ax, phi = rais[s]; Rr = Rotation.from_rotvec(phi * k / a.raise_n * ax).as_matrix()
            tg[s] = tgt(o + Rr @ (P_sq[s] - o), R=Rr @ R_sq[s])
        seg(op + ":raise", 12, cruise if 1 < k < a.raise_n else minjerk, run=False, **tg)
    seg(op + ":lift", 30, minjerk, run=False, **{s: tgt(rb.cmd[s]["P"] + np.array([0, 0, a.lift])) for s in ACT})
    # -------------------------------------------------------- carry (translation) to the pre-place pose
    Gpre = {s: grip_card(CN[s], *prep[s], squeeze=sq) for s in ACT}
    zc = {s: max(rb.cmd[s]["P"][2], Gpre[s][0][2] + 1.0) for s in ACT}
    # carry through Kc Cartesian waypoints on a straight raised line, each solved by multi-start IK nearest to the previous joints and
    # joint-interpolated in between (frame-by-frame tracking flipped the wrist at 6.6 rad/s; one joint-space move dipped 2.5 cm into the table)
    st = {s: rb.cmd[s]["P"].copy() for s in ACT}; Kc = 5
    if a.carry_mode == "spline":
        seg(op + ":carry", a.carry_n, run=False, way={s: [(st[s] + k / Kc * (np.r_[Gpre[s][0][:2], zc[s]] - st[s]), Gpre[s][1]) for k in range(1, Kc + 1)] for s in ACT})
    else:
        for k in range(1, Kc + 1):
            seg(op + ":carry", 18, cruise if 1 < k < Kc else minjerk, run=False, joint=True, **{s: tgt(st[s] + k / Kc * (np.r_[Gpre[s][0][:2], zc[s]] - st[s]), R=Gpre[s][1]) for s in ACT})
    seg(op + ":down", 30, minjerk, run=False, **{s: tgt(Gpre[s][0]) for s in ACT})
    sg = seg(op + ":steady", 15)
    # -------------------------------------------------------- lower until the foot touches the table
    dz = {s: 0.0 for s in ACT}; touched = {s: False for s in ACT}
    pend = BR is not None and not BR["done"]
    if a.mode == "open":
        seg(op + ":lower", 40, minjerk, run=False, **{s: tgt(Gpre[s][0] - np.array([0, 0, a.pre_up])) for s in ACT}); sg = seg(op + ":dwell", 10)
        for s in ACT: dz[s] = a.pre_up
    else:
        if pend and not REPLAY: raise SystemExit("branch after a tactile phase needs --replay-touch")
        ref = {s: hand_force(sg, s) for s in ACT} if not (a.dry or pend) else {}; prevF = {}; hits = {}
        for it in range(int((a.pre_up + 1.0) / a.dlow)):
            mv = {}
            for s in ACT:
                if not touched[s]: dz[s] += a.dlow; mv[s] = tgt(Gpre[s][0] - np.array([0, 0, dz[s]]))
            sg = seg(op + ":lower", 5, **mv)
            pend = BR is not None and not BR["done"]
            if a.dry and not pend:
                for s in ACT: touched[s] = dz[s] >= a.pre_up - 1e-9
                if all(touched.values()): break
                continue
            if pend:
                for s in ACT:
                    if not touched[s] and dz[s] * 10 >= REPLAY[("touch", op, s)] - 1e-6: touched[s] = True; event(kind="touch", op=op, side=s, card=CN[s], lowered_mm=dz[s] * 10, replayed_from=a.replay_touch)
                if all(touched.values()): break
                continue
            for s in ACT:
                if touched[s]: continue
                Fh = hand_force(sg, s); dF = Fh - ref[s]; dstep = Fh - prevF.get(s, ref[s]); prevF[s] = Fh
                print("  lower %s: %.2f mm, dF %s N, step change %s N" % (s, dz[s] * 10, np.round(dF, 4), np.round(dstep, 4)), flush=True)
                hits[s] = hits.get(s, 0) + 1 if dF[2] > a.f_touch else 0
                if hits[s] >= a.touch_confirm or dF[2] > 2 * a.f_touch or dstep[2] > a.f_touch_step:
                    touched[s] = True; event(kind="touch", op=op, side=s, card=CN[s], lowered_mm=dz[s] * 10, dF=dF.tolist(), dstep=dstep.tolist(), nominal_mm=a.pre_up * 10)
            if all(touched.values()): break
        sg = seg(op + ":dwell", 5)
    # -------------------------------------------------------- lean about the foot until the top touches its partner
    th = {s: 0.0 for s in ACT}
    def lean_pose(s, deg):
        o, Rc = prep[s]; o = o - np.array([0, 0, dz[s]]); return grip_card(CN[s], *rot_about_foot(o, Rc, deg), squeeze=sq)
    if a.mode == "open" or not a.lean_tactile:
        seg(op + ":lean", 30, minjerk, **{s: tgt(*lean_pose(s, a.pre_tilt)) for s in ACT}); th = {s: a.pre_tilt for s in ACT}
    else:
        leaned = {s: False for s in ACT}; ref = {s: hand_force(sg, s) for s in ACT} if not (a.dry or (BR is not None and not BR["done"])) else {}; lh = {}
        for it in range(int(round((a.pre_tilt + a.lean_max) / a.dlean))):
            mv = {}
            for s in ACT:
                if not leaned[s]: th[s] += a.dlean; mv[s] = tgt(*lean_pose(s, th[s]))
            sg = seg(op + ":lean", 6, **mv)
            pend = BR is not None and not BR["done"]
            if a.dry and not pend:
                for s in ACT: leaned[s] = th[s] >= a.pre_tilt - 1e-9
                if all(leaned.values()): break
                continue
            if pend:
                for s in ACT:
                    if not leaned[s] and th[s] >= REPLAY[("lean_contact", op, s)] - 1e-6: leaned[s] = True; event(kind="lean_contact", op=op, side=s, card=CN[s], deg=th[s], replayed_from=a.replay_touch)
                if all(leaned.values()): break
                if pend: continue
            for s in ACT:
                if leaned[s]: continue
                n_c = lean_pose(s, th[s])[1][:, 1]                       # pad normal (across the card) of the commanded grip
                dF = hand_force(sg, s) - ref[s]; fn = float(dF @ n_c)
                print("  lean %s: %.2f deg, dF %s N, across-card %.4f N" % (s, th[s], np.round(dF, 4), fn), flush=True)
                lh[s] = lh.get(s, 0) + 1 if abs(fn) > a.f_lean else 0
                if lh[s] >= 2 or abs(fn) > 2 * a.f_lean: leaned[s] = True; event(kind="lean_contact", op=op, side=s, card=CN[s], deg=th[s], dF=dF.tolist(), across_N=fn, nominal_deg=a.pre_tilt)
            if all(leaned.values()): break
    seg(op + ":dwell2", 10, run=False)
    # -------------------------------------------------------- release and retreat
    RN = {s: grip_card(CN[s], *prep[s], squeeze=sq)[1] for s in ACT}
    # release: the index backs off the card only to unload it (the two index fingers are both inside the frame, ~3 cm apart),
    # the thumb opens outward; then the hand slides back out of the frame along its fingers (-y), then up and away
    seg(op + ":open", 20, minjerk, run=False, **{s: tgt(rb.cmd[s]["P"] - (sq + a.open_back) * RN[s][:, 1], gap=0.6) for s in ACT})
    seg(op + ":away", 30, minjerk, run=False, **{s: tgt(rb.cmd[s]["P"] - 0.1 * RN[s][:, 1] + np.array([0, -2.5, 0.2])) for s in ACT})   # straight back (-y, along the card face), 1 mm off it
    seg(op + ":retreat", 40, minjerk, run=False, **{s: tgt(rb.cmd[s]["P"] + np.array([0, -3.0, 3.0])) for s in ACT})
    seg(op + ":park", 140, minjerk, run=False, joint=True, **{s: tgt(PARK[s]["P"] + np.array([0, 0, 3.0]), R=PARK[s]["R"], gap=G_OPEN) for s in ACT})
    seg(op + ":watch", int(a.watch * 50))
    event(kind="op_end", op=op, lowered_mm={s: dz[s] * 10 for s in ACT}, leaned_deg=th)

rb.save_motion(os.path.join(RUN, "motion.npz"), extra=dict(phases=PH, args=vars(a)))
if a.dry:
    runner._write_asset(); ch = CH.build(runner.asset, runner.fcdir, fingers, substeps=runner.sub, report_error=False, K=a.K, F_max=a.fmax)
    import cp_check
    ck = cp_check.Checker(rb, runner.meta_file); Fc = make_cfg.info["F"]; worst = {}
    held = {}
    for p in PH:
        if p[0].endswith(":squeeze") or p[0].endswith(":open"):
            op = p[0].split(":")[0]
            for s, nm in OPS[op]:
                h = held.setdefault(nm, [None, None, s])
                if p[0].endswith(":squeeze"): h[0] = p[2]
                else: h[1] = p[1]
    rel = {}
    for f in list(range(0, len(rb.Q), a.check_every)) + [len(rb.Q) - 1]:
        K = rb.bake([rb.Q[f]]); K = {s: K[s][0] for s in K}
        ph = [p[0] for p in PH if p[1] <= f <= p[2] and not p[0].startswith("op_")] or ["start"]
        cards = {}
        for nm in CARDS:
            o, Rc = true[nm]; h = held.get(nm)
            if h and h[0] is not None and f >= h[0]:
                s = h[2]
                if nm not in rel:
                    q0 = rb.Q[h[0]][:28] if s == "left" else rb.Q[h[0]][28:]; P0, R0 = rb.grip_pose(s, q0); rel[nm] = (R0.T @ (o - P0), R0.T @ Rc)
                fh = min(f, h[1]) if h[1] is not None else f
                qh = rb.Q[fh][:28] if s == "left" else rb.Q[fh][28:]
                P, R = rb.grip_pose(s, qh); o, Rc = P + R @ rel[nm][0], R @ rel[nm][1]
            cards[nm] = G.card_vertices(o, Rc) / 100.0
        res = ck.frame(K, cards, boxes, Fc)
        for nm, V in cards.items():
            h = held.get(nm)
            if h and h[0] is not None and f >= h[0] and (h[1] is None or f <= h[1]):
                for bn, b in boxes.items(): res[("held_" + nm, bn)] = cp_check.Checker.box_clear(V, b)
                for on, Vo in cards.items():
                    if on != nm: res[("held_" + nm, on)] = cp_check.Checker.card_clear(V, Vo, Fc)
        for (lab, ob), d in res.items():
            key = (lab, ob, ph[0])
            if key not in worst or d < worst[key][0]: worst[key] = (d, f)
    for nm in CARDS:
        V = G.card_vertices(*true[nm]) / 100.0
        for bn, b in boxes.items():
            d = cp_check.Checker.box_clear(V, b)
            if d < 1e-3: print("INITIAL card %s vs %s: %.3f mm%s" % (nm, bn, d * 1e3, "  <-- TOO CLOSE" if d < 2.5e-4 else ""))
    rows = sorted(((d, f, lab, ob, ph) for (lab, ob, ph), (d, f) in worst.items()), key=lambda r: r[0])
    print("CLEARANCE (mm), smallest first (hand part / object / phase / frame):")
    for d, f, lab, ob, ph in rows[:70]: print("  %8.2f  %-22s %-12s %-16s f%d" % (d * 1e3, lab, ob, ph, f))
    json.dump([dict(mm=d * 1e3, frame=f, part=lab, obj=ob, phase=ph) for d, f, lab, ob, ph in rows], open(os.path.join(RUN, "clearance.json"), "w"), indent=1)
    Q = np.array(rb.Q); v = np.abs(np.diff(Q, axis=0)).max(0) * 50
    print("max joint speed rad/s: left arm %s right arm %s" % (np.round(v[:6], 2), np.round(v[28:34], 2)))
    print("frames %d (%.1f s)" % (len(rb.Q), len(rb.Q) / 50.0))
else:
    allsig = TL.concat(SIG)
    new = {"%s__%s" % (L, k): v for L, d in allsig.items() for k, v in d.items()}
    np.savez_compressed(os.path.join(RUN, "signals.npz"), **new, **{"tare__" + L: v for L, v in TARE.items()})
    json.dump(dict(args=vars(a), events=EV, phases=PH, runner=dict(log=runner.summary()["log"]),
                   dt=runner.dt, sub=runner.sub, save_every=runner.save_every, meta_file=runner.meta_file, tare={L: v.tolist() for L, v in TARE.items()}, placed=[nm for op in a.ops.split(",") for _, nm in OPS[op]], ops=OPS,
                   cards={nm: dict(true=[true[nm][0].tolist(), true[nm][1].tolist()], final=[CARDS[nm][1][0].tolist(), CARDS[nm][1][1].tolist()], side=CARDS[nm][0]) for nm in CARDS},
                   boxes={k: {kk: np.asarray(vv).tolist() for kk, vv in b.items()} for k, b in boxes.items()}), open(os.path.join(RUN, "episode.json"), "w"), indent=1)
    sm = runner.summary(); print("episode done: %d segments, %d steps, solver wall %.0f s, total wall %.0f s" % (sm["segments"], sm["steps"], sm["solver_wall_s"], time.time() - t_start))
