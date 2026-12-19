#!/usr/bin/env python
"""Open a child-proof (push-down-and-turn) cap by feel: one episode (run inside a GPU worker entry; IK on the CPU between segments).

  python run_cap.py <name> --mode closed            feedback policy (below)
  python run_cap.py <name> --mode below --f-fixed 1.0 --strokes 3
                                                    control: the same grasp / turn / re-grasp motion, the push regulated to a FIXED force below
                                                    F_engage and never raised (no engagement logic)
  --bottle collider   the bottle is fixed (static collider), only the cap hand works      --bottle free   the left hand holds a free bottle
  --dry               IK and geometry only

Tactile signals (tactile_loop.SegmentRunner): tie force of each force-controlled fingertip link minus its free-motion tare = the force
the finger puts on the object. For the cap hand it is resolved about the grasp axis: N squeeze (radial), T tangential (torque = R sum T),
P axial push (down +). The policy only reads these (and its own commands); it never reads the cap's or the bottle's simulated pose.

POLICY (closed)
  grasp     close thumb / index / middle step by step until each fingertip's N reaches its target (thumb balances the two fingers)
  push      lower the hand until the summed axial force P reaches the push target F* (secant steps on the measured stiffness)
  turn      in segments of --seg-deg: the hand turns about the cap axis and rises along the thread's lead; before each segment the height
            is corrected from the force error F* - P (force regulation through the fingertips).
     (a) ENGAGEMENT: resisting torque tau >= --tau-on = the dogs are meshed. If the hand has turned more than the dogs' backlash and
         tau is still ~0 (the outer cap spins freely), F* is raised by --df and the turn goes on. Once tau has risen, F* is held at the
         force sensed at that moment plus a margin.
     (b) SLIP: a fingertip whose sqrt(T^2 + P^2) / N exceeds --rho-slip is about to slide on the cap: all grip targets x 1.25 and the
         fingers close by the corresponding amount.
  tug       at the end of a stroke the hand rises in 1 mm steps: an axial PULL above --pull-thr means the thread still holds the cap
     (c) THREAD ENDED: the cap comes up with the hand and the axial force stays at the cap's weight -> stop turning, lift, carry, put down
         (descent stopped by the rise of the axial force when the cap lands on the table).
  re-grasp  open, turn back to the start angle, go to the estimated cap height (previous height + lead x engaged rotation), close again."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
sys.path[:0] = [HERE, SP.task_dir("onesheet")]
OUT = SP.out("sweep", "childcap")       # run outputs (outside the repository): $SW_OUT/sweep/childcap/runs/<name>
ap = argparse.ArgumentParser()
ap.add_argument("name"); ap.add_argument("--mode", default="closed", choices=["closed", "below"]); ap.add_argument("--bottle", default="collider", choices=["collider", "free"])
ap.add_argument("--strokes", type=int, default=6); ap.add_argument("--stop-after", default=None); ap.add_argument("--dry", action="store_true")
ap.add_argument("--n-grip", type=float, default=1.2, help="N per finger (index, middle); the thumb's target balances them"); ap.add_argument("--n-hold", type=float, default=2.5, help="N per finger of the bottle hand")
ap.add_argument("--f-push0", type=float, default=1.4); ap.add_argument("--df", type=float, default=0.5); ap.add_argument("--f-margin", type=float, default=0.4); ap.add_argument("--f-fixed", type=float, default=1.0)
ap.add_argument("--tau-on", type=float, default=0.020, help="N m"); ap.add_argument("--rho-slip", type=float, default=0.55); ap.add_argument("--pull-thr", type=float, default=1.2)
ap.add_argument("--omega", type=float, default=50.0, help="deg/s"); ap.add_argument("--seg-deg", type=float, default=9.0); ap.add_argument("--phi-lo", type=float, default=-45.0); ap.add_argument("--phi-hi", type=float, default=36.0)
ap.add_argument("--backlash", type=float, default=24.0, help="deg of turning without torque after which the push target is raised")
ap.add_argument("--K", type=float, default=3000.0); ap.add_argument("--fmax", type=float, default=6.0); ap.add_argument("--mu-f", type=float, default=0.8); ap.add_argument("--mu-table", type=float, default=0.1)
ap.add_argument("--mu-thread", type=float, default=0.3); ap.add_argument("--k-lift", type=float, default=400.0); ap.add_argument("--preload", type=float, default=1.0)
ap.add_argument("--put", type=float, nargs=2, default=[12.0, 27.0]); ap.add_argument("--pre-unscrew", type=float, default=0.0, help="deg: TEST option, the cap starts this far unscrewed"); ap.add_argument("--no-left", action="store_true"); ap.add_argument("--incr", type=float, default=5e-3); ap.add_argument("--inner", type=int, default=20); ap.add_argument("--eps-v", type=float, default=3e-4); ap.add_argument("--coarse", action="store_true")
ap.add_argument("--seed", type=int, default=None, help="SWEEP: hidden start drawn from this seed (scene only, never read by the policy): bottle xy offset, outer-cap dog phase, lift-spring preload")
a = ap.parse_args()
HID = dict(dx=0.0, dy=0.0, phase=0.0, preload=a.preload)
if a.seed is not None:
    import numpy as _np
    _g = _np.random.default_rng(2000 + a.seed); _r = 1.5e-3 * _np.sqrt(_g.uniform()); _th = _g.uniform(0, 2 * _np.pi)
    HID = dict(dx=float(_r * _np.cos(_th)), dy=float(_r * _np.sin(_th)), phase=float(_g.uniform(-22.5, 22.5)), preload=float(_g.uniform(0.7, 1.3)))
    a.preload = HID["preload"]
    print("HIDDEN START (scene only): seed %d  bottle offset %.2f, %.2f mm  outer-cap phase %.1f deg  lift-spring preload %.2f N" % (a.seed, 1e3 * HID["dx"], 1e3 * HID["dy"], HID["phase"], HID["preload"]), flush=True)
import cap_mesh as M, cap_scene as S
from cap_robot import Robot, FING, cruise, minjerk, BX, BY, ZG, RO, A_L, e_r, GRASP_DZ
import tactile_loop as TL

RUN = os.path.join(OUT, "runs", a.name); os.makedirs(RUN, exist_ok=True)
rb = Robot(); FPS = 50; USE_LEFT = (a.bottle == "free") and not a.no_left
HELIX = M.LEAD * 100 / 360.0                         # cm of rise per degree
OPEN = {f: 1.0 for f in FING}; PRE = {f: 0.15 for f in FING}; PRE2 = {f: 0.04 for f in FING}
L_AWAY = 6.0 * e_r(150.0)
ZL = 100 * (S.D_HAT + 1e-4) if a.bottle == "free" else 0.0
P_GRASP = rb.C0 + [0, 0, ZL + 100 * M.LEAD * a.pre_unscrew / 360.0 + GRASP_DZ]
kf0 = rb.start(P=P_GRASP + [0, 0, 3.0], phi=0.0, rd=OPEN, Loff=L_AWAY, ld=OPEN)
print("start: IK error %.3f cm, margins %s, clearances %s" % (rb.start_err, rb.margins(), {k: round(v, 2) for k, v in rb.clearances().items()}), flush=True)


def make_cfg():
    cfg, info = S.make_scene(os.path.join(RUN, "scene"), xy=(BX / 100 + HID["dx"], BY / 100 + HID["dy"]), outer_phase=HID["phase"], bottle=a.bottle, mu_thread=a.mu_thread, mu_table=a.mu_table, mu_bottle=a.mu_f, k_lift=a.k_lift, preload=a.preload, pre_unscrew=a.pre_unscrew,
                             incr=a.incr, rigid_coarse=a.coarse, inner=a.inner, eps_v=a.eps_v)
    make_cfg.info = info
    return cfg


make_cfg(); INFO = make_cfg.info
fingers = ["right_" + f for f in FING] + (["left_" + f for f in FING] if USE_LEFT else [])
Kd = {s: (1.5 * a.K if s.endswith("thumb") else a.K) for s in fingers}; Fd = {s: (1.5 * a.fmax if s.endswith("thumb") else a.fmax) for s in fingers}
runner = TL.SegmentRunner(RUN, rb.hand_mesh(), fingers, make_cfg, objects=["outer", "bottle"], mu=a.mu_f, fc=dict(K=Kd, F_max=Fd, friction=a.mu_f, mu_hand=0.5),
                          solver=SP.CS_RUN_SPRING, save_every=5)
runner.append(kf0)
SIG = []; EV = []; PH = []; CMDS = []
LINKS = ["%s_tip" % s for s in fingers]; TARE = {L: np.zeros(3) for L in LINKS}
AX = np.array([BX, BY]) / 100.0
IDX = {}


def axis_moment(sig, link, ax_xy, last=6):
    """Moment (N m) about the vertical axis through ax_xy (m) of ALL the tie-spring forces on a link = the torque the fingertip puts on
    the cap about that axis (quasi-static; the link's weight has no moment about a vertical axis). Uses measured tie-force vectors and COMMAND anchor locations. Moving the moment arm along a spring leaves its moment unchanged.
    Scalar spring output and endpoints are used only to reconstruct the measured force vector; object poses never enter the policy."""
    if not IDX:
        meta = _sw.load_json(runner.meta_file); x0 = np.load(os.path.join(runner.sim, "x_0.npy")).astype(np.float64)
        for nm, g in meta["links"].items():
            ib = np.array([int(np.argmin(np.linalg.norm(x0 - np.array(p), axis=1))) for p in g["anchors"]]); ig = np.array([int(np.argmin(np.linalg.norm(x0 - np.array(p), axis=1))) for p in g["ghost_anchors"]])
            IDX[nm] = (ib, ig, meta["spring_offset"] + g["springs"][0], meta["spring_offset"] + g["springs"][1])
    ib, ig, a0, a1 = IDX[link]; m = []
    for st in sig[link]["steps"][-last:]:
        X = np.load(os.path.join(runner.sim, "x_%d.npy" % st)).astype(np.float64); T = np.load(os.path.join(runner.sim, "springs_%d.npy" % st))[a0:a1, 1]
        d = X[ig] - X[ib]; Fv = T[:, None] * d / np.linalg.norm(d, axis=1)[:, None]; r = X[ig][:, :2] - ax_xy; m.append(float((r[:, 0] * Fv[:, 1] - r[:, 1] * Fv[:, 0]).sum()))
    return float(np.mean(m))


def seg(phase, nfr, prof=cruise, helix=0.0, **cmd):
    f0 = len(rb.Q); kf = rb.move(nfr, prof=prof, helix=helix, **cmd); PH.append((phase, f0, len(rb.Q) - 1)); runner.append(kf)
    if rb.last_err > 0.05: print("  WARNING: IK error %.3f cm in phase %s, margins %s" % (rb.last_err, phase, rb.margins()), flush=True)
    if a.dry: return None
    s = runner.run(); SIG.append(s); return s


def event(**kw):
    kw["t"] = runner.step * runner.dt; EV.append(kw); print("  EVENT", json.dumps(kw), flush=True)


def read_cap(sig, last=6):
    """Forces of the cap hand's fingertips on the cap, about the commanded grasp axis (mean of the last `last` saved steps = 60 ms)."""
    out = {}; ax = np.asarray(rb.cmd["P"][:2]) / 100.0
    if sig is None: return dict(F=0.0, tau=0.0, Nsum=0.0, rho=0.0, **{f: dict(N=0.0, T=0.0, P=0.0, rho=0.0) for f in FING})
    for f in FING:
        d = sig["right_%s_tip" % f]; g = d["force"][-last:].mean(0) - TARE["right_%s_tip" % f]; p = d["cmd"][-1][:2] - ax; r = np.linalg.norm(p); er = p / r; et = np.array([-er[1], er[0]])
        N = -(g[:2] @ er); tq = axis_moment(sig, "right_%s_tip" % f, ax, last); T = tq / M.R_OUT; P = -g[2]                    # T: the tangential force at the cap's radius that gives the measured moment
        out[f] = dict(N=float(N), T=float(T), tau=tq, P=float(P), rho=float(np.hypot(T, P) / max(N, 0.05)), err=float(d["error_mm"][-1]))
    out["F"] = sum(out[f]["P"] for f in FING); out["tau"] = sum(out[f]["tau"] for f in FING); out["Nsum"] = sum(out[f]["N"] for f in FING)
    out["rho"] = float(np.hypot(out["tau"] / M.R_OUT, out["F"]) / max(out["Nsum"], 0.1))             # friction utilisation of the grasp: tangential load (torque / radius, axial) over the summed squeeze
    return out


def read_left(sig, last=6):
    out = {}
    if sig is None or not USE_LEFT: return {f: dict(N=0.0, T=0.0, P=0.0) for f in FING}
    for f in FING:
        d = sig["left_%s_tip" % f]; g = d["force"][-last:].mean(0) - TARE["left_%s_tip" % f]; er = e_r(A_L[f]); et = np.array([-er[1], er[0], 0.0])
        out[f] = dict(N=float(-(g @ er)), T=float(g @ et), P=float(-g[2]), tau=axis_moment(sig, "left_%s_tip" % f, AX, last))
    out["tau"] = sum(out[f]["tau"] for f in FING); out["F"] = sum(out[f]["P"] for f in FING); out["Nsum"] = sum(out[f]["N"] for f in FING)
    out["rho"] = float(np.hypot(out["tau"] / (M.AF / 2), out["F"]) / max(out["Nsum"], 0.1))
    return out


def fmt(r): return "F %.2f N  tau %.1f mNm  N %s  rho %.2f" % (r["F"], r["tau"] * 1e3, "/".join("%.2f" % r[f]["N"] for f in FING), r["rho"])


def close_hand(side, targets, phase, max_it=30):
    """Close the three fingers step by step until each fingertip's normal force reaches its target."""
    key = "rd" if side == "right" else "ld"; rd_ = (lambda s: read_cap(s)) if side == "right" else read_left
    d = dict(rb.cmd[key]); N = {f: 0.0 for f in FING}; r = None; touch = {}
    for it in range(max_it):
        todo = [f for f in FING if N[f] < targets[f]]
        if not todo: break
        for f in todo:
            gapN = targets[f] - N[f]; k = Kd["%s_%s" % (side, f)]
            d[f] -= 0.03 if N[f] < 0.15 else float(np.clip(100 * 0.7 * gapN / k, 0.004, 0.03))            # cm; in contact: 70 % of the remaining force by the tie stiffness
        s = seg(phase, 4, **{key: d})
        if a.dry: break
        r = rd_(s); N = {f: r[f]["N"] for f in FING}
        for f in FING:
            if f not in touch and N[f] >= 0.15: touch[f] = d[f] + 100 * N[f] / Kd["%s_%s" % (side, f)]      # cm: commanded gap at which this fingertip met the surface (extrapolated back to zero force)
    close_hand.touch = touch
    return r, it + 1


def squeeze(r):
    """Squeeze regulation: open / close each cap finger toward its target force (returns the new gap commands)."""
    gt = grip_t(); rd_ = dict(rb.cmd["rd"])
    if r is not None:
        for f in FING: rd_[f] += float(np.clip(100 * 0.5 * (r[f]["N"] - gt[f]) / Kd["right_" + f], -0.02, 0.02))
    return rd_


t_start = time.time(); result = dict(free=False, strokes=0)
# ---------------------------------------------------------------- approach (free motion: tare)
seg("approach", 40, minjerk, P=P_GRASP + [0, 0, 3.0], phi=a.phi_lo, Loff=np.zeros(3) if USE_LEFT else L_AWAY, ld=OPEN)
c = rb.clearances(); print("approached: clearances (cm) %s, margins %s" % ({k: round(v, 2) for k, v in c.items()}, rb.margins()), flush=True)
seg("descend", 30, minjerk, P=P_GRASP, rd=OPEN, ld=PRE if USE_LEFT else OPEN)
s = seg("still", 10)
if not a.dry:
    for L in LINKS: TARE[L] = s[L]["force"][-8:].mean(0)
    allf = TL.concat(SIG)
    event(kind="tare", tare={L: TARE[L].tolist() for L in LINKS}, noise={L: dict(std_still=s[L]["force"].std(0).tolist(), max_dev_motion=np.abs(allf[L]["force"] - TARE[L]).max(0).tolist(), err_mm=float(s[L]["error_mm"].mean())) for L in LINKS})
# ---------------------------------------------------------------- bottle hand
if USE_LEFT:
    r, n_it = close_hand("left", dict(thumb=0.6, index=a.n_hold, middle=a.n_hold), "hold_close")
    if not a.dry: event(kind="hold", N={f: r[f]["N"] for f in FING}, steps=n_it, gaps_mm={f: 10 * rb.cmd["ld"][f] for f in FING})
    c = rb.clearances(); print("bottle hand closed: clearances (cm) %s" % {k: round(v, 2) for k, v in c.items()}, flush=True)
if a.stop_after == "hold": a.strokes = 0
# ---------------------------------------------------------------- strokes
N_t = a.n_grip; NL_t = a.n_hold; F_t = a.f_push0 if a.mode == "closed" else a.f_fixed; F_eng_sensed = None; z_cap = P_GRASP[2]; k_ax = 400.0      # N/m: axial stiffness estimate
grip_t = lambda: dict(thumb=2 * np.cos(np.radians(20.0)) * N_t, index=N_t, middle=N_t)          # the thumb balances the two fingers (they sit at +-20 deg opposite it)
seg("pre_close", 12, rd=PRE2)
for stroke in range(1, a.strokes + 1):
    result["strokes"] = stroke; rec = dict(kind="stroke", stroke=stroke, segs=[])
    r, n_it = close_hand("right", grip_t(), "grasp")
    for loc_it in range(2 if stroke == 1 else 1):
        # TACTILE LOCALISATION of the cap axis: the three touch gaps g_f = c . e_f + delta (c = offset of the cap's axis from the commanded
        # grasp axis, delta = common radius error). If the offset is large the hand lets go, centres itself on the cap and closes again
        # (at most twice), so that it turns about the cap's real axis (and the measured moment is about that axis).
        if a.dry or len(close_hand.touch) < 3: break
        from cap_robot import A_R
        E = np.array([[np.cos(np.radians(A_R[f] + rb.cmd["phi"])), np.sin(np.radians(A_R[f] + rb.cmd["phi"])), 1.0] for f in FING]); cx, cy, dlt = np.linalg.solve(E, np.array([close_hand.touch[f] for f in FING]))
        event(kind="localise", stroke=stroke, offset_mm=[10 * cx, 10 * cy], radius_err_mm=10 * dlt, touch_gap_mm={f: 10 * close_hand.touch[f] for f in FING})
        if np.hypot(cx, cy) < (0.05 if stroke == 1 else 0.06): break
        seg("recentre", 5, rd={f: max(close_hand.touch.values()) + 0.08 for f in FING}); seg("recentre", 8, P=rb.cmd["P"] + [cx, cy, 0.0]); P_GRASP = P_GRASP + [cx, cy, 0.0]
        r, n2 = close_hand("right", grip_t(), "grasp"); n_it += n2
    if not a.dry:
        event(kind="grasp", stroke=stroke, N={f: r[f]["N"] for f in FING}, target=N_t, steps=n_it, read=fmt(r))
    if a.stop_after == "grasp": break
    # ---- push to the target force
    z0 = rb.cmd["P"][2]; F_prev, z_prev = (r["F"] if r else 0.0), z0; x_push = 0.0
    for it in range(14):
        F = r["F"] if r else 0.0
        if F >= F_t - 0.08: break
        dz = float(np.clip((F_t - F) / k_ax, 0.0002, 0.0005 if F_eng_sensed is not None else 0.0010))   # m
        s = seg("push", 4, P=rb.cmd["P"] - [0, 0, 100 * dz]); x_push += dz
        if a.dry: break
        r = read_cap(s)
        if r["F"] - F > 0.02: k_ax = float(np.clip((r["F"] - F) / dz, 250.0, 6000.0))
        if a.mode == "closed" and r["rho"] > a.rho_slip and r["F"] < F_t - 0.1:
            N_t *= 1.25; event(kind="slip", where="push", rho=r["rho"], new_grip=N_t, read=fmt(r)); r, _ = close_hand("right", grip_t(), "regrip")
    if not a.dry: event(kind="push", stroke=stroke, F=r["F"], target=F_t, x_push_mm=x_push * 1e3, k_ax=k_ax, read=fmt(r))
    # ---- turn in segments with force regulation
    engaged = False; lost = False; high = 0; free_turn = 0.0; eng_turn = 0.0; dz_prev = 0.0; F_prev = r["F"] if r else 0.0; nseg = int(round((a.phi_hi - a.phi_lo) / a.seg_deg)); dphi = (a.phi_hi - a.phi_lo) / nseg; nf = max(2, int(round(dphi / a.omega * FPS))); low = 0
    for k in range(nseg):
        F = r["F"] if r else F_t
        # force regulation (+ = lower the hand). The plant is soft (the lift spring, 0.4 N/mm) until the dogs bottom out, then stiff
        # (the fingertip ties): push more only by the measured secant stiffness, back off only when far above the target.
        if dz_prev > 1e-4 and F - F_prev > 0.02: k_ax = float(np.clip((F - F_prev) / dz_prev, 400.0, 8000.0))
        err = F_t - F
        if err > 0.15: dz = float(np.clip(0.8 * err / k_ax, 0.00012, 0.0006))
        elif err < -1.2: dz = -0.0003
        else: dz = 0.0
        F_prev, dz_prev = F, dz
        hx = HELIX if engaged else 0.0                                                             # the hand rises along the thread only while the dogs are felt to be engaged
        rd_ = squeeze(r)
        s = seg("turn", nf, helix=hx, phi=rb.cmd["phi"] + dphi, P=rb.cmd["P"] - [0, 0, 100 * dz], rd=rd_); x_push += dz
        if a.dry: continue
        r = read_cap(s); rec["segs"].append(dict(phi=rb.cmd["phi"], F=r["F"], tau=r["tau"], rho=r["rho"], F_t=F_t, engaged=engaged)); print("   turn %d.%d  phi %.0f  %s  (F* %.2f, dz %.2f mm)" % (stroke, k, rb.cmd["phi"], fmt(r), F_t, dz * 1e3), flush=True)
        if a.mode == "closed":
            if not engaged:
                high = high + 1 if r["tau"] >= a.tau_on else 0
                if high >= 2 or r["tau"] >= 1.75 * a.tau_on:                                        # two segments in a row above the threshold, or one far above it
                    engaged = True; low = 0
                    if F_eng_sensed is None: F_eng_sensed = r["F"]
                    F_t = max(F_t, r["F"] + a.f_margin)
                    event(kind="engaged", stroke=stroke, F=r["F"], tau=r["tau"], phi=rb.cmd["phi"], F_target=F_t)
                else:
                    free_turn += dphi
                    if free_turn >= a.backlash and F_eng_sensed is None:               # once the engagement force is known, a free start of a stroke is the dogs riding tooth on tooth: keep turning, do not push harder
                        F_t += a.df; free_turn = 0.0; event(kind="free_spin", stroke=stroke, F=r["F"], tau=r["tau"], phi=rb.cmd["phi"], F_target=F_t)
            else:
                eng_turn += dphi
                low = low + 1 if r["tau"] < 0.4 * a.tau_on else 0
                if low >= 2:
                    event(kind="lost", stroke=stroke, F=r["F"], tau=r["tau"], phi=rb.cmd["phi"], F_target=F_t); lost = True
            if r["rho"] > a.rho_slip:
                N_old = N_t; N_t *= 1.25; dg = 100 * (N_t - N_old) / a.K                              # cm of extra closure
                rb_rd = {f: rb.cmd["rd"][f] - dg * (1.6 if f == "thumb" else 1.0) / (1.5 if f == "thumb" else 1.0) for f in FING}
                event(kind="slip", where="turn", stroke=stroke, rho=r["rho"], new_grip=N_t, read=fmt(r)); s = seg("regrip", 3, rd=rb_rd); r = read_cap(s); rec["segs"][-1]["regrip"] = N_t
            if USE_LEFT:
                rl = read_left(s); rhoL = rl["rho"]; rec["segs"][-1]["left"] = dict(tau=rl["tau"], F=rl["F"], Nsum=rl["Nsum"], rho=rl["rho"])
                if rhoL > a.rho_slip:
                    NL_t *= 1.25; ld_ = {f: rb.cmd["ld"][f] - 100 * 0.25 * a.n_hold / a.K for f in FING}; event(kind="hold_slip", stroke=stroke, rho=rhoL, new_hold=NL_t); s = seg("regrip", 3, ld=ld_); r = read_cap(s)
            if lost: break
        else:
            if r["tau"] >= a.tau_on: eng_turn += dphi
    z_cap += HELIX * eng_turn; rec.update(eng_turn=eng_turn, F_target=F_t, N_target=N_t)
    if a.stop_after == "turn": event(**rec); break
    # ---- tug test: raise the hand in 1 mm steps (squeeze regulated). Thread holds = an axial PULL above --pull-thr. Cap free = the hand
    #      has risen past the push travel and the thread's play, the squeeze is still there, and the axial force is the cap's weight.
    raised = 0.0; pull = 0.0; lim = x_push + 2 * M.AXIAL_PLAY + 0.0025; held = False; pulls = []; W_CAP = (INFO["m_inner"] + INFO["m_outer"]) * 9.81
    while raised < lim:
        s = seg("tug", 4, P=rb.cmd["P"] + [0, 0, 0.1], rd=squeeze(r)); raised += 0.001
        if a.dry: break
        r = read_cap(s); pull = max(pull, -r["F"]); pulls.append(-r["F"])
        if -r["F"] >= a.pull_thr: held = True; break
    verdict = "thread holds"
    if not a.dry and not held:
        p_end = float(np.mean(pulls[-2:])); gt = grip_t()
        if 0.5 * W_CAP <= p_end <= 1.8 * W_CAP and r["Nsum"] >= 0.5 * sum(gt.values()): verdict = "cap is free"
        else: verdict = "grip lost"; held = True; N_t *= 1.25                                    # neither a pull nor the cap's weight: the fingers slid on the cap -> re-grasp harder
    rec.update(tug_raised_mm=raised * 1e3, tug_pull=pull, held=held); event(**rec)
    if not a.dry: event(kind="tug", stroke=stroke, raised_mm=raised * 1e3, pull=pull, pull_end=float(np.mean(pulls[-2:])), Nsum=r["Nsum"], cap_weight=W_CAP, verdict=verdict)
    if (not held and not a.dry) or (a.dry and stroke == 3): result["free"] = True; break
    if stroke == a.strokes: break
    # ---- release, turn back, re-grasp
    seg("release", 6, rd={f: 0.6 for f in FING}); seg("return", 32, minjerk, phi=a.phi_lo, P=[P_GRASP[0], P_GRASP[1], z_cap]); seg("pre_close", 8, rd=PRE2)
# ---------------------------------------------------------------- lift, carry, put down / or just let go
if result["free"]:
    seg("lift", 40, minjerk, P=rb.cmd["P"] + [0, 0, 3.5]); z_top = rb.cmd["P"][2]
    seg("carry", 60, minjerk, P=[a.put[0], a.put[1], z_top], phi=-10.0)
    z_table = ZG - 100 * M.Z_SK0 + GRASP_DZ; seg("lower", 50, minjerk, P=[a.put[0], a.put[1], z_table + 1.0]); r0 = read_cap(SIG[-1]) if SIG else None; landed = False
    for it in range(20):
        s = seg("land", 4, P=rb.cmd["P"] - [0, 0, 0.1])
        if a.dry: break
        r = read_cap(s)
        if r["F"] - r0["F"] > 0.6: landed = True; break
    if not a.dry: event(kind="landed", landed=landed, dF=r["F"] - r0["F"], z_cmd=float(rb.cmd["P"][2]), z_expected=float(z_table))
    seg("open", 12, rd=OPEN); seg("retreat", 40, minjerk, P=rb.cmd["P"] + [0, 0, 5.0])
else:
    seg("release", 10, rd=OPEN); seg("retreat", 30, minjerk, P=rb.cmd["P"] + [0, 0, 3.0])
if USE_LEFT: seg("left_open", 12, ld=OPEN); seg("left_away", 30, minjerk, Loff=L_AWAY)
seg("end", 10)
event(kind="end", free=result["free"], strokes=result["strokes"], F_engage_sensed=F_eng_sensed, F_target=F_t, N_target=N_t, wall_s=time.time() - t_start)

rb.save_motion(os.path.join(RUN, "motion.npz"), extra=dict(phases=PH, args=vars(a)))
if not a.dry:
    allsig = TL.concat(SIG)
    np.savez_compressed(os.path.join(RUN, "signals.npz"), **{"%s__%s" % (L, k): v for L, d in allsig.items() for k, v in d.items()}, **{"tare_" + L: TARE[L] for L in LINKS})
    json.dump(dict(args=vars(a), events=EV, phases=PH, runner=runner.summary(), fps=FPS, dt=runner.dt, sub=runner.sub, save_every=runner.save_every, meta_file=runner.meta_file, info=INFO, links=LINKS, use_left=USE_LEFT,
                   BX=BX, BY=BY, ZG=ZG, result=result), open(os.path.join(RUN, "episode.json"), "w"), indent=1)
    sm = runner.summary(); print("episode done: %d segments, %d steps, solver wall %.0f s (stepping %.0f s), total wall %.0f s" % (sm["segments"], sm["steps"], sm["solver_wall_s"], sm["solver_steps_s"], time.time() - t_start))
else:
    print("dry run: %d frames (%.1f s), phases %d" % (len(rb.Q), len(rb.Q) / FPS, len(PH)))
