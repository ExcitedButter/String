#!/usr/bin/env python
"""Pick exactly one sheet by feel: one episode (run it inside a GPU worker entry; the IK runs on the CPU between solver segments).

  python run_episode.py <name> --mode closed  --s2 1.5      feedback policy; s2 = set-back (cm) of sheet 1 behind the top sheet's edge
                                                            (1.5: the pinch takes one sheet, 0.5: it takes two). The policy never reads s2.
  python run_episode.py <name> --mode open    --s2 0.5      the same motion without feedback (fixed hold height, fixed thumb closure, lift)
  python run_episode.py <name> --mode char    --s2 ...      characterisation: pinch by force feedback, then the full rub travel, no decision
  python run_episode.py <name> --mode plate                 sensor calibration: free motion, then press + shear on a fixed plate of friction --mu-plate
  --pieces K: 0 = feedback segments as the policy asks; 1 = the SAME commands replayed in one piece (needs --replay <episode dir>)

Tactile signals (tactile_loop.SegmentRunner): tie force of the force-controlled left thumb tip and right index tip, minus the free-motion
tare. N = normal force on the sheet (z), T = tangential force along the rub direction (-y), slip = simulated thumb displacement."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
OUT = SP.out(os.environ.get("SW_ONESHEET_DIR", "sweep/onesheet"))      # task output dir: runs/<name> lives here (outside the repository)
ap = argparse.ArgumentParser()
ap.add_argument("name"); ap.add_argument("--mode", default="closed", choices=["closed", "open", "char", "plate"])
ap.add_argument("--s2", type=float, default=1.8); ap.add_argument("--n-sheets", type=int, default=6)
ap.add_argument("--mu-pp", type=float, default=0.25); ap.add_argument("--mu-fp", type=float, default=0.8); ap.add_argument("--mu-plate", type=float, default=0.5)
ap.add_argument("--depth-err", type=float, default=0.0, help="cm: error of the hand's depth (the policy does not know it): + = deeper into the pile")
ap.add_argument("--K", type=float, default=500.0); ap.add_argument("--fmax", type=float, default=1.0)
ap.add_argument("--n-star", type=float, default=0.5, help="N: pinch normal force the thumb closes to"); ap.add_argument("--n-hold", type=float, default=0.25, help="N: hold-down force of the right fingertip")
ap.add_argument("--r-one", type=float, default=0.45, help="decision threshold on T/N: reaching it without slip = one sheet")
ap.add_argument("--rub-speed", type=float, default=0.3, help="cm/s of commanded shear"); ap.add_argument("--rub-max", type=float, default=0.20, help="cm of commanded shear of a rub test")
ap.add_argument("--char-max", type=float, default=0.45); ap.add_argument("--slip-frac", type=float, default=0.9, help="slip = the simulated thumb moves at more than this fraction of its commanded speed"); ap.add_argument("--drag-speed", type=float, default=1.0)
ap.add_argument("--drag", type=float, default=1.0); ap.add_argument("--retreat", type=float, default=1.4); ap.add_argument("--lift", type=float, default=5.0); ap.add_argument("--lift-back", type=float, default=2.0); ap.add_argument("--lift-x", type=float, default=-2.0); ap.add_argument("--dry-two", action="store_true")
ap.add_argument("--ol-gap", type=float, default=-0.09, help="cm: open loop, the fixed thumb closure (the closed loop needed -0.11 for 0.55 N on one sheet)"); ap.add_argument("--ol-hold", type=float, default=-0.09, help="cm: open loop, fixed fingertip depth below the nominal touch height")
ap.add_argument("--max-iter", type=int, default=3); ap.add_argument("--lat0", type=float, default=0.2)
ap.add_argument("--replay", default=None); ap.add_argument("--pieces", type=int, default=0); ap.add_argument("--stop-after", default=None, help="phase name after which the episode ends (tests)")
ap.add_argument("--check-pen", action="store_true"); ap.add_argument("--kb", type=float, default=3.7e-3); ap.add_argument("--no-hold", action="store_true", help="the right hand stays up (control)")
ap.add_argument("--dry", action="store_true", help="IK and geometry checks only, no simulation")
a = ap.parse_args()
if a.mode == "plate": a.no_hold = True
import one_scene as S
from one_robot import Robot, cruise, minjerk, PX
import tactile_loop as TL

RUN = os.path.join(OUT, "runs", a.name); os.makedirs(RUN, exist_ok=True)
rb = Robot(); FPS = 50
cm = 100.0; n = a.n_sheets
Z_TOUCH = S.Z_PLAT * cm + (n - 1) * 0.03 + (rb.HL.top - rb.top_baked)        # pinch-point height at which the index collider's top just touches the top sheet's underside
if a.mode == "plate": Z_TOUCH = 16.0
XP, YP = S.X_P * cm, S.Y_P * cm + a.depth_err
HOLD = np.array([(S.X_LEFT + S.SW_) * cm + 0.4, YP + 6.0, S.Z_PLAT * cm + (n - 2) * 0.03 + 0.05])     # fingertip lowest point when it just touches sheet 1's exposed strip
G_OPEN, G_PRE = 1.2, 0.25
Pl0 = np.array([XP, YP - 4.0, Z_TOUCH - 0.15]); Pr0 = HOLD + [0, 0, 2.5]
kf0 = rb.start(Pl0, G_OPEN, a.lat0, Pr0)


def make_cfg():
    if a.mode == "plate":
        cfg, info = S.make_scene(os.path.join(RUN, "scene"), plate=0.001, mu_plate=a.mu_plate, z_index_top=(Z_TOUCH - (rb.HL.top - rb.top_baked)) / cm)
    else:
        cfg, info = S.make_scene(os.path.join(RUN, "scene"), n_sheets=n, s2=a.s2 / cm, mu_pp=a.mu_pp, mu_fp=a.mu_fp, kb=a.kb)
    cfg["logging"]["debug_check_penetration"] = bool(a.check_pen)
    make_cfg.info = info
    return cfg


def post(cfg, ch):
    fr = cfg["contact_table"]["friction"]
    for sname in make_cfg.info["sheets"]: fr += [[sname, "hand_left", a.mu_fp], [sname, "hand_right", a.mu_fp]]
    if a.mode == "plate":
        for g in ch.meta["links"].values(): fr.append([g["body"], "plate", a.mu_plate])


make_cfg()
fingers = ["left_thumb", "right_index"]
runner = TL.SegmentRunner(RUN, rb.hand_mesh(), fingers, make_cfg, objects=make_cfg.info["sheets"], mu=a.mu_fp, fc=dict(K=a.K, F_max=a.fmax, friction=a.mu_fp, mu_hand=a.mu_fp), post_install=post)
runner.append(kf0)
SIG = []; EV = []; PH = []          # per-segment signals, policy events, phases [(name, start frame, end frame)]
TARE = {"left_thumb_tip": np.zeros(3), "right_index_tip": np.zeros(3)}
REPLAY = _sw.load_json(os.path.join(a.replay, "commands.json")) if a.replay else None
CMDS = []; pending = []


def seg(phase, nfr, prof=cruise, **cmd):
    """One feedback segment: command -> keyframes -> solver -> signals."""
    f0 = len(rb.Q); kf = rb.move(nfr, prof=prof, **cmd); PH.append((phase, f0, len(rb.Q) - 1)); CMDS.append(dict(phase=phase, n=nfr, prof=prof.__name__, **{k: (np.asarray(v).tolist() if v is not None else None) for k, v in cmd.items()}))
    runner.append(kf)
    if a.dry: return None
    if a.pieces == 1:
        pending.append(phase); return None
    s = runner.run(); SIG.append(s); return s


def read(sig, link, last=4):
    """Tare-corrected contact force on a link (N, world; mean over the last `last` saved steps), its commanded and simulated position (m)."""
    d = sig[link]; f = -(d["force"][-last:].mean(0) - TARE[link]); return f, d["cmd"][-1], d["act"][-1]


def event(**kw):
    kw["t"] = runner.step * runner.dt; EV.append(kw); print("  EVENT", json.dumps(kw), flush=True)


t_start = time.time()
if REPLAY is not None:
    # the same commands, no policy: either as the recorded segments (--pieces 0) or in one piece (--pieces 1)
    profs = dict(cruise=cruise, minjerk=minjerk)
    for c in REPLAY:
        seg(c["phase"], c["n"], profs[c["prof"]], **{k: c[k] for k in ("Pl", "gap", "lat", "Pr") if c.get(k) is not None})
    if a.pieces == 1 and not a.dry: SIG.append(runner.run())
    if not a.dry:                                    # tare from the 'still' phase, as the policy run does
        al = TL.concat(SIG); f1 = [p for p in PH if p[0] == "still"][0][2] * runner.sub
        for L in TARE: m = (al[L]["steps"] > f1 - 40) & (al[L]["steps"] <= f1); TARE[L] = al[L]["force"][m].mean(0)
else:
    # ---------------------------------------------------------------- approach (free motion: the sensor's tare and noise)
    Pl_under = np.array([XP, YP, Z_TOUCH - 0.15]); Pl_touch = np.array([XP, YP, Z_TOUCH])
    Pr_above = HOLD + [0, 0, 0.06] if not a.no_hold else Pr0
    seg("approach", 45, minjerk, Pl=Pl_under, Pr=HOLD + [0, 0, 0.5] if not a.no_hold else Pr0)
    c = rb.checks(); print("under the overhang: left hand lowest %.1f cm, right %.1f cm, hand-to-hand gap %.2f cm" % (c["left_low"], c["right_low"], c["gap"]), flush=True)
    s = seg("rise", 30, minjerk, Pl=Pl_touch, gap=G_PRE, Pr=Pr_above)
    s = seg("still", 10)
    if not a.dry:
        allfree = TL.concat(SIG)
        for L in TARE: TARE[L] = s[L]["force"][-8:].mean(0)
        noise = {L: dict(tare_N=TARE[L].tolist(), std_still_N=s[L]["force"].std(0).tolist(), max_dev_motion_N=np.abs(allfree[L]["force"] - TARE[L]).max(0).tolist(),
                         track_err_still_mm=float(s[L]["error_mm"].mean()), track_err_motion_max_mm=float(allfree[L]["error_mm"].max()),
                         pos_std_still_um=(s[L]["act"].std(0) * 1e6).tolist()) for L in TARE}
        event(kind="tare", noise=noise)
    if a.stop_after == "still": raise SystemExit
    # ---------------------------------------------------------------- right hand: hold the pile down by force
    if not a.no_hold and a.mode != "plate":
        if a.mode == "open":
            seg("hold_down", 20, Pr=HOLD + [0, 0, a.ol_hold])
        else:
            z = 0.06
            for it in range(14):
                z -= 0.02; s = seg("hold_down", 5, Pr=HOLD + [0, 0, z])
                if a.dry: break
                f, _, _ = read(s, "right_index_tip"); print("  hold-down: commanded %.2f mm below touch -> N_h %.3f N" % (-z * 10, f[2]), flush=True)
                if f[2] >= a.n_hold: break
            if not a.dry: event(kind="hold", N_h=float(f[2]), steps=it + 1, z_cmd_mm=float(z * 10))
    # ---------------------------------------------------------------- pinch / rub / decide / separate
    Pl = Pl_touch.copy(); it_fb = 0; decision = None; decisions = []
    while True:
        # pinch: close the thumb until the normal force reaches N*
        gap = rb.cmd["gap"]; N = T = 0.0
        if a.mode == "open":
            s = seg("close", 30, gap=a.ol_gap); s = seg("settle", 10)
        else:
            for k in range(40):
                gap -= 0.04 if N < 0.05 else 0.02; s = seg("close", 5, gap=gap)
                if a.dry: break
                f, _, _ = read(s, "left_thumb_tip"); N = f[2]
                if N >= a.n_star: break
            s = seg("settle", 5)
        if a.dry: N0 = T0 = 0.0; p0 = c0 = np.zeros(3)
        else:
            f, c0, p0 = read(s, "left_thumb_tip"); N0, T0 = f[2], f[1]; event(kind="pinch", iter=it_fb, gap_cmd_mm=float(rb.cmd["gap"] * 10), N=float(N0), T0=float(T0), Tx0=float(f[0]))
        if a.mode == "open": decision = "one (assumed, no feedback)"; break
        if a.stop_after == "pinch": raise SystemExit
        # rub test: ONE solver segment (a restart costs one friction-less step, which would dump the stored shear): the thumb shears toward
        # the robot (-y) at --rub-speed over --rub-max; the tactile curve of the segment decides afterwards.
        lat = rb.cmd["lat"]; curve = []; onset = None; verdict = None; travel = a.char_max if a.mode in ("char", "plate") else a.rub_max
        s = seg("rub", int(round(travel / a.rub_speed * FPS)), lat=lat + travel); lat += travel
        if not a.dry:
            d = s["left_thumb_tip"]; Fc = -(d["force"] - TARE["left_thumb_tip"]); cm_ = -(d["cmd"][:, 1] - c0[1]) * 1e3; ac_ = -(d["act"][:, 1] - p0[1]) * 1e3; W_ = 5      # 50 ms windows
            for i in range(W_, len(cm_)):
                sf = (ac_[i] - ac_[i - W_]) / max(cm_[i] - cm_[i - W_], 1e-9)
                curve.append(dict(cmd_mm=float(cm_[i]), act_mm=float(ac_[i]), N=float(Fc[i, 2]), T=float(Fc[i, 1]), r=float(Fc[i, 1] / max(Fc[i, 2], 1e-6)), slip_frac=float(sf)))
            sl = np.array([c_["slip_frac"] > a.slip_frac for c_ in curve]); rr = np.array([c_["r"] for c_ in curve])
            for i in range(len(sl) - 4):
                if sl[i:i + 5].all(): onset = dict(curve[i]); break                    # slip onset: the thumb moves with its command for 50 ms
            r_end = float(rr[-10:].mean()); r_max = float(rr.max())
            for c_ in curve[::10]: print("  rub: cmd %.2f mm  thumb moved %.2f mm  N %.3f  T %.3f  T/N %.3f  slip fraction %.2f" % (c_["cmd_mm"], c_["act_mm"], c_["N"], c_["T"], c_["r"], c_["slip_frac"]), flush=True)
            # two sheets can never transmit more shear than paper-paper friction: T/N above the threshold at any time = one sheet.
            # Otherwise a sustained slip below the threshold = two (or more).
            if r_max >= a.r_one: verdict = "one"
            elif onset is not None: verdict = "two"
            else: verdict = "one" if r_end >= 0.8 * a.r_one else "two"               # no slip yet: a stuck pinch that already carries most of the threshold is one sheet; otherwise treat as two (re-test after the separation move)
        if a.dry: verdict = "two" if (a.dry_two and it_fb == 0) else "one"
        rec = dict(kind="decision", iter=it_fb, verdict=verdict, r_at_decision=(r_max if verdict == "one" else (onset["r"] if onset else r_end)) if curve else None, r_onset=onset["r"] if onset else None, onset_cmd_mm=onset["cmd_mm"] if onset else None,
                   r_end=r_end if curve else None, r_max=r_max if curve else None, margin_to_threshold=(abs((r_max if verdict == "one" else (onset["r"] if onset else r_end)) - a.r_one) if curve else None), threshold=a.r_one, N_mean=float(np.mean([c_["N"] for c_ in curve])) if curve else None, curve=curve)
        decisions.append(rec); event(**rec)
        if a.mode in ("char", "plate"): decision = "characterisation"; break
        if verdict == "one": decision = "one"; break
        it_fb += 1
        if it_fb > a.max_iter: decision = "gave up (still two)"; break
        # separate: keep rubbing (drag the top sheet off the lower one, which the index holds), let go, re-pinch shallower
        s = seg("drag", int(round(a.drag / a.drag_speed * FPS)), lat=lat + a.drag)
        if not a.dry:
            f, cc, pp = read(s, "left_thumb_tip"); event(kind="drag", N=float(f[2]), T=float(f[1]), r=float(f[1] / max(f[2], 1e-6)), thumb_moved_mm=float(-(pp[1] - p0[1]) * 1e3))
        seg("open", 15, gap=G_OPEN)
        Pl = Pl + [0, -a.retreat, 0]; seg("retreat", 30, minjerk, Pl=Pl + [0, 0, -0.15], lat=a.lat0)
        seg("rise", 15, minjerk, Pl=Pl, gap=G_PRE); seg("still", 5)
    if decision == "one" or a.mode == "open":
        if a.stop_after != "decision":
            seg("lift", 40, minjerk, Pl=Pl + [0.5 * a.lift_x, -0.5 * a.lift_back, 0.5 * a.lift]); seg("lift", 40, minjerk, Pl=Pl + [a.lift_x, -a.lift_back, a.lift]); seg("hold", 20)
    event(kind="end", decision=decision, feedback_iterations=it_fb, wall_s=time.time() - t_start)

rb.save_motion(os.path.join(RUN, "motion.npz"), extra=dict(phases=PH, args=vars(a)))
json.dump(CMDS, open(os.path.join(RUN, "commands.json"), "w"))
if not a.dry:
    allsig = TL.concat(SIG)
    np.savez_compressed(os.path.join(RUN, "signals.npz"), **{"%s__%s" % (L, k): v for L, d in allsig.items() for k, v in d.items()}, tare_left_thumb_tip=TARE["left_thumb_tip"], tare_right_index_tip=TARE["right_index_tip"])
    json.dump(dict(args=vars(a), events=EV, phases=PH, runner=runner.summary(), fps=FPS, dt=runner.dt, sub=runner.sub, save_every=runner.save_every, Z_TOUCH=Z_TOUCH, HOLD=HOLD.tolist(), meta_file=runner.meta_file,
                   n_sheet_vertices=int(len(make_cfg.info["V0"][0])) if make_cfg.info["V0"] else 0, n_sheets=make_cfg.info["n_sheets"]), open(os.path.join(RUN, "episode.json"), "w"), indent=1)
    sm = runner.summary(); print("episode done: %d segments, %d steps, solver wall %.0f s (stepping %.0f s), restart overhead mean %.1f s, prep mean %.1f s, total wall %.0f s" % (
        sm["segments"], sm["steps"], sm["solver_wall_s"], sm["solver_steps_s"], sm["restart_overhead_mean_s"] or 0, sm["prep_mean_s"] or 0, time.time() - t_start))
