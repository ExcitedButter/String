#!/usr/bin/env python
"""Turn one page by feel: one episode (run inside a GPU worker entry; IK on the CPU between solver segments).

  python run_pt.py <name> --mode closed [--dz 1.5 --mu-pp 0.35 --mu-pair 0.5]   feedback policy. dz (mm, book height offset), mu-pp (paper-paper
                                                                               friction), mu-pair (friction of the top two right leaves) are the
                                                                               HIDDEN start: the policy never reads them.
  python run_pt.py <name> --mode open --replay runs/<ref> [...]                the commands of episode <ref> replayed in one piece, no feedback.

Tactile signals (onesheet/tactile_loop.SegmentRunner): tie forces of three force-controlled fingertip links (no pads), free-motion tare
removed: RIGHT index tip (N = normal force on the leaf, T = shear toward the spine), LEFT middle tip (the lifting finger's load) and LEFT
index tip (the catching finger). The policy uses these forces and its own commands only; never a leaf pose.

Policy:  touch   lower the right fingertip in 0.5 mm steps until N > 0.05 N (this also measures the book's height), then press to N*
         rub     ONE segment, 1.5 cm toward the spine: T/N at the end >= --r-slide = the fingertip slides on the paper -> lift, go back,
                 raise N* (x --up), again. Below it the leaf has buckled and follows: trim N to N*, drag the rest.
         insert  left middle finger under the buckle (height from the touch), right finger eases back until T ~ 0, then leaves
         weigh   load on the left middle tip: > --w-two = two leaves came up -> withdraw, let them fall back, lower N* (geometric mean with
                 the last sliding N*), again; < --w-none = nothing on the finger -> again
         carry   way-points up and over the spine; the leaf leans on the middle finger, then (past vertical) falls a few degrees onto the
                 raised index: 'caught' when the index tip feels it. Only then lower both fingers to the left stack and slip out.
Round 2 (run_pt_v2.py, episodes pt-eA..eD): before 'weigh' a PROBE (left middle lifts the arch in 1 mm steps; stiffness after contact > --s-two
mN/mm = two leaves -> let down, lay back, lower N* by bisection, again) and an 'ease' (right tip walks back until its shear is gone).
Round 2b (this file, --release yield): the release was still a fling (the arch pushed 0.2 N on the right tip after the fixed 1 cm lift-off and
rode up with the tip when it left). Now the right tip YIELDS: it moves along the force it feels (2 cm/N, <= 1.5 mm per 0.1 s) until the leaf
pushes < --f-free on two reads, then backs off along that direction and leaves sideways (+y) past the leaf's far end.
  pt-yA, pt-yB, pt-fD ran these defaults (gain 2 cm/N, <= 1.5 mm per step, 40 steps): in pt-yA the tip stopped 4.6 cm up with the leaf still
  pushing 40 mN, and the leaf sprang 36 -> 60 deg (peak 221 deg/s) when the tip slid out. Refinement (pt-yA2): --yield-gain 4 --yield-step 0.25
  --yield-min 0.15 --yield-max 60 (keep giving way at >= 1.5 mm per 0.1 s while the leaf pushes)."""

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
OUT = SP.out(os.environ.get("SW_PAGETURN_DIR", "pageturn"))                  # task output dir (outside the repository): runs/<name>; --replay / --branch paths are relative to it
ap = argparse.ArgumentParser()
ap.add_argument("name"); ap.add_argument("--mode", default="closed", choices=["closed", "open"]); ap.add_argument("--replay", default=None)
ap.add_argument("--dz", type=float, default=0.0); ap.add_argument("--kb", type=float, default=2e-4, help="hidden: paper bending stiffness"); ap.add_argument("--mu-pp", type=float, default=0.2); ap.add_argument("--mu-pair", type=float, default=-1.0); ap.add_argument("--mu-tip", type=float, default=1.0); ap.add_argument("--mu-hand", type=float, default=0.5)
ap.add_argument("--K", type=float, default=450.0); ap.add_argument("--fmax", type=float, default=3.0)
ap.add_argument("--n-star", type=float, default=0.6); ap.add_argument("--up", type=float, default=2.0); ap.add_argument("--n-max", type=float, default=2.4)
ap.add_argument("--r-slide", type=float, default=0.9); ap.add_argument("--rub", type=float, default=1.5); ap.add_argument("--drag", type=float, default=4.5); ap.add_argument("--speed", type=float, default=2.0)
ap.add_argument("--press-x", type=float, default=10.0); ap.add_argument("--in-x", type=float, default=2.3); ap.add_argument("--in-z", type=float, default=0.4); ap.add_argument("--reach", type=float, default=5.5); ap.add_argument("--ifl", type=float, default=0.45)
ap.add_argument("--w-two", type=float, default=1e9, help="mN"); ap.add_argument("--w-none", type=float, default=-1e9, help="mN"); ap.add_argument("--f-catch", type=float, default=1.5, help="mN on the index tip"); ap.add_argument("--f-min", type=float, default=0.3, help="mN: below this on both left tips = the leaf is gone")
ap.add_argument("--s-two", type=float, default=70.0, help="mN/mm: arch stiffness on the probing finger above which two leaves are on it (calibration: one leaf 41, 46; two leaves 110)"); ap.add_argument("--s-none", type=float, default=10.0)
ap.add_argument("--l-touch", type=float, default=2.0, help="mN: the probing finger has found the arch"); ap.add_argument("--probe", type=float, default=0.3, help="cm the probing finger lifts the arch"); ap.add_argument("--branch", default=None, help="calibration: start from the end of the last drag of this episode (same hidden start!)")
ap.add_argument("--max-tries", type=int, default=3); ap.add_argument("--stop-after", default=None); ap.add_argument("--dry", action="store_true"); ap.add_argument("--check-pen", action="store_true")
ap.add_argument("--release", default="yield", choices=["yield", "v2"], help="yield (round 2b): after the ease the right fingertip YIELDS to the force it feels until the leaf no longer pushes; v2: the "
                "fixed 1 cm lift-off and a quick leave of round 2 (the leaf, still pushing 0.2 N, rode on the tip and was flung)")
ap.add_argument("--yield-gain", type=float, default=2.0, help="cm of fingertip motion per N of felt force, per step"); ap.add_argument("--yield-step", type=float, default=0.15, help="cm: largest move per 0.1 s step")
ap.add_argument("--yield-min", type=float, default=0.0, help="cm: smallest move per step while the leaf still pushes (refinement, tried in pt-yA2 with 0.15, gain 4, step 0.25, max 60)")
ap.add_argument("--f-free", type=float, default=0.02, help="N: the leaf no longer pushes on the right fingertip"); ap.add_argument("--yield-max", type=int, default=40)
a = ap.parse_args()
import pg_common as C
import pt_scene as S
from pt_robot import Robot, cruise, minjerk
import tactile_loop as TL

RUN = os.path.join(OUT, "runs", a.name); os.makedirs(RUN, exist_ok=True); FPS = 50
rb = Robot(ifl0=a.ifl, lpitch=0.0)
ZT = (C.HB + C.NR * C.PITCH) * 100; XPIN = C.pin_x("pR%d" % C.TOP) * 100; Y0 = C.Y0 * 100; YP = Y0 + C.PH * 50; X0 = XPIN + a.press_x; YT = Y0 + a.reach
R_, M_, I_ = "right_index_tip", "left_middle_tip", "left_index_tip"; M2_, I2_ = "left_middle_MP", "left_index_MP"      # the left fingers are sensed over tip AND middle phalanx: a leaf lying across a finger rests on either
kf0 = rb.start([X0, YP, ZT + 1.0], [XPIN + a.in_x, Y0 - 1.2, ZT + a.in_z + 0.2], a.ifl)


def make_cfg():
    cfg, info = S.make_scene(os.path.join(RUN, "scene"), dz=a.dz * 1e-3, mu_pp=a.mu_pp, mu_pair=a.mu_pair if a.mu_pair > 0 else None, kb=a.kb, check_pen=a.check_pen); make_cfg.info = info; return cfg


def post(cfg, ch):
    cfg["contact_table"]["friction"] += [[nm, "hand_" + sd, a.mu_hand] for nm in C.NAMES for sd in ("left", "right")]


make_cfg()
runner = TL.SegmentRunner(RUN, rb.hand_mesh(), ["left_middle", "left_middle_MP", "left_index", "left_index_MP", "right_index"], make_cfg, objects=list(C.NAMES), mu=a.mu_tip, post_install=post, solver=SP.CS_RUN_SPRING,
                          fc=dict(K=a.K, F_max=a.fmax, friction=a.mu_tip, mu_hand=a.mu_hand, E=5e6, n_around=20, spacing=2.5e-3))
runner.append(kf0)
SIG = []; EV = []; PH = []; CMDS = []; TARE = {L: np.zeros(3) for L in (R_, M_, I_, M2_, I2_)}
profs = dict(cruise=cruise, minjerk=minjerk)


def seg(phase, nfr, prof=cruise, run=True, **cmd):
    f0 = len(rb.Q); kf = rb.move(nfr, prof=prof, **cmd); PH.append((phase, f0, len(rb.Q) - 1)); CMDS.append(dict(phase=phase, n=nfr, prof=prof.__name__, **{k: np.asarray(v).tolist() for k, v in cmd.items()}))
    runner.append(kf)
    if a.dry or not run: return None
    s = runner.run(); SIG.append(s); return s


def F(sig, link, last=4): return -(sig[link]["force"][-last:].mean(0) - TARE[link])            # contact force on the link (N, world)
def event(**kw):
    kw["t"] = runner.step * runner.dt; EV.append(kw); print("  EVENT", json.dumps(kw), flush=True)
def left_mN(s):
    fm, fi = (F(s, M_, 6) + F(s, M2_, 6)) * 1e3, (F(s, I_, 6) + F(s, I2_, 6)) * 1e3; return fm, fi


t_start = time.time(); result = None
if a.mode == "open":
    REPLAY = _sw.load_json(os.path.join(OUT, a.replay, "commands.json"))
    for c in REPLAY: seg(c["phase"], c["n"], profs[c["prof"]], run=False, **{k: c[k] for k in ("Pr", "Pl", "ifl") if k in c})
    if not a.dry:
        SIG.append(runner.run()); al = SIG[0]; f1 = [p for p in PH if p[0] == "still"][0][2] * runner.sub
        for L in TARE: m = (al[L]["steps"] > f1 - 40) & (al[L]["steps"] <= f1); TARE[L] = al[L]["force"][m].mean(0)
    result = "open loop (no feedback)"
else:
    BR = None
    if a.branch:
        import shutil
        src = os.path.join(OUT, a.branch); cm_ = _sw.load_json(os.path.join(src, "commands.json")); kd = max(i for i, c in enumerate(cm_) if c["phase"] == "drag"); epb = _sw.load_json(os.path.join(src, "episode.json"))
        for c in cm_[:kd + 1]: seg(c["phase"], c["n"], profs[c["prof"]], run=False, **{k: c[k] for k in ("Pr", "Pl", "ifl") if k in c})
        runner.step = runner.end_step; runner.seg = 500
        for f in ("x_0.npy", "springs_0.npy", "ckpt_x_%d.npy" % runner.step, "ckpt_v_%d.npy" % runner.step): shutil.copy(os.path.join(src, "sim", f), os.path.join(runner.sim, f))
        sgb = np.load(os.path.join(src, "signals.npz"))
        for L in TARE: TARE[L] = sgb["tare_" + L]
        pe = [e for e in epb["events"] if e["kind"] == "press"][-1]; BR = dict(zs=pe["surface_offset_mm"] / 10.0, z=rb.cmd["Pr"][2] - ZT, x=rb.cmd["Pr"][0], n_star=pe["N_target"], tries=pe["attempt"])
        print("branch from %s at step %d: %s" % (a.branch, runner.step, BR), flush=True)
    else:
        seg("approach", 15, minjerk, Pr=[X0, YP, ZT + 0.35]); s = seg("still", 10)
    if not a.dry and not a.branch:
        al = TL.concat(SIG)
        for L in TARE: TARE[L] = s[L]["force"][-8:].mean(0)
        event(kind="tare", noise={L: dict(tare_mN=(TARE[L] * 1e3).round(2).tolist(), std_still_mN=(s[L]["force"].std(0) * 1e3).round(3).tolist(), max_dev_motion_mN=(np.abs(al[L]["force"] - TARE[L]).max(0) * 1e3).round(2).tolist()) for L in TARE})
    n_star = a.n_star; n_slide = None; n_two = None; dz_ins = 0.0; tries = 0; zs = None; x = X0
    while result is None:
        tries += 1
        if tries > a.max_tries: result = "gave up (did not turn)"; break
        if BR is not None: zs, z, x, n_star = BR["zs"], BR["z"], BR["x"], BR["n_star"]; BR = None; slide = False
        else:
          # ---------------- touch: find the leaf by force, press to N*
          z = rb.cmd["Pr"][2] - ZT; N = 0.0
          while z > -0.75:
              z -= 0.05; s = seg("touch", 4, Pr=[X0, YP, ZT + z])
              if a.dry: break
              N = F(s, R_)[2]
              if N > 0.05: break
          if not a.dry and N <= 0.05: result = "no contact found"; break
          zs = z + N / a.K * 100.0                                   # the leaf's surface relative to the nominal height (cm), from force and stiffness
          for k in range(3):
              z -= (n_star - N) / a.K * 100.0; s = seg("press", 8, Pr=[X0, YP, ZT + z]); s = seg("settle", 4)
              if a.dry: break
              N = F(s, R_)[2]
              if abs(N - n_star) < 0.08 * n_star: break
          if not a.dry: event(kind="press", attempt=tries, N_target=n_star, N=float(N), surface_offset_mm=float(zs * 10), z_cmd_mm=float(z * 10))
          if a.stop_after == "press": break
          # ---------------- rub: one segment; the force ratio decides
          x = X0 - a.rub; s = seg("rub", int(round(a.rub / a.speed * FPS)), Pr=[x, YP, ZT + z]); slide = False
          def ratio(s):
              d = s[R_]; Fc = -(d["force"] - TARE[R_]); r = Fc[:, 0] / np.maximum(Fc[:, 2], 1e-6); return float(r.max()), float(r[-8:].mean()), float(Fc[-8:, 2].mean()), float(Fc[-8:, 0].mean()), float((d["cmd"][-1, 0] - d["act"][-1, 0]) * 1e3)
          if not a.dry:
              r_max, r_end, N, T, lag = ratio(s); slide = r_end >= a.r_slide
              event(kind="rub", attempt=tries, verdict="SLIDING on the paper" if slide else "leaf follows", r_max=r_max, r_end=r_end, N=N, T=T, threshold=a.r_slide)
          if not slide and not a.dry:
              z -= (n_star - N) / a.K * 100.0; seg("trim", 4, Pr=[x, YP, ZT + z])
          if not slide:
              x = X0 - a.drag; s = seg("drag", int(round((a.drag - a.rub) / a.speed * FPS)), Pr=[x, YP, ZT + z])
              if not a.dry:
                  r_max, r_end, N, T, lag = ratio(s); slide = r_end >= a.r_slide
                  event(kind="drag", attempt=tries, verdict="SLIDING on the paper" if slide else "leaf follows", r_max=r_max, r_end=r_end, N=N, T=T)
          if slide:
              n_slide = n_star; n_star = float(np.sqrt(n_slide * n_two)) if n_two else min(n_star * a.up, a.n_max)
              seg("unload", 10, Pr=[x, YP, ZT + zs + 0.4]); seg("back", 25, minjerk, Pr=[X0, YP, ZT + zs + 0.2]); continue
          if a.stop_after == "drag": break
        # ---------------- left middle finger under the buckle WHILE the right fingertip still holds it; probe the arch from below
        zl = ZT + zs + a.in_z + dz_ins; xl = XPIN + a.in_x
        s = seg("insert", 50, minjerk, Pl=[xl, YT, zl]); h = 0.0; hc = None; probe = []
        for k in range(14):
            h += 0.1; s = seg("probe", 4, Pl=[xl, YT, zl + h])
            if a.dry: break
            fm, fi = left_mN(s); L = float(-(fm[2] + fi[2])); fr = F(s, R_); probe.append(dict(h_mm=h * 10, load_mN=L, middle_mN=fm.round(2).tolist(), index_mN=fi.round(2).tolist(), T=float(fr[0]), N=float(fr[2])))
            print("  probe: +%.0f mm  left load %.2f mN (middle z %.2f, index z %.2f)  right N %.3f T %.3f" % (h * 10, L, fm[2], fi[2], fr[2], fr[0]), flush=True)
            if hc is None and -fm[2] > a.l_touch: hc = h
            if hc is not None and h >= hc + a.probe - 1e-9: break
        verdict = "one leaf"
        if not a.dry:
            Lm = [-p_["middle_mN"][2] for p_ in probe]; kc = int(round(hc * 10)) - 1 if hc is not None else None
            slope = (Lm[-1] - Lm[kc]) / max((len(Lm) - 1 - kc), 1) if kc is not None else 0.0          # mN per mm of lift, after contact: the stiffness of the arch(es) on the finger
            verdict = "TWO leaves" if slope > a.s_two else ("nothing" if slope < a.s_none else "one leaf")
            event(kind="probe", attempt=tries, contact_mm=(hc * 10 if hc is not None else None), slope_mN_mm=float(slope), verdict=verdict, s_two=a.s_two, s_none=a.s_none, load_end_mN=float(Lm[-1]), N=probe[-1]["N"], T=probe[-1]["T"], curve=probe)
        if verdict != "one leaf":
            # not exactly one leaf on the finger: take the finger out from under the buckle, let the buckle down under the right fingertip, change the press force, again
            if verdict == "TWO leaves": n_two = n_star; n_star = float(np.sqrt((n_slide if n_slide else 0.5 * n_star) * n_star))      # bisect between 'slides' and 'takes two'
            else: n_slide = n_star; n_star = float(np.sqrt(n_slide * n_two)) if n_two else min(n_star * a.up, a.n_max)
            seg("down", 20, Pl=[xl, YT, zl]); seg("withdraw", 50, minjerk, Pl=[xl, Y0 - 1.2, zl])
            while x < X0 - 1e-6: x = min(x + 0.75, X0); seg("lay_back", 15, Pr=[x, YP, ZT + z])
            seg("unload", 15, Pr=[X0, YP, ZT + zs + 0.2]); seg("wait", 15); continue
        if a.stop_after == "probe": break
        # ---------------- controlled release: the right fingertip walks back until its shear is gone (the leaf lies down over the left finger), lifts slowly, leaves
        for k in range(14):
            x = min(x + 0.4, X0 + 0.6); s = seg("ease", 10, Pr=[x, YP, ZT + z])
            if a.dry: break
            T = F(s, R_)[0]
            if T < 0.03 or x >= X0 + 0.6 - 1e-9: break
        if a.release == "v2":
            seg("lift_off", 30, Pr=[x, YP, ZT + zs + 1.0]); seg("leave", 30, minjerk, Pr=[XPIN + C.PW * 100 + 3.5, YP, ZT + 5.0])
        else:
            # yield: the leaf is an elastic arch held down by this fingertip and up by the left middle finger. Move the fingertip ALONG the force it
            # feels (admittance: gain cm/N, at most yield_step per 0.1 s) so the arch gives its energy back slowly; stop when it no longer pushes.
            P = np.array(rb.cmd["Pr"], float); quiet = 0; ylog = []; d = np.array([0.0, 0.0, 1.0])
            for k in range(a.yield_max):
                if a.dry: break
                fr = F(s, R_); f2 = np.array([fr[0], 0.0, fr[2]]); fn = float(np.linalg.norm(f2)); ylog.append(dict(x=float(P[0]), z=float(P[2] - ZT), Fx=float(fr[0]), Fz=float(fr[2])))
                quiet = quiet + 1 if fn < a.f_free else 0
                if quiet >= 2: break
                if fn >= a.f_free: d = f2 / fn; P = P + d * min(max(a.yield_gain * fn, a.yield_min), a.yield_step)      # still pushed: give way
                s = seg("yield", 5, Pr=P.tolist())                                                                        # (one quiet read: hold and read again)
            if not a.dry: event(kind="yield", steps=len(ylog), free=bool(quiet >= 2), rise_mm=float((P[2] - ZT - z) * 10), dx_mm=float((P[0] - x) * 10), F_end_N=float(fn), log=ylog)
            # leave without crossing the leaf: back off 1.5 cm along the last felt direction (away from the leaf), slide out past the leaf's
            # far end along +y at that height, then over to the parking pose outside the fore-edge
            P1 = P + d * 1.5; seg("retreat", 25, minjerk, Pr=P1.tolist()); YE = Y0 + C.PH * 100 + 2.5; zp = max(P1[2], ZT + 5.0)
            seg("out", 60, minjerk, Pr=[P1[0], YE, P1[2]]); seg("over", 40, minjerk, Pr=[XPIN + C.PW * 100 + 3.5, YE, zp]); seg("leave", 30, minjerk, Pr=[XPIN + C.PW * 100 + 3.5, YP, zp])
        s = seg("weigh", 20)
        if a.dry: W = 0.0
        else:
            fm, fi = left_mN(s); event(kind="weigh", attempt=tries, middle_mN=fm.round(2).tolist(), index_mN=fi.round(2).tolist())      # recorded only
        if a.stop_after == "weigh": break
        # ---------------- carry: up and over the spine; go down on the left only when the index has caught the leaf
        up = [(1.3, 2.4), (0.0, 4.2), (-1.5, 4.8), (-3.0, 4.6), (-4.5, 4.0), (-6.0, 3.4), (-7.0, 3.0)]; caught = False; lost = 0; log = []
        for (cx, cz) in up:
            s = seg("carry", 20, Pl=[XPIN + cx, YT, ZT + zs + cz])
            if a.dry: continue
            fm, fi = left_mN(s); fmn, fin = float(np.linalg.norm(fm)), float(np.linalg.norm(fi)); log.append(dict(x=cx, z=cz, middle_mN=fm.round(2).tolist(), index_mN=fi.round(2).tolist()))
            print("  carry: x %+.1f z %.1f  middle %s (|%.2f|)  index %s (|%.2f|) mN" % (cx, cz, fm.round(2), fmn, fi.round(2), fin), flush=True)
            if fin > a.f_catch: caught = True; break
            lost = lost + 1 if max(fmn, fin) < a.f_min else 0
            if lost >= 2: break
        if not a.dry: event(kind="carry", caught=caught, lost=bool(lost >= 2), at=log[-1], log=log)
        if not a.dry and not caught:
            # the leaf is not on the catching finger: do not go down on it; back out upward and start again
            seg("abort_up", 30, minjerk, Pl=[rb.cmd["Pl"][0], YT, ZT + zs + 7.0]); seg("abort_back", 40, minjerk, Pl=[XPIN + a.in_x, Y0 - 1.2, ZT + zs + 7.0]); seg("abort_down", 30, minjerk, Pl=[XPIN + a.in_x, Y0 - 1.2, zl])
            seg("wait", 50); dz_ins += 0.15       # a failed catch: wait for the leaf to settle and go in higher next time
            seg("return", 40, minjerk, Pr=[X0, YP, ZT + zs + 0.2]); continue
        cx = rb.cmd["Pl"][0] - XPIN
        for (dx, cz, ifl) in ((-1.5, 2.6, 0.3), (-3.0, 1.4, 0.15), (-4.0, 0.7, 0.05)):
            s = seg("lower", 20, Pl=[XPIN + cx + dx, YT, ZT + zs + cz], ifl=ifl)
            if not a.dry: fm, fi = left_mN(s); print("  lower: middle %s index %s mN" % (fm.round(2), fi.round(2)), flush=True)
        s = seg("slip_out", 50, Pl=[XPIN - 14.5, YT, ZT + zs + 0.7]); s = seg("clear", 20, minjerk, Pl=[XPIN - 15.0, YT - 1.0, ZT + zs + 3.5]); s = seg("end", 25)
        if not a.dry: fm, fi = left_mN(s); event(kind="released", middle_mN=fm.round(2).tolist(), index_mN=fi.round(2).tolist())
        result = "turned (by feel)"
    event(kind="end", result=result, tries=tries, n_star=n_star, wall_s=time.time() - t_start)

rb.save_motion(os.path.join(RUN, "motion.npz"), extra=dict(phases=PH, args=vars(a)))
json.dump(CMDS, open(os.path.join(RUN, "commands.json"), "w"))
if not a.dry:
    allsig = TL.concat(SIG)
    np.savez_compressed(os.path.join(RUN, "signals.npz"), **{"%s__%s" % (L, k): v for L, d in allsig.items() for k, v in d.items()}, **{"tare_" + L: TARE[L] for L in TARE})
    json.dump(dict(args=vars(a), events=EV, phases=PH, runner=runner.summary(), fps=FPS, dt=runner.dt, sub=runner.sub, save_every=runner.save_every, ZT=ZT, XPIN=XPIN, meta_file=runner.meta_file, result=result), open(os.path.join(RUN, "episode.json"), "w"), indent=1)
    sm = runner.summary(); print("episode done: %s; %d segments, %d steps, solver wall %.0f s, total wall %.0f s" % (result, sm["segments"], sm["steps"], sm["solver_wall_s"], time.time() - t_start))
