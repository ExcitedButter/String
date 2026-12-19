#!/usr/bin/env python
"""Pick a pin-tumbler lock by feel: one episode (run inside a GPU worker entry; IK on the CPU between solver segments).

  python run_lock.py <name> --seed S --mode closed                 feedback policy (below)
  python run_lock.py <name> --seed S --mode closed --tau-fixed 40  control: the same policy, the wrench torque held at a fixed value (mN m)
  python run_lock.py <name> --seed S --mode replay --ref <run>     control: OPEN LOOP, the hand commands of another episode replayed
  --dry   IK and geometry only

THE LOCK (hidden from the policy): binding order (chamber offsets), key pin lengths, pin friction and return-spring preload come from
--seed (lock_scene.lock_params). The policy never reads the seed, the lock parameters, or any simulated pose of plug / pins / tools.

WHAT THE POLICY KNOWS: the nominal lock geometry (where the keyway and the three pins are, the height of the key pins' lower ends at
rest), its own hand commands, and the tie forces of the force-controlled finger links (tactile_loop.SegmentRunner; force minus tare):
  F_pick  = vertical sum of the tie forces of the five links that hold the pick (thumb tip, index / middle tip and middle phalanx)
            = the force the pick tip puts on a pin (exact when quasi-static, whatever the grip force)
  tau_w   = moment about the plug axis of the tie force of the left index fingertip, which presses on the wrench handle

POLICY (closed)
  grasp     the thumb closes on the pick's handle (force-capped). Tare in the air.
  tension   the left index finger goes down on the wrench handle until tau_w is felt, then regulates tau_w to the target by moving the
            finger (P control on the measured torque through the soft tie).
  probe     every unset pin gets one PUMP: in ONE solver segment the pick rises --h-probe mm above the pin's rest contact and comes
            back down (friction-critical: no restart while a pin is loaded). Felt: median F_pick from the contact to the top. A pin whose
            force stands out (>= --ratio x the lowest) is the BINDING pin (held by friction: stiff); the others feel like their spring.
            Nobody stands out -> torque too low: target x --up. (fixed-torque control: gives up after --max-fail rounds)
  lift      the binding pin is pumped higher and higher (+ --dh mm per pump). After every pump:
              SET     tau_w has DROPPED (the plug turned a step: the finger's soft tie relaxed) -> pin done, torque restored
              JAM     F_pick near the top > --f-lim and no set -> torque too high: target x --down (fixed-torque control: failure counted)
  yield     after every set: did tau_w fall by more than 35 % (the plug ran away), or can the finger advance 2.5 mm without tau_w
            coming back? Then the pick is taken OUT (it would stop the plug after a few degrees) and the finger advances 2 x 2.5 mm:
            tau_w does not come back -> the plug is FREE -> turn. Otherwise the pick goes in again.
  turn      the finger pushes the handle round the plug axis in 10 deg segments (torque watched) to 90 deg. WRENCH CHECK after every segment:
            a free plug needs at least the return spring's torque (lowest nominal preload 2.5 mN m + 2 mN m/rad x commanded angle) and the
            fingertip must feel a force (> 0.03 N). Otherwise "wrench lost" (the finger slipped off the handle: the plug has gone back to its
            stop and the pins have fallen): the finger moves out sideways, up, back over the handle's rest place and down until it feels it, the pick
            goes in again and picking restarts (once); a second loss -> give up. Only a turn that passes every check counts as opened."""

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
OUT = SP.out("sweep", "lockpick")       # run outputs (outside the repository): $SW_OUT/sweep/lockpick/runs/<name>
ap = argparse.ArgumentParser()
ap.add_argument("name"); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--mode", default="closed", choices=["closed", "replay"]); ap.add_argument("--ref", default=None)
ap.add_argument("--tau0", type=float, default=15.0, help="initial torque target mN m"); ap.add_argument("--tau-fixed", type=float, default=None); ap.add_argument("--tau-max", type=float, default=30.0); ap.add_argument("--tau-min", type=float, default=4.0)
ap.add_argument("--up", type=float, default=1.4); ap.add_argument("--down", type=float, default=0.65)
ap.add_argument("--h-probe", type=float, default=1.0); ap.add_argument("--dh", type=float, default=0.8); ap.add_argument("--h-max", type=float, default=5.0); ap.add_argument("--f-lim", type=float, default=0.7)
ap.add_argument("--ratio", type=float, default=1.3); ap.add_argument("--dbind", type=float, default=0.05, help="N: least excess of the binding pin's peak over the lowest peak")
ap.add_argument("--set-frac", type=float, default=0.1); ap.add_argument("--set-abs", type=float, default=1.0, help="mN m")
ap.add_argument("--max-rounds", type=int, default=12); ap.add_argument("--max-fail", type=int, default=2); ap.add_argument("--stop-after", default=None)
ap.add_argument("--v-up", type=float, default=6.0, help="mm/s"); ap.add_argument("--turn-deg", type=float, default=92.0)
ap.add_argument("--Kw", type=float, default=60.0); ap.add_argument("--Fw", type=float, default=1.0); ap.add_argument("--Ks", type=float, default=6000.0); ap.add_argument("--Fs", type=float, default=5.0)
ap.add_argument("--Kt", type=float, default=2000.0); ap.add_argument("--Ft", type=float, default=3.5); ap.add_argument("--mu-f", type=float, default=0.8); ap.add_argument("--E-pick", type=float, default=1e9); ap.add_argument("--E-link", type=float, default=5e6)
ap.add_argument("--incr", type=float, default=5e-3); ap.add_argument("--inner", type=int, default=20); ap.add_argument("--eps-v", type=float, default=3e-4); ap.add_argument("--coarse", action="store_true"); ap.add_argument("--dry", action="store_true"); ap.add_argument("--rho-pick", type=float, default=700.0); ap.add_argument("--pcg-tol", type=float, default=1e-3)
a = ap.parse_args()
import lock_mesh as M, lock_scene as S, keys as KY
from lock_robot import Robot, cruise, minjerk
import tactile_loop as TL
from scipy.signal import medfilt

RUN = os.path.join(OUT, "runs", a.name); os.makedirs(RUN, exist_ok=True)
rb = Robot(); FPS = 50; LP = S.lock_params(a.seed); O = np.array(S.O_DEF)
RETR = 7.5                                              # cm: the pick hand's retracted position (tip outside the lock)
XPIN = [-(100 * (M.PIN_Y[j] - M.PIN_Y[1])) for j in range(3)]       # cm: command T_x that puts the pick tip under pin j (the lock axis is -x)
Z_REST = 0.30 - KY.Z_TRAV                               # cm: command T_z at which the tip's top is at the nominal rest height of the key pins' lower ends
R_W = 0.046                                             # m: nominal lever arm of the wrench finger
TAU_RET0, K_RET_NOM = 2.5e-3, S.K_RET                    # N m, N m/rad: the lowest return-spring preload of the nominal design (2.5-4.0 mN m; the lock's own value is hidden) and its stiffness
AXIS = np.array([O[1], O[2]])                           # the plug axis in the world y-z plane (m)
kf0 = rb.start(T=[RETR, 0, 0], Lw=[0, 0, 0.5], th=0.8)
print("start: IK error %.3f cm, margins %s, gap between the hands %.2f cm" % (rb.start_err, rb.margins(), rb.hands_gap()), flush=True)
PICK0 = S.to_lock((KY.TIP0 + [RETR, 0, 0.06]) / 100.0, O)     # the pick starts lying on the open hand's fingers, 0.6 mm above them


def make_cfg():
    cfg, info = S.make_scene(os.path.join(RUN, "scene"), LP, O=O, tools=("wrench", "pick"), pick_pose=PICK0, E_pick=a.E_pick, rho_pick=a.rho_pick, pcg_tol=a.pcg_tol, incr=a.incr, rigid_coarse=a.coarse, inner=a.inner, eps_v=a.eps_v)
    make_cfg.info = info
    return cfg


def post(cfg, ch):
    ex = cfg["contact_table"]["exclude"]; mech = ["plug"] + ["kp%d" % i for i in range(3)] + ["dr%d" % i for i in range(3)]
    names = [c["name"] for c in cfg["colliders"] if c["name"].startswith("hand_")] + [g["body"] for g in ch.meta["links"].values()]
    ex.extend([n, m] for n in names for m in mech)


make_cfg(); INFO = make_cfg.info
SUP = ["right_index", "right_middle", "right_index_MP", "right_middle_MP"]; fingers = ["right_thumb"] + SUP + ["left_index"]
Kd = {"right_thumb": a.Kt, "left_index": a.Kw, **{s: a.Ks for s in SUP}}; Fd = {"right_thumb": a.Ft, "left_index": a.Fw, **{s: a.Fs for s in SUP}}
runner = TL.SegmentRunner(RUN, rb.hand_mesh(), fingers, make_cfg, objects=["pick", "wrench"], mu=a.mu_f, fc=dict(K=Kd, F_max=Fd, friction=a.mu_f, mu_hand=0.5, E=a.E_link),
                          solver=SP.CS_RUN_SPRING, save_every=5, post_install=post)
runner.append(kf0)
SIG = []; EV = []; PH = []
RL = ["right_thumb_tip", "right_index_tip", "right_middle_tip", "right_index_MP", "right_middle_MP"]; LL = "left_index_tip"
TARE = dict(pick=np.zeros(3), wf=np.zeros(3), wm=0.0); IDX = {}


def link_moment(sig, link):
    """Moment (N m) about the plug axis (world +x through AXIS) of measured tie-spring force vectors at COMMAND anchors, per saved step. This is identical because each anchor displacement is parallel to its force."""
    if not IDX:
        meta = _sw.load_json(runner.meta_file); x0 = np.load(os.path.join(runner.sim, "x_0.npy")).astype(np.float64)
        for nm, g in meta["links"].items():
            ib = np.array([int(np.argmin(np.linalg.norm(x0 - np.array(p), axis=1))) for p in g["anchors"]]); ig = np.array([int(np.argmin(np.linalg.norm(x0 - np.array(p), axis=1))) for p in g["ghost_anchors"]])
            IDX[nm] = (ib, ig, meta["spring_offset"] + g["springs"][0], meta["spring_offset"] + g["springs"][1])
    ib, ig, a0, a1 = IDX[link]; m = []
    for st in sig[link]["steps"]:
        X = np.load(os.path.join(runner.sim, "x_%d.npy" % st)).astype(np.float64); T = np.load(os.path.join(runner.sim, "springs_%d.npy" % st))[a0:a1, 1]
        d = X[ig] - X[ib]; Fv = T[:, None] * d / np.linalg.norm(d, axis=1)[:, None]; r = X[ig][:, 1:] - AXIS; m.append(float((r[:, 0] * Fv[:, 2] - r[:, 1] * Fv[:, 1]).sum()))
    return np.array(m)


def F_pick(sig): return sig["_Fz"] - TARE["pick"][2]             # N, + = the pick pushes a pin up
def tau_w(sig): return sig["_M"] - TARE["wm"]                 # N m, + = the finger turns the plug in the opening direction
TR = dict(t=[], Fz=[], M=[])                                     # raw traces of the two tactile quantities, every saved step


def seg(phase, moves):
    """moves: list of (frames, profile, command dict) or (frames, profile, command dict, path); all in ONE solver segment."""
    f0 = len(rb.Q)
    for mv in moves:
        kf = rb.move(mv[0], prof=mv[1], path=(mv[3] if len(mv) > 3 else None), **mv[2]); runner.append(kf)
        if rb.last_err > 0.05: print("  WARNING: IK error %.3f cm in phase %s, margins %s" % (rb.last_err, phase, rb.margins()), flush=True)
    PH.append((phase, f0, len(rb.Q) - 1))
    if a.dry: return None
    s = runner.run(); SIG.append(s); s["_Fz"] = sum(s[L]["force"] for L in RL)[:, 2]; s["_M"] = link_moment(s, LL)
    TR["t"].append(np.asarray(s[LL]["t"])); TR["Fz"].append(s["_Fz"]); TR["M"].append(s["_M"])
    return s


def event(**kw):
    kw["t"] = runner.step * runner.dt; kw["frame"] = len(rb.Q) - 1; EV.append(kw); print("  EVENT", json.dumps(kw), flush=True)


t_start = time.time(); result = dict(opened=False, sets=[], turned=0.0, insert_blocked=False)


def save_all():
    rb.save_motion(os.path.join(RUN, "motion.npz"), extra=dict(phases=PH, args=vars(a)))
    if not a.dry:
        for s in SIG: s.pop("_Fz", None); s.pop("_M", None)
        allsig = TL.concat(SIG)
        np.savez_compressed(os.path.join(RUN, "signals.npz"), **{"%s__%s" % (L, k): v for L, d in allsig.items() for k, v in d.items()}, tare_pick=TARE["pick"], tare_wf=TARE["wf"], tare_wm=TARE["wm"], tr_t=np.concatenate(TR["t"]), tr_Fz=np.concatenate(TR["Fz"]), tr_M=np.concatenate(TR["M"]))
        json.dump(dict(args=vars(a), events=EV, phases=PH, runner=runner.summary(), fps=FPS, dt=runner.dt, sub=runner.sub, save_every=runner.save_every, meta_file=runner.meta_file, info=INFO, RL=RL, LL=LL, result=result),
                  open(os.path.join(RUN, "episode.json"), "w"), indent=1)
        sm = runner.summary(); print("episode done: %d segments, %d steps, solver wall %.0f s (stepping %.0f s), total wall %.0f s" % (sm["segments"], sm["steps"], sm["solver_wall_s"], sm["solver_steps_s"], time.time() - t_start))
    else:
        print("dry run: %d frames (%.1f s), phases %d, final margins %s, hands gap %.2f" % (len(rb.Q), len(rb.Q) / FPS, len(PH), rb.margins(), rb.hands_gap()))


try:
    # ================================================================ replay (open-loop control)
    if a.mode == "replay":
        ref = np.load(os.path.join(OUT, "runs", a.ref, "motion.npz"), allow_pickle=True); cmds = json.loads(str(ref["cmd"])); refph = json.loads(str(ref["scene"]))["phases"]
        assert np.allclose(cmds[0]["T"], rb.cmd["T"]) and np.allclose(cmds[0]["Lw"], rb.cmd["Lw"]), "the reference starts elsewhere"
        tared = set()
        for ph, f0, f1 in refph:                            # the same segmentation as the reference episode
            mv = [(1, (lambda u: u), dict(T=cmds[f]["T"], Lw=cmds[f]["Lw"], th=cmds[f]["th"])) for f in range(f0, f1 + 1)]; s = seg(ph, mv)
            if not a.dry and ph in ("still", "hold") and ph not in tared:   # tares for the plots only (taken as in the closed loop; the replay decides nothing)
                tared.add(ph)
                if ph == "still": TARE["wf"] = s[LL]["force"][-6:].mean(0); TARE["wm"] = float(s["_M"][-6:].mean())
                else: TARE["pick"] = sum(s[L]["force"] for L in RL)[-8:].mean(0)
        event(kind="end", mode="replay", ref=a.ref, wall_s=time.time() - t_start)
    else:
        # ============================================================ grasp + tares
        s = seg("still", [(8, cruise, {})])
        if not a.dry:
            TARE["wf"] = s[LL]["force"][-6:].mean(0); TARE["wm"] = float(s["_M"][-6:].mean())
        seg("grasp", [(15, cruise, dict(th=-0.2)), (10, cruise, {})])
        s = seg("hold", [(10, cruise, {})])
        if not a.dry:
            Fz = sum(s[L]["force"] for L in RL); TARE["pick"] = Fz[-8:].mean(0)
            event(kind="tare", pick_sum=TARE["pick"].tolist(), pick_std=Fz[-8:].std(0).tolist(), thumb=s["right_thumb_tip"]["force"][-4:].mean(0).tolist(), supports={L: s[L]["force"][-4:].mean(0).tolist() for L in RL[1:]},
                  wrench_force=TARE["wf"].tolist(), wrench_moment=TARE["wm"], pick_weight=INFO["mass"]["pick"] * 9.81)
        # ============================================================ insert the pick (free motion) and find the wrench handle
        s = seg("insert", [(60, minjerk, dict(T=[XPIN[0], 0, 0])), (5, cruise, {})])
        if not a.dry:
            f = F_pick(s); blocked = bool(abs(f[-4:].mean()) > 0.08); event(kind="inserted", F_pick_max=float(np.abs(f).max()), F_pick_end=float(f[-4:].mean()), F_pick_std=float(f[-8:].std()), blocked=blocked)
            if blocked: a.stop_after = "tension"; a.max_rounds = 0; result["insert_blocked"] = True      # the pick is felt to be pressed against something after the insertion: no picking
        tau_t = (a.tau_fixed if a.tau_fixed is not None else a.tau0) * 1e-3; adapt = a.tau_fixed is None
        st = dict(tau=0.0, contact=False, adv=0.0)

        def press(dz_mm, nf=4, hold=3):
            """Move the wrench finger down by dz (mm, + = more torque); returns the torque felt at the end (mean of the last 60 ms)."""
            s = seg("tension", [(nf, cruise, dict(Lw=rb.cmd["Lw"] - [0, 0, 0.1 * dz_mm])), (hold, cruise, {})])
            if a.dry: return st["tau"]
            tw = tau_w(s); st["trace"] = tw; return float(np.median(tw[-6:]))

        def regulate(target, max_it=24, tol=0.12):
            """P control of the wrench torque by the finger's height. Returns 'ok', 'yield' (the plug gives way) or 'limit'."""
            slack = 0.0
            for it in range(max_it):
                err = target - st["tau"]
                if abs(err) <= tol * target and st["contact"]: return "ok"
                if not st["contact"]: dz = 3.0
                else: dz = float(np.clip(0.8 * err / (a.Kw * R_W) * 1e3, -3.0, 3.0))
                t0 = st["tau"]; st["tau"] = press(dz)
                if a.dry: st["contact"] = True; st["tau"] = target; return "ok"
                if not st["contact"]:
                    if st["tau"] > 0.8e-3: st["contact"] = True; event(kind="touch_wrench", tau=st["tau"], Lw_z=float(rb.cmd["Lw"][2]))
                    continue
                if dz > 0.5:
                    gain = (st["tau"] - t0) / (a.Kw * R_W * dz * 1e-3)                 # 1 = the handle does not move, 0 = it gives way completely
                    slack = slack + dz if gain < 0.3 else 0.0
                    if slack >= 5.0 and st["tau"] < 0.75 * target: return "yield"
            return "limit"

        def pump(j, h):
            """One pump on pin j: move under it, rise to h mm above the nominal rest contact, come back down: ONE solver segment.
            Felt: F_bind = median of the pick's force from the contact (the force reaches the spring preload) to the top: a binding pin is held by
            friction (the force climbs with the pick's own stiffness, then the pin slides under load), a free pin only shows its spring;
            F_top = the force near the top (last 30 % of the rise);
            the wrench torque before and after."""
            mv = []
            if abs(rb.cmd["T"][0] - XPIN[j]) > 1e-6: mv.append((max(8, int(round(abs(rb.cmd["T"][0] - XPIN[j]) / 4.0 * FPS))), minjerk, dict(T=[XPIN[j], 0, 0])))
            mv.append((4, cruise, {}))
            zt = Z_REST + 0.1 * h; n_up = max(6, int(round(10 * zt / a.v_up * FPS)))
            mv += [(n_up, cruise, dict(T=[XPIN[j], 0, zt])), (3, cruise, {}), (max(5, n_up // 2), cruise, dict(T=[XPIN[j], 0, 0])), (7, cruise, {})]
            s = seg("pump%d" % j, mv)
            if a.dry: return dict(pin=j, h=h, F_bind=0.0, F_top=0.0, F_peak=0.0, tau0=st["tau"], tau1=st["tau"], drop=0.0, set=False)
            spf = runner.sub // runner.save_every; f = F_pick(s); tw = tau_w(s); n0 = sum(m[0] for m in mv[:-4]) * spf       # samples before the rise (the move under the pin + 4 still frames)
            n1 = min(len(f), n0 + (n_up + 3) * spf)                                                                            # end of the rise + the 3 still frames at the top
            base = float(np.median(f[max(0, n0 - 6): n0])); g = medfilt(f - base, 5)[n0:n1]                                    # relative to the level just before the rise; 50 ms median (single-sample contact glitches are not a feel)
            zc = np.array([10.0 * zt * cruise(min((k + 1) / float(spf) / n_up, 1.0)) for k in range(n1 - n0)])                # commanded rise (mm) at every sample
            on = (g > 0.09); on = on & np.r_[on[1:], False] & np.r_[on[2:], False, False] & np.r_[on[3:], False, False, False]     # contact = the force stays above 0.09 N (the pins' spring preload is felt) for 4 samples (40 ms)
            if on.any():
                ic = int(np.argmax(on)); zcont = float(zc[ic]); win = np.arange(len(g)) >= ic + int(round(0.2 / max(zc[-1] / (spf * n_up), 1e-6)))        # from 0.2 mm after the contact to the top
                F_bind = float(np.median(g[win])) if win.sum() >= 4 else float(np.median(g[-4:])); contact = zcont - 10.0 * Z_REST
            else: F_bind = 0.0; contact = None
            F_top = float(np.median(g[int(0.7 * len(g)):]))
            t_b = float(np.median(tw[max(0, n0 - 5): n0 + 1])); t_a = float(np.median(tw[-6:])); thr = max(a.set_frac * t_b, a.set_abs * 1e-3)
            r = dict(pin=j, h=h, F_bind=F_bind, F_top=F_top, F_peak=float(g.max()), contact_mm=contact, tau0=t_b, tau1=t_a, tau_min=float(tw[n0:].min()), tau_max=float(tw[n0:].max()))
            if t_b - t_a <= thr and t_b - t_a > 0.3 * thr:           # a doubtful drop: wait 0.1 s (one more solver segment: whatever friction still held is let go) and read the torque again
                s2 = seg("settle", [(5, cruise, {})]); t_a = float(np.median(tau_w(s2)[-6:])); r["tau1"] = t_a; r["settled"] = True
            r["drop"] = t_b - t_a; r["set"] = bool(r["drop"] > thr); st["tau"] = t_a
            return r

        def gain_press(dz=2.5):
            """The finger advances dz mm: against a binding pin the torque rises by K_w r dz (the soft tie is compressed, gain 1); if the plug
            turns with the finger it hardly changes (gain 0)."""
            t0 = st["tau"]; st["tau"] = press(dz, nf=5, hold=8); return (st["tau"] - t0) / (a.Kw * R_W * dz * 1e-3)

        def yield_check(last):
            """After a set: is the plug free? A pick in the keyway stops the plug after a few degrees, so the decisive test is made with the
            pick OUT: (1) candidate if the torque fell by more than 35 % in the pump (the plug ran away), or the finger can advance 2.5 mm
            without the torque coming back, or no pin is left; (2) pick out, the finger advances 2 x 2.5 mm: free if the torque does not
            come back either time. Not free -> pick in again. Returns True if the plug is free (the pick is then already outside)."""
            if a.dry: return not unset
            g1 = None; cand = (last is not None and last["drop"] > 0.35 * last["tau0"]) or not unset
            if not cand: g1 = gain_press(); cand = g1 < 0.3
            if not cand: event(kind="yield_test", gains=[g1], tau=st["tau"], yields=False, pick="in"); return False
            seg("withdraw", [(50, minjerk, dict(T=[RETR, 0, 0])), (3, cruise, {})]); gains = [gain_press(), gain_press()]; free = gains[-1] < 0.3
            event(kind="yield_test", gains=([g1] if g1 is not None else []) + gains, tau=st["tau"], yields=bool(free), pick="out", big_drop=bool(last is not None and last["drop"] > 0.35 * last["tau0"]))
            if not free: seg("insert", [(60, minjerk, dict(T=[XPIN[0], 0, 0])), (5, cruise, {})])
            return free

        res = regulate(tau_t)
        if not a.dry: event(kind="tension", result=res, tau=st["tau"], target=tau_t, Lw_z=float(rb.cmd["Lw"][2]))
        def reseat():
            """The finger lost the wrench during the turn. Without torque the return spring turns the plug back to its stop (nominal design),
            so the handle is back at its rest place and the pins have fallen. The finger moves out sideways at its height (2.5 cm away from the
            lock face and 2.5 cm outward along the handle: clear of the handle even if it slipped below it; checked on the baked hand meshes),
            up, back over the handle's rest place and down until it feels the handle (regulate's contact search, as at the start)."""
            side = rb.cmd["Lw"] + [2.5, -2.5, 0.0]; zu = max(float(side[2]), 1.3)
            seg("reseat", [(25, minjerk, dict(Lw=side)), (25, minjerk, dict(Lw=np.array([side[0], side[1], zu]))), (25, minjerk, dict(Lw=np.array([0.0, 0.0, zu]))),
                           (15, minjerk, dict(Lw=np.array([0.0, 0.0, 0.5]))), (5, cruise, {})])
            st["contact"] = False; st["tau"] = 0.0

        fails = 0; rnd = 0; lost = 0; result["wrench_lost"] = 0
        while True:                                   # one attempt; another one only after the finger lost the wrench in the turn (at most once)
            unset = [0, 1, 2]; opened = False
            while a.stop_after != "tension" and rnd < a.max_rounds and not opened:
                rnd += 1
                if not unset: unset = [0, 1, 2]; event(kind="recount", reason="every pin counted as set but the plug is not free: all pins probed again")
                # ---- probe every unset pin
                pr = {}; got_set = None; last = None
                for j in list(unset):
                    r = pump(j, a.h_probe); pr[j] = r; event(kind="probe", round=rnd, **r)
                    if r["set"]: got_set = j; break
                if a.dry:
                    got_set = unset[0]
                if got_set is None:
                    jb = max(pr, key=lambda j: pr[j]["F_bind"]); lows = [pr[j]["F_bind"] for j in pr if j != jb]
                    if lows: base = min(lows); st["F_spring"] = base
                    else: base = st.get("F_spring", 0.15)
                    binding = pr[jb]["F_bind"] >= max(a.ratio * base, base + a.dbind)
                    event(kind="decide", round=rnd, peaks={str(j): pr[j]["F_bind"] for j in pr}, binder=(jb if binding else None), base=base, tau_target=tau_t)
                    if not binding:
                        if adapt and tau_t < a.tau_max * 1e-3: tau_t = min(tau_t * a.up, a.tau_max * 1e-3); event(kind="torque_up", reason="no pin binds", tau_target=tau_t)
                        else:
                            fails += 1; event(kind="fail", reason="no pin binds", fails=fails)
                            if fails >= a.max_fail: break
                        res = regulate(tau_t); continue
                    # ---- pump the binding pin higher and higher
                    h = a.h_probe; last = pr[jb]
                    while True:
                        if last["F_top"] > a.f_lim:
                            if last["F_bind"] < 0.4 * last["F_top"]:          # low force on the way, a steep rise only at the end: the pin ran into its end stop without a set -> it was not the binding pin
                                event(kind="not_binding", pin=jb, F_bind=last["F_bind"], F_top=last["F_top"]); break
                            if adapt and tau_t > a.tau_min * 1e-3: tau_t = max(tau_t * a.down, a.tau_min * 1e-3); event(kind="torque_down", reason="jam: pin %d does not give way at %.2f N" % (jb, last["F_top"]), tau_target=tau_t)
                            else: fails += 1; event(kind="fail", reason="jam", pin=jb, F_top=last["F_top"], fails=fails)
                            break
                        h += a.dh
                        if h > a.h_max + 1e-9:
                            fails += 1; event(kind="fail", reason="no set at the highest lift", pin=jb, fails=fails); break
                        if regulate(tau_t) == "yield": break
                        last = pump(jb, h); event(kind="lift", round=rnd, **last)
                        if last["set"]: got_set = jb; break
                    if fails >= a.max_fail and not adapt: break
                    if fails >= a.max_fail + 2: break
                if got_set is not None:
                    unset.remove(got_set); result["sets"].append(got_set); event(kind="SET", pin=got_set, order=len(result["sets"]), unset=list(unset))
                    if yield_check(last): opened = True; event(kind="YIELD", tau=st["tau"], sets=list(result["sets"])); break
                res = regulate(tau_t)
                if not a.dry: event(kind="tension", result=res, tau=st["tau"], target=tau_t, Lw_z=float(rb.cmd["Lw"][2]))
                if res == "yield" and yield_check(None): opened = True; event(kind="YIELD", tau=st["tau"], sets=list(result["sets"]))
            # ======================================================== pick out (if it is not yet); turn the plug if it gave way
            if abs(rb.cmd["T"][0] - RETR) > 1e-6: seg("withdraw", [(50, minjerk, dict(T=[RETR, 0, 0])), (3, cruise, {})])
            if not opened: break
            fk = rb.k["left"].fk(rb.q["left"]); c0 = KY.WC + rb.cmd["Lw"] + [0, 0, 0.3 + 0.75]; r0 = np.array([c0[1] - O[1] * 100, c0[2] - O[2] * 100]); L0 = rb.cmd["Lw"].copy(); ang = 0.0   # finger centre relative to the axis (cm)
            def arc(a0, a1):
                def path(u):
                    al = np.radians(a0 + u * (a1 - a0)); return dict(Lw=L0 + [0.0, r0[0] * np.cos(al) - r0[1] * np.sin(al) - r0[0], r0[0] * np.sin(al) + r0[1] * np.cos(al) - r0[1]])
                return path
            tstate = "done"
            while ang < a.turn_deg - 1e-6:
                a1 = min(ang + 10.0, a.turn_deg); s = seg("turn", [(max(4, int(round((a1 - ang) / 45.0 * FPS))), cruise, {}, arc(ang, a1))]); ang = a1
                if a.dry:
                    if os.environ.get("LP_DRY_LOST") and lost == 0: tstate = "lost"; break        # dry-run test of the recovery path only
                    continue
                tw = tau_w(s); tq = float(tw[-4:].mean()); fw = float(np.linalg.norm(s[LL]["force"][-4:].mean(0) - TARE["wf"])); need = TAU_RET0 + K_RET_NOM * np.radians(ang)
                event(kind="turn", cmd_deg=ang, tau=tq, tau_max=float(tw.max()), tau_need=need, finger_force=fw, margin=min(rb.margins().values()))
                if tq > 0.040: event(kind="blocked", cmd_deg=ang, tau=tq); tstate = "blocked"; break
                if tq < need or fw < 0.03:
                    # a free plug turned by the finger needs at least the return spring's torque (lowest nominal preload + stiffness x angle):
                    # less than that, or no force on the fingertip, means the finger is no longer on the wrench
                    event(kind="wrench_lost", cmd_deg=ang, tau=tq, tau_need=need, finger_force=fw); tstate = "lost"; break
            if tstate == "lost":
                lost += 1; result["wrench_lost"] = lost
                if lost >= 2: event(kind="fail", reason="wrench lost in the turn a second time: gave up"); break
                reseat(); seg("insert", [(60, minjerk, dict(T=[XPIN[0], 0, 0])), (5, cruise, {})])
                res = regulate(tau_t)
                if not a.dry: event(kind="tension", result=res, tau=st["tau"], target=tau_t, Lw_z=float(rb.cmd["Lw"][2]), after="reseat")
                if not st["contact"]: event(kind="fail", reason="the wrench handle was not found again: gave up"); break
                if rnd >= a.max_rounds or (fails >= a.max_fail and not adapt): event(kind="fail", reason="no rounds left after the re-seat"); break
                continue
            result["opened"] = (tstate == "done"); result["turned"] = ang
            break
        seg("end", [(15, cruise, {})])
        event(kind="end", opened=result["opened"], sets=result["sets"], turned_cmd=result["turned"], tau_target=tau_t, rounds=rnd, wall_s=time.time() - t_start)
except Exception as ex:
    import traceback; traceback.print_exc(); result["error"] = repr(ex)
    try: event(kind="end", opened=False, error=repr(ex), sets=result["sets"], wall_s=time.time() - t_start)
    except Exception: pass
save_all()
