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
ap.add_argument("--replay-ref", default="c2")
a = ap.parse_args()
_ref=_sw.load_json(os.path.join(OUT,"runs",a.replay_ref,"episode.json"))
_keep={k:getattr(a,k) for k in ("name","seed","dry","replay_ref")}
for k,v in _ref["args"].items(): setattr(a,k,v)
for k,v in _keep.items(): setattr(a,k,v)
a.mode="replay"

HID = dict(dx=0.0, dy=0.0, phase=0.0, preload=a.preload)
if a.seed is not None:
    import numpy as _np
    _g = _np.random.default_rng(2000 + a.seed); _r = 1.5e-3 * _np.sqrt(_g.uniform()); _th = _g.uniform(0, 2 * _np.pi)
    HID = dict(dx=float(_r * _np.cos(_th)), dy=float(_r * _np.sin(_th)), phase=float(_g.uniform(-22.5, 22.5)), preload=float(_g.uniform(0.7, 1.3)))
    a.preload = HID["preload"]
    print("HIDDEN START (scene only): seed %d  bottle offset %.2f, %.2f mm  outer-cap phase %.1f deg  lift-spring preload %.2f N" % (a.seed, 1e3 * HID["dx"], 1e3 * HID["dy"], HID["phase"], HID["preload"]), flush=True)
import cap_mesh as M, cap_scene as S
from cap_robot import Robot, FING, BX, BY, ZG, e_r, GRASP_DZ
import tactile_loop as TL

RUN = os.path.join(OUT, "runs", a.name); os.makedirs(RUN, exist_ok=True)
rb = Robot(); FPS = 50; USE_LEFT = (a.bottle == "free") and not a.no_left
OPEN = {f: 1.0 for f in FING}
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
SIG = []; EV = []; PH = []
LINKS = ["%s_tip" % s for s in fingers]; TARE = {L: np.zeros(3) for L in LINKS}


def event(**kw):
    kw["t"] = runner.step * runner.dt; EV.append(kw); print("  EVENT", json.dumps(kw), flush=True)


# TRUE OPEN LOOP: exact saved hand keyframes and original solver segment boundaries.
# Source policy events are not copied as observations or verdicts on this new start.
t_start=time.time()
source=os.path.join(OUT,"runs",a.replay_ref)
with np.load(os.path.join(source,"motion.npz"),allow_pickle=True) as z:
    qsrc=np.asarray(z["joint_q"]); csrc=json.loads(str(z["cmd"]))
ksrc={sd:np.load(os.path.join(source,"asset","hand_%s_kf.npy"%sd)) for sd in runner.kf}
for sd in ksrc: np.testing.assert_allclose(kf0[sd][0],ksrc[sd][0],atol=1e-7,rtol=0)
PH=[tuple(v) for v in _ref["phases"]]
tare_step=round(next(e["t"] for e in _ref["events"] if e["kind"]=="tare")/runner.dt)
prev=0
for segment in _ref["runner"]["log"]:
    end=segment["end"]//runner.sub
    runner.append({sd:ksrc[sd][prev+1:end+1] for sd in ksrc})
    if not a.dry:
        sg=runner.run();SIG.append(sg)
        if runner.step==tare_step:
            for L in LINKS:TARE[L]=sg[L]["force"][-8:].mean(0)
            event(kind="tare",tare={k:v.tolist() for k,v in TARE.items()})
    prev=end
rb.Q=[v for v in qsrc];rb.cmd_log=csrc
result=dict(free=None,strokes=_ref["result"]["strokes"],replay_ref=a.replay_ref)
event(kind="end",free=None,strokes=result["strokes"],replay_ref=a.replay_ref,wall_s=time.time()-t_start)
rb.save_motion(os.path.join(RUN, "motion.npz"), extra=dict(phases=PH, args=vars(a)))
if not a.dry:
    allsig = TL.concat(SIG)
    np.savez_compressed(os.path.join(RUN, "signals.npz"), **{"%s__%s" % (L, k): v for L, d in allsig.items() for k, v in d.items()}, **{"tare_" + L: TARE[L] for L in LINKS})
    json.dump(dict(args=vars(a), events=EV, phases=PH, runner=runner.summary(), fps=FPS, dt=runner.dt, sub=runner.sub, save_every=runner.save_every, meta_file=runner.meta_file, info=INFO, links=LINKS, use_left=USE_LEFT,
                   BX=BX, BY=BY, ZG=ZG, result=result), open(os.path.join(RUN, "episode.json"), "w"), indent=1)
    sm = runner.summary(); print("episode done: %d segments, %d steps, solver wall %.0f s (stepping %.0f s), total wall %.0f s" % (sm["segments"], sm["steps"], sm["solver_wall_s"], sm["solver_steps_s"], time.time() - t_start))
else:
    print("dry run: %d frames (%.1f s), phases %d" % (len(rb.Q), len(rb.Q) / FPS, len(PH)))
