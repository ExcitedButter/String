#!/usr/bin/env python
"""Fasten and release a side-release buckle by feel: one episode (run inside a GPU worker entry; IK on the CPU between segments).
v3.4 (2026-11-30, round 3): the fasten is v3.3 unchanged (run_bk.py); the RELEASE is new (see RELEASE v3.4 below and the notes at the end).

  python run_bk3.py <name> [--start apart|latched] [--release closed|onesided|insufficient|none]
           [--off dx dy dz (mm)] [--pitch deg] [--k-scale s]      HIDDEN start parameters (never read by the policy)
  --replay <run>   CONTROL (a): replay EVERY command of another run frame by frame (incl. its per-segment probe force caps), cut into the
                   same solver segments, no feedback
  --dry            IK and geometry only (CPU)

Tactile signals: as v3.3 (tie force of each force-controlled fingertip link minus its free weight; P = pull felt by the left hand after
the right hand moved to the buttons). The policy reads only these, the per-finger normal forces and its own commands, never a pose.

RELEASE v3.4
  re-grasp  as v3.3 (open, move past, index up under the housing, slide +x until the index FEELS the mid rib); NEW: the index then closes
            until it pushes the housing up with --ipress (pinch against the thumb; round 2 caught only the rib's tip and slid under it).
  touch     thumb and middle close until each feels a button (--touch); tare. SEAT: pull until --p-seat (free play taken up).
  squeeze   per finger, 0.25 mm per segment, until that finger's force-vs-travel slope jumps (>= --s-bot N/mm in two consecutive
            readings: its pad has reached the housing = the button is pushed as far as it goes) or its force reaches --n-f-max.
            The left hand holds a light pull --p-sq (follows the male in / out); the index re-presses if its force drops.
  loaded    before EVERY probe: both squeezing fingers must still push >= max(--n-load, --load-frac x their bottoming force), else they
            are re-seated by feel (close more); a probe is never taken with unloaded buttons.
  probe     ONE segment, FORCE-CAPPED BY CONSTRUCTION: for the probe and its back-off the left fingertips' tie springs along the two
            link axes that carry the pull (u, e1; the grip axis e2 is untouched) are capped (--cap-e1, u at 0.4 x that: no sideways
            force), so the left hand cannot pull harder than ~2.5-3 N whatever happens; the hand travels --probe-mm (> the latch's free
            play). Pull felt >= --p-hold: HELD (the links saturate without travel) -> back off, re-centre the male (left hand z, the
            sequence --recentre mm) and probe again; below: CLEAR -> keep pulling with the squeeze kept.
  verify    after a clear: open the buttons, retake the housing by feel, pull 28 mm: largest pull < --p-verify = RELEASED (felt).
  controls  --release onesided: only the middle finger squeezes (same probes, re-centring, pull and verification); --release
            insufficient: both fingers squeeze only --insuff-mm past the touch. Both controls always do the pull-out + verification.
"""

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
OUT = SP.out("buckle")                  # run outputs (outside the repository): $SW_OUT/buckle/runs/<name>
# --solver names of the original task directory -> binaries. cs_run_patched = build of solver_patches/buckle_patched.diff (not committed).
SOLVERS = {"cs_run_patched": os.environ.get("SW_CS_RUN_PATCHED", os.path.join(OUT, "cs_run_patched")), "cs_run_spring": SP.CS_RUN_SPRING}
ap = argparse.ArgumentParser()
ap.add_argument("name"); ap.add_argument("--start", default="apart", choices=["apart", "latched"]); ap.add_argument("--fasten", default="closed", choices=["closed", "none"])
ap.add_argument("--release", default="closed", choices=["closed", "onesided", "insufficient", "none"]); ap.add_argument("--replay", default=None); ap.add_argument("--replay-until", default=None, help="replay only up to the last segment of this phase of the source run (e.g. reseat = end of the fasten)"); ap.add_argument("--dry", action="store_true")
ap.add_argument("--off", type=float, nargs=3, default=[0.0, 0.0, 0.0], help="mm, HIDDEN: offset of the female part + right hand"); ap.add_argument("--pitch", type=float, default=0.0, help="deg, HIDDEN"); ap.add_argument("--k-scale", type=float, default=1.0, help="HIDDEN: prong stiffness factor")
ap.add_argument("--n-grip", type=float, default=3.5); ap.add_argument("--f-lat", type=float, default=0.4); ap.add_argument("--lat-max", type=float, default=0.6, help="cm: bound of the total lateral correction per axis"); ap.add_argument("--g-lat", type=float, default=0.04, help="cm per N")
ap.add_argument("--r-min", type=float, default=0.8); ap.add_argument("--n-flex", type=int, default=4, help="readings with R >= r-min (the prongs flexing) before a drop counts as a click"); ap.add_argument("--click-after", type=float, default=15.0, help="mm of insertion since the first contact before a drop counts as a click (prior: the catch is ~33 mm past the mouth)"); ap.add_argument("--click-frac", type=float, default=0.2); ap.add_argument("--click-floor", type=float, default=0.35); ap.add_argument("--click-n", type=int, default=2)
ap.add_argument("--r-stop", type=float, default=9.0); ap.add_argument("--p-latch", type=float, default=2.0); ap.add_argument("--tug-mm", type=float, default=6.5); ap.add_argument("--tug-frames", type=int, default=16)
ap.add_argument("--dsq", type=float, default=0.025, help="cm per squeeze segment (2 per level)"); ap.add_argument("--probe-mm", type=float, default=6.0); ap.add_argument("--clear-n", type=int, default=2, help="consecutive low probes (one squeeze level apart) that mean CLEAR"); ap.add_argument("--fmax-rindex", type=float, default=9.0, help="N: force cap of the right index (it holds the housing at the rib during the release)"); ap.add_argument("--probe-frames", type=int, default=16); ap.add_argument("--p-hold", type=float, default=1.7)
ap.add_argument("--p-seat", type=float, default=0.5, help="N: light pull that seats the ears on the catch faces before and during the squeeze"); ap.add_argument("--probe-n-min", type=float, default=0.6); ap.add_argument("--n-sq-max", type=float, default=3.0); ap.add_argument("--sq-max-mm", type=float, default=6.0); ap.add_argument("--insuff-mm", type=float, default=1.2)
ap.add_argument("--rg-over", type=float, default=0.8, help="cm: the re-grasp move goes this far past the target before the rib search"); ap.add_argument("--rib-touch", type=float, default=0.4, help="N: index x-force that means the mid rib is felt"); ap.add_argument("--index-dip", type=float, default=0.5, help="cm: the right index drops this far while the hand moves to the buttons (it passes the mid rib)"); ap.add_argument("--touch", type=float, default=0.2); ap.add_argument("--max-ins", type=float, default=6.2, help="cm: travel limit of the insertion")
ap.add_argument("--ipress", type=float, default=1.0, help="N: upward push of the right index on the housing during the release"); ap.add_argument("--press-after-touch", action="store_true", help="press the index only after thumb and middle touch the buttons (they then counter the push)"); ap.add_argument("--press-after-squeeze", action="store_true", help="press the index only after the squeeze (axial hold for the probes; the squeeze slopes stay those of the buttons)")
ap.add_argument("--s-bot", type=float, default=1.4, help="N/mm: force-vs-travel slope that means the pad has reached the housing (prong alone: ~0.4-0.8)"); ap.add_argument("--n-bot-min", type=float, default=1.0); ap.add_argument("--n-f-max", type=float, nargs="+", default=[4.0], help="N: force at which a squeezing finger stops (one value, or thumb middle)"); ap.add_argument("--max-sq-steps", type=int, default=34)
ap.add_argument("--sq-travel", type=float, nargs=2, default=None, help="mm v5.3: squeeze by TRAVEL past the touch (thumb middle), +--travel-step per attempt, force cap --f-cap; PRIOR from r5L10_f15"); ap.add_argument("--travel-step", type=float, nargs="+", default=[0.5], help="mm per attempt (one value or thumb middle)")
ap.add_argument("--sq-mode", default="slope", choices=["slope", "force"], help="slope = v3.4 (squeeze until the force-travel slope jumps); force = v3.5 (per-finger force targets rising per attempt)")
ap.add_argument("--f-start", type=float, nargs=2, default=[2.5, 3.0], help="v3.5: first squeeze force targets thumb middle (N)"); ap.add_argument("--f-step", type=float, default=0.5); ap.add_argument("--f-cap", type=float, nargs=2, default=[4.5, 5.5])
ap.add_argument("--rib-check", type=float, default=0.0, help="N v5.6: before every probe the index must push the rib along +x at least this much (axial hold of the housing); else the right hand re-finds the rib by feel (+0.6 mm steps, max 8)"); ap.add_argument("--lag-axis", default="norm", choices=["norm", "x"], help="v5.4 x: the probe's link lag is measured along the pull axis only (act - cmd in x), not the tie offset's norm (which includes the grip's own compression: 7 N re-grip -> ~1 mm per finger)"); ap.add_argument("--fr-hold", type=float, default=1.5, help="N: rise of the right hand's x-force during a probe (since the touch tare) that means the pull reached the housing = HELD (v3.7)"); ap.add_argument("--lag-hold", type=float, default=2.0, help="mm: mean lag of the left fingertip links behind their commanded probe travel at the probe's end that means HELD (the capped tie saturated without travel); v3.6"); ap.add_argument("--regrip-left", type=float, default=0.0, help="N: v4.1 before the release the left thumb closes until it presses the male this hard (more yaw friction in the left pinch)"); ap.add_argument("--repress-frac", type=float, default=0.5); ap.add_argument("--repress-step", type=float, default=0.01, help="cm per segment the index closes when its push fell below --repress-frac x --ipress (v4.1: 0.8 / 0.02)"); ap.add_argument("--thumb-plus-index", action="store_true", help="v4.2: the thumb's squeeze target is raised by the index's measured upward push (that part of the thumb's force only pinches the housing against the index)"); ap.add_argument("--centre-y", type=float, default=0.0, help="cm/N v4.3: after the touch (before the index press) a light squeeze (--centre-n) during which the right hand moves along world y by this gain x the thumb+middle sideways force, until it is below 0.12 N twice (the pads' lowest points over the buttons)"); ap.add_argument("--centre-n", type=float, default=1.0); ap.add_argument("--centre-clip", type=float, default=0.04, help="cm per centring step"); ap.add_argument("--centre-range", type=float, default=0.7, help="cm"); ap.add_argument("--centre-drop-index", action="store_true", help="v5.2: the index drops 1.5 mm during the centring so it does not drag the housing"); ap.add_argument("--centre-steps", type=int, default=16); ap.add_argument("--follow-db", type=float, default=0.2, help="N deadband of the y follow"); ap.add_argument("--follow-clip", type=float, default=0.02, help="cm per step of the y follow"); ap.add_argument("--follow-src", default="all", choices=["all", "tm"], help="v4.3 tm: the squeeze-time y follow uses the thumb+middle sideways force only"); ap.add_argument("--follow-y", type=float, default=0.0, help="cm/N: v4.0 lateral admittance: during every squeeze/re-seat step the right hand moves along world y (the buckle's thickness) by this gain x the change of the right fingers' summed y-force since the touch (clip 0.3 mm/step, 6 mm total): it settles where its fingers no longer push the buckle sideways"); ap.add_argument("--shift-y", type=float, default=0.0, help="mm: v5.0 PRIOR: before the touch the right hand moves this much along world y (+ = away from the robot) so the tilted thumb/middle pads sit level on the buttons (measured: their lowest points lie ~5 mm toward the robot); the index drops 1.5 mm during the move so it does not drag the housing"); ap.add_argument("--pre-shift", type=float, default=0.0, help="mm: v3.9 PRIOR: after the rib is found, the right hand backs off this much more in -x (the thumb away from the housing's bump; the index then has that much slack to the rib)"); ap.add_argument("--thumb-scan", type=float, nargs="*", default=[], help="mm: v3.8 right-hand x offsets at which the thumb touches the top before the squeeze; the hand stays where the touch is HIGHEST (the button stands 2 mm above the housing's bump)"); ap.add_argument("--n-load", type=float, default=0.8); ap.add_argument("--load-frac", type=float, default=0.6); ap.add_argument("--p-sq", type=float, default=0.2)
ap.add_argument("--cap-e1", type=float, default=0.8, help="N: probe cap of each left fingertip's e1 tie family (u family: 0.4 x)"); ap.add_argument("--p-verify", type=float, default=2.5)
ap.add_argument("--recentre", type=float, nargs="*", default=[-1.0, 1.0, -2.0, 2.0], help="mm: left-hand z offsets tried after a held probe")
ap.add_argument("--fork", default=None, help="start from the saved state of this run at --fork-step (its history is kept; the release starts there)"); ap.add_argument("--fork-step", type=int, default=None, help="solver step = end of the source's last re-grasp segment (thumb/middle above the buttons)")
ap.add_argument("--K", type=float, default=3000.0); ap.add_argument("--fmax", type=float, default=6.0); ap.add_argument("--mu-f", type=float, default=0.8); ap.add_argument("--mu-btn", type=float, default=0.15); ap.add_argument("--mu-pp", type=float, default=0.3)
ap.add_argument("--incr", type=float, default=5e-3); ap.add_argument("--inner", type=int, default=20); ap.add_argument("--eps-v", type=float, default=3e-4); ap.add_argument("--no-straps", action="store_true"); ap.add_argument("--lift", type=float, default=2.5)
ap.add_argument("--solver", default="cs_run_patched", help="Local battery friction-first-step patched solver; explicit numerical change")
ap.add_argument("--force-only", action="store_true", help="Do not use fingertip act/cmd lag in the release decision; P and right-hand force plus final verification only")
ap.add_argument("--p-end-clear",type=float,default=1e9,help="Force-only clear gate: mean final probe pull must be below this N; default preserves previous policy.")
ap.add_argument("--release-fmax",type=float,default=None,help="Force-cap command after the fork checkpoint only; replay preserves timing and saved fastening prefix.")
a = ap.parse_args()
import bk_geom as G, bk_scene as S
from bk_robot import Robot, FING, cruise, minjerk, CX, CY, CZ
import tactile_loop as TL

RUN = os.path.join(OUT, "runs", a.name); os.makedirs(RUN, exist_ok=True)
LATCHED = a.start == "latched"; FPS = 50
if a.replay:
    NOM = _sw.load_json(os.path.join(OUT, "runs", a.replay, "episode.json"))
    for k in ("start", "lift", "n_grip", "K", "fmax", "mu_f", "mu_btn", "mu_pp", "incr", "inner", "eps_v", "no_straps"): setattr(a, k, NOM["args"][k])   # same scene + hand settings as the nominal run
    a.fasten = "replay"; a.release = "replay"; LATCHED = a.start == "latched"
FORKED = bool(a.fork)
if FORKED:
    SRC = _sw.load_json(os.path.join(OUT, "runs", a.fork, "episode.json"))
    for k in ("start", "lift", "n_grip", "K", "fmax", "mu_f", "mu_btn", "mu_pp", "incr", "inner", "eps_v", "no_straps", "off", "pitch", "k_scale", "fmax_rindex"): setattr(a, k, SRC["args"][k])   # same scene + hand settings
    LATCHED = a.start == "latched"
rb = Robot(off=np.array(a.off) / 10.0, pitch=a.pitch)
CENTRE = np.array([CX, CY, CZ]) / 100.0
MALE_LATCHED = G.LATCH_X + 0.0004                                                                  # latched start: 0.4 mm in from the catch contact
PL0 = np.array([100 * (MALE_LATCHED - G.X_M0), 0, 0]) if LATCHED else np.zeros(3)                  # the left hand holds the male part in the latched place
PR0 = np.zeros(3)
OPEN = 0.9; UNDER = 0.08; TH0 = 0.08; BTN_GAP = 0.45 + 0.08; MID_DOWN = 0.7       # cm: open gap; start gaps; finger gap just above a button; middle finger below the housing's rib (4.5 mm)
rd0 = dict(thumb=TH0, index=UNDER, middle=UNDER); ld0 = dict(thumb=TH0, index=UNDER, middle=UNDER)
kf0 = rb.start(PR=PR0, PL=PL0, rd=rd0, ld=ld0)


def part_boxes():
    xm = CX + 100 * G.X_M0 + rb.cmd["PL"][0]; zl, zr = CZ + rb.cmd["PL"][2], CZ + rb.cmd["PR"][2]; xr = CX + rb.cmd["PR"][0] - PR0[0] * 0
    return [((xm - 100 * G.L_BASE, CY - 0.95, zl - 2.05), (xm, CY + 0.95, zl + 2.05)), ((CX, CY - 0.95, zr - 2.05), (CX + 7.95, CY + 0.95, zr + 2.05))]


print("start: IK error %.3f cm, margins %s, clearances %s" % (rb.start_err, {k: round(v, 1) for k, v in rb.margins().items()}, {k: round(v, 2) for k, v in rb.clearances(part_boxes()).items()}), flush=True)


def make_cfg():
    cfg, info = S.make_scene(os.path.join(RUN, "scene"), CENTRE, off=np.array(a.off) / 1e3 if not LATCHED else (0, 0, 0), pitch=a.pitch if not LATCHED else 0.0, pivot=(0.05, 0, 0), k_scale=a.k_scale, mu_pp=a.mu_pp,
                             straps=not a.no_straps, male_x=MALE_LATCHED if LATCHED else None, incr=a.incr, inner=a.inner, eps_v=a.eps_v)
    make_cfg.info = info
    return cfg


RELEASE_FMAX = a.release_fmax
RELEASE_CAP_STEP = a.fork_step if a.fork else 0
if a.replay:
    RELEASE_FMAX = NOM.get("release_fmax", NOM["args"].get("release_fmax"))
    RELEASE_CAP_STEP = NOM.get("release_cap_step", NOM["args"].get("fork_step") or 0)
CAP = dict(c=None); CAPLOG = []


def post_install(cfg, ch):
    # Change saturation of existing links only after saved fasten, at the same step in replay.
    if RELEASE_FMAX is not None and runner.step >= RELEASE_CAP_STEP:
        off = ch.meta["spring_offset"]
        for nm, g in ch.meta["links"].items():
            if nm == "right_index_tip": continue
            a0, a1 = [off + v for v in g["springs"]]
            for k in range(a0, a1): cfg["springs"][k]["max_force"] *= RELEASE_FMAX / a.fmax
    if CAP["c"] is not None:                       # probe force cap: left fingertips' tie families u (0.4 c) and e1 (c); e2 (grip) untouched
        off = ch.meta["spring_offset"]
        for nm, g in ch.meta["links"].items():
            if not nm.startswith("left_"): continue
            a0 = off + g["springs"][0]
            for k in range(8): cfg["springs"][a0 + k]["max_force"] = (0.4 * CAP["c"] if k < 4 else CAP["c"]) / 4
    ct = cfg["contact_table"]; links = [g["body"] for g in ch.meta["links"].values()]
    for b in links:
        for o in ("male", "female"): ct["friction"].append([b, o, a.mu_btn if (o == "male" and "right" in b) else a.mu_f])       # the right fingertips touch the male part only at its smooth release buttons
    if not a.no_straps:
        for st in ("strap_m", "strap_f"):
            for c in cfg["colliders"]: ct["exclude"].append([st, c["name"]])
            for b in links: ct["exclude"].append([st, b])


make_cfg(); INFO = make_cfg.info
fingers = ["%s_%s" % (s, f) for s in ("left", "right") for f in FING]
Kd = {s: (1.5 * a.K if s.endswith("thumb") else a.K) for s in fingers}; Fd = {s: (1.5 * a.fmax if s.endswith("thumb") else a.fmax) for s in fingers}; Fd["right_index"] = a.fmax_rindex
runner = TL.SegmentRunner(RUN, rb.hand_mesh(), fingers, make_cfg, objects=[], mu=None, fc=dict(K=Kd, F_max=Fd, friction=a.mu_f, mu_hand=0.5, E=2e7),
                          solver=SOLVERS.get(a.solver, os.path.join(OUT, a.solver)), save_every=5, post_install=post_install)
runner.append(kf0)
SIG = []; EV = []; PH = []; LINKS = ["%s_tip" % s for s in fingers]; FREE = {L: np.zeros(3) for L in LINKS}; HOLD = dict(L=np.zeros(3), R=np.zeros(3)); STATE = dict(free_set=False, mode="both")
SGN = dict(thumb=-1.0, index=1.0, middle=1.0)       # direction (world z) in which each finger pushes on its part


def _after_run(s):
    SIG.append(s)
    if not STATE["free_set"]:
        meta = _sw.load_json(runner.meta_file)
        for L in LINKS: FREE[L] = np.array([0.0, 0.0, meta["links"][L]["mass"] * 9.81])
        STATE["free_set"] = True


def seg(phase, nfr, prof=cruise, **cmd):
    f0 = len(rb.Q); kf = rb.move(nfr, prof=prof, **cmd); PH.append((phase, f0, len(rb.Q) - 1)); runner.append(kf)
    if rb.last_err > 0.05: print("  WARNING: IK error %.3f cm in phase %s, margins %s" % (rb.last_err, phase, rb.margins()), flush=True)
    if a.dry: return None
    CAPLOG.append(CAP["c"]); s = runner.run(); _after_run(s)
    return s


def event(**kw):
    kw["t"] = runner.step * runner.dt; EV.append(kw); print("  EVENT", json.dumps(kw, default=float), flush=True)


def read(sig, last=5):
    """Forces of the fingertips on the parts (mean of the last `last` saved steps = 50 ms)."""
    if sig is None:
        z = {f: dict(N=0.0, F=np.zeros(3)) for f in FING}; return dict(left=z, right=z, SL=np.zeros(3), SR=np.zeros(3), f=np.zeros(3), fL=np.zeros(3), fR=np.zeros(3), R=0.0, P=0.0, PL=0.0)
    out = {}
    for s in ("left", "right"):
        out[s] = {}
        for f in FING:
            L = "%s_%s_tip" % (s, f); Fv = sig[L]["force"][-last:].mean(0) - FREE[L]; out[s][f] = dict(N=float(SGN[f] * Fv[2]), F=Fv, err=float(sig[L]["error_mm"][-1]))
    out["SL"] = sum(out["left"][f]["F"] for f in FING); out["SR"] = sum(out["right"][f]["F"] for f in FING)
    out["fL"] = -(out["SL"] - HOLD["L"]); out["fR"] = out["SR"] - HOLD["R"]; out["f"] = 0.5 * (out["fL"] + out["fR"]); out["R"] = float(-out["f"][0]); out["P"] = float(out["f"][0]); out["PL"] = float(out["fL"][0])
    return out


def fr_trace(sig):
    """Per saved step: x-force of the right hand on the parts since the touch tare (3-sample median). If the latch holds, a pull of the left hand
    reaches the housing and the right hand (index at the rib) feels it; once released only the buttons' friction reaches it."""
    SRt = sum(sig["right_%s_tip" % f]["force"] - FREE["right_%s_tip" % f] for f in FING); v = (SRt - HOLD["R"])[:, 0]
    return np.array([np.median(v[max(0, i - 1):i + 2]) for i in range(len(v))])


def p_trace(sig):
    """Per saved step of a segment: pull felt by the left hand (fL_x) and by both hands (f_x), 3-sample median."""
    SLt = sum(sig["left_%s_tip" % f]["force"] - FREE["left_%s_tip" % f] for f in FING); SRt = sum(sig["right_%s_tip" % f]["force"] - FREE["right_%s_tip" % f] for f in FING)
    pl = -(SLt - HOLD["L"])[:, 0]; pb = 0.5 * (pl + (SRt - HOLD["R"])[:, 0])
    med = lambda v: np.array([np.median(v[max(0, i - 1):i + 2]) for i in range(len(v))])
    return med(pl), med(pb)


def fmt(r): return "R_ax %.2f  f_y %.2f f_z %.2f | L(N t/i/m) %s | R %s | fL_x %.2f fR_x %.2f" % (r["R"], r["f"][1], r["f"][2], "/".join("%.2f" % r["left"][f]["N"] for f in FING), "/".join("%.2f" % r["right"][f]["N"] for f in FING), r["fL"][0], r["fR"][0])


def close_to(side, targets, phase, max_it=40, rate=0.03, frames=4):
    """Close the given fingers step by step until each one's normal force reaches its target (N). Returns the last reading and the touch gaps."""
    key = "rd" if side == "right" else "ld"; d = dict(rb.cmd[key]); N = {f: 0.0 for f in targets}; r = None; touch = {}
    for it in range(max_it):
        todo = [f for f in targets if N[f] < targets[f]]
        if not todo: break
        for f in todo:
            k = Kd["%s_%s" % (side, f)]; d[f] -= rate if N[f] < 0.1 else float(np.clip(100 * 0.7 * (targets[f] - N[f]) / k, 0.004, rate))
        s = seg(phase, frames, **{key: d})
        if a.dry: break
        r = read(s); N = {f: r[side][f]["N"] for f in targets}
        for f in targets:
            if f not in touch and N[f] >= 0.1: touch[f] = d[f] + 100 * N[f] / Kd["%s_%s" % (side, f)]
    return r, touch, it + 1


def Pof(r): return r["PL"] if STATE["mode"] == "left" else r["P"]


def probe(phase, mm, frames):
    """ONE segment: the left hand pulls back `mm`. Returns (largest pull felt, final reading, trace)."""
    s = seg(phase, frames, minjerk, PL=rb.cmd["PL"] - [mm / 10.0, 0, 0])
    if a.dry: return 0.0, read(None), []
    pl, pb = p_trace(s); tr = pl if STATE["mode"] == "left" else pb
    return float(tr.max()), read(s), tr


def relieve(phase, p_to=0.3, max_n=8):
    """Left hand forward until the pull felt is below p_to (closed loop, 0.5 mm per N, 0.3..1.2 mm per step)."""
    r = read(SIG[-1]) if (SIG and not a.dry) else read(None); n = 0
    while Pof(r) > p_to and n < max_n and not a.dry:
        s = seg(phase, 4, PL=rb.cmd["PL"] + [float(np.clip(0.05 * Pof(r), 0.03, 0.12)), 0, 0]); r = read(s); n += 1
    return r, n


def fork_restore():
    """Continue from the source run's state at --fork-step: copy its saved states (x, springs, the checkpoint), its hand keyframes, its
    command history and tares; the new run's solver segments restart from that checkpoint."""
    import shutil
    src = os.path.join(OUT, "runs", a.fork); sub = runner.sub; F = a.fork_step // sub; assert F * sub == a.fork_step
    ends = [r_["end"] for r_ in SRC["runner"]["log"]]; assert a.fork_step in ends, "fork step must end a source segment"
    for f in os.listdir(os.path.join(src, "sim")):
        m_ = f.split("_")
        if f.startswith(("x_", "springs_")) and int(f.split("_")[-1][:-4]) <= a.fork_step: shutil.copy(os.path.join(src, "sim", f), runner.sim)
    for f in ("ckpt_x_%d.npy" % a.fork_step, "ckpt_v_%d.npy" % a.fork_step, "resolved_config.json"): shutil.copy(os.path.join(src, "sim", f), runner.sim)
    with np.load(os.path.join(src, "motion.npz"), allow_pickle=True) as z: Q = np.array(z["joint_q"]); cmds = json.loads(str(z["cmd"]))
    nl = len(rb.q["left"]); rb.Q = [q for q in Q[:F + 1]]; rb.cmd_log = cmds[:F + 1]; c = cmds[F]
    rb.cmd = dict(PL=np.array(c["PL"], float), PR=np.array(c["PR"], float), rd=dict(c["rd"]), ld=dict(c["ld"])); rb.q = {"left": Q[F][:nl].copy(), "right": Q[F][nl:].copy()}
    runner.kf = {sd: [np.load(os.path.join(src, "asset", "hand_%s_kf.npy" % sd))[:F + 1].astype(np.float32)] for sd in runner.kf}
    runner.step = a.fork_step; runner.seg = ends.index(a.fork_step) + 1; runner.log = [dict(r_) for r_ in SRC["runner"]["log"][:runner.seg]]
    CAPLOG.extend(SRC.get("segcap", [None] * runner.seg)[:runner.seg])
    mf = runner.meta_file; runner.meta_file = SRC["meta_file"]; sg = runner.signals(0, a.fork_step); _after_run(sg); runner.meta_file = mf
    for e in SRC["events"]:
        if e["t"] <= a.fork_step * runner.dt + 1e-9: EV.append(dict(e, forked_from=a.fork))
    h = [e for e in SRC["events"] if e["kind"] == "hold_tare"][0]; HOLD["L"] = np.array(h["SL"]); HOLD["R"] = np.array(h["SR"])
    PH.extend([tuple(p_) for p_ in SRC["phases"] if p_[2] <= F])
    fe = [e for e in SRC["events"] if e["kind"] == "fastened"]
    if fe: result["latched_felt"] = fe[-1]["felt"]
    print("forked from %s at step %d (frame %d, %d source segments); last command %s" % (a.fork, a.fork_step, F, runner.seg, c), flush=True)


t_start = time.time(); result = dict(latched_felt=None, released_felt=None)
if FORKED: fork_restore()
# ================================================================ CONTROL (a): open-loop replay of every command of the nominal run
if a.replay:
    with np.load(os.path.join(OUT, "runs", a.replay, "motion.npz"), allow_pickle=True) as z: cmds = json.loads(str(z["cmd"]))
    ends = [r["end"] // NOM["sub"] for r in NOM["runner"]["log"]]; nph = NOM["phases"]; prev = runner.step // runner.sub if FORKED else 0; ends = [e for e in ends if e > prev]
    if a.replay_until:
        last = max(f1 for nm, f0, f1 in nph if nm == a.replay_until); ends = [e for e in ends if e <= last]
    tare_after = {}                                                    # the nominal run's tares (for the logged signals only; nothing is decided)
    for e in NOM["events"]:
        if e["kind"] in ("hold_tare", "touch"): tare_after[int(round(e["t"] / NOM["dt"])) // NOM["sub"]] = e["kind"]
    def phase_of(fr):
        for nm, f0, f1 in nph:
            if f0 <= fr <= f1: return nm
        return "replay"
    for e in ends:
        kfs = {sd: [] for sd in rb.mesh}; f0 = len(rb.Q)
        for fr in range(prev + 1, e + 1):
            c = cmds[fr]; kf = rb.move(1, prof=lambda u: 1.0, PL=c["PL"], PR=c["PR"], rd=c["rd"], ld=c["ld"])
            for sd in kfs: kfs[sd].append(kf[sd])
        PH.append(("replay_" + phase_of(e), f0, len(rb.Q) - 1)); runner.append({sd: np.concatenate(v, 0) for sd, v in kfs.items()}); prev = e
        if a.dry: continue
        CAP["c"] = NOM.get("segcap", [None] * len(ends))[len(CAPLOG)]; CAPLOG.append(CAP["c"]); s = runner.run(); _after_run(s)
        if e in tare_after:
            r = read(s, last=8)
            if tare_after[e] == "hold_tare": HOLD["L"] = r["SL"].copy(); HOLD["R"] = r["SR"].copy(); event(kind="hold_tare", SL=HOLD["L"].tolist(), SR=HOLD["R"].tolist(), noise_std={"left": [0, 0, 0], "right": [0, 0, 0]}, N={sd: {f: r[sd][f]["N"] for f in FING} for sd in ("left", "right")})
            else: HOLD["L"] = r["SL"].copy(); HOLD["R"] = r["SR"].copy(); event(kind="touch", SL=HOLD["L"].tolist(), SR=HOLD["R"].tolist(), N={f: r["right"][f]["N"] for f in ("thumb", "middle")}, touch_gap_mm={}, steps=0)
    if not a.dry: event(kind="replay_done", frames=prev, source=a.replay, read=fmt(read(SIG[-1])))
else:
  if not FORKED:
    # ------------------------------------------------------------ settle on the fingers, grasp
    CL = dict(thumb=-0.03, index=0.0, middle=0.0)
    kfc = rb.move(3, ld=CL, rd=CL)
    PH.append(("clamp", 1, 3)); runner.append(kfc)
    s = seg("settle", 8)
    if not a.dry: r = read(s); event(kind="settle", support={sd: {f: r[sd][f]["N"] for f in FING} for sd in ("left", "right")})
    rL, touchL, nL = close_to("left", dict(thumb=a.n_grip), "grasp_left")
    rR, touchR, nR = close_to("right", dict(thumb=a.n_grip), "grasp_right")
    if not a.dry: r = read(SIG[-1]); event(kind="grasp", N={sd: {f: r[sd][f]["N"] for f in FING} for sd in ("left", "right")}, steps=nL, touch_gap_mm={f: 10 * v for f, v in touchL.items()})
    if a.lift > 0: seg("lift", 30, minjerk, PL=rb.cmd["PL"] + [0, 0, a.lift], PR=rb.cmd["PR"] + [0, 0, a.lift])
    s = seg("hold", 12)
    if not a.dry:
        r = read(s, last=8); HOLD["L"] = r["SL"].copy(); HOLD["R"] = r["SR"].copy()
        nz = {sd: np.std(sum(s["%s_%s_tip" % (sd, f)]["force"][-8:] for f in FING), axis=0).tolist() for sd in ("left", "right")}
        event(kind="hold_tare", SL=HOLD["L"].tolist(), SR=HOLD["R"].tolist(), noise_std=nz, weights_N=dict(male=INFO["m_male"] * 9.81, female=INFO["m_female"] * 9.81), N={sd: {f: r[sd][f]["N"] for f in FING} for sd in ("left", "right")})
    print("held: clearances %s margins %s" % ({k: round(v, 2) for k, v in rb.clearances(part_boxes()).items()}, {k: round(v, 1) for k, v in rb.margins().items()}), flush=True)

    # ------------------------------------------------------------ fasten
    if a.fasten == "closed" and not LATCHED:
        seg("approach", 14, minjerk, PL=rb.cmd["PL"] + [0.6, 0, 0]); x_start = rb.cmd["PL"][0] - 0.6
        attempts = 0; total_corr = np.zeros(3); contact = False; x_contact = None
        while attempts < 3:
            attempts += 1; r_peak = 0.0; clicked = False; stopped = None; r = read(SIG[-1]) if SIG else read(None); n_lat = 0; n_low = 0; n_high = 0
            while rb.cmd["PL"][0] - x_start < a.max_ins:
                fl = np.array([0.0, r["f"][1], r["f"][2]]); big = np.abs(fl).max()
                corr = np.where((np.abs(fl) > a.f_lat) & (contact or big > 2 * a.f_lat), np.clip(a.g_lat * fl, -0.08, 0.08), 0.0)
                corr = np.clip(total_corr + corr, -a.lat_max, a.lat_max) - total_corr
                if big > 2.5 * a.f_lat and n_lat < 2 and np.abs(corr).max() > 0: adv = 0.0
                elif not contact and r["R"] <= 0.3 and big <= a.f_lat: adv = 0.2
                elif r_peak < a.r_min and r["R"] < 0.6: adv = 0.1
                else: adv = 0.05
                n_lat = n_lat + 1 if adv == 0.0 else 0
                s = seg("insert", 4, PL=rb.cmd["PL"] + [adv, corr[1], corr[2]]); total_corr += corr
                if a.dry:
                    if rb.cmd["PL"][0] - x_start > 4.9: clicked = True; break
                    continue
                r = read(s); print("   insert x %.2f mm  %s%s" % (10 * (rb.cmd["PL"][0] - x_start), fmt(r), "  corr y %.2f z %.2f mm" % (10 * corr[1], 10 * corr[2]) if np.abs(corr).max() > 0 else ""), flush=True)
                if np.abs(corr).max() > 0: event(kind="lateral", f_y=float(fl[1]), f_z=float(fl[2]), corr_mm=[10 * corr[1], 10 * corr[2]], x_mm=10 * (rb.cmd["PL"][0] - x_start))
                if r["R"] > 0.3: contact = True
                if contact and x_contact is None: x_contact = rb.cmd["PL"][0]
                r_peak = max(r_peak, r["R"]); n_high += int(r["R"] >= a.r_min)
                low = n_high >= a.n_flex and x_contact is not None and 10 * (rb.cmd["PL"][0] - x_contact) >= a.click_after and r["R"] < max(a.click_floor, a.click_frac * r_peak) and big <= 2 * a.f_lat; n_low = n_low + 1 if low else 0
                if n_low >= a.click_n:
                    clicked = True; event(kind="click", R_peak=r_peak, R_now=r["R"], x_mm=10 * (rb.cmd["PL"][0] - x_start), attempt=attempts); break
                if r["R"] > a.r_stop: stopped = r["R"]; event(kind="stop", R=r["R"], x_mm=10 * (rb.cmd["PL"][0] - x_start), attempt=attempts); break
            pk, r, tr = probe("tug", a.tug_mm, a.tug_frames); ok = pk >= a.p_latch
            event(kind="tug", latched=bool(ok), P_peak=pk, travel_mm=a.tug_mm, trace=[float(v) for v in tr], attempt=attempts, clicked=clicked, P_end=r["P"])
            result["latched_felt"] = bool(ok) or a.dry
            if ok or a.dry: break
        r, nrel = relieve("reseat")
        if not a.dry: event(kind="fastened", felt=result["latched_felt"], lateral_corr_total_mm=(10 * total_corr[1:]).tolist(), travel_mm=10 * (rb.cmd["PL"][0] - x_start), relieve_steps=nrel, read=fmt(r))

  if True:                                                                      # (both a fresh and a forked episode)
    # ------------------------------------------------------------ release (v3.4)
    if a.release != "none" and (result["latched_felt"] or LATCHED or a.release != "closed"):
        # re-grasp (v3.2/3.3): open wide (the buckle hangs on the left hand), move past the target, raise the index under the flat bottom,
        # then slide the hand +x until the index FEELS the mid rib (the housing springs back 4-5 mm when the right hand lets go)
        if not FORKED:
            i_sup = rb.cmd["rd"]["index"]
            seg("regrasp", 10, rd=dict(thumb=OPEN, index=OPEN, middle=OPEN))
            seg("regrasp", 20, minjerk, PR=rb.cmd["PR"] + [100 * G.REGRASP - a.rg_over, 0, 0])
            seg("regrasp", 8, rd=dict(index=i_sup))
            r = read(SIG[-1]) if not a.dry else read(None); n_rib = 0; x_rg = rb.cmd["PR"][0]
            while not a.dry and n_rib < 24 and r["right"]["index"]["F"][0] < a.rib_touch:
                s = seg("find_rib", 3, PR=rb.cmd["PR"] + [0.08, 0, 0]); r = read(s); n_rib += 1
            if not a.dry: event(kind="rib_found", found=bool(r["right"]["index"]["F"][0] >= a.rib_touch), Fx=float(r["right"]["index"]["F"][0]), travel_mm=10 * (rb.cmd["PR"][0] - x_rg), steps=n_rib)
            seg("regrasp", 4, PR=rb.cmd["PR"] - [0.03, 0, 0])
            print("regrasp: clearances %s margins %s" % ({k: round(v, 2) for k, v in rb.clearances(part_boxes()).items()}, {k: round(v, 1) for k, v in rb.margins().items()}), flush=True)
            seg("regrasp", 8, rd=dict(thumb=BTN_GAP, middle=BTN_GAP))
        if a.pre_shift:                                                          # v3.9: fixed prior back-off (thumb away from the bump)
            seg("regrasp", 8, minjerk, PR=rb.cmd["PR"] - [a.pre_shift / 10.0, 0, 0])
            if not a.dry: event(kind="pre_shift", mm=a.pre_shift)
        if a.shift_y:                                                            # v5.0: fixed prior y shift with the index lowered (no drag)
            i_now = rb.cmd["rd"]["index"]
            seg("shift_y", 6, rd=dict(index=i_now + 0.15)); seg("shift_y", 10, minjerk, PR=rb.cmd["PR"] + [0, a.shift_y / 10.0, 0]); seg("shift_y", 6, rd=dict(index=i_now))
            if not a.dry: event(kind="shift_y", mm=a.shift_y)
        if a.regrip_left > 0:                                                    # v4.1: firmer left pinch (yaw friction) before the release
            rr, _, nn = close_to("left", dict(thumb=a.regrip_left), "regrip_left", rate=0.01, frames=3)
            if not a.dry: event(kind="regrip_left", N={f: rr["left"][f]["N"] for f in FING}, steps=nn)
        def press():
            STATE["pressed"] = True; r, _, n_ip = close_to("right", dict(index=a.ipress), "press", rate=0.01, frames=3)
            if not a.dry: event(kind="index_press", N=r["right"]["index"]["N"], Fx=float(r["right"]["index"]["F"][0]), steps=n_ip, gap_mm=10 * rb.cmd["rd"]["index"])
            return r
        if a.ipress > 0 and not (a.press_after_touch or a.press_after_squeeze): press()                    # v3.4: the index pushes the housing up (pinch with the thumb)
        SQF = ("middle",) if a.release == "onesided" else ("thumb", "middle")
        if a.thumb_scan and not a.dry:                                          # v3.8: find the button with the thumb (highest touch along x)
            x_rib = rb.cmd["PR"][0]; hits = []
            for dxs in a.thumb_scan:
                seg("scan", 6, rd=dict(thumb=BTN_GAP)); seg("scan", 6, minjerk, PR=[x_rib + dxs / 10.0, rb.cmd["PR"][1], rb.cmd["PR"][2]])
                rr, tt, nn = close_to("right", dict(thumb=a.touch), "scan_touch", rate=0.02, frames=3)
                g = 10 * tt.get("thumb", -9.9); hits.append((g, dxs)); event(kind="thumb_scan", dx_mm=dxs, touch_gap_mm=g, N=rr["right"]["thumb"]["N"], steps=nn)
            best = max(hits, key=lambda h: (round(h[0] / 0.3), -abs(h[1])))[1]           # highest touch; ties (within 0.3 mm) -> the smallest shift
            seg("scan", 6, rd=dict(thumb=BTN_GAP)); seg("scan", 6, minjerk, PR=[x_rib + best / 10.0, rb.cmd["PR"][1], rb.cmd["PR"][2]])
            event(kind="thumb_scan_pick", dx_mm=best, hits=hits)
        r, touch, n_it = close_to("right", {f: a.touch for f in ("thumb", "middle")}, "touch", rate=0.02, frames=3)
        if a.centre_y > 0 and not a.dry:                                       # v4.3: centre the pads on the buttons by the sideways force they feel
            yc0 = rb.cmd["PR"][1]; quiet = 0; kk = 0; i_c = rb.cmd["rd"]["index"]
            if a.centre_drop_index: s = seg("centre", 6, rd=dict(index=i_c + 0.15)); r = read(s)
            for kk in range(a.centre_steps):
                fy = float(r["right"]["thumb"]["F"][1] + r["right"]["middle"]["F"][1]); d = dict(rb.cmd["rd"])
                for f in ("thumb", "middle"):
                    if r["right"][f]["N"] < a.centre_n: d[f] -= 0.01
                lo = min(r["right"][f]["N"] for f in ("thumb", "middle"))
                quiet = quiet + 1 if (abs(fy) < 0.12 and lo >= 0.6 * a.centre_n) else 0
                if quiet >= 2: break
                dy = float(np.clip(a.centre_y * fy, -a.centre_clip, a.centre_clip)) if abs(fy) >= 0.12 else 0.0
                yn = float(np.clip(rb.cmd["PR"][1] + dy, yc0 - a.centre_range, yc0 + a.centre_range))
                s = seg("centre", 3, rd=d, PR=[rb.cmd["PR"][0], yn, rb.cmd["PR"][2]]); r = read(s)
                print("   centre %d: fy(thumb+middle) %+.2f N  N %.2f/%.2f  hand y %+.2f mm" % (kk + 1, fy, r["right"]["thumb"]["N"], r["right"]["middle"]["N"], 10 * (yn - yc0)), flush=True)
            if a.centre_drop_index: s = seg("centre", 6, rd=dict(index=i_c)); r = read(s)
            event(kind="centred", y_mm=10 * (rb.cmd["PR"][1] - yc0), fy=float(r["right"]["thumb"]["F"][1] + r["right"]["middle"]["F"][1]), N={f: r["right"][f]["N"] for f in ("thumb", "middle")}, steps=kk + 1)
            STATE["y0"] = rb.cmd["PR"][1]
        if a.ipress > 0 and a.press_after_touch: r = press()
        STATE["mode"] = "left"                                                  # from here P = pull felt by the left hand (the right fingers are on the male part)
        if not a.dry:
            HOLD["R"] = r["SR"].copy(); HOLD["L"] = r["SL"].copy()
            event(kind="touch", SL=HOLD["L"].tolist(), SR=HOLD["R"].tolist(), N={f: r["right"][f]["N"] for f in ("thumb", "middle")}, touch_gap_mm={f: 10 * v for f, v in touch.items()}, steps=n_it)
        r = read(SIG[-1]) if not a.dry else read(None); n = 0; x_s = rb.cmd["PL"][0]
        while Pof(r) < a.p_seat and n < 16 and not a.dry:                    # SEAT: take up the latch's free play until the ears rest on the catch faces
            s = seg("seat", 3, PL=rb.cmd["PL"] - [0.05, 0, 0]); r = read(s); n += 1
        if not a.dry: event(kind="seated", P=Pof(r), travel_mm=10 * (x_s - rb.cmd["PL"][0]), steps=n)
        g0 = {f: rb.cmd["rd"][f] for f in ("thumb", "middle")}
        trav = lambda f: 10 * (g0[f] - rb.cmd["rd"][f])

        def sq_step(phase, close, r):
            """One squeeze segment: the fingers in `close` close 0.25 mm; the index re-presses if it lost its push; the left hand holds --p-sq."""
            d = dict(rb.cmd["rd"])
            for f in close: d[f] -= a.dsq
            if STATE.get("pressed") and r["right"]["index"]["N"] < a.repress_frac * a.ipress: d["index"] -= a.repress_step
            e_p = Pof(r) - a.p_sq; dx = float(np.clip(0.025 * e_p, -0.03, 0.03)) if abs(e_p) > 0.15 else 0.0
            PRn = None
            if a.follow_y > 0 and not a.dry:                                      # v4.0: follow the sideways push of the right fingers (admittance in y)
                fy = float(r["SR"][1] - HOLD["R"][1]) if a.follow_src == "all" else float(r["right"]["thumb"]["F"][1] + r["right"]["middle"]["F"][1])
                dy = float(np.clip(a.follow_y * fy, -a.follow_clip, a.follow_clip)) if abs(fy) > a.follow_db else 0.0
                y_new = float(np.clip(rb.cmd["PR"][1] + dy, STATE.setdefault("y0", rb.cmd["PR"][1]) - 0.6, STATE["y0"] + 0.6))
                if y_new != rb.cmd["PR"][1]: PRn = [rb.cmd["PR"][0], y_new, rb.cmd["PR"][2]]; STATE["ylog"] = STATE.get("ylog", []) + [(round(fy, 2), round(10 * (y_new - STATE["y0"]), 2))]
            s = seg(phase, 3, rd=d, PL=rb.cmd["PL"] + [dx, 0, 0], **({"PR": PRn} if PRn is not None else {}))
            return read(s) if not a.dry else read(None)

        if a.sq_mode == "force":
            # v3.5: each finger squeezes until ITS force reaches its target (thumb and middle separately); after a held probe the targets rise by
            # --f-step and the left hand moves the male sideways (z) to the next offset of --recentre before the next probe
            lim = a.insuff_mm if a.release == "insufficient" else a.sq_max_mm
            def tgt(f, att): return min((a.f_start[0] if f == "thumb" else a.f_start[1]) + a.f_step * att, a.f_cap[0] if f == "thumb" else a.f_cap[1])
            def squeeze_to(phase, att, r, max_steps):
                k = 0
                for k in range(max_steps):
                    if a.sq_travel and a.release != "insufficient":                # v5.3: travel targets, force only as a cap
                        need = [f for f in SQF if trav(f) < (a.sq_travel[0] if f == "thumb" else a.sq_travel[1]) + (a.travel_step[0] if (f == "thumb" or len(a.travel_step) == 1) else a.travel_step[1]) * att - 1e-6 and trav(f) < lim - 1e-6 and r["right"][f]["N"] < (a.f_cap[0] if f == "thumb" else a.f_cap[1])]
                    else:
                        need = [f for f in SQF if trav(f) < lim - 1e-6 and (a.release == "insufficient" or r["right"][f]["N"] < tgt(f, att) + (max(0.0, r["right"]["index"]["N"]) if (a.thumb_plus_index and f == "thumb") else 0.0))]
                    if not need or a.dry: break
                    r = sq_step(phase, need, r)
                    print("   %s %d (attempt %d): travel %s  N %s / target %s  index N %.2f Fx %.2f  P %.2f" % (phase, k + 1, att, "/".join("%.2f" % trav(f) for f in SQF), "/".join("%.2f" % r["right"][f]["N"] for f in SQF), "/".join("%.1f" % tgt(f, att) for f in SQF), r["right"]["index"]["N"], r["right"]["index"]["F"][0], Pof(r)), flush=True)
                return r, k
            r, nsq = squeeze_to("squeeze", 0, r, a.max_sq_steps)
            if not a.dry: event(kind="squeezed", travel_mm={f: trav(f) for f in SQF}, N={f: r["right"][f]["N"] for f in SQF}, target={f: tgt(f, 0) for f in SQF}, steps=nsq, right_y_mm=10 * (rb.cmd["PR"][1] - STATE.get("y0", rb.cmd["PR"][1])), fy_right=float(r["SR"][1] - HOLD["R"][1]))
            if a.ipress > 0 and a.press_after_squeeze: r = press()
            z0 = rb.cmd["PL"][2]; cleared = False; n_probe = 0
            for att, zoff in enumerate([0.0] + list(a.recentre)):
                if att > 0:
                    seg("recentre", 8, minjerk, PL=[rb.cmd["PL"][0], rb.cmd["PL"][1], z0 + zoff / 10.0])
                    r = read(SIG[-1]) if not a.dry else read(None)
                    if not a.dry: event(kind="recentre", z_mm=zoff, N={f: r["right"][f]["N"] for f in SQF}, P=Pof(r))
                    r, nsq = squeeze_to("reseat", att, r, 14)                       # re-seat / squeeze to the (raised) targets by feel
                if STATE.get("pressed") and not a.dry:                              # v4.1: the index must hold the housing too (re-press by feel)
                    for kk in range(6):
                        if r["right"]["index"]["N"] >= 0.4 * a.ipress: break
                        r = sq_step("repress", [], r)
                if a.rib_check > 0 and not a.dry:                                   # v5.6: the housing must be held axially (index on the rib)
                    nr = 0
                    while r["right"]["index"]["F"][0] < a.rib_check and nr < 8:
                        s = seg("find_rib", 3, PR=rb.cmd["PR"] + [0.06, 0, 0]); r = read(s); nr += 1
                    if nr: event(kind="rib_refound", steps=nr, Fx=float(r["right"]["index"]["F"][0]))
                ok = all(r["right"][f]["N"] >= max(a.n_load, a.load_frac * (tgt(f, att) if (a.release != "insufficient" and not a.sq_travel) else 0.0)) for f in SQF) if not a.dry else True
                if a.rib_check > 0 and not a.dry: ok = ok and r["right"]["index"]["F"][0] >= a.rib_check
                if STATE.get("pressed") and not a.dry: ok = ok and r["right"]["index"]["N"] >= 0.4 * a.ipress
                if not a.dry: event(kind="loaded", ok=bool(ok), N={f: r["right"][f]["N"] for f in SQF}, target={f: tgt(f, att) for f in SQF}, travel_mm={f: trav(f) for f in SQF}, index_N=r["right"]["index"]["N"], index_Fx=float(r["right"]["index"]["F"][0]), attempt=att)
                if not ok: continue                                                 # never probe (and never call clear) with unloaded buttons
                CAP["c"] = a.cap_e1
                s = seg("probe", a.probe_frames, minjerk, PL=rb.cmd["PL"] - [a.probe_mm / 10.0, 0, 0]); n_probe += 1
                if a.dry: CAP["c"] = None; continue
                pl, pb = p_trace(s); pk = float(pl.max()); rp = read(s); lag = None if a.force_only else (float(np.mean([rp["left"][f]["err"] for f in FING])) if a.lag_axis == "norm" else float(np.mean([1e3 * (s["left_%s_tip" % f]["act"][-1][0] - s["left_%s_tip" % f]["cmd"][-1][0]) for f in FING]))); frx = float(fr_trace(s).max())
                event(kind="probe", attempt=att, z_mm=zoff, P_max=pk, P_end=Pof(rp), trace=[float(v) for v in pl], N={f: r["right"][f]["N"] for f in SQF}, N_after={f: rp["right"][f]["N"] for f in SQF},
                      index_Fx_after=float(rp["right"]["index"]["F"][0]), left_err_mm={f: rp["left"][f]["err"] for f in FING}, lag_mm=lag, fR_x_max=frx)
                if pk < a.p_hold and (a.force_only or lag < a.lag_hold) and float(np.mean(pl[-5:])) < a.p_end_clear and frx < a.fr_hold:                             # CLEAR only if the pull stayed low AND the links followed
                    cleared = True; CAP["c"] = None; event(kind="cleared", attempt=att, P_max=pk, z_mm=zoff); break
                r, nb = relieve("backoff", max_n=14); CAP["c"] = None
                event(kind="held", attempt=att, P_max=pk, backoff_steps=nb, P_after=Pof(r))
        else:
            # SQUEEZE until each finger bottoms (slope change) - or, for the insufficient control, --insuff-mm
            bot = {f: False for f in SQF}; Nbot = {f: 0.0 for f in SQF}; hist = {f: [] for f in SQF}; nhit = {f: 0 for f in SQF}
            lim = a.insuff_mm if a.release == "insufficient" else a.sq_max_mm
            for k in range(a.max_sq_steps):
                todo = [f for f in SQF if not bot[f]]
                if not todo or (a.dry and k > 12): break
                r = sq_step("squeeze", todo, r)
                if a.dry: continue
                for f in todo:
                    Nf = r["right"][f]["N"]; hist[f].append(Nf)
                    slope = (hist[f][-1] - hist[f][-3]) / (20 * a.dsq) if len(hist[f]) >= 3 else 0.0       # N/mm over the last 0.5 mm
                    nhit[f] = nhit[f] + 1 if (slope >= a.s_bot and Nf >= a.n_bot_min) else 0
                    why = None
                    if a.release == "insufficient": why = "insufficient (control)" if trav(f) >= lim - 1e-6 else None
                    elif nhit[f] >= 2: why = "slope"
                    elif Nf >= (a.n_f_max[0] if (f == "thumb" or len(a.n_f_max) == 1) else a.n_f_max[1]): why = "force"
                    elif trav(f) >= lim - 1e-6: why = "travel limit"
                    if why: bot[f] = True; Nbot[f] = Nf; event(kind="bottomed", finger=f, why=why, travel_mm=trav(f), N=Nf, slope=slope, step=k + 1)
                print("   squeeze %d: travel %s  N %s  index N %.2f Fx %.2f  P %.2f" % (k + 1, "/".join("%.2f" % trav(f) for f in SQF), "/".join("%.2f" % r["right"][f]["N"] for f in SQF), r["right"]["index"]["N"], r["right"]["index"]["F"][0], Pof(r)), flush=True)
            for f in SQF:
                if not bot[f] and not a.dry: bot[f] = True; Nbot[f] = r["right"][f]["N"]; event(kind="bottomed", finger=f, why="step cap", travel_mm=trav(f), N=Nbot[f], slope=0.0, step=a.max_sq_steps)

            if a.ipress > 0 and a.press_after_squeeze: r = press()
            # PROBE (force-capped), re-centring after a held probe
            z0 = rb.cmd["PL"][2]; cleared = False; n_probe = 0
            for att, zoff in enumerate([0.0] + list(a.recentre)):
                if att > 0:
                    seg("recentre", 8, minjerk, PL=[rb.cmd["PL"][0], rb.cmd["PL"][1], z0 + zoff / 10.0])
                    r = read(SIG[-1]) if not a.dry else read(None)
                    if not a.dry: event(kind="recentre", z_mm=zoff, N={f: r["right"][f]["N"] for f in SQF}, P=Pof(r))
                k = 0
                for k in range(10):                                                 # LOADED check: re-seat the fingers by feel before the probe
                    need = [f for f in SQF if r["right"][f]["N"] < max(a.n_load, a.load_frac * Nbot[f])] if not a.dry else []
                    if not need: break
                    r = sq_step("reseat", need, r)
                ok = all(r["right"][f]["N"] >= max(a.n_load, a.load_frac * Nbot[f]) for f in SQF) if not a.dry else True
                if not a.dry: event(kind="loaded", ok=bool(ok), N={f: r["right"][f]["N"] for f in SQF}, index_N=r["right"]["index"]["N"], index_Fx=float(r["right"]["index"]["F"][0]), reseat_steps=k, attempt=att)
                if not ok: continue                                                 # never probe (and never call clear) with unloaded buttons
                CAP["c"] = a.cap_e1
                s = seg("probe", a.probe_frames, minjerk, PL=rb.cmd["PL"] - [a.probe_mm / 10.0, 0, 0]); n_probe += 1
                if a.dry: CAP["c"] = None; continue
                pl, pb = p_trace(s); pk = float(pl.max()); rp = read(s); lag = None if a.force_only else (float(np.mean([rp["left"][f]["err"] for f in FING])) if a.lag_axis == "norm" else float(np.mean([1e3 * (s["left_%s_tip" % f]["act"][-1][0] - s["left_%s_tip" % f]["cmd"][-1][0]) for f in FING]))); frx = float(fr_trace(s).max())
                event(kind="probe", attempt=att, z_mm=zoff, P_max=pk, P_end=Pof(rp), trace=[float(v) for v in pl], N={f: r["right"][f]["N"] for f in SQF}, N_after={f: rp["right"][f]["N"] for f in SQF},
                      index_Fx_after=float(rp["right"]["index"]["F"][0]), left_err_mm={f: rp["left"][f]["err"] for f in FING}, lag_mm=lag, fR_x_max=frx)
                if pk < a.p_hold and (a.force_only or lag < a.lag_hold) and float(np.mean(pl[-5:])) < a.p_end_clear and frx < a.fr_hold:                             # CLEAR only if the pull stayed low AND the links followed
                    cleared = True; CAP["c"] = None; event(kind="cleared", attempt=att, P_max=pk, z_mm=zoff); break
                r, nb = relieve("backoff", max_n=14); CAP["c"] = None                 # back off (still capped), then the caps go back to normal
                event(kind="held", attempt=att, P_max=pk, backoff_steps=nb, P_after=Pof(r))
        result["released_felt"] = False if not a.dry else None; result["cleared_felt"] = bool(cleared); result["n_probe"] = n_probe
        if cleared or a.release in ("onesided", "insufficient") or a.dry:
            s = seg("pull_out", 24, minjerk, PL=rb.cmd["PL"] - [0.8, 0, 0])      # the squeeze is kept; the buttons slide out from under the fingers
            if not a.dry: pl, pb = p_trace(s); r = read(s); event(kind="apart", P=Pof(r), P_max=float(pl.max()), squeeze={f: r["right"][f]["N"] for f in SQF})
            seg("open", 8, rd={f: BTN_GAP for f in ("thumb", "middle")})
            close_to("right", dict(thumb=2.0, index=0.4, middle=0.4), "retake", rate=0.03, frames=3)      # the right hand takes the housing by feel
            s = seg("verify", 40, minjerk, PL=rb.cmd["PL"] - [2.8, 0, 0])
            if not a.dry:
                pl, pb = p_trace(s); r = read(s); vmax = float(pl.max()); result["released_felt"] = bool(vmax < a.p_verify)
                event(kind="verify", P=Pof(r), P_max=vmax, released=result["released_felt"])
        else:
            seg("relax", 10, rd={f: BTN_GAP for f in SQF})
seg("end", 15)
event(kind="end", wall_s=time.time() - t_start, **result)

rb.save_motion(os.path.join(RUN, "motion.npz"), extra=dict(phases=PH, args=vars(a)))
if not a.dry:
    allsig = TL.concat(SIG)
    np.savez_compressed(os.path.join(RUN, "signals.npz"), **{"%s__%s" % (L, k): v for L, d in allsig.items() for k, v in d.items()}, **{"free_" + L: FREE[L] for L in LINKS})
    json.dump(dict(args=vars(a), events=EV, phases=PH, runner=runner.summary(), fps=FPS, dt=runner.dt, sub=runner.sub, save_every=runner.save_every, meta_file=runner.meta_file, info=INFO, links=LINKS, result=result,
                   centre=CENTRE.tolist(), latched_start=LATCHED, version=8, segcap=CAPLOG, release_fmax=RELEASE_FMAX, release_cap_step=RELEASE_CAP_STEP), open(os.path.join(RUN, "episode.json"), "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else float(o))
    sm = runner.summary(); print("episode done: %d segments, %d steps, solver wall %.0f s (stepping %.0f s), total wall %.0f s" % (sm["segments"], sm["steps"], sm["solver_wall_s"], sm["solver_steps_s"], time.time() - t_start))
else:
    print("dry run: %d frames (%.1f s), phases %d, final margins %s" % (len(rb.Q), len(rb.Q) / FPS, len(PH), {k: round(v, 1) for k, v in rb.margins().items()}))
# v2 changes against v1 (v1_code/run_bk.py), from the v1 runs f3, r1, r2:
#  - the click came 0.6 mm before the shoulder and was masked (f3: both ears engaged at t 8.67 s while R_ax kept rising): geometry v2 has 3.4 mm
#    of over-travel after the click (bk_geom.NECK, shorter prong tips); click = --click-n consecutive low readings after a flex plateau and --click-after mm; --r-stop 7.5 -> 9 N (6 N stopped mid-flex: v22n, v22s1, v22s2).
#  - v1 tugs were cut into 0.4 mm segments: every restart has one friction-free step, the grasps crept and the pull never exceeded ~1.6 N even
#    when latched (f3 tugs 1.65 / 1.54 N, latched by truth). Tugs and release probes are now ONE segment each. Grip 2.5 -> 3.5 N.
#  - v1 re-grasp opened all three right fingers: the buckle sagged onto them and was dragged 13-18 mm with the hand, so the "squeeze" pressed
#    on the housing (f3/r2 prong deflection < 0.3 mm). Now the index stays under the housing. The release thumb sits 1.5 mm in front of the
#    housing's top bump (bk_geom.BUMP_F, REGRASP -19 mm): a probe pull on a still-latched buckle is held by the right hand (v1: 4-6 mm gap).
#  - v1 release "cleared" = pull fallen to 60 % of a pre-pull: grasp creep alone does that (f3, r2 false clears). Now: probes, after a seating
#    pull (v23lc without it: the male floated 3.4 mm inside the catch, the 3.5 mm probe felt 1.2 N and called a latched buckle clear).
#  - latched start: v1 placed the male 0.88 mm INTO the catch bars (LATCH_X sign error); now 0.4 mm in front of the catch contact.
