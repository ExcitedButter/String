#!/usr/bin/env python
"""Put a battery into its compartment by feel: one episode (run inside a GPU worker entry; IK on the CPU between segments).

  python run_bat.py <name> [--off dx dy (mm)] [--yaw deg] [--k-scale s] [--lip-scale s]     HIDDEN start (never read by the policy)
  --replay <run>   CONTROL: replay EVERY command of another (nominal) run frame by frame, cut into the same solver segments, no feedback
  --dry            IK and geometry only (CPU); writes the compliant-link asset for the fingertip penetration check

v2 BIMANUAL (bat_robot.py, bat_box.py, bat_scene2.py). The battery BOX (V-groove, spring plate on 4 springs to its back wall, snap tabs,
+ post, vertical handle; one free stiff tet body + the free plate) stands on a pedestal; the LEFT hand grasps its handle by touch (thumb on
the -x face, index over middle on the +x face) and lifts it 12 mm off: from then on the box is held ONLY by the contact of the three
force-controlled left fingertips. Its pose on the pedestal (hence in the left hand) is HIDDEN (offset dx, dy, yaw), as are the spring
stiffness (k_scale) and the tab stiffness (lip_scale, realised by the tab wall thickness). The battery starts in a fixed V-cradle 80 mm
beside the box (-y, a known place); the RIGHT hand grasps it there by touch, lifts it, carries it over the box and inserts it by feel.
The battery is held ONLY by the contact (friction) of three force-controlled right fingertips (fem_spring/compliant_hand.py, no pads).

Tactile signals (tactile_loop.SegmentRunner): per fingertip link, the tie force minus its free value (before the grasp) = the force the
fingertip puts on the battery. Summed over the three: S. With the battery held still in the air (hold tare S0, M0):
    F = -(S - S0)  force of the compartment on the battery (world N);   M = -(M_S - M_S0)  its moment about the grasp centre (N m)
    R_ax = F_x  axial resistance against the push (-x);  F_up = F_z  upward push of the compartment (= the hand presses down);
    F_lat = F_y lateral;  x_lat = M_z / F_y  where along the battery the lateral force acts (mm from the grasp centre, + = toward the + end).
The policy reads only these, the per-finger normal forces and its own commands. It never reads a simulated pose.

POLICY (closed)
  grasp    close the three fingers step by step until each fingertip's normal force reaches its target (thumb = sum of the two fingers);
           lift, carry over the compartment (tilted --tilt0 deg, + end up), hold tare.
  settle   lower the - end in 0.4 mm steps until F_up >= --f-seat (the - end rests in the V-groove). Felt off-centre (|F_lat| / F_up above
           --lat-ratio: one V face only): move along F_lat, lift, lower again.
  push     along the groove (-x) in 1 mm steps (0.75 mm after the contact). Contact = R_ax rises by --r-touch above the sliding baseline.
           SLOPE of R_ax over the travel since the contact (least squares): spring = --k-lo..--k-hi N/mm; BLOCKED = slope above --k-block or
           R_ax above --r-cap before --comp-min mm -> back off 2 mm, lift 1 mm, move 1 mm sideways along the felt lateral force, retry.
           Stop at --comp mm of travel since the contact (spring compressed: the + end clears the + post).
  lower    the + end in pitch steps about the - end (2 deg, 1 deg below 4 deg). CLICK = F_up drops below (1 - --click-frac) x its peak after
           a rise >= --click-min. BLOCKED = F_up >= --f-block: with a lateral force located toward the + end (x_lat > 0, |F_lat| >=
           --f-lat-yaw, a tab top) -> yaw 0.6 deg about the - end along F_lat; otherwise (+ end on the + post) -> push 1 mm further into the
           spring. Back up one step and retry (at most --max-retry).
  seat     press 0.6 mm down, then up until F_up < 0.3 N; let the spring carry the battery onto the + post (hand +x while R_ax < -0.3 N).
  tug      ONE segment: the hand rises --tug-mm; the largest pull felt (-F_up, 3-sample median) >= --p-ret = RETAINED.
  release  back down, open the fingers, lift away."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, json, os, re, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "common")); import swpaths as SP  # noqa: E402
sys.path[:0] = [HERE, SP.task_dir("onesheet")]
OUT = SP.out("battery")                 # run outputs (outside the repository): $SW_OUT/battery/runs/<name>
# --solver names of the original task directory -> binaries. cs_run_patched = build of solver_patches/buckle_patched.diff (not committed).
SOLVERS = {"cs_run_patched": os.environ.get("SW_CS_RUN_PATCHED", os.path.join(OUT, "cs_run_patched")), "cs_run_spring": SP.CS_RUN_SPRING}
ap = argparse.ArgumentParser()
ap.add_argument("name"); ap.add_argument("--replay", default=None); ap.add_argument("--branch", default=None, help="resume from another run's checkpoint at the end of its hold tare (same scene / hidden start); the insertion policy runs from there")
ap.add_argument("--branch-phase", default="approach"); ap.add_argument("--solver", default="cs_run_spring", help="solver binary in this directory (cs_run_patched: friction snapshot re-taken on the first step after a restart)"); ap.add_argument("--dry", action="store_true"); ap.add_argument("--stop-after", default=None)
ap.add_argument("--off", type=float, nargs=2, default=[0.0, 0.0], help="mm, HIDDEN compartment offset"); ap.add_argument("--yaw", type=float, default=0.0, help="deg, HIDDEN")
ap.add_argument("--k-scale", type=float, default=1.0, help="HIDDEN"); ap.add_argument("--lip-scale", type=float, default=1.0, help="HIDDEN")
ap.add_argument("--bat-dx", type=float, default=0.0, help="mm, HIDDEN: the battery lies this far along +x in the cradle (so it sits shifted along its axis in the right hand)")
ap.add_argument("--lip-soft", type=float, default=0.4, help="design (known): tab stiffness factor vs v1.2 (realised by the tab wall thickness); v5 runs used 1.0")
ap.add_argument("--n-grip", type=float, default=9.0, help="N, thumb; index and middle half each"); ap.add_argument("--K", type=float, default=5000.0); ap.add_argument("--fmax", type=float, default=12.0)
ap.add_argument("--mu-f", type=float, default=0.8); ap.add_argument("--E-link", type=float, default=2e7)
ap.add_argument("--x0", type=float, default=11.0); ap.add_argument("--z0", type=float, default=2.2); ap.add_argument("--tilt0", type=float, default=12.0)
ap.add_argument("--f-seat", type=float, default=0.6); ap.add_argument("--f-lat-settle", type=float, default=99.0); ap.add_argument("--r-post", type=float, default=-0.5, help="N: seat step stops when the felt axial force falls below this (the + post carries the spring)"); ap.add_argument("--f-lat-mend", type=float, default=99.0, help="N: lateral force at the - end that triggers the - end lateral move when the lowering is blocked (v9: 0.5; v10 default: off -> push-more as v7)"); ap.add_argument("--lat-ratio", type=float, default=0.3); ap.add_argument("--g-lat", type=float, default=1.0, help="mm per N"); ap.add_argument("--f-lat", type=float, default=0.4)
ap.add_argument("--r-touch", type=float, default=0.3); ap.add_argument("--k-lo", type=float, default=0.15); ap.add_argument("--k-hi", type=float, default=0.9); ap.add_argument("--k-block", type=float, default=1.5); ap.add_argument("--k-false", type=float, default=0.08)
ap.add_argument("--r-cap", type=float, default=4.5); ap.add_argument("--comp", type=float, default=5.5); ap.add_argument("--r-seat", type=float, default=0.0, help="N: push on until the felt axial force reaches this (the travel since the contact includes the box's give in the left hand)"); ap.add_argument("--comp-max", type=float, default=10.0); ap.add_argument("--comp-min", type=float, default=3.5); ap.add_argument("--max-travel", type=float, default=26.0)
ap.add_argument("--click-min", type=float, default=1.2); ap.add_argument("--click-frac", type=float, default=0.45); ap.add_argument("--f-block", type=float, default=12.5); ap.add_argument("--f-lat-yaw", type=float, default=0.5)
ap.add_argument("--max-retry", type=int, default=5); ap.add_argument("--tug-mm", type=float, default=1.5); ap.add_argument("--p-ret", type=float, default=0.6)
ap.add_argument("--n-grip-l", type=float, default=10.0, help="N, left thumb on the handle; index and middle half each"); ap.add_argument("--K-l", type=float, default=6000.0); ap.add_argument("--fmax-l", type=float, default=12.0)
ap.add_argument("--incr", type=float, default=5e-3); ap.add_argument("--inner", type=int, default=20); ap.add_argument("--eps-v", type=float, default=3e-4)
a = ap.parse_args()
import bat_geom as G, bat_box as BX, bat_scene2 as S
from bat_robot import Robot, FING, SIDE, L_SIDE, XT, KEY_B, bat_T, c2w, cruise, minjerk
import tactile_loop as TL

RUN = os.path.join(OUT, "runs", a.name); os.makedirs(RUN, exist_ok=True); FPS = 50
if a.replay:
    NOM = _sw.load_json(os.path.join(OUT, "runs", a.replay, "episode.json"))
    for k in ("n_grip", "K", "fmax", "mu_f", "E_link", "x0", "z0", "tilt0", "incr", "inner", "eps_v", "n_grip_l", "K_l", "fmax_l"): setattr(a, k, NOM["args"][k])     # same scene + hand settings
    a.lip_soft = NOM["args"].get("lip_soft", 1.0)
rb = Robot()
CR = (0.0, -80.0)                                                                                   # mm: the cradle (known place, nominal frame)
B_CR = dict(px=-3.0 + CR[0], py=CR[1], pz=0.9, tilt=0.0, yaw=0.0)                                   # battery start: in the cradle, 0.5 mm above its rest height
OPEN = {f: 0.6 for f in FING}
OPEN_L = {f: 0.45 for f in FING}
Vb_loc, _ = G.battery_mesh(); R0, t0 = bat_T(dict(B_CR, px=B_CR["px"] + a.bat_dx)); BAT0 = Vb_loc @ R0.T + t0 + S.ORIGIN    # world m (hidden shift along the cradle)
statics = [("cradle_" + nm, V + np.array([CR[0], CR[1], 0.0]) * 1e-3 + S.ORIGIN, F) for nm, V, F in G.collider_parts()[:2]]
Vpd, Fpd = BX.pedestal(); statics.append(("pedestal", Vpd + S.ORIGIN + [0, 0, -S.LIFT], Fpd))                        # nominal start place of the box (no hidden offset)


def make_cfg():
    cfg, info = S.make_scene(os.path.join(RUN, "scene"), BAT0, off=(a.off[0] * 1e-3, a.off[1] * 1e-3), yaw=a.yaw, k_scale=a.k_scale, lip_scale=a.lip_scale * a.lip_soft,
                             extra_w=statics, incr=a.incr, inner=a.inner, eps_v=a.eps_v)
    make_cfg.info = info
    return cfg


make_cfg(); INFO = make_cfg.info
fingers = ["right_" + f for f in FING] + ["left_" + f for f in FING]
Kd = {s: (1.5 if s.endswith("thumb") else 1.0) * (a.K if s.startswith("right") else a.K_l) for s in fingers}; Fd = {s: (1.5 if s.endswith("thumb") else 1.0) * (a.fmax if s.startswith("right") else a.fmax_l) for s in fingers}
runner = TL.SegmentRunner(RUN, rb.hand_mesh(), fingers, make_cfg, objects=["battery", "box"], mu=a.mu_f, fc=dict(K=Kd, F_max=Fd, friction=a.mu_f, mu_hand=0.5, E=a.E_link),
                          solver=SOLVERS.get(a.solver, os.path.join(OUT, a.solver)), save_every=5)
B_UP = dict(B_CR, pz=B_CR["pz"] + 25.0)
kf0 = rb.start(B=B_UP, rd=OPEN, L=dict(lx=0.0, ly=0.0, lz=-1e3 * S.LIFT), ld=OPEN_L)
print("start: IK error %.3f cm, margin %.1f deg, clearances %s %s" % (rb.start_err, rb.margins(), {k: round(v, 2) for k, v in rb.clearances(cradle=CR).items()}, {k: round(v, 2) for k, v in rb.left_clearances((0, 0, -S.LIFT)).items()}), flush=True)
runner.append(kf0)
SIG = []; EV = []; PH = []; LINKS = ["%s_tip" % s for s in fingers]; RLINKS = [L for L in LINKS if L.startswith("right")]; LLINKS = [L for L in LINKS if L.startswith("left")]; FREE = {L: np.zeros(3) for L in LINKS}; HOLD = dict(S=np.zeros(3), M=np.zeros(3)); IDX = {}


def seg(phase, nfr, prof=cruise, **cmd):
    f0 = len(rb.Q); kf = rb.move(nfr, prof=prof, **cmd); PH.append((phase, f0, len(rb.Q) - 1)); runner.append(kf)
    if rb.last_err > 0.05: print("  WARNING: IK error %.3f cm in phase %s, margin %.1f" % (rb.last_err, phase, rb.margins()), flush=True)
    if a.dry: return None
    s = runner.run(); SIG.append(s); return s


def seg_multi(phase, moves):
    """Several moves in ONE solver segment (fewer restarts)."""
    f0 = len(rb.Q); kfs = [rb.move(n, prof=p, **c) for n, p, c in moves]; PH.append((phase, f0, len(rb.Q) - 1)); runner.append({sd: np.concatenate([k[sd] for k in kfs], 0) for sd in kfs[0]})
    if a.dry: return None
    s = runner.run(); SIG.append(s); return s


def event(**kw):
    kw["t"] = runner.step * runner.dt; EV.append(kw); print("  EVENT", json.dumps(kw, default=float), flush=True)


def grasp_centre(B=None):
    R, t = bat_T(B or rb.cmd["B"]); return c2w(R @ np.array([XT * 1e-3, 0, 0]) + t) / 100.0      # world m


def spring_wrench(sig, p, last):
    """Sum of the tie-spring forces on the three links and their moment about p (world m), per saved step of the last `last`."""
    if not IDX:
        meta = _sw.load_json(runner.meta_file); x0 = np.load(os.path.join(runner.sim, "x_0.npy")).astype(np.float64)
        for nm, g in meta["links"].items():
            if not nm.startswith("right"): continue
            ib = np.array([int(np.argmin(np.linalg.norm(x0 - np.array(q), axis=1))) for q in g["anchors"]]); ig = np.array([int(np.argmin(np.linalg.norm(x0 - np.array(q), axis=1))) for q in g["ghost_anchors"]])
            IDX[nm] = (ib, ig, meta["spring_offset"] + g["springs"][0], meta["spring_offset"] + g["springs"][1])
    Fs, Ms = [], []
    for st in sig[LINKS[0]]["steps"][-last:]:
        X = np.load(os.path.join(runner.sim, "x_%d.npy" % st)).astype(np.float64); Sg = np.load(os.path.join(runner.sim, "springs_%d.npy" % st)); F = np.zeros(3); M = np.zeros(3)
        for nm, (ib, ig, a0, a1) in IDX.items():
            d = X[ig] - X[ib]; Fv = Sg[a0:a1, 1][:, None] * d / np.linalg.norm(d, axis=1)[:, None]; F += Fv.sum(0); M += np.cross(X[ib] - p, Fv).sum(0)
        Fs.append(F); Ms.append(M)
    return np.array(Fs), np.array(Ms)


def read(sig, last=5):
    """Tactile reading (mean of the last `last` saved steps = 50 ms)."""
    if sig is None: return dict(N={**{f: 0.0 for f in FING}, **{"L" + f: 0.0 for f in FING}}, F=np.zeros(3), M=np.zeros(3), R_ax=0.0, F_up=0.0, F_lat=0.0, x_lat=0.0, S=np.zeros(3), MS=np.zeros(3))
    N = {}
    for f in FING:
        L = "right_%s_tip" % f; g = sig[L]["force"][-last:].mean(0) - FREE[L]; N[f] = float(-SIDE[f] * g[1])
    Fs, Ms = spring_wrench(sig, grasp_centre(), last); Sv = Fs.mean(0) - sum(FREE[L] for L in RLINKS); MS = Ms.mean(0)
    for f in FING:
        L = "left_%s_tip" % f; g = sig[L]["force"][-last:].mean(0) - FREE[L]; N["L" + f] = float(-L_SIDE[f] * g[0])
    F = -(Sv - HOLD["S"]); M = -(MS - HOLD["M"])
    x_lat = float(1e3 * M[2] / F[1]) if abs(F[1]) > 0.15 else 0.0
    return dict(N=N, F=F, M=M, R_ax=float(F[0]), F_up=float(F[2]), F_lat=float(F[1]), x_lat=x_lat, S=Sv, MS=MS)


def trace(sig):
    """Per saved step of a segment: F_up (3-sample median), for the tug."""
    Fs, Ms = spring_wrench(sig, grasp_centre(), len(sig[LINKS[0]]["steps"])); Fz = -((Fs - sum(FREE[L] for L in RLINKS))[:, 2] - HOLD["S"][2])
    return np.array([np.median(Fz[max(0, i - 1):i + 2]) for i in range(len(Fz))])


def fmt(r): return "R_ax %+.2f F_up %+.2f F_lat %+.2f (x_lat %+.0f mm) M_z %+.1f mNm | N t/i/m %s | left %s" % (r["R_ax"], r["F_up"], r["F_lat"], r["x_lat"], 1e3 * r["M"][2], "/".join("%.2f" % r["N"][f] for f in FING), "/".join("%.2f" % r["N"].get("L" + f, 0.0) for f in FING))


def close_hand(targets, phase, side="right", pre=None, max_it=30):
    key = "rd" if side == "right" else "ld"; pfx = "" if side == "right" else "L"
    if pre is not None: seg(phase + "_pre", 8, **{key: {f: pre for f in FING}})
    d = dict(rb.cmd[key]); N = {f: 0.0 for f in FING}; r = None; touch = {}
    for it in range(max_it):
        todo = [f for f in FING if N[f] < targets[f]]
        if not todo: break
        for f in todo:
            k = Kd["%s_%s" % (side, f)]; d[f] -= 0.04 if N[f] < 0.15 else float(np.clip(100 * 0.7 * (targets[f] - N[f]) / k, 0.004, 0.04))
        s = seg(phase, 4, **{key: d})
        if a.dry:
            if it >= 2: break
            continue
        r = read(s); N = {f: r["N"][pfx + f] for f in FING}
        for f in FING:
            if f not in touch and N[f] >= 0.15: touch[f] = d[f] + 100 * N[f] / Kd["%s_%s" % (side, f)]
    return r, touch, it + 1


B = lambda: rb.cmd["B"]
t_start = time.time(); result = dict(clicked=False, retained=None)
if a.replay:
    # ================================================================ CONTROL: open-loop replay of every command of the nominal run
    with np.load(os.path.join(OUT, "runs", a.replay, "motion.npz"), allow_pickle=True) as z: cmds = json.loads(str(z["cmd"]))
    ends = [r["end"] // NOM["sub"] for r in NOM["runner"]["log"]]; nph = NOM["phases"]; prev = 0
    tare_at = {int(round(e["t"] / NOM["dt"])) // NOM["sub"]: e["kind"] for e in NOM["events"] if e["kind"] in ("free_tare", "hold_tare")}
    def phase_of(fr):
        for nm, f0, f1 in nph:
            if f0 <= fr <= f1: return nm
        return "replay"
    if a.branch:
        # resume this replay from another REPLAY run (same hidden start) whose replayed commands are identical up to the start of
        # --branch-phase of the nominal (e.g. a replay of v7n continued with the commands of v9n, which branched from v7n there)
        import shutil
        SRC = os.path.join(OUT, "runs", a.branch); NB = _sw.load_json(os.path.join(SRC, "episode.json"))
        for k in ("off", "yaw", "k_scale", "lip_scale", "bat_dx"): assert NB["args"].get(k, 0.0 if k == "bat_dx" else None) == getattr(a, k), "replay branch: hidden argument %s differs" % k
        with np.load(os.path.join(SRC, "motion.npz"), allow_pickle=True) as z: cmds_src = json.loads(str(z["cmd"]))
        f_cut = min(f0 for nm, f0, f1 in nph if nm == a.branch_phase) - 1; st_cut = f_cut * NOM["sub"]
        assert any(r_["end"] == st_cut for r_ in NB["runner"]["log"]), "replay branch: the source has no checkpoint at frame %d" % f_cut
        assert all(cmds_src[i] == cmds[i] for i in range(f_cut + 1)), "replay branch: the source replayed different commands before the cut"
        kfs = {sd: [] for sd in rb.mesh}
        for fr in range(1, f_cut + 1):
            c = cmds[fr]; kf = rb.move(1, prof=lambda u: 1.0, B=c["B"], rd=c["rd"], L=c["L"], ld=c["ld"])
            for sd in kfs: kfs[sd].append(kf[sd])
        runner.append({sd: np.concatenate(v, 0) for sd, v in kfs.items()})
        for nm, f0, f1 in NB["phases"]:
            if f1 <= f_cut: PH.append((nm, f0, f1))
        for fn in os.listdir(os.path.join(SRC, "sim")):
            m_ = re.match(r"(x|springs)_(\d+)\.npy$", fn)
            if (m_ and int(m_.group(2)) <= st_cut) or fn in ("ckpt_x_%d.npy" % st_cut, "ckpt_v_%d.npy" % st_cut, "resolved_config.json"): shutil.copy(os.path.join(SRC, "sim", fn), runner.sim)
        runner.step = st_cut; runner.seg = 1000; runner.log = [dict(r_, inherited=True) for r_ in NB["runner"]["log"] if r_["end"] <= st_cut]
        for e in NB["events"]:
            if e["t"] <= st_cut * NOM["dt"] + 1e-9: EV.append(e)
        FREE.update({L: np.load(os.path.join(SRC, "signals.npz"))["free_" + L] for L in LINKS}); HOLD["S"] = np.load(os.path.join(SRC, "signals.npz"))["hold_S"]; HOLD["M"] = np.load(os.path.join(SRC, "signals.npz"))["hold_M"]
        prev = f_cut; event(kind="branch", source=a.branch, step=st_cut, phase=a.branch_phase)
        if not a.dry:
            from String_World_Solver.FEM.extensions.bimanual import compliant_hand
            runner._write_asset(); chb = compliant_hand.build(runner.asset, runner.fcdir, runner.fingers, substeps=runner.sub, report_error=False, **runner.fc); chb.install(make_cfg(), objects=runner.objects, mu=runner.mu)
            SIG.append(runner.signals(0, st_cut))
    for e in ends:
        if e <= prev: continue
        kfs = {sd: [] for sd in rb.mesh}; f0 = len(rb.Q)
        for fr in range(prev + 1, e + 1):
            c = cmds[fr]; kf = rb.move(1, prof=lambda u: 1.0, B=c["B"], rd=c["rd"], L=c["L"], ld=c["ld"])
            for sd in kfs: kfs[sd].append(kf[sd])
        PH.append(("replay_" + phase_of(e), f0, len(rb.Q) - 1)); runner.append({sd: np.concatenate(v, 0) for sd, v in kfs.items()}); prev = e
        if a.dry: continue
        s = runner.run(); SIG.append(s)
        if e in tare_at:                                                   # the same tares as the nominal run (for the logged signals only; nothing is decided)
            if tare_at[e] == "free_tare":
                for L in LINKS: FREE[L] = s[L]["force"][-4:].mean(0)
            else: r = read(s, last=8); HOLD["S"] = r["S"].copy(); HOLD["M"] = r["MS"].copy()
            event(kind=tare_at[e])
    if not a.dry: event(kind="replay_done", frames=prev, source=a.replay, read=fmt(read(SIG[-1])))
else:
    if a.branch:
        # ---------------------------------------------------------------- resume: rebuild the commands of the source run up to the end of its hold tare (CPU),
        # copy its saved states and the checkpoint there; the policy state (free tare, hold tare) comes from the source's events. Same scene required.
        import shutil
        SRC = os.path.join(OUT, "runs", a.branch); NB = _sw.load_json(os.path.join(SRC, "episode.json"))
        for k in ("off", "yaw", "k_scale", "lip_scale", "bat_dx", "lip_soft", "n_grip", "K", "fmax", "mu_f", "E_link", "x0", "z0", "tilt0", "incr", "inner", "eps_v", "n_grip_l", "K_l", "fmax_l"):
            assert NB["args"].get(k, {"lip_soft": 1.0, "bat_dx": 0.0}.get(k)) == getattr(a, k), "branch: scene/hand argument %s differs from the source run" % k
        with np.load(os.path.join(SRC, "motion.npz"), allow_pickle=True) as z: cmds = json.loads(str(z["cmd"]))
        f_cut = min(f0 for nm, f0, f1 in NB["phases"] if nm == a.branch_phase) - 1; st_cut = f_cut * NB["sub"]
        assert any(r_["end"] == st_cut for r_ in NB["runner"]["log"]), "branch: no checkpoint at frame %d" % f_cut
        kfs = {sd: [] for sd in rb.mesh}
        for fr in range(1, f_cut + 1):
            c = cmds[fr]; kf = rb.move(1, prof=lambda u: 1.0, B=c["B"], rd=c["rd"], L=c["L"], ld=c["ld"])
            for sd in kfs: kfs[sd].append(kf[sd])
        runner.append({sd: np.concatenate(v, 0) for sd, v in kfs.items()})
        for nm, f0, f1 in NB["phases"]:
            if f1 <= f_cut: PH.append((nm, f0, f1))
        for fn in os.listdir(os.path.join(SRC, "sim")):
            m_ = re.match(r"(x|springs)_(\d+)\.npy$", fn)
            if (m_ and int(m_.group(2)) <= st_cut) or fn in ("ckpt_x_%d.npy" % st_cut, "ckpt_v_%d.npy" % st_cut, "resolved_config.json"): shutil.copy(os.path.join(SRC, "sim", fn), runner.sim)
        runner.step = st_cut; runner.seg = 1000
        runner.log = [dict(r_, inherited=True) for r_ in NB["runner"]["log"] if r_["end"] <= st_cut]     # the source's segment cuts (for an open-loop replay of this run); cost counted in the source
        for e in NB["events"]:
            if e["t"] <= st_cut * NB["dt"] + 1e-9: EV.append(e)
            if e["kind"] == "free_tare": FREE.update({L: np.array(v) for L, v in e["free"].items()})
            if e["kind"] == "hold_tare" and e["t"] <= st_cut * NB["dt"] + 1e-9: HOLD["S"] = np.array(e["S"]); HOLD["M"] = np.array(e["M"])
        event(kind="branch", source=a.branch, step=st_cut, phase=a.branch_phase)
        if not a.dry:                                                  # the inherited signals (the policy's first reading after the branch = the source's last one)
            from String_World_Solver.FEM.extensions.bimanual import compliant_hand
            runner._write_asset(); chb = compliant_hand.build(runner.asset, runner.fcdir, runner.fingers, substeps=runner.sub, report_error=False, **runner.fc); chb.install(make_cfg(), objects=runner.objects, mu=runner.mu)
            SIG.append(runner.signals(0, st_cut))
    else:
        # ================================================================ left hand: grasp the box's handle by touch, lift the box off the pedestal
        s = seg("still", 6)
        if not a.dry:
            for L in LINKS: FREE[L] = s[L]["force"][-4:].mean(0)
            event(kind="free_tare", free={L: FREE[L].tolist() for L in LINKS}, std={L: s[L]["force"][-4:].std(0).tolist() for L in LINKS})
        tgl = dict(thumb=a.n_grip_l, index=0.5 * a.n_grip_l, middle=0.5 * a.n_grip_l)
        r, touchl, n_it = close_hand(tgl, "grasp_box", side="left", pre=0.3)
        if not a.dry: event(kind="box_grasp", N={f: r["N"]["L" + f] for f in FING}, target=tgl, steps=n_it, touch_gap_mm={f: 10 * v for f, v in touchl.items()})
        seg("box_lift", 25, minjerk, lz=0.0)
        print("box lifted: left clearances %s margin %.1f" % ({k: round(v, 2) for k, v in rb.left_clearances().items()}, rb.margins()), flush=True)
        # ================================================================ right hand: grasp the battery in the cradle
        seg("descend", 25, minjerk, pz=B_CR["pz"] - 0.5)
        tg = dict(thumb=a.n_grip, index=0.5 * a.n_grip, middle=0.5 * a.n_grip)
        r, touch, n_it = close_hand(tg, "grasp", pre=0.15)
        if not a.dry: event(kind="grasp", N={f: r["N"][f] for f in FING}, target=tg, steps=n_it, touch_gap_mm={f: 10 * v for f, v in touch.items()})
        # transport: up, over (the battery's underside 45 mm above the box floor: clear of the spring plate (top 27 mm), back wall (29 mm),
        # tabs (24 mm)), then straight down to the start pose (v3np's lower carry swept the battery through the spring plate and knocked it over)
        s = seg_multi("transport", [(30, minjerk, dict(pz=B()["pz"] + 30.0)), (50, minjerk, dict(px=a.x0, py=0.0, pz=45.0, tilt=a.tilt0)), (35, minjerk, dict(pz=a.z0 + 4.0)), (10, cruise, dict())])
        if not a.dry:
            r = read(s, last=8); HOLD["S"] = r["S"].copy(); HOLD["M"] = r["MS"].copy()
            Fs, Ms = spring_wrench(s, grasp_centre(), 8)
            event(kind="hold_tare", S=HOLD["S"].tolist(), M=HOLD["M"].tolist(), noise_std_N=Fs.std(0).tolist(), noise_std_mNm=(1e3 * Ms.std(0)).tolist(), N=r["N"], weight_N=INFO["m_battery"] * 9.81, box_weight_N=INFO["m_box"] * 9.81)
        c = rb.clearances(); print("held over the compartment: clearances %s margin %.1f" % ({k: round(v, 2) for k, v in c.items()}, rb.margins()), flush=True)
    if a.stop_after == "hold": a.max_retry = -1
    # ================================================================ v3 policy: few, long segments (every solver restart costs one friction-free step
    # in the stock solver); decisions from the force TRACE inside each segment (10 ms resolution) against the policy's own commands.
    def trace_full(sig):
        """Per saved step of a segment: t, F (env force on the battery, N), M_z (about the commanded grasp centre), the commanded B."""
        n = len(sig[LINKS[0]]["steps"]); Fs, Ms = spring_wrench(sig, grasp_centre(), n)
        F = -((Fs - sum(FREE[L] for L in RLINKS)) - HOLD["S"]); Mz = -(Ms[:, 2] - HOLD["M"][2])
        st = np.asarray(sig[LINKS[0]]["steps"]); fr = st / float(runner.sub); f0 = np.clip(np.floor(fr).astype(int), 0, len(rb.cmd_log) - 1); f1 = np.clip(f0 + 1, 0, len(rb.cmd_log) - 1); w = fr - f0
        Bc = {k: (1 - w) * np.array([rb.cmd_log[i]["B"][k] for i in f0]) + w * np.array([rb.cmd_log[i]["B"][k] for i in f1]) for k in ("px", "py", "pz", "tilt", "yaw")}
        med = lambda v: np.array([np.median(v[max(0, i - 1):i + 2]) for i in range(len(v))])
        return dict(t=st * runner.dt, F=np.c_[med(F[:, 0]), med(F[:, 1]), med(F[:, 2])], Mz=med(Mz), B=Bc)
    def settle(max_n=6, dz=0.35):
        """- end into the groove: lower in small steps until F_up >= f_seat; one V face only (|F_lat| / F_up > lat_ratio): move along F_lat."""
        r = read(SIG[-1]) if (SIG and not a.dry) else read(None); n_lat = 0
        for it in range(max_n + 3):
            if not a.dry and r["F_up"] >= a.f_seat:
                if (abs(r["F_lat"]) > a.lat_ratio * r["F_up"] or abs(r["F_lat"]) > a.f_lat_settle) and n_lat < 3:
                    dy = float(np.clip(a.g_lat * r["F_lat"], -1.2, 1.2)); n_lat += 1
                    event(kind="settle_lateral", F_up=r["F_up"], F_lat=r["F_lat"], x_lat=r["x_lat"], dy_mm=dy)
                    s = seg("settle_lat", 6, py=B()["py"] + dy, pz=B()["pz"] + 0.5); r = read(s); continue
                return r, True
            s = seg("settle", 5, pz=B()["pz"] - dz)
            if a.dry and it >= 3: return read(None), True
            if not a.dry: r = read(s)
        return r, False
    SKIP = {"approach": 0, "push": 1, "lower": 2, "press": 3}.get(a.branch_phase, 0) if a.branch else 0     # branch: phases before the branch point were done by the source run
    if a.max_retry >= 0 and SKIP <= 0:
        seg("approach", 14, pz=1.0)                                                     # no contact expected above pz 1.0 even with the largest lateral offsets
        r, ok = settle()
        if not a.dry: event(kind="settled", ok=ok, read=fmt(r), pz=B()["pz"], py=B()["py"])
    # ================================================================ push along the groove: 2 mm segments, slope from the in-segment trace
    def push():
        contact = None; base = []; H = []; retries = 0; k_fit = float("nan"); r0 = 0.0; px_start = B()["px"]; n_above = 0
        while px_start - B()["px"] < a.max_travel:
            r = read(SIG[-1]) if not a.dry else read(None)
            dy = float(np.clip(0.5 * a.g_lat * r["F_lat"], -0.4, 0.4)) if abs(r["F_lat"]) > a.f_lat else 0.0
            dz = 0.25 if r["F_up"] > 2.5 * a.f_seat else (-0.15 if r["F_up"] < 0.15 else 0.0)        # keep the - end resting lightly in the groove
            s = seg("push", 12, px=B()["px"] - 2.0, py=B()["py"] + dy, pz=B()["pz"] + dz)
            if a.dry:
                if px_start - B()["px"] >= 12: return dict(k_fit=0.4, comp=a.comp, retries=0)
                continue
            T = trace_full(s); trav = px_start - T["B"]["px"]; R = T["F"][:, 0]
            print("   push to %.1f mm: R_ax %s | F_up %.2f F_lat %.2f" % (trav[-1], " ".join("%.2f" % v for v in R[::3]), T["F"][-1, 2], T["F"][-1, 1]), flush=True)
            for i in range(len(R)):
                if trav[i] < 0.6: continue                                                   # v14: skip the stick-slip transient at the start of the push
                if contact is None:
                    above = len(base) >= 8 and R[i] > np.median(base) + a.r_touch
                    n_above = n_above + 1 if above else 0
                    if n_above >= 3:                                                         # v14: 3 consecutive samples (30 ms) above the sliding baseline
                        contact = float(trav[i - 2]); r0 = float(np.median(base)); event(kind="contact", travel_mm=contact, R_ax=float(R[i]), baseline=r0)
                        H = [(float(trav[j] - contact), float(R[j] - r0)) for j in range(i - 2, i + 1)]
                    elif not above: base.append(float(R[i]))
                else: H.append((float(trav[i] - contact), float(R[i] - r0)))
            if contact is None: continue
            Hh = np.array(H); comp = float(trav[-1] - contact); m = Hh[:, 0] > 0.3
            k_fit = float(np.polyfit(Hh[m, 0], Hh[m, 1], 1)[0]) if m.sum() >= 5 else float("nan")
            if comp >= 2.0 and np.isfinite(k_fit) and k_fit < a.k_false:                    # v14: no force growth with travel -> it was not the spring
                event(kind="contact_false", travel_mm=contact, comp_mm=comp, k_fit=k_fit); contact = None; H = []; base = [float(v) for v in R[-8:]]; n_above = 0; continue
            blocked = (np.isfinite(k_fit) and k_fit > a.k_block) or (Hh[-1, 1] > a.r_cap and comp < a.comp_min)
            if blocked and retries < 2:
                retries += 1; side = np.sign(T["F"][-1, 1]) if abs(T["F"][-1, 1]) > 0.2 else (1.0 if retries % 2 else -1.0)
                event(kind="push_blocked", comp_mm=comp, R_ax=float(Hh[-1, 1]), k_fit=k_fit, F_lat=float(T["F"][-1, 1]), side=side)
                seg("backoff", 10, px=B()["px"] + comp + 2.0, pz=B()["pz"] + 1.0, py=B()["py"] + side * 1.0); settle()
                contact = None; base = []; H = []; px_start = B()["px"]; n_above = 0; continue
            Rn = float(Hh[-1, 1])                                                            # felt axial force above the sliding baseline
            if a.r_seat <= 0 and (comp >= a.comp - 1e-6 or (np.isfinite(k_fit) and comp + 2.0 > a.comp + 1.0)):     # v7 rule: travel since the contact only
                if comp < a.comp - 0.2: s = seg("push", 6, px=B()["px"] - (a.comp - comp)); comp = a.comp
                return dict(k_fit=k_fit, comp=comp, retries=retries, R_ax=float(read(SIG[-1])["R_ax"] - r0), spring=bool(np.isfinite(k_fit) and a.k_lo <= k_fit <= a.k_hi), contact_mm=contact)
            if (comp >= a.comp - 1e-6 and Rn >= a.r_seat) or comp >= a.comp_max - 1e-6:
                return dict(k_fit=k_fit, comp=comp, retries=retries, R_ax=Rn, spring=bool(np.isfinite(k_fit) and a.k_lo <= k_fit <= a.k_hi), contact_mm=contact)
            if np.isfinite(k_fit) and k_fit > 0.05:                                          # next step: what the felt slope says is still missing (0.5..2 mm)
                need = max(a.comp - comp, (a.r_seat - Rn) / k_fit)
                if need < 2.0:
                    s = seg("push", 8, px=B()["px"] - float(np.clip(need + 0.2, 0.5, 2.0)), pz=B()["pz"]); T = trace_full(s); trav = px_start - T["B"]["px"]; R = T["F"][:, 0]
                    for i in range(len(R)): H.append((float(trav[i] - contact), float(R[i] - r0)))
                    print("   push to %.1f mm: R_ax %s" % (trav[-1], " ".join("%.2f" % v for v in R[::3])), flush=True)
                    return dict(k_fit=k_fit, comp=float(trav[-1] - contact), retries=retries, R_ax=float(R[-1] - r0), spring=bool(a.k_lo <= k_fit <= a.k_hi), contact_mm=contact)
        return dict(k_fit=k_fit, comp=0.0, retries=retries, R_ax=float(read(SIG[-1])["R_ax"]), spring=False, no_contact=contact is None)
    if a.max_retry >= 0 and SKIP <= 1:
        pr = push(); event(kind="pushed", **pr, px=B()["px"])
    # ================================================================ lower the + end: 3 deg segments, click from the in-segment F_up trace
    if a.max_retry >= 0 and SKIP == 3:                                                 # branch after the lowering: take its outcome from the source run
        lw = [e for e in EV if e["kind"] == "lowered"][-1]; clicked = lw["clicked"]; n_push = lw["push_more"]; result["clicked"] = clicked
    if a.max_retry >= 0:
      if SKIP < 3:
        peak = 0.0; retries = 0; clicked = False; n_yaw = 0; n_push = 0; n_mlat = 0
        while B()["tilt"] > 0.0 and not clicked:
            tl = max(0.0, B()["tilt"] - 3.0); s = seg("lower", 12, tilt=tl)
            if a.dry: continue
            T = trace_full(s); Fu = T["F"][:, 2]; Fl = T["F"][:, 1]; blocked_i = None
            for i in range(len(Fu)):
                peak = max(peak, Fu[i])
                if peak >= a.click_min and Fu[i] <= (1 - a.click_frac) * peak:
                    clicked = True; event(kind="click", tilt=float(T["B"]["tilt"][i]), F_up=float(Fu[i]), peak=float(peak)); break
                if Fu[i] >= a.f_block and blocked_i is None: blocked_i = i
            r = read(s); print("   lower to %.1f deg: F_up %s (peak %.2f) F_lat %.2f x_lat %.0f" % (tl, " ".join("%.2f" % v for v in Fu[::3]), peak, r["F_lat"], r["x_lat"]), flush=True)
            if clicked: break
            if blocked_i is not None and retries < a.max_retry:
                retries += 1; up = min(a.tilt0, tl + 3.0); x_lat = float(np.median(T["Mz"][blocked_i:] / np.where(np.abs(Fl[blocked_i:]) > 0.15, Fl[blocked_i:], np.nan))) * 1e3 if np.any(np.abs(Fl[blocked_i:]) > 0.15) else 0.0
                f_lat = float(np.median(Fl[blocked_i:]))
                if abs(f_lat) >= a.f_lat_yaw and x_lat > 0:
                    dyaw = 0.6 * np.sign(f_lat); n_yaw += 1
                    event(kind="lower_blocked_yaw", tilt=tl, F_up=float(Fu[blocked_i:].max()), F_lat=f_lat, x_lat=x_lat, dyaw=dyaw)
                    seg("backup", 8, tilt=up, yaw=B()["yaw"] + dyaw)
                elif abs(f_lat) >= a.f_lat_mend and n_mlat < 3:                              # the - end rides on a V face: move it along the felt force, keep the + end (turn about it)
                    dy = float(np.clip(a.g_lat * f_lat, -1.5, 1.5)); n_mlat += 1; dyaw = -float(np.degrees(dy / 80.0))
                    event(kind="lower_blocked_lat", tilt=tl, F_up=float(Fu[blocked_i:].max()), F_lat=f_lat, x_lat=x_lat, dy_mm=dy, dyaw=dyaw)
                    seg("backup", 8, tilt=up, py=B()["py"] + dy, yaw=B()["yaw"] + dyaw, pz=B()["pz"] + 0.3)
                else:
                    n_push += 1; event(kind="lower_blocked_push", tilt=tl, F_up=float(Fu[blocked_i:].max()), F_lat=f_lat, x_lat=x_lat)
                    seg("backup", 8, tilt=up, px=B()["px"] - 1.0)
                peak = 0.0
        if not clicked and not a.dry:                                    # flat and no click yet: press down in 0.3 mm steps (one segment)
            s = seg("press_find", 12, pz=B()["pz"] - 1.2); T = trace_full(s); Fu = T["F"][:, 2]
            for i in range(len(Fu)):
                peak = max(peak, Fu[i])
                if peak >= a.click_min and Fu[i] <= (1 - a.click_frac) * peak: clicked = True; event(kind="click", tilt=0.0, F_up=float(Fu[i]), peak=float(peak), where="press"); break
        result["clicked"] = clicked; event(kind="lowered", clicked=clicked, retries=retries, yaw_corrections=n_yaw, minus_end_lateral=n_mlat, push_more=n_push, yaw=B()["yaw"], py=B()["py"], px=B()["px"])
      if True:                                                                          # seat and tug (also after a branch at phase press)
        # ============================================================ seat: flat, press 0.6 mm, unload, let the spring carry the battery onto the + post
        s = seg("press", 8, tilt=0.0, pz=B()["pz"] - 0.3); r = read(s) if not a.dry else read(None)
        s = seg("unload", 8, pz=B()["pz"] + 0.3 + (max(0.0, min(1.2, 0.12 * (r["F_up"] - 0.3))) if not a.dry else 0.0)); r = read(s) if not a.dry else read(None)
        # v9 SEAT: let the spring bring the battery onto the + post: the hand gives way +x in 0.75 mm steps while the felt axial force stays
        # smooth; the + post is felt as a sharp drop of R_ax (the post pushes back) -> back off 0.3 mm. Bounded by the extra push of the
        # lowering retries + 2 mm (the battery cannot be further than that from the post).
        if not a.dry:
            # v11: the + post is reached when it carries the spring's push: the felt axial force falls to ~0 (v10 stopped at the first
            # drop, which was only the friction reversing when the hand began to give way)
            # v12: give back the extra push of the blocked lowering (n_push mm: the battery was at the + post when the lowering was
            # blocked, or the push was not needed); stop early when the + post pushes back (felt R_ax < r_post). v11 stopped when R_ax
            # fell to ~0, but the lips' friction hides the spring from the hand (v11s2 stopped 5.1 mm short of the post).
            R0s = r["R_ax"]; moved = 0.0; lim = n_push * 1.0; post = False
            while moved < lim - 1e-6:
                stp = min(0.75, lim - moved); s = seg("seat", 6, px=B()["px"] + stp); moved += stp; r = read(s)
                print("   seat +%.2f mm: R_ax %.2f (start %.2f)" % (moved, r["R_ax"], R0s), flush=True)
                if r["R_ax"] < a.r_post: post = True; break
            event(kind="seat", moved_mm=moved, post_felt=post, R_ax=r["R_ax"])
        if not a.dry: event(kind="seated_felt", read=fmt(r), px=B()["px"], pz=B()["pz"])
        # ============================================================ tug: one segment
        s = seg("tug", 15, minjerk, pz=B()["pz"] + a.tug_mm)
        if not a.dry:
            tr = trace(s); pull = float(-tr.min()); result["retained"] = bool(pull >= a.p_ret)
            event(kind="tug", pull=pull, retained=result["retained"], N=read(s)["N"])
        seg("tug_back", 10, minjerk, pz=B()["pz"] - a.tug_mm)
    # ================================================================ release, retreat
    seg("release", 12, rd={f: 1.0 for f in FING}); seg("retreat", 30, minjerk, pz=B()["pz"] + 40.0); s = seg("end", 15)
    if not a.dry: event(kind="box_hold_end", N={f: read(s)["N"]["L" + f] for f in FING})
    event(kind="end", **result, wall_s=time.time() - t_start)

rb.save_motion(os.path.join(RUN, "motion.npz"), extra=dict(phases=PH, args=vars(a)))
if not a.dry:
    allsig = TL.concat(SIG)
    np.savez_compressed(os.path.join(RUN, "signals.npz"), **{"%s__%s" % (L, k): v for L, d in allsig.items() for k, v in d.items()}, **{"free_" + L: FREE[L] for L in LINKS}, hold_S=HOLD["S"], hold_M=HOLD["M"])
    np.save(os.path.join(RUN, "hold_tare_t.npy"), np.array([e["t"] for e in EV if e["kind"] == "hold_tare"]))
    json.dump(dict(args=vars(a), events=EV, phases=PH, runner=runner.summary(), fps=FPS, dt=runner.dt, sub=runner.sub, save_every=runner.save_every, meta_file=runner.meta_file, info=INFO, links=LINKS,
                   result=result, cradle=CR, B_CR=B_CR), open(os.path.join(RUN, "episode.json"), "w"), indent=1, default=float)
    sm = runner.summary(); print("episode done: %d segments, %d steps, solver wall %.0f s (stepping %.0f s), total wall %.0f s" % (sm["segments"], sm["steps"], sm["solver_wall_s"], sm["solver_steps_s"], time.time() - t_start))
else:
    runner._write_asset(); from String_World_Solver.FEM.extensions.bimanual import compliant_hand
    compliant_hand.build(runner.asset, runner.fcdir, fingers, substeps=runner.sub, report_error=False, **runner.fc)
    print("dry run: %d frames (%.1f s), phases %d; asset written to %s" % (len(rb.Q), len(rb.Q) / FPS, len(PH), runner.asset))
