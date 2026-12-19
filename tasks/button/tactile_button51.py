#!/usr/bin/env python
"""Button through a buttonhole, TACTILE CLOSED LOOP, version 5.1 (2026-11-28) = version 5 plus:
  * SNAG-AWARE WITHDRAWAL (release G and the re-pinch's step back): in v5 runs v5p3 and v5m3 the thumb tip, which had pushed the trailing
    rim through the slit, stayed caught in the buttonhole (cloth wrapped around it, friction 0.8) while the hand backed out; its tie saturated
    (20-25 mm behind its command) and the solver stalled minutes later. Now the thumb first opens in place, then the hand backs out in 5 mm
    steps; if the thumb's tie force exceeds --f-snag (it should be ~0 when free) the hand returns 5 mm, opens the thumb further and tries the
    next withdrawal direction (straight back, back and away from the disc face, back toward it, back and up, back and down).
  * SOLVER RETRY: a segment that aborts (20 steps at the outer-iteration cap) or exceeds its time budget (PCG at its cap for minutes) is rerun
    from its start checkpoint with tighter Newton settings (inner 30 iterations, K_min 6). Numerics only; the commands are unchanged.
Version 5 (2026-11-27). Built on tactile_button.py (v4) and onesheet/tactile_loop.py.
Decisions use only the tie forces of the two force-controlled thumb links (left_thumb_tip on the button, right_thumb_tip on panel B) and the
policy's own commands; no object pose is read. No pads, no scripted hold on the button after step 250.

  A  both thumbs close in guarded steps until each FEELS its target force                                  (unchanged from tac3)
  B  tilt (one segment); if the left grip reads low afterwards, it is raised                                (unchanged from tac3)
  C  pinch pass, ONE segment (as tac3). SLIT SENSING: inside that segment the slit's lips reach the thumb on the button's far face; the
     thumb's force along the insertion axis rises. The step at which it has risen --lip-th N above its plateau is read from the segment's
     force trace (post hoc: no restart inside the pass, restarts release friction). Its delay against the nominal start gives the slit's
     lateral offset: dx = delay / (steps per mm). The sensitivity was measured on the OPEN-LOOP runs (tp4, ol_shift2, ol_m3: +60 steps for
     +3 mm, -120 steps for -3 mm), the zero on the closed-loop nominal tac3 (lip onset 790 steps after the pass start).
  D  thumb opens, the hand steps back along the plane it carried AND sideways by dx (the index rail and the push line move with it),
     the thumb closes deeper; panel A's edge (the garment) goes under the SENSED slit position (v4 used the true shift: removed)
  E  tap forward until the thumb FEELS the trailing rim                                                        (as v4)
  F  push at the rim in 4 mm steps (thumb tie capped at --fmax). Termination: after a peak >= --f-peak, the push force has dropped below
     --drop x peak (through OR slipped), or the travel limit. Then the THROUGH TEST: the pinch retreats 4 mm; held by the slit = the thumb's
     force along the push axis falls by more than --t-held (calibrated on tac4/tac4m: 1.6 N not through, 3.5 N 77 % through, 9.5 N through).
     Not through -> RE-PINCH: thumb opens, the hand steps back 12 mm, thumb closes, taps forward to the rim again, pushes again (<= --max-repinch)
  G  left thumb opens slowly, the hand backs out (the right hand still holds panel B)                         (as v4)
  H  RETENTION CHECK with the right thumb (still pinching panel B): panel A's edge is pulled (the record pull test: 15 mm toward the robot,
     50 mm down) and the right thumb reads the load that reaches panel B; then the right hand tugs panel B up 5 mm and reads force vs travel.
  I  the right hand lets go; hold (the record)
--fork SRC: start from run tac_SRC at the end of its phase --fork-phase (its state copied) and run only H, I (calibration of the check).
  python tactile_button5.py <name> [--b-shift cm] [--b-yaw deg] [--lat off] [--fork SRC]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, sys, shutil, glob
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
OUT = SP.out(os.environ.get("SW_BUTTON_DIR", "button"))                     # task output dir (outside the repository): <name>.json, scene_<name>, tac_<name>, hand/asset_tp2
sys.path[:0] = [os.path.join(HERE, "hand"), HERE, SP.task_dir("onesheet")]
os.environ.setdefault("BTN_PINCH_X", "-1.7"); os.environ.setdefault("BTN_THICK", "0.25")
ap = argparse.ArgumentParser()
ap.add_argument("name"); ap.add_argument("--b-shift", type=float, default=0.0); ap.add_argument("--b-yaw", type=float, default=0.0); ap.add_argument("--slit", type=float, default=5.5)
ap.add_argument("--fmax", type=float, default=20.0); ap.add_argument("--f-grip", type=float, default=6.0); ap.add_argument("--f-grip-r", type=float, default=7.0)
ap.add_argument("--f-touch", type=float, default=3.0); ap.add_argument("--drop", type=float, default=0.5); ap.add_argument("--f-peak", type=float, default=8.0)
ap.add_argument("--t-held", type=float, default=5.0); ap.add_argument("--max-repinch", type=int, default=2); ap.add_argument("--max-push", type=float, default=5.2); ap.add_argument("--max-total", type=float, default=8.0)
ap.add_argument("--lip-th", type=float, default=1.0); ap.add_argument("--lip-t0", type=float, default=790.0, help="steps after the pass start: lip onset on the nominal start (tac3)")
ap.add_argument("--spm-pos", type=float, default=20.0, help="steps of delay per mm of slit offset toward +x (open-loop runs: 60 / 3)")
ap.add_argument("--spm-neg", type=float, default=40.0, help="steps of advance per mm toward -x (open-loop runs: 120 / 3)"); ap.add_argument("--dx-max", type=float, default=5.0, help="mm")
ap.add_argument("--dx-dead", type=float, default=0.5, help="mm"); ap.add_argument("--lat", default="on", choices=["on", "off"])
ap.add_argument("--back", type=float, default=3.0); ap.add_argument("--deeper", type=float, default=0.24); ap.add_argument("--thread-k", type=float, default=30000.0); ap.add_argument("--thread-len", type=float, default=0.06)
ap.add_argument("--f-pull", type=float, default=99.0, help="N: retention check, load felt by the right thumb under the garment pull (calibration cal_*: 0.45-0.72 retained vs 0.28 not: unused)"); ap.add_argument("--k-tug", type=float, default=1.0, help="N: ... under its own 5 mm tug after the pull (calibration cal_*: 1.31-3.31 retained vs 0.62 not)")
ap.add_argument("--fork", default=None); ap.add_argument("--fork-phase", default="G release"); ap.add_argument("--stop-after", default=None)
ap.add_argument("--f-snag", type=float, default=8.0, help="N: thumb tie force that means 'caught' while backing out")
ap.add_argument("--dry", action="store_true", help="CPU test of the policy's flow: no solver, random small forces")
a = ap.parse_args()
import subprocess
import btn_kin as K1, btn_kin3 as K3, grasp, plan3 as PL
import tactile_loop as TL
from robot_scene import YamSharpaBench
P = SP.PY
RUN = os.path.join(OUT, "tac_" + a.name); os.makedirs(RUN, exist_ok=True); AS = os.path.join(OUT, "scene_" + a.name)
subprocess.run([P, "-B", os.path.join(HERE, "gen_button3.py"), a.name, "--slit", str(a.slit), "--mu-mem", "1500", "--kmin", "3", "--inner", "10", "--frac", "0.85", "--slack", "1.2", "--pull-z", "5.0",
                "--pinch", "--no-patch", "--no-rigid-coarse", "--b-shift", str(a.b_shift), "--b-yaw", str(a.b_yaw), "--thread-k", str(a.thread_k), "--thread-len", str(a.thread_len)], check=True, stdout=subprocess.DEVNULL)
CFG0 = _sw.load_json(os.path.join(OUT, a.name + ".json")); META0 = _sw.load_json(os.path.join(OUT, a.name + "_meta.json"))
RETRY = [0]
def make_cfg():
    c = json.loads(json.dumps(CFG0)); c["simulation"] = {"gravity": [0, 0, -9.81], "abort_after_capped_steps": 20}
    if RETRY[0] > 0: c["newton"]["inner_max_iters"] = 30; c["contact"]["K_min"] = 6
    return c
def post(cfg, ch):
    fr = cfg["contact_table"]["friction"]
    for s in ("left", "right"): fr += [["panel_a", "hand_" + s, 0.8], ["panel_b", "hand_" + s, 0.8], ["stud", "hand_" + s, 0.8]]
BA = os.path.join(OUT, "hand", "asset_tp2"); hm = _sw.load_json(os.path.join(BA, "hand_meta.json"))["links"]; mz = np.load(os.path.join(BA, "motion.npz"), allow_pickle=True)
names = [str(n).split("/")[-1] for n in mz["body_names"]]; bq0 = mz["body_q"][0].astype(np.float64); Qbase = mz["joint_q"].copy()
def qR(q):
    x, y, z, w = q; return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
mesh = {}; loc = {}
from String_World.FEM.extensions.bimanual import compliant_hand
for s in ("left", "right"):
    V, Fc = compliant_hand.load_obj(os.path.join(BA, "hand_%s.obj" % s)); mesh[s] = dict(F=Fc, links=hm[s]); loc[s] = []
    for ln, (i0, i1) in hm[s].items():
        b = names.index(ln); loc[s].append((b, i0, i1, (V[i0:i1] * 100.0 - bq0[b, :3]) @ qR(bq0[b, 3:7])))
bench = YamSharpaBench(device="cpu", with_table=False)
def verts(jq):
    bench.joint_q[:] = jq; bq = np.asarray(bench._fk(), dtype=np.float64); out = {}
    for s in ("left", "right"):
        V = np.zeros((max(i1 for _, _, i1, _ in loc[s]), 3))
        for b, i0, i1, L in loc[s]: V[i0:i1] = (L @ qR(bq[b, 3:7]).T + bq[b, :3]) * 0.01
        out[s] = V
    return out
H = K3.Hands3(bench, gap_cloth=-0.125, cloth_thick=0.05); kL, kR = H.kL, H.kR; bw = H.bw; mj = PL.minjerk
qLc = H.qL.copy(); qLo = grasp.open_thumb(kL, H.qL, 25.0); qRc = H.qR.copy(); qRo = np.zeros(kR.n_q); qRo[6:] = H.signs * grasp.open_thumb(kL, H.qc_left, 25.0)[6:]
def shapeL(o): q = qLc + o * (qLo - qLc); return np.clip(q, kL.lo + 0.02, kL.hi - 0.02)[6:]
def shapeR(o): q = qRc + o * (qRo - qRc); return np.clip(q, kR.lo + 0.02, kR.hi - 0.02)[6:]
plan = PL.make_plan(frac=0.85, slack=1.2, pull_z=5.0); EDGE0 = plan["a_edge"]; a_anchor = np.load(os.path.join(AS, "a_anchor.npy")); A0 = np.load(os.path.join(AS, "panel_a_rest.npy"))[a_anchor]
runner = TL.SegmentRunner(RUN, mesh, ["left_thumb", "right_thumb"], make_cfg, objects=["panel_a", "panel_b", "stud"], mu=0.8, fc=dict(K=5000.0, F_max=a.fmax, friction=0.8, mu_hand=0.5, E=5e6),
                          solver=SP.CS_RUN_SPRING, save_every=10, post_install=post)
JQ = []; EDGE = []; DCMD = []; PH = []; LOG = []; SIG = []
_run0 = runner.run
def _run_retry():
    for attempt in range(3):
        try:
            sig = _run0(timeout=240.0 + 3.0 * (runner.end_step - runner.step)); RETRY[0] = 0; return sig
        except (RuntimeError, subprocess.TimeoutExpired) as ex:
            lg = os.path.join(RUN, "seg_%03d.log" % runner.seg)
            if os.path.exists(lg): os.replace(lg, lg[:-4] + "_fail%d.log" % attempt)
            RETRY[0] = attempt + 1; print("[solver retry] segment %d (steps %d..%d) attempt %d failed: %s" % (runner.seg, runner.step, runner.end_step, attempt + 1, str(ex)[:160]), flush=True)
            LOG.append(dict(phase="solver retry", seg=runner.seg, steps=[runner.step, runner.end_step], attempt=attempt + 1, frame=len(JQ) - 1, t=(len(JQ) - 1) / 50.0))
    raise RuntimeError("segment %d failed 3 times" % runner.seg)
runner.run = _run_retry
if a.dry:
    rng = np.random.default_rng(0)
    def _fake_run():
        start, end = runner.step, runner.end_step; st = np.arange(start + 10, end + 1, 10)
        runner.step = end; runner.seg += 1; n_ = len(st)
        return {k: dict(steps=st, force=rng.normal(0, 3.0, (n_, 3)), t=st * 0.002) for k in ("left_thumb_tip", "right_thumb_tip")}
    runner.run = _fake_run
qL = Qbase[0, :28].copy(); qRr = Qbase[0, 28:].copy(); oL = 1.0; oR = 1.0
def disc_cmd(q): fk = kL.fk(q); return K1.T4(fk.R[bw], fk.p[bw]) @ H.stud_in_wristL
def push_frames(name, frames):
    """frames: list of (qL28, qR28, edge xyz cm). Appends, simulates the segment, returns the mean tie force (world, N) of each thumb over the last 4 saved steps."""
    f0 = len(JQ); kf = {"left": [], "right": []}
    for ql, qr, e in frames:
        JQ.append(np.r_[ql, qr]); EDGE.append(np.array(e)); DCMD.append(disc_cmd(ql)); v = verts(JQ[-1]); kf["left"].append(v["left"]); kf["right"].append(v["right"])
    E = np.array(EDGE); kfa = A0[None] + (E - E[0])[:, None, :] * 0.01; np.save(os.path.join(AS, "kf_a_anchor.npy"), np.concatenate([kfa, kfa[-1:]], 0).astype(np.float32))
    runner.append({s: np.array(k) for s, k in kf.items()}); sig = runner.run(); SIG.append(sig); PH.append(dict(name=name, start=f0, end=len(JQ) - 1))
    return {k: np.asarray(v["force"])[-4:].mean(0) for k, v in sig.items()}, sig
def say(**kw):
    kw["frame"] = len(JQ) - 1; kw["t"] = (len(JQ) - 1) / 50.0; LOG.append(kw)
    print("[tactile]", json.dumps({k: (round(v, 3) if isinstance(v, float) else v) for k, v in kw.items()}), flush=True)
nrm = lambda F, k: float(np.linalg.norm(F[k])); LT, RT = "left_thumb_tip", "right_thumb_tip"
def finish():
    if a.dry: print("dry run finished: frames", len(JQ), "phases", [p["name"] for p in PH][-12:]); sys.exit(0)
    name = a.name; json.dump(dict(log=LOG, phases=PH, args=vars(a), runner=runner.summary()), open(os.path.join(RUN, "tactile_log.json"), "w"), indent=1, default=float)
    np.save(os.path.join(AS, "disc_cmd.npy"), np.array([np.r_[np.c_[D[:3, :3], D[:3, 3:4] * 0.01], [[0, 0, 0, 1]]] for D in DCMD]))
    lnk = os.path.join(OUT, name)
    if not os.path.lexists(lnk): os.symlink(os.path.join(RUN, "sim"), lnk)
    m = dict(META0); rel = next((p["start"] for p in PH if p["name"].startswith("I")), len(JQ)); opn = next((p["start"] for p in PH if p["name"].startswith("D")), len(JQ))
    m.update(name=name, phases=PH, frames=runner.step, f_release=rel, release_step=rel * 10, f_open=opn, open_step=opn * 10, fix_step=250, fc_meta=runner.meta_file, hand_asset=runner.asset, pinch=True, tactile=True, compliant="left_thumb,right_thumb")
    json.dump(m, open(os.path.join(OUT, name + "_meta.json"), "w"), indent=1); json.dump(_sw.load_json(os.path.join(RUN, "seg_%03d.json" % (runner.seg - 1))), open(os.path.join(OUT, name + ".json"), "w"), indent=1)
    np.savez_compressed(os.path.join(runner.asset, "motion.npz"), joint_q=np.array(JQ), fps=50.0, scene=json.dumps(dict(units="cm", left_phases=PH, right_phases=PH)))
    print("done:", name, "frames", len(JQ), "steps", runner.step, "segments", runner.seg, flush=True); sys.exit(0)
LAT = 0.0                     # cm: the sensed lateral offset of the slit, applied to the left hand's motion after the pass
E_INS = np.array(plan["e"])

# ======================================================================================================== fork (calibration only)
if a.fork:
    SRC = os.path.join(OUT, "tac_" + a.fork); lg = _sw.load_json(os.path.join(SRC, "tactile_log.json"))
    ph = [p for p in lg["phases"] if p["name"].startswith(a.fork_phase)][-1]; fend = ph["end"]; S = fend * 10
    jq = np.load(os.path.join(SRC, "asset", "motion.npz"))["joint_q"][:fend + 1]; kfa = np.load(os.path.join(OUT, "scene_" + a.fork, "kf_a_anchor.npy"))[:fend + 1].astype(np.float64)
    dc = np.load(os.path.join(OUT, "scene_" + a.fork, "disc_cmd.npy"))[:fend + 1]
    sim = os.path.join(RUN, "sim"); os.makedirs(sim, exist_ok=True)
    for f in glob.glob(os.path.join(SRC, "sim", "x_*.npy")) + glob.glob(os.path.join(SRC, "sim", "springs_*.npy")):
        st = int(os.path.basename(f).split("_")[1][:-4])
        if st <= S: shutil.copy(f, sim)
    for f in ("ckpt_x_%d.npy" % S, "ckpt_v_%d.npy" % S, "resolved_config.json"): shutil.copy(os.path.join(SRC, "sim", f), sim)
    for k in range(len(jq)):
        JQ.append(jq[k].copy()); EDGE.append(EDGE0[0] + (kfa[k] - A0).mean(0) * 100.0); D = dc[k].copy(); D[:3, 3] *= 100.0; DCMD.append(D)
    for s in ("left", "right"): runner.kf[s] = [np.load(os.path.join(SRC, "asset", "hand_%s_kf.npy" % s))[:fend + 1]]
    runner.step = S; PH.append(dict(name="(fork of %s up to the end of '%s')" % (a.fork, ph["name"]), start=0, end=fend))
    qL = jq[-1][:28].copy(); qRr = jq[-1][28:].copy(); oR = float(next(e["oR_seated"] for e in lg["log"] if "oR_seated" in e))
    say(phase="fork", source=a.fork, step=S, src_b_shift=lg["args"].get("b_shift"))
else:
    # ============================================================================================== A: approach and guarded closing
    fr = []
    for f in range(0, 11):
        oL = oR = max(1.0 - mj(f / 10.0) * 0.65, 0.35); ql = Qbase[f, :28].copy(); ql[6:] = shapeL(oL); qr = Qbase[f, 28:].copy(); qr[6:] = shapeR(oR); fr.append((ql, qr, EDGE0[f]))
    F, _ = push_frames("A close", fr); f = 10; tare = {k: F[k].copy() for k in F}; okL = okR = False
    gripL = lambda F_: float(np.linalg.norm(F_[LT] - tare[LT])); gripR = lambda F_: float(np.linalg.norm(F_[RT] - tare[RT]))
    for it in range(12):
        okL = okL or gripL(F) >= a.f_grip; okR = okR or gripR(F) >= a.f_grip_r
        if okL and okR: break
        if not okL: oL -= 0.09 if gripL(F) < 0.5 else 0.04
        if not okR: oR -= 0.09 if gripR(F) < 0.5 else 0.04
        fr = []
        for j in range(3):
            f = min(f + 1, 30); ql = Qbase[f, :28].copy(); ql[6:] = shapeL(oL); qr = Qbase[f, 28:].copy(); qr[6:] = shapeR(oR); fr.append((ql, qr, EDGE0[f]))
        F, _ = push_frames("A close", fr); say(phase="A", it=it, oL=oL, oR=oR, FL=gripL(F), FR=gripR(F))
    say(phase="A seated", oL_seated=oL, oR_seated=oR, FL=gripL(F), FR=gripR(F), felt=bool(okL and okR))
    # ============================================================================================== B: tilt, raise the grip if it reads low
    fr = []
    for f in range(f + 1, 81): ql = Qbase[f, :28].copy(); ql[6:] = shapeL(oL); qr = Qbase[f, 28:].copy(); qr[6:] = shapeR(oR); fr.append((ql, qr, EDGE0[f]))
    F, _ = push_frames("B tilt", fr); say(phase="B", FL=gripL(F), FR=gripR(F))
    if gripL(F) < 0.75 * a.f_grip:
        oL -= 0.12; ql = Qbase[80, :28].copy(); ql[6:] = shapeL(oL); qr = Qbase[80, 28:].copy(); qr[6:] = shapeR(oR); F, _ = push_frames("B regrip", [(ql, qr, EDGE0[80])] * 4); say(phase="B grip raised", oL=oL, FL=gripL(F))
    # ============================================================================================== C: pinch pass (one segment) + slit sensing
    mk = lambda f: (lambda ql, qr: (ql, qr, EDGE0[f]))(np.r_[Qbase[f, :6], shapeL(oL)], np.r_[Qbase[f, 28:34], shapeR(oR)])
    c0 = runner.step; F, sigC = push_frames("C pinch pass", [mk(f) for f in range(81, 176)]); qL = np.r_[Qbase[175, :6], shapeL(oL)]
    st = np.asarray(sigC[LT]["steps"])[:-1] - c0; fz = np.asarray(sigC[LT]["force"])[:-1]
    ref = fz[(st >= 410) & (st <= 510)].mean(0); lip = (fz - ref) @ E_INS; hit = np.where((lip > a.lip_th) & (st > 510))[0]
    if len(hit):
        i = hit[0]; t_ev = float(st[i])
        if i > 0 and lip[i - 1] <= a.lip_th: t_ev = float(np.clip(st[i - 1] + (a.lip_th - lip[i - 1]) / max(lip[i] - lip[i - 1], 1e-6) * (st[i] - st[i - 1]), st[i - 1], st[i]))
        d = t_ev - a.lip_t0; dx = d / a.spm_pos if d > 0 else d / a.spm_neg
    else: t_ev = float("nan"); dx = a.dx_max                       # no onset inside the pass: the slit is further along than the largest calibrated offset
    dx = float(np.clip(dx, -a.dx_max, a.dx_max)); dx = 0.0 if abs(dx) < a.dx_dead else dx
    LAT = dx / 10.0 if a.lat == "on" else 0.0
    say(phase="C slit sensed", lip_onset_steps=t_ev, lip_trace=[round(float(v), 2) for v in lip[::5]], dx_mm=dx, lateral_applied_cm=LAT, FL=gripL(F), FR=gripR(F))
    if a.stop_after == "C": finish()
    # ============================================================================================== D: release, step back (+ sideways by the sensed offset), re-close
    qRr = Qbase[175, 28:].copy(); qRr[6:] = shapeR(oR); Mc = disc_cmd(qL); qL_C = qL.copy(); e0 = EDGE[-1].copy(); e_t = np.array([LAT, PL.YB - 0.8, e0[2]])
    # PRIOR (a constant from an earlier run, NOT sensed here): after a thumb release the button lies about 26 deg flatter than it was carried
    Mt = Mc @ np.load(os.path.join(HERE, "hand", "prior_release.npy")); W = Mt[:3, 0].copy(); XH = np.array([1.0, 0, 0])
    def blend(Ma, Mb, w):
        Rr = Ma[:3, :3].T @ Mb[:3, :3]; ang = np.arccos(np.clip((np.trace(Rr) - 1) / 2, -1, 1)); M = np.eye(4)
        if ang < 1e-9: M[:3, :3] = Ma[:3, :3]
        else: ax = np.array([Rr[2, 1] - Rr[1, 2], Rr[0, 2] - Rr[2, 0], Rr[1, 0] - Rr[0, 1]]) / (2 * np.sin(ang)); M[:3, :3] = Ma[:3, :3] @ K1.rot_axis(ax, w * ang)
        M[:3, 3] = Ma[:3, 3] + w * (Mb[:3, 3] - Ma[:3, 3]); return M
    def left_at(s, o, w=1.0):
        global qL
        Mb = Mt.copy(); Mb[:3, 3] += s * W + LAT * XH + OFF; M = blend(Mc, Mb, w) if w < 1.0 else Mb; qL[6:] = shapeL(o); qL = kL.solve(qL, kL.ARM, H.terms_frame(H.stud_in_wristL, M, qL)).q; return qL.copy()
    OFF = np.zeros(3); A_ax = Mt[:3, 1].copy(); T_ax = Mt[:3, 2].copy()
    DIRS = [-W] + [v / np.linalg.norm(v) for v in (-W + 0.7 * A_ax, -W - 0.7 * A_ax, -W + 0.7 * T_ax, -W - 0.7 * T_ax)]
    def withdraw(dist, tag, o_open=1.0, step=0.5):
        """thumb opens in place, then the hand backs out `dist` cm in `step` cm steps, reading the thumb's tie force; above --f-snag the thumb
        is caught: return the step, open the thumb further, try the next direction. Returns the thumb opening used."""
        global OFF
        fr = [(left_at(s, -a.deeper + (o_open + a.deeper) * float(mj((j + 1) / 15.0))), qRr.copy(), edge_now()) for j in range(15)]
        F, _ = push_frames(tag + ": thumb opens", fr); o = o_open; done = 0.0; k = 0; snags = 0; fn = nrm(F, LT)
        say(phase=tag + " opened", thumb_force=fn)
        while done < dist - 1e-6:
            d = DIRS[k % len(DIRS)]; O0 = OFF.copy(); n_ = 8
            fr = []
            for j in range(n_): OFF = O0 + d * step * float(mj((j + 1) / n_)); fr.append((left_at(s, o), qRr.copy(), edge_now()))
            F, _ = push_frames(tag + ": back out", fr); fn = nrm(F, LT)
            if fn > a.f_snag and snags < 8:
                snags += 1; o = min(o + 0.25, 1.6); k += 1
                fr = []
                for j in range(n_): OFF = O0 + d * step * (1 - float(mj((j + 1) / n_))); fr.append((left_at(s, o), qRr.copy(), edge_now()))
                F, _ = push_frames(tag + ": caught, back in, open further", fr); say(phase=tag + " snag", thumb_force=fn, backed=done, next_dir=k % len(DIRS), opening=o)
            else: done += step
        say(phase=tag + " out", thumb_force=fn, backed=done, snags=snags, offset_cm=[round(float(v), 2) for v in OFF]); return o
    ne = [0]
    def edge_now():
        ne[0] += 1; w = float(mj(ne[0] / 60.0)); return e0 * (1 - w) + e_t * w
    back = a.back; fr = []
    for j in range(15): qq = qL_C.copy(); qq[6:] = shapeL(oL + (1.0 - oL) * float(mj((j + 1) / 15.0))); fr.append((qq, qRr.copy(), e0))
    qL = fr[-1][0].copy()
    fr += [(left_at(-back, 1.0, float(mj((j + 1) / 25.0))), qRr.copy(), e0) for j in range(25)]
    F, _ = push_frames("D release, step back", fr); FL_free = F[LT].copy()
    for tr in range(4):
        fr = [(left_at(-back, 1.0 + (-a.deeper - 1.0) * float(mj((j + 1) / 12.0))), qRr.copy(), e0) for j in range(12)]
        F, _ = push_frames("D re-close", fr); land = float(np.linalg.norm(F[LT] - FL_free)); say(phase="D re-close", back=back, landing_force=land)
        if land < 4.0: break
        back += 0.8; fr = [(left_at(-back + 0.8 * (1 - float(mj((j + 1) / 14.0))), -a.deeper + (1.0 + a.deeper) * min(1.0, (j + 1) / 6.0)), qRr.copy(), e0) for j in range(14)]
        F, _ = push_frames("D back off", fr)
    # ============================================================================================== E: tap forward until the thumb lands on the trailing rim
    s = -back
    def tap_to_rim(s, tag, n_max=14):
        """open 0.3 cm forward, close, read; the first landing > f_touch is the trailing rim. Returns (s, s_touch or None)."""
        for it in range(n_max):
            fr = [(left_at(s + 0.3 * (j + 1) / 6.0, -a.deeper + (0.7 + a.deeper) * float(mj((j + 1) / 5.0))), qRr.copy(), edge_now()) for j in range(6)]; s += 0.3
            fr += [(left_at(s, 0.7 + (-a.deeper - 0.7) * float(mj((j + 1) / 8.0))), qRr.copy(), edge_now()) for j in range(8)]
            F, _ = push_frames(tag, fr); land = float(np.linalg.norm(F[LT] - FL_free)); say(phase=tag, s=s, landing_force=land)
            if land > a.f_touch: return s, s
        return s, None
    s, s_touch = tap_to_rim(s, "E tap")
    say(phase="E edge felt" if s_touch is not None else "E no contact", s_touch=s_touch if s_touch is not None else float("nan"))
    if s_touch is None or a.stop_after == "E": finish()
    # ============================================================================================== F: push, through test, re-pinch if not through
    travel = 0.0; tests = []; through = False; repinch = 0
    def push_steps(n_max):
        global s, travel
        why = "travel"; sat = 0; peak = 0.0; F = None
        for it in range(n_max):
            fr = [(left_at(s + 0.4 * (j + 1) / 10.0, -a.deeper), qRr.copy(), edge_now()) for j in range(10)]; s += 0.4; travel += 0.4; F, sig = push_frames("F push at the rim", fr)
            fp = float(F[LT] @ W); peak = max(peak, fp); sat = sat + 1 if nrm(F, LT) > 1.2 * a.fmax else 0
            say(phase="F", attempt=repinch, travel=travel, push_force=fp, peak=peak, FR=nrm(F, RT))
            if peak >= a.f_peak and fp < a.drop * peak: why = "force dropped after the peak"; break
            if sat >= 3: why = "force limit"; break
            if travel >= a.max_total: why = "total travel limit"; break
        return F, why, peak
    while True:
        F, why, peak = push_steps(int(round(a.max_push / 0.4)) if repinch == 0 else 8)
        F0 = F[LT].copy(); FR0_ = F[RT].copy()
        fr = [(left_at(s - 0.4 * float(mj((j + 1) / 10.0)), -a.deeper), qRr.copy(), edge_now()) for j in range(10)]
        F1, _ = push_frames("F through test (pinch retreats 4 mm)", fr); d_w = float((F1[LT] - F0) @ W); d_r = float(np.linalg.norm(F1[RT] - FR0_))
        fr = [(left_at(s - 0.4 * (1 - float(mj((j + 1) / 8.0))), -a.deeper), qRr.copy(), edge_now()) for j in range(8)]; F, _ = push_frames("F through test (back)", fr)
        through = d_w < -a.t_held; tests.append(dict(attempt=repinch, why=why, peak=peak, dF_push_axis=d_w, dF_right=d_r, through=bool(through)))
        say(phase="F through test", attempt=repinch, why=why, peak=peak, travel=travel, dF_push_axis=d_w, dF_right=d_r, held_by_the_slit=bool(through))
        if through or repinch >= a.max_repinch or travel >= a.max_total: break
        # RE-PINCH: thumb opens, the hand steps back 12 mm, the thumb closes, taps forward to the rim again
        repinch += 1
        o_ = withdraw(1.5, "F re-pinch")                                   # open, back out 15 mm (snag-aware)
        ds = float(OFF @ W); O0 = OFF.copy(); fr = []
        for j in range(10): OFF = O0 * (1 - float(mj((j + 1) / 10.0))); fr.append((left_at(s + ds * float(mj((j + 1) / 10.0)), o_), qRr.copy(), edge_now()))
        s += ds; OFF = np.zeros(3); F, _ = push_frames("F re-pinch: back onto the push line", fr); FL_free = F[LT].copy()
        fr = [(left_at(s, o_ + (-a.deeper - o_) * float(mj((j + 1) / 12.0))), qRr.copy(), edge_now()) for j in range(12)]
        F, _ = push_frames("F re-pinch: close", fr); land = float(np.linalg.norm(F[LT] - FL_free)); say(phase="F re-pinch", attempt=repinch, s=s, landing_force=land)
        if land <= a.f_touch:
            s, st_ = tap_to_rim(s, "F re-pinch tap", n_max=8)
            if st_ is None: say(phase="F re-pinch: rim not found"); break
    say(phase="F end", push_travel=travel, s_end=s, through_by_touch=bool(through), repinches=repinch, tests=tests)
    # ============================================================================================== G: slow release, back out (right hand still on panel B)
    withdraw(5.0, "G release")
# ============================================================================================================ H: retention check (right thumb)
e1 = EDGE[-1].copy(); FRa = None
# H0: the same 5 mm tug BEFORE the garment is pulled (a second candidate feature for the calibration)
fr = [(qL.copy(), qRr.copy(), e1)] * 5; F, _ = push_frames("H0 settle", fr); FR00 = F[RT].copy(); Mp0 = H.held_pose("R", qRr); fr = []
for j in range(15): M = Mp0.copy(); M[:3, 3] += np.array([0, 0, 0.5]) * float(mj((j + 1) / 15.0)); qRr = H.track("R", M, qRr); fr.append((qL.copy(), qRr.copy(), e1))
fr += [(qL.copy(), qRr.copy(), e1)] * 10; F, _ = push_frames("H0 right hand tugs panel B up 5 mm (before the pull)", fr); dT0 = F[RT] - FR00
fr = []
for j in range(15): M = Mp0.copy(); M[:3, 3] += np.array([0, 0, 0.5]) * (1 - float(mj((j + 1) / 15.0))); qRr = H.track("R", M, qRr); fr.append((qL.copy(), qRr.copy(), e1))
F, _ = push_frames("H0 tug back", fr); say(phase="H0 tug", dFR=[float(v) for v in dT0], tug0_load_z=float(dT0[2]))
fr = [(qL.copy(), qRr.copy(), e1 + np.array([0, -1.5, 0]) * float(mj((j + 1) / 30.0))) for j in range(30)]; F, _ = push_frames("H garment pull (toward the robot)", fr); FRa = F[RT].copy()
fr = [(qL.copy(), qRr.copy(), e1 + np.array([0, -1.5, -5.0 * float(mj((j + 1) / 60.0))])) for j in range(60)] + [(qL.copy(), qRr.copy(), e1 + np.array([0, -1.5, -5.0]))] * 20
F, sigP = push_frames("H garment pull (down 5 cm)", fr); FRb = F[RT].copy(); dP = FRb - FRa
say(phase="H garment pull", dFR=[float(v) for v in dP], dFR_norm=float(np.linalg.norm(dP)))
Mp0 = H.held_pose("R", qRr); qR0 = qRr.copy(); fr = []
for j in range(15): M = Mp0.copy(); M[:3, 3] += np.array([0, 0, 0.5]) * float(mj((j + 1) / 15.0)); qRr = H.track("R", M, qRr); fr.append((qL.copy(), qRr.copy(), e1 + np.array([0, -1.5, -5.0])))
fr += [(qL.copy(), qRr.copy(), e1 + np.array([0, -1.5, -5.0]))] * 10; F, sigT = push_frames("H right hand tugs panel B up 5 mm", fr); dT = F[RT] - FRb
ft = np.asarray(sigT[RT]["force"]); trav = [0.5 * float(mj(min(1.0, (k + 1) * 1.0 / 15.0))) for k in range(len(ft))]
fr = []
for j in range(15): M = Mp0.copy(); M[:3, 3] += np.array([0, 0, 0.5]) * (1 - float(mj((j + 1) / 15.0))); qRr = H.track("R", M, qRr); fr.append((qL.copy(), qRr.copy(), e1 + np.array([0, -1.5, -5.0])))
F, _ = push_frames("H tug back", fr)
# load arriving at the right thumb: its tie force rises along +z (the tie holds the link up against cloth pulled down / held back)
retained = (float(dP[2]) > a.f_pull) or (float(dT[2]) > a.k_tug)
say(phase="H tug", dFR=[float(v) for v in dT], tug_load_z=float(dT[2]), pull_load_z=float(dP[2]), force_vs_travel=[[round(t_, 3), round(float((f_ - FRb)[2]), 3)] for t_, f_ in zip(trav, ft)], retained_by_touch=bool(retained))
# ============================================================================================================ I: right hand lets go, hold (the record)
g = np.radians(255.0); fdir = np.array([np.sin(g), 0.0, -np.cos(g)]); Mp0 = H.held_pose("R", qRr); fr = []
for j in range(40):
    o = float(mj((j + 1) / 20.0)); qRr[6:] = shapeR(oR + (1 - oR) * o); M = Mp0.copy(); M[:3, 3] += 0.15 * o * M[:3, 2] - 5.0 * float(mj((j - 14) / 25.0)) * fdir; qRr = H.track("R", M, qRr); fr.append((qL.copy(), qRr.copy(), e1 + np.array([0, -1.5, -5.0])))
fr += [(qL.copy(), qRr.copy(), e1 + np.array([0, -1.5, -5.0]))] * 40
F, _ = push_frames("I let go, hold under the pull", fr)
finish()
