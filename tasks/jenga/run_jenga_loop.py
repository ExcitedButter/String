#!/usr/bin/env python
"""Jenga by feel: probe for a loose block, pull it out with a regulated grip, set it down until contact is felt.
One episode (run inside a GPU worker entry; FK on the CPU between segments).

  python run_jenga_loop.py <name> --seed 3 --mode closed          the tactile policy below
  python run_jenga_loop.py <name> --seed 3 --mode open            control: the same candidates in the same order, no probing: every
                                                                  candidate is poked to full depth, gripped with a fixed thumb force,
                                                                  pulled without an abort and released at the end of the planned descent
  --rigid-poke     (control) the poking index fingertips are position-controlled rigid colliders instead of force-capped links

THE TOWER: 16 layers of three 135 x 45 x 27 mm blocks. In every candidate layer one of the three blocks is 1 mm thinner (carries no
load); which one is drawn from --seed. The policy never reads the seed, the block thicknesses or any block pose.

WHAT THE POLICY KNOWS: the nominal tower geometry (where the layers are), a library of joint-space plans made by the open-loop IK
planner for the CENTRE block of each candidate layer (lib/L<layer>/motion.npz: poke with one index finger, pinch-grasp with the other
hand, pull, carry down toward the table, release), its own commands, and the tie forces of the force-controlled links
(tactile_loop.SegmentRunner signals; force minus the free-motion tare). Decisions only shorten, reverse or re-scale these plans:

  PROBE     the poking index tip (force cap 1 N) is driven PROBE mm into the candidate's end face. Sensed push force (mean of the
            last 60 ms) >= --f-tight: the block is load-bearing -> the plan is played backwards (back off), next candidate.
            Otherwise the block gave way: loose -> go on.
  POKE      the rest of the push, in two segments; a push force >= --f-tight on the way = jammed -> back off.
  PULL      in 0.5 s segments. After each: slip ratio rho = T / N of the thumb (T along the pull, N the press; mean of the last
            60 ms of the segment). rho > --rho-hi: the thumb's force setting x 1.3; rho < --rho-lo: x 0.85 (within [--g-min, --g-max]).
            Resisting force (sum of all pulling-hand ties along the pull) >= --r-abort: something else is being dragged -> the pull
            is played backwards, the hand lets go and retreats, next candidate.
  SET DOWN  after the planned carry the hand descends in 0.1 s segments; when the supporting fingers' upward tie force falls by
            --touch N (the table carries them) the descent stops there, the thumb opens and the hand rolls the block off.
Evaluation (block displacements, tower drift) reads the simulated poses AFTER the episode; the policy does not."""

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
OUT = SP.out(os.environ.get("SW_JENGA_DIR", "render_audit/jenga/resim"))     # task output dir (outside the repository): <lib>/L<layer>, runs/<name>
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", "ik"), os.path.join(FEM, "tool", "robot"), os.path.join(FEM, "tool"), SP.task_dir("onesheet"), SP.COMMON]
ap = argparse.ArgumentParser()
ap.add_argument("name"); ap.add_argument("--seed", type=int, default=1); ap.add_argument("--mode", default="closed", choices=["closed", "open"])
ap.add_argument("--cands", default="8,6,10,4,12"); ap.add_argument("--n-extract", type=int, default=3); ap.add_argument("--rigid-poke", action="store_true")
ap.add_argument("--probe-mm", type=float, default=7.0); ap.add_argument("--f-tight", type=float, default=0.75)
ap.add_argument("--g0", type=float, default=1.2, help="initial thumb force setting (N)"); ap.add_argument("--g-min", type=float, default=0.8); ap.add_argument("--g-max", type=float, default=4.0)
ap.add_argument("--g-open", type=float, default=2.5, help="fixed thumb force of the open-loop control")
ap.add_argument("--rho-hi", type=float, default=0.5); ap.add_argument("--rho-lo", type=float, default=0.2); ap.add_argument("--r-abort", type=float, default=2.0)
ap.add_argument("--touch", type=float, default=0.5); ap.add_argument("--loose-mm", type=float, default=1.0)
ap.add_argument("--stop-after", default=None, help="test: stop after this phase of the first candidate (probe | poke | grasp | pull)")
ap.add_argument("--lib", default="lib"); ap.add_argument("--clear-cm", type=float, default=1.3, help="after the touch the hand rises this much before it rolls the block off")
ap.add_argument("--max-cands", type=int, default=99); ap.add_argument("--dry", action="store_true")
a = ap.parse_args()
from robot_scene import YamSharpaBench                     # noqa: E402
from bake_hand_motion import cluster, quat_R               # noqa: E402
import tactile_loop as TL                                  # noqa: E402

RUN = os.path.join(OUT, "runs", a.name); os.makedirs(RUN, exist_ok=True)
FPS, DT = 50.0, 0.002; CANDS = [int(x) for x in a.cands.split(",")]
t_wall = time.time()

# ---------------------------------------------------------------- robot: FK -> collider vertices (as tool/bake_hand_motion.py)
bench = YamSharpaBench(device="cpu", with_table=False)


def hand_meshes(cell_tip=0.22, cell_palm=0.55, cell=0.36):
    m = bench.model; names = [str(n) for n in bench.body_labels]
    sb = m.shape_body.numpy(); ss = m.shape_scale.numpy(); sx = m.shape_transform.numpy(); out = {}
    for side in ("left", "right"):
        Vs, Fs, owner, off, ranges = [], [], [], 0, {}
        for i in range(m.shape_count):
            link = names[sb[i]].split("/")[-1]
            if not link.startswith(side + "_") or not any(t in link for t in ("hand_C_MC", "thumb_", "index_", "middle_", "ring_", "pinky_")): continue
            src = m.shape_source[i]
            V = np.asarray(src.vertices, dtype=np.float64) * ss[i]; F = np.asarray(src.indices, dtype=np.int64).reshape(-1, 3)
            V = V @ quat_R(sx[i][3:7]).T + sx[i][:3]
            c = cell_tip if ("elastomer" in link or link.endswith("_DP")) else (cell_palm if "C_MC" in link else cell)
            Vd, Fd = cluster(V, F, c); ranges[link] = [off, off + len(Vd)]; Vs.append(Vd); Fs.append(Fd + off); owner += [int(sb[i])] * len(Vd); off += len(Vd)
        out[side] = dict(V=np.vstack(Vs), F=np.vstack(Fs), owner=np.array(owner), links=ranges)
    return out


MESH = hand_meshes()


def bake(Qs):
    out = {s: np.empty((len(Qs), len(MESH[s]["V"]), 3), np.float32) for s in MESH}
    for f, q in enumerate(Qs):
        bench.joint_q[:] = q; bq = np.asarray(bench._fk()).astype(np.float64)
        for s, m in MESH.items():
            X = np.empty_like(m["V"])
            for b in np.unique(m["owner"]):
                kk = m["owner"] == b; X[kk] = m["V"][kk] @ quat_R(bq[b, 3:7]).T + bq[b, :3]
            out[s][f] = (X * 0.01).astype(np.float32)
    return out


# ---------------------------------------------------------------- the plan library
LIB = {}
for L in CANDS:
    z = np.load(os.path.join(OUT, a.lib, "L%d" % L, "motion.npz"), allow_pickle=True); sc = json.loads(str(z["scene"])); b = sc["jenga"]["blocks"][0]
    pull = "right" if b["pull_hand"] == "R" else "left"; poke = "left" if pull == "right" else "right"
    ph = {p["name"].split("_")[0]: (p["start"], p["end"]) for p in sc[pull + "_phases"] if p["name"] not in ("hold", "lead")}
    LIB[L] = dict(Q=np.asarray(z["joint_q"], dtype=np.float64), b=b, pull=pull, poke=poke, ph=ph, dir=float(b["dir"][0]))
BN = [str(n).split("/")[-1] for n in np.load(os.path.join(OUT, a.lib, "L%d" % CANDS[0], "motion.npz"), allow_pickle=True)["body_names"]]
JN = [str(n) for n in np.load(os.path.join(OUT, a.lib, "L%d" % CANDS[0], "motion.npz"), allow_pickle=True)["joint_names"]]
SIDE = {s: np.array([n.startswith(s) or ("/" + s) in n or (s + "_") in n for n in JN]) for s in ("left", "right")}
assert SIDE["left"].sum() > 0 and SIDE["right"].sum() > 0 and not (SIDE["left"] & SIDE["right"]).any(), "cannot split the joints by side: %s" % JN[:6]
JS = json.loads(str(np.load(os.path.join(OUT, a.lib, "L%d" % CANDS[0], "motion.npz"), allow_pickle=True)["scene"]))["jenga"]

# ---------------------------------------------------------------- the scene (the policy does not see THIN)
rng = np.random.default_rng(a.seed)
while True:
    THIN = {L: int(rng.integers(0, 3)) for L in CANDS}                        # the thin slot of each candidate layer
    n_loose = sum(v == 1 for v in THIN.values())
    if 2 <= n_loose <= 3: break                                               # 2-3 loose centre blocks, so at least two tight ones
TEMPLATE = _sw.load_json(os.path.join(HERE, "data", "fourc_template.json"))      # = fem_spring/jenga_fc4/fourc.json reduced to the keys used here (make_template.py)
for _b in TEMPLATE["bodies"]: _b["file"] = os.path.join(HERE, "data", _b["file"])  # block mesh, a copy of jenga/asset_jenga_static/block.msh
NB, NV = 48, 63; H = JS["block_cm"][2] * 0.01; S0 = JS["scale"]


def make_cfg():
    cfg = {k: json.loads(json.dumps(TEMPLATE[k])) for k in ("materials", "planes", "contact", "newton", "linear_solver", "logging")}
    bodies = [json.loads(json.dumps(b)) for b in TEMPLATE["bodies"] if b["name"][0] == "b" and b["name"][1:3].isdigit()]
    for b in bodies:
        l, k = int(b["name"][1:3]), int(b["name"][4]); thin = (l in THIN and THIN[l] == k)
        b["scale"] = [S0, S0, S0 * (1 - a.loose_mm * 1e-3 / H) if thin else S0]
    cfg["bodies"] = bodies; cfg["colliders"] = []; cfg["springs"] = []; cfg["contact_table"] = {"exclude": [], "friction": []}
    cfg["simulation"] = {"gravity": [0, 0, -9.81], "abort_after_capped_steps": 50}
    return cfg


BLOCKS = [b["name"] for b in make_cfg()["bodies"]]; assert len(BLOCKS) == NB
FING = ("thumb", "index_MP", "middle_MP", "index", "middle")
CAP = {"thumb": a.g0 if a.mode == "closed" else a.g_open, "index_MP": 0.8, "middle_MP": 0.8, "index": 1.0, "middle": 0.3}
fingers = ["%s_%s" % (s, f) for s in ("right", "left") for f in FING if not (a.rigid_poke and f == "index")]
Fd = {s: CAP[s.split("_", 1)[1]] for s in fingers}; Kd = {s: v / 1.5e-3 for s, v in Fd.items()}
LINK = lambda side, f: "%s_%s" % (side, f) + ("" if f.endswith("MP") else "_tip")
runner = TL.SegmentRunner(RUN, {s: dict(F=m["F"], links=m["links"]) for s, m in MESH.items()}, fingers, make_cfg, objects=BLOCKS, mu=0.8,
                          fc=dict(K=Kd, F_max=Fd, friction=0.8, mu_hand=0.5), solver=SP.CS_RUN_SPRING, save_every=5)
QP = []; PH = []; EV = []; SIG = []; TARE = {}


def set_thumb(side, g):
    s = side + "_thumb"; runner.fc["F_max"][s] = float(g); runner.fc["K"][s] = float(g) / 1.5e-3


def play(phase, Qs, cand=None):
    """Append joint frames, simulate them as ONE segment, return its signals."""
    f0 = len(QP); QP.extend(np.asarray(Qs)); PH.append(dict(phase=phase, cand=cand, f0=f0, f1=len(QP) - 1)); runner.append(bake(Qs))
    if a.dry: return None
    s = runner.run(); SIG.append(s); return s


def lerp(q0, q1, n):
    u = (np.arange(1, n + 1) / n)[:, None]; u = u * u * (3 - 2 * u); return q0[None] * (1 - u) + q1[None] * u


def event(**kw):
    kw["t"] = round(runner.step * DT, 3); EV.append(kw); print("  EVENT", json.dumps(kw), flush=True)


def F(sig, link, last=6):
    """Force of the link on what it touches... minus sign: the tie force (minus tare) is what the tie adds to hold the link."""
    return sig[link]["force"][-last:].mean(0) - TARE.get(link, 0.0)


def dump():
    json.dump(dict(name=a.name, args=vars(a), thin={str(k): v for k, v in THIN.items()}, events=EV, phases=PH, dt=DT, sub=runner.sub, save_every=runner.save_every, fps=FPS,
                   n_blocks=NB, n_block_vertices=NV, blocks=BLOCKS, meta_file=runner.meta_file, segments=runner.log, wall_s=time.time() - t_wall, tare={k: v.tolist() for k, v in TARE.items()},
                   fingers=fingers, tower_y=JS["tower_y"] * 0.01, block_L=JS["block_cm"][0] * 0.01, block_H=H), open(os.path.join(RUN, "episode.json"), "w"), indent=1)
    np.savez_compressed(os.path.join(RUN, "motion.npz"), joint_q=np.array(QP), fps=FPS)
    if SIG:
        d = {}
        for L_ in SIG[0]:
            d[L_ + "__t"] = np.concatenate([s_[L_]["t"] for s_ in SIG]); d[L_ + "__force"] = np.concatenate([s_[L_]["force"] for s_ in SIG]) - TARE.get(L_, 0.0)
            d[L_ + "__error_mm"] = np.concatenate([s_[L_]["error_mm"] for s_ in SIG])
        np.savez_compressed(os.path.join(RUN, "signals.npz"), **d)


# ---------------------------------------------------------------- episode
print("seed %d: thin slots (hidden from the policy) %s; candidates (centre blocks) %s; mode %s" % (a.seed, THIN, CANDS, a.mode), flush=True)
q = LIB[CANDS[0]]["Q"][0].copy(); QP.append(q); runner.append(bake([q]))
sig = play("settle", np.repeat(q[None], 40, 0))                               # 0.8 s: the tower settles, the ties carry the links' weight
if sig is not None:
    for L_, d in sig.items(): TARE[L_] = d["force"][-10:].mean(0)
extracted = []; tried = 0
for L in CANDS:
    if len(extracted) >= a.n_extract or tried >= a.max_cands: break
    tried += 1
    lb = LIB[L]; Q = lb["Q"]; b = lb["b"]; pull, poke, ph, sx = lb["pull"], lb["poke"], lb["ph"], lb["dir"]
    tipP = LINK(poke, "index"); thumb = LINK(pull, "thumb"); sup = [LINK(pull, f) for f in FING[1:] if not (a.rigid_poke and f == "index")]
    g = a.g0 if a.mode == "closed" else a.g_open; set_thumb(pull, g)
    f_probe = b["f_contact"] + int(round(a.probe_mm / 0.5))                  # the plan pushes 0.5 mm per frame
    # ---- approach + probe (one segment: the friction-dependent reading lies inside it)
    Qa = np.vstack([lerp(q, Q[b["f_start"]], 25), Q[b["f_start"] + 1:f_probe + 1]])
    sig = play("probe", Qa, L); q = Qa[-1]
    fpush = 0.0 if sig is None or a.rigid_poke else float(F(sig, tipP)[0] * sx)
    event(what="probe", layer=L, push_force=round(fpush, 3), threshold=a.f_tight, tip_error_mm=None if sig is None or a.rigid_poke else round(float(sig[tipP]["error_mm"][-1]), 2))
    if a.mode == "closed" and fpush >= a.f_tight:
        event(what="tight", layer=L, decision="back off, next candidate")
        Qb = Qa[::-1][1:]; play("backoff", Qb, L); q = Qb[-1]; continue
    if a.mode == "closed": event(what="loose", layer=L, decision="poke it out")
    if a.stop_after == "probe": break
    # ---- poke: the rest of the push in two segments
    jam = False; fm = (f_probe + b["f_pushed"]) // 2
    for f0, f1 in ((f_probe, fm), (fm, b["f_pushed"])):
        sig = play("poke", Q[f0 + 1:f1 + 1], L); q = Q[f1]
        fpush = 0.0 if sig is None or a.rigid_poke else float(F(sig, tipP)[0] * sx)
        event(what="poke", layer=L, push_force=round(fpush, 3))
        if a.mode == "closed" and fpush >= a.f_tight:
            jam = True; event(what="jammed", layer=L, decision="back off"); n_back = f1 - b["f_start"]
            Qb = Q[b["f_start"]:f1 + 1][::-1][1:]; play("backoff", Qb, L); q = Qb[-1]; break
    if jam: continue
    if a.stop_after == "poke": break
    # ---- retract the poking finger, bring the other hand to the pinch, close
    sig = play("grasp", Q[b["f_pushed"] + 1:ph["grip"][1] + 1], L); q = Q[ph["grip"][1]]
    if sig is not None:
        ft = F(sig, thumb); event(what="grasp", layer=L, thumb_press=round(float(-ft[2]), 3), support_up=round(float(sum(F(sig, s_)[2] for s_ in sup)), 3), thumb_setting=g)
    if a.stop_after == "grasp": break
    # ---- pull in 0.5 s segments: grip regulated from the thumb's slip ratio, abort on a rising resisting force
    f0 = ph["pull"][0] - 1; aborted = False
    while f0 < ph["pull"][1]:
        f1 = min(f0 + 25, ph["pull"][1]); sig = play("pull", Q[f0 + 1:f1 + 1], L); q = Q[f1]
        if sig is not None:
            ft = F(sig, thumb); N = max(float(-ft[2]), 0.05); T = abs(float(ft[0])); rho = T / N
            res = float(sum(F(sig, s_)[0] for s_ in [thumb] + sup) * sx)
            ev = dict(what="pull", layer=L, N=round(N, 3), T=round(T, 3), rho=round(rho, 3), resist=round(res, 3), thumb_setting=round(g, 3))
            if a.mode == "closed":
                if res >= a.r_abort:
                    ev["decision"] = "ABORT: resisting force above %.1f N" % a.r_abort; event(**ev); aborted = True
                    Qb = Q[ph["topinch"][0] - 1:f1 + 1][::-1][1:].copy(); Qb[:, SIDE[poke]] = q[SIDE[poke]]      # only the pulling hand goes back
                    play("abort", Qb, L); q = Qb[-1]; break
                g_new = g
                if rho > a.rho_hi: g_new = min(g * 1.3, a.g_max)
                elif rho < a.rho_lo: g_new = max(g * 0.85, a.g_min)
                if g_new != g: ev["decision"] = "thumb setting %.2f -> %.2f N" % (g, g_new); g = g_new; set_thumb(pull, g)
            event(**ev)
        f0 = f1
    if aborted: continue
    if a.stop_after == "pull": break
    # ---- carry, then descend until the table is felt under the supporting fingers
    c0, c1 = ph["carry"]; f_hi = c0 + int(0.7 * (c1 - c0))
    sig = play("carry", Q[ph["pull"][1] + 1:f_hi + 1], L); q = Q[f_hi]
    up0 = None if sig is None else float(sum(F(sig, s_)[2] for s_ in sup)); f_stop = c1; touched = False
    if a.mode == "closed":
        f0 = f_hi
        while f0 < c1:
            f1 = min(f0 + 2, c1); Qs = np.vstack([lerp(Q[k], Q[k + 1], 3) for k in range(f0, f1)])      # 3 x slower than the plan: at most a few mm per segment
            sig = play("lower", Qs, L); q = Q[f1]; f0 = f1
            if sig is None: continue
            up = float(sum(F(sig, s_, last=3)[2] for s_ in sup))
            if up < up0 - a.touch:
                touched = True; f_stop = f1
                bi = BN.index("%s_index_DP" % pull); zz = []
                for k in range(c0, f1 + 1): bench.joint_q[:] = Q[k]; zz.append(float(np.asarray(bench._fk())[bi, 2]))
                up_k = [k for k in range(len(zz)) if zz[k] >= zz[-1] + a.clear_cm]; f_up = c0 + (up_k[-1] if up_k else 0)
                event(what="touch", layer=L, support_up=round(up, 3), carry_level=round(up0, 3), hand_height_cm=round(zz[-1], 2), decision="table felt: stop, rise %.1f cm, roll the block off" % a.clear_cm)
                Qu = Q[f_up:f1][::-1]; play("clear", Qu, L); q = Qu[-1]; break
        if not touched: event(what="no touch", layer=L, decision="end of the planned descent: release from there")
    else:
        sig = play("lower", Q[f_hi + 1:c1 + 1], L); q = Q[c1]
    # ---- release: the planned settle / open / tip / level / park, as joint offsets from where the descent stopped
    dq = q - Q[c1]; o0, o1 = c1 + 1, ph["tip"][1]
    Qr = Q[o0:o1 + 1] + dq; play("release", Qr, L); q = Qr[-1]
    l0, l1 = ph["level"][0], b["f_done"]; w = 1 - np.clip((np.arange(l0, l1 + 1) - l0) / float(ph["level"][1] - l0), 0, 1)
    Qr = Q[l0:l1 + 1] + w[:, None] * dq; play("park", Qr, L); q = Qr[-1]
    extracted.append(L); event(what="released", layer=L, set_down_by_touch=touched)
    dump()
play("end", np.repeat(q[None], 50, 0))
event(what="done", extracted=extracted, candidates_tried=tried)
dump()
print("episode %s: extracted %s, %d segments, %d steps, wall %.0f s" % (a.name, extracted, runner.seg, runner.step, time.time() - t_wall), flush=True)
