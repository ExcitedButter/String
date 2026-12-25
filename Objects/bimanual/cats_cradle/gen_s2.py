#!/usr/bin/env python
"""Cat's cradle, second pick (open loop, fixed commands): continue the first-pick run fd1r from its last state. The right
hand stays as it ended (its index holding the loop it drew); the LEFT index folds into a hook, the left hand goes to the
right palm along a planned path (in front -> at depth -> engaged), the index curls round the right palmar string, holds,
and the left hand draws it back home (+ end-in), then everything holds still.
Every keyframe of the commanded motion is checked for exact hand-hand clearance (link meshes) before anything is written.
Writes ONLY under cradle_open/ ($SW_OUT/cradle_open): assets/<name>, configs/<name>.json, runs/<name> (by the solver).
   python gen_s2.py --name s2a --De 16.5 -0.5 -4 [--lead 3.5 --out 3.5 ...] [--check]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, json, os, subprocess, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import OUT, SIM1, PREV, prev_state, setj, mj
from geo import Geo, Point, Axis, Posture, FINGER_TIP, TIP_DIR, PAD_N
from scipy.spatial.transform import Rotation as Rot
import swpaths as SP                                           # (common.py put common/ on sys.path)
FEM = SP.FEM

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True)
ap.add_argument("--De", type=float, nargs=3, required=True, help="cm: engaged offset of the left middle fingertip target from its fd1r end place")
ap.add_argument("--lead", type=float, default=3.5); ap.add_argument("--out", type=float, default=3.5)
ap.add_argument("--app", type=float, nargs=3, default=None, help="cm: explicit at-depth -> engaged approach vector (replaces lead)")
ap.add_argument("--pre", type=float, nargs=3, default=None, help="cm: explicit in-front offset relative to at-depth (replaces out)")
ap.add_argument("--fold", nargs="*", default="index_PIP=0.6 index_DIP=0.4 index_MCP_FE=0.8".split())
ap.add_argument("--curl", nargs="*", default="index_PIP=1.6 index_DIP=1.2".split())
ap.add_argument("--lfing", nargs="*", default=[], help="other left-hand joints set during the fold (kept)")
ap.add_argument("--t-fold", type=float, default=0.8)
ap.add_argument("--tp", nargs=5, type=float, default=[1.0, 2.4, 3.2, 4.2, 8.2], help="s: leave, in front, at depth, engaged, back home (the hold is inserted after engaged)")
ap.add_argument("--hold", type=float, default=1.0); ap.add_argument("--t-end", type=float, default=11.0)
ap.add_argument("--end-in", type=float, default=4.0); ap.add_argument("--end-dz", type=float, default=0.0)
ap.add_argument("--back", type=float, nargs=3, default=None, help="cm: intermediate draw-back waypoint (offset), reached at --t-back")
ap.add_argument("--t-back", type=float, default=None, help="s (before the hold shift): time the draw-back passes --back")
ap.add_argument("--rot", type=float, nargs=3, default=[0.0, 0.0, 0.0], help="deg, world rotvec applied to the left hand orientation at engaged (blended in along the path)")
ap.add_argument("--fc", type=float, default=8.0); ap.add_argument("--min-clear", type=float, default=1.5, help="mm: refuse to write below this commanded hand-hand clearance")
ap.add_argument("--keep-cross-excl", action="store_true", help="keep the old exclusion of contact between left and right force-controlled links")
ap.add_argument("--check", action="store_true")
a = ap.parse_args()
adir = Path(OUT) / "assets" / a.name; adir.mkdir(parents=True, exist_ok=True)

G = Geo(); kL, kR = G.kin["left"], G.kin["right"]
pm, Qp, x_full, n, xfile = prev_state(); A1 = pm["args"]; dt = A1["dt"]; sub = A1["sub"]; tilt = A1["tilt"]
q_end = Qp[-1].copy(); x_end = x_full[:2 * n]; half = float(pm["half"][-1])
S = 0.5 * (x_end[:n] + x_end[n:]) * 100.0
PS = S[(S[:, 0] > 9.0) & (S[:, 1] > 22.5) & (S[:, 2] > 26.5) & (S[:, 2] < 37.3)]       # right palmar string (both spans)
print("continuing %s from %s; half %.2f cm; right palmar string %d points" % (PREV, os.path.basename(xfile), half, len(PS)), flush=True)


def solveL(off, rotdeg, prev):
    t = np.radians(tilt); Rr = Rot.from_rotvec(np.radians(rotdeg)).as_matrix()
    up = Rr @ np.array([np.cos(t), np.sin(t), 0.0]); face = Rr @ np.array([np.sin(t), -np.cos(t), 0.0]); q0 = prev[:28].copy()
    ref = q_end[:28].copy(); ref[6:] = 0.0
    for kv in A1["set"]:
        jn, v = kv.split("="); ref[kL.jidx[jn]] = float(np.clip(float(v), kL.lo[kL.jidx[jn]] + 0.02, kL.hi[kL.jidx[jn]] - 0.02))
    ref[:6] = q0[:6]
    terms = [Point("middle_DP", FINGER_TIP, (-half + off[0], A1["y"] + off[1], A1["z"] + off[2])), Axis("middle_DP", TIP_DIR, tuple(up), w=1.0), Axis("middle_DP", PAD_N, tuple(face), w=1.0), Posture(ref, 0.003)]
    sols = [so for so in kL.solve_multi(ref, kL.ARM, terms, n_starts=6, seed=2) if so.pos_err < 0.05]
    if not sols: raise SystemExit("the left hand cannot reach offset %s" % (off,))
    so = min(sols, key=lambda o: np.abs(o.q[:6] - q0[:6]).max()); q = prev.copy(); q[:6] = so.q[:6]; return q, so.pos_err


# ---- waypoints (real frame, cm): right-hand finger direction fR and palm normal nR
t_ = np.radians(tilt); fR = np.array([-np.cos(t_), np.sin(t_), 0.0]); nR = np.array([-np.sin(t_), -np.cos(t_), 0.0])
De = np.array(a.De)
D1 = De - np.array(a.app) if a.app is not None else De + a.lead * fR
D0 = D1 + (np.array(a.pre) if a.pre is not None else a.out * nR)
Dend = np.array([a.end_in, 0.0, a.end_dz])
wp_ = [np.zeros(3), D0, D1, De, De, Dend]; rw = [0.0, 1.0, 1.0, 1.0, 1.0, 0.0]
tp = list(a.tp[:4]) + [a.tp[3] + a.hold, a.tp[4] + a.hold]
if a.back is not None:
    wp_ = wp_[:5] + [np.array(a.back)] + wp_[5:]; rw = rw[:5] + [0.5] + rw[5:]; tp = tp[:5] + [a.t_back + a.hold] + tp[5:]
NS = len(wp_) - 1
frames = int(round(a.t_end / dt)); K = frames // sub + 1; tk = np.arange(K) * sub * dt
assert tp[-1] < a.t_end - 1.4, "need >= 1.5 s of final hold"
dL = np.zeros((K, 3)); wr = np.zeros(K)
for j in range(NS):
    u = mj((tk - tp[j]) / (tp[j + 1] - tp[j])); m_ = (tk >= tp[j]) & (tk <= tp[j + 1])
    dL[m_] = (wp_[j] + u[:, None] * (wp_[j + 1] - wp_[j]))[m_]; wr[m_] = (rw[j] + u * (rw[j + 1] - rw[j]))[m_]
dL[tk > tp[-1]] = wp_[-1]
# IK knots every ~1 cm (and every 0.1 of the rotation weight)
kn = [(np.zeros(3), 0.0)]
for j in range(NS):
    nseg = max(1, int(np.ceil(max(np.linalg.norm(wp_[j + 1] - wp_[j]) / 0.8, abs(rw[j + 1] - rw[j]) / 0.1))))
    kn += [(wp_[j] + f * (wp_[j + 1] - wp_[j]), rw[j] + f * (rw[j + 1] - rw[j])) for f in np.linspace(0, 1, nseg + 1)[1:]]
qfold0 = q_end[:28].copy()
qk = [qfold0]; errs = [0.0]
for D, w in kn[1:]:
    q_, e_ = solveL(D, w * np.array(a.rot), qk[-1]); qk.append(q_); errs.append(e_)
qk = np.array(qk)
sk = np.concatenate([[0], np.cumsum([np.linalg.norm(kn[i + 1][0] - kn[i][0]) + abs(kn[i + 1][1] - kn[i][1]) for i in range(len(kn) - 1)])]); sk = sk + np.arange(len(sk)) * 1e-9
pathlen = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(dL, axis=0), axis=1) + np.abs(np.diff(wr)))])
print("IK: %d knots, worst position error %.2e cm, largest arm joint change between knots %.3f rad" % (len(kn), max(errs), np.abs(np.diff(qk[:, :6], axis=0)).max()), flush=True)
wf = mj(tk / a.t_fold); wc = mj((tk - a.tp[3]) / a.hold); q_frames = []
for s_, f_, c_ in zip(pathlen, wf, wc):
    q = q_end.copy(); ql = np.array([np.interp(s_, sk, qk[:, j]) for j in range(28)]); ql[6:] = q_end[6:28]
    ql = setj(kL, ql, a.fold + a.lfing, f_); ql = setj(kL, ql, a.curl, c_); q[:28] = ql; q_frames.append(q)
Qf = np.array(q_frames); np.save(adir / "plan_q.npy", Qf)

# ---- checks on the commanded motion
from multiprocessing import Pool
def hh(i): return i, G.hand_hand(G.fk(Qf[i]))
with Pool(16) as pool: H = sorted(pool.map(hh, range(0, K)))
hmin = min(H, key=lambda r: r[1][0]); print("commanded hand-hand clearance: min %.2f mm at keyframe %d (t %.2f s) %s|%s; keyframes < 2 mm: %d"
                                            % (hmin[1][0] * 10, hmin[0], tk[hmin[0]], hmin[1][1], hmin[1][2], sum(1 for _, r in H if r[0] < 0.2)), flush=True)
ie = int(np.searchsorted(tk, a.tp[3])); fe = G.fk(Qf[ie]); fc_ = G.fk(Qf[min(K - 1, int(np.searchsorted(tk, a.tp[3] + a.hold)))])
b = G.links[("left", "index_PP")]["b"]; Rpp, ppp = fe["left"].R[b], fe["left"].p[b]; L = (PS - ppp) @ Rpp
crook = (L[:, 0] > 1.3) & (L[:, 0] < 4.0) & (L[:, 2] > -3.0) & (L[:, 2] < -1.1) & (np.abs(L[:, 1]) < 1.3)
print("engaged (t %.2f): right palmar string points in the hook's crook: %d (z %s); open hook to palmar string %.2f mm; curled %.2f mm"
      % (tk[ie], crook.sum(), np.round(PS[crook, 2], 1).tolist(), G.to_points(fe, PS, "left")[0] * 10, G.to_points(fc_, PS, "left")[0] * 10), flush=True)
for nm, i in (("in front", np.searchsorted(tk, a.tp[1])), ("at depth", np.searchsorted(tk, a.tp[2])), ("engaged", ie)):
    f_ = G.fk(Qf[min(i, K - 1)]); print("  %-9s t %.2f: hand-hand %.2f mm (%s|%s); left index to palmar string %.2f mm" % ((nm, tk[min(i, K - 1)]) + tuple([G.hand_hand(f_)[0] * 10]) + G.hand_hand(f_)[1:] + (G.to_points(f_, PS, "left", filt=lambda k: "index" in k[1])[0] * 10,)), flush=True)
json.dump(dict(hh=[(int(i), float(r[0]), r[1], r[2]) for i, r in H], crook=int(crook.sum())), open(adir / "plan_check.json", "w"))
if a.check: raise SystemExit(0)
if hmin[1][0] * 10 < a.min_clear: raise SystemExit("commanded hand-hand clearance %.2f mm below --min-clear %.2f mm: not written" % (hmin[1][0] * 10, a.min_clear))

# ---- bake, scene
def fk_all(q): G.bench.joint_q[:] = q; return np.asarray(G.bench._fk()).copy()
names = ["left_" + n_ for n_ in kL.joint_names] + ["right_" + n_ for n_ in kR.joint_names]; dm = adir / "motion"; dm.mkdir(exist_ok=True)
np.savez_compressed(dm / "motion.npz", joint_q=Qf, fps=50.0, phase_names=np.array(["all"]), phase_start=np.array([0]), phase_end=np.array([K - 1]),
                    joint_names=np.array(names), body_q=np.stack([fk_all(q) for q in Qf]).astype(np.float32), body_names=np.array(G.bench.body_labels), scene=json.dumps(dict(options=vars(a))))
subprocess.run([sys.executable, os.path.join(FEM, "tool", "bake_hand_motion.py"), "--motion", str(dm / "motion.npz"), "--out", str(dm)], check=True, stdout=subprocess.DEVNULL)
import fc_util                                                  # common/fc_util.py
cfg = _sw.load_json(os.path.join(SIM1, "configs", PREV + ".json")); mu = A1["mu"]
cfg["bodies"] = [b_ for b_ in cfg["bodies"] if b_["name"] == "string"]; cfg["springs"] = []; cfg["materials"] = {"string": cfg["materials"]["string"]}
assert cfg["bodies"][0]["dirichlet"] == [], "string must have no prescribed vertices"
cfg["colliders"] = [{"name": "hand_" + s, "type": "tri", "file": str(dm / ("hand_%s.obj" % s)), "thickness": 0.0, "friction": mu, "scale": [1, 1, 1], "rotation": [0, 0, 0],
                     "translation": [0, 0, 0], "motion": {"type": "keyframes", "file": str(dm / ("hand_%s_kf.npy" % s)), "substeps": sub}} for s in ("left", "right")]
cfg["contact_table"] = {"exclude": [], "friction": [["string", c_["name"], mu] for c_ in cfg["colliders"]]}
fc_util.install(cfg, dm, sub, a.fc, mu)
if not a.keep_cross_excl:
    side = lambda nm: "left" if "_left_" in nm else ("right" if "_right_" in nm else None)
    ex0 = len(cfg["contact_table"]["exclude"])
    cfg["contact_table"]["exclude"] = [p for p in cfg["contact_table"]["exclude"] if not (p[0].startswith("fc_") and p[1].startswith("fc_") and "ghost" not in p[0] + p[1] and side(p[0]) != side(p[1]))]
    print("contact exclusions: %d -> %d (left-right force-controlled link pairs now collide)" % (ex0, len(cfg["contact_table"]["exclude"])), flush=True)
cfg["simulation"]["frames"] = frames; cfg["simulation"]["output_dir"] = str(Path(OUT) / "runs" / a.name)
pcfg = _sw.load_json(os.path.join(SIM1, "configs", PREV + ".json"))
ov = fc_util.carried_links(pcfg, os.path.join(pm["motion"], "fc", "compliant_meta.json"), x_full, cfg)
np.save(adir / "x_start.npy", fc_util.start_state(cfg, x_end, ov)); cfg["simulation"]["restart"] = {"step": 1, "positions": str(adir / "x_start.npy")}
(Path(OUT) / "configs").mkdir(exist_ok=True); (Path(OUT) / "configs" / (a.name + ".json")).write_text(json.dumps(cfg, indent=1))
args = dict(A1); args.update(t_end=a.t_end)
meta = dict(kind="pick2", prev=PREV, prev_root=SIM1, dR=np.zeros((K, 3)).tolist(), dL=dL.tolist(), args=args, args2=vars(a), n=n, length=pm["length"], t=tk.tolist(), half=[half] * K, motion=str(dm))
(adir / "meta.json").write_text(json.dumps(meta))
print(json.dumps(dict(config=str(Path(OUT) / "configs" / (a.name + ".json")), frames=frames)))
