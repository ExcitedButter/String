
# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import os, sys, json, re
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
import numpy as np
from pencheck import Robot, check_frame, summarize, worst_per_frame
from fcdraw import FCDraw
import nk_scene as S
H = SP.out("necklace", make=False); N = sys.argv[1]; every = int(sys.argv[2]); mode = sys.argv[3]
cfg = _sw.load_json(f"{H}/{N}.json"); meta = _sw.load_json(f"{H}/{N}_meta.json"); run = f"{H}/{N}"; AS = os.path.join(H, meta["asset"]); p = meta["P"]
if isinstance(p, str): p = eval(p)
dt = float(cfg["simulation"]["dt"])
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
nn = meta["counts"]["necklace"]; SF = np.load(f"{run}/surface_faces.npy").astype(np.int32)
V, T, info = S.necklace_mesh(p); X0 = np.load(f"{run}/x_0.npy"); perm = S.file_to_run(np.load(f"{H}/{N}_v0.npy"), X0[:meta.get("n_bodies", nn)])
lab = np.full(len(X0), -1, np.int32); lab[perm] = 0
Fn = SF[(lab[SF] >= 0).all(1)]; nb = meta["n_bodies"]; Fp = SF[((lab[SF] < 0) & (SF < nb)).all(1)]
Vt, Ft, ti = S.tray_mesh(p); Vb, Fb = S.bust_mesh(p)
z = np.load(os.path.join(AS, "motion.npz"), allow_pickle=True); Q = z["joint_q"]; fps = float(z["fps"])
rob = Robot(); fx = FCDraw(rob.bench, meta["fc_meta"], run); allr = []; infos = []
def sub(X, F):
    u = np.unique(F); rm = -np.ones(len(X), int); rm[u] = np.arange(len(u)); return X[u], rm[F]
for j in range(0, len(steps), every):
    s = steps[j]; Xm = np.load(f"{run}/x_{s}.npy").astype(np.float64); X = Xm * 100.0
    f = min(int(round(s * dt * fps)), len(Q) - 1)
    Vn, Fn2 = sub(X, Fn)
    objs = [dict(name="necklace", V=Vn, F=Fn2, closed=True), dict(name="tray", V=Vt * 100, F=Ft, closed=True), dict(name="bust", V=Vb * 100, F=Fb, closed=True)]
    if mode == "orig":
        Vp, Fp2 = sub(X, Fp); rows = check_frame(rob, Q[f], objs, extra_links=[dict(name="blob_fc", V=Vp, F=Fp2)])
    else:
        q, tg, info2 = fx.apply(s, Q[f], Xm); infos.append((s * dt, info2))
        rows = check_frame(rob, q, objs, hidden=fx.hidden_links(), extra_links=[dict(name="env_" + nm, V=V_, F=F_) for nm, V_, F_ in fx.envelope(Xm)])
    allr.append((s * dt, j, rows))
res = summarize(allr, top=30)
if infos: print("fc shift max %.2f mm, IK residual max %.2f mm" % (max(v["shift_mm"] for t, i in infos for v in i.values()), max(v["ik_residual_mm"] for t, i in infos for v in i.values())))
json.dump(dict(run=N, every=every, mode=mode, worst=res, per_frame=worst_per_frame(allr), fc=infos), open(os.path.join(SP.out("render_audit", "necklace"), f"pen_{N}_{mode}.json"), "w"), indent=1)
