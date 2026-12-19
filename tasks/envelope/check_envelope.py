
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
H = SP.out("envelope", make=False); N = sys.argv[1]; every = int(sys.argv[2]); mode = sys.argv[3]   # orig | fixed
run = f"{H}/{N}"; cfg = _sw.load_json(run + ".json"); meta = _sw.load_json(run + "_meta.json"); dt = cfg["simulation"]["dt"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
g = np.load(os.path.join(meta["scene_dir"], "grids.npz"), allow_pickle=True); ne, nl = meta["n_env"], meta["n_letter"]
z = np.load(os.path.join(H, meta["hand_asset"], "motion.npz"), allow_pickle=True); Q = z["joint_q"]; fps = float(z["fps"])
fm = _sw.load_json(meta["fc_meta"]); fcl = []; o2 = ne + nl
for nm, gl in fm["links"].items():
    T = np.array([[int(v) - 1 for v in l.split()[5:9]] for l in open(gl["mesh"]).read().split("$Elements\n")[1].split("$EndElements")[0].strip().split("\n")[1:]])
    f = np.vstack([T[:, [0, 1, 2]], T[:, [0, 1, 3]], T[:, [0, 2, 3]], T[:, [1, 2, 3]]]); sr = np.sort(f, axis=1)
    _, i, c = np.unique(sr, axis=0, return_index=True, return_counts=True); fcl.append((nm, o2, gl["n_vertices"], f[i[c == 1]])); o2 += gl["n_vertices"]
rob = Robot(); fx = FCDraw(rob.bench, meta["fc_meta"], run); allr = []; infos = []
for j in range(0, len(steps), every):
    s = steps[j]; Xm = np.load(f"{run}/x_{s}.npy").astype(np.float64); X = Xm * 100.0
    f = min(int(round(s * dt * fps)), len(Q) - 1)
    objs = [dict(name="envelope", V=X[:ne], F=g["Fe"], closed=False), dict(name="letter", V=X[ne:ne + nl], F=g["Fl"], closed=False)]
    if mode == "orig":
        extra = [dict(name="fc_blob_" + nm, V=X[o:o + n], F=ff) for nm, o, n, ff in fcl]
        rows = check_frame(rob, Q[f], objs, extra_links=extra)
    else:
        q, tg, info = fx.apply(s, Q[f], Xm); infos.append((s * dt, info))
        rows = check_frame(rob, q, objs, hidden=fx.hidden_links(), extra_links=[dict(name="env_" + nm, V=V, F=F) for nm, V, F in fx.envelope(Xm)])
    allr.append((s * dt, j, rows))
res = summarize(allr, top=30)
if infos:
    sh = max(v["shift_mm"] for t, i in infos for v in i.values()); rr = max(v["ik_residual_mm"] for t, i in infos for v in i.values())
    print("fc shift max %.2f mm, IK residual max %.2f mm" % (sh, rr)); print("first infos", infos[:3])
json.dump(dict(run=N, every=every, mode=mode, worst=res, per_frame=worst_per_frame(allr), fc=infos), open(os.path.join(SP.out("render_audit", "envelope"), f"pen_{N}_{mode}.json"), "w"), indent=1)
