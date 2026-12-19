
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
import sew_common as S
H = SP.out("sewing", make=False); N = sys.argv[1]; every = int(sys.argv[2]); mode = sys.argv[3]
cfg = _sw.load_json(f"{H}/{N}.json"); meta = _sw.load_json(f"{H}/{N}_meta.json"); run = f"{H}/{N}"; SC = os.path.join(H, meta["scene"])
dt = float(cfg["simulation"]["dt"]); po = meta["plan_options"]; po = eval(po) if isinstance(po, str) else po
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
S.configure(po.get("geom")); gi = np.load(os.path.join(SC, "gidx.npz")); tp = np.load(os.path.join(SC, "topo.npz"))
P = {"panel_a": (gi["panel_a"][tp["Fa"]], False), "panel_b": (gi["panel_b"][tp["Fb"]], False), "needle": (gi["needle"][S.tet_surface(tp["Tn"])], True), "thread": (gi["thread"][S.tet_surface(tp["Tt"])], True)}
z = np.load(os.path.join(H, meta["asset"], "motion.npz"), allow_pickle=True); Q = z["joint_q"]
rob = Robot(); fx = FCDraw(rob.bench, meta["fc_meta"], run); allr = []; infos = []
def sub(X, F):
    u = np.unique(F); rm = -np.ones(len(X), int); rm[u] = np.arange(len(u)); return X[u], rm[F]
for j in range(0, len(steps), every):
    s = steps[j]; Xm = np.load(f"{run}/x_{s}.npy").astype(np.float64); X = Xm * 100.0
    f = min(int(round(s * dt * S.FPS)), len(Q) - 1)
    objs = []
    for nm, (F, cl) in P.items():
        V, F2 = sub(X, F); objs.append(dict(name=nm, V=V, F=F2, closed=cl))
    if mode == "orig":
        rows = check_frame(rob, Q[f], objs)          # the original renderer does not draw the fc envelopes at all
    else:
        q, tg, info2 = fx.apply(s, Q[f], Xm); infos.append((s * dt, info2))
        rows = check_frame(rob, q, objs, hidden=fx.hidden_links(), extra_links=[dict(name="env_" + nm, V=V_, F=F_) for nm, V_, F_ in fx.envelope(Xm)])
    allr.append((s * dt, j, rows))
res = summarize(allr, top=30)
if infos: print("fc shift max %.2f mm, IK residual max %.2f mm" % (max(v["shift_mm"] for t, i in infos for v in i.values()), max(v["ik_residual_mm"] for t, i in infos for v in i.values())))
json.dump(dict(run=N, every=every, mode=mode, worst=res, per_frame=worst_per_frame(allr), fc=infos), open(os.path.join(SP.out("render_audit", "sewing"), f"pen_{N}_{mode}.json"), "w"), indent=1)
