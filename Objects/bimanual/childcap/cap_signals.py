"""Time series of the tactile signals of an episode (the same resolution the policy uses, for every saved step)."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, os
import numpy as np
import cap_mesh as M
FING = ("thumb", "index", "middle")


def series(RUN):
    ep = _sw.load_json(os.path.join(RUN, "episode.json")); sg = np.load(os.path.join(RUN, "signals.npz"))
    with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: cmd = json.loads(str(z["cmd"]))
    t = sg["right_thumb_tip__t"]; fr = np.clip(np.round(t * ep["fps"]).astype(int), 0, len(cmd) - 1)
    ax = np.array([cmd[i]["P"][:2] for i in fr]) / 100.0; out = dict(t=t, phi=np.array([cmd[i]["phi"] for i in fr]), Pz=np.array([cmd[i]["P"][2] for i in fr]))
    F = np.zeros(len(t)); tau = np.zeros(len(t)); Ns = np.zeros(len(t)); rho = np.zeros(len(t))
    # exact moment of every tie spring about the commanded grasp axis (as run_cap.axis_moment), cached
    cache = os.path.join(RUN, "moments.npz")
    if os.path.exists(cache) and len(np.load(cache)["t"]) == len(t): MOM = dict(np.load(cache))
    else:
        sim = os.path.join(RUN, "sim"); meta = _sw.load_json(ep["meta_file"]); x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64); idx = {}
        for nm, g in meta["links"].items():
            if not nm.startswith("right"): continue
            ib = np.array([int(np.argmin(np.linalg.norm(x0 - np.array(p), axis=1))) for p in g["anchors"]]); ig = np.array([int(np.argmin(np.linalg.norm(x0 - np.array(p), axis=1))) for p in g["ghost_anchors"]])
            idx[nm] = (ib, ig, meta["spring_offset"] + g["springs"][0], meta["spring_offset"] + g["springs"][1])
        MOM = {nm: np.zeros(len(t)) for nm in idx}; MOM["t"] = t
        for k, st in enumerate(sg["right_thumb_tip__steps"]):
            X = np.load(os.path.join(sim, "x_%d.npy" % st)).astype(np.float64); S_ = np.load(os.path.join(sim, "springs_%d.npy" % st))
            for nm, (ib, ig, a0, a1) in idx.items():
                d = X[ig] - X[ib]; Fv = S_[a0:a1, 1][:, None] * d / np.linalg.norm(d, axis=1)[:, None]; r = X[ib][:, :2] - ax[k]; MOM[nm][k] = (r[:, 0] * Fv[:, 1] - r[:, 1] * Fv[:, 0]).sum()
        np.savez_compressed(cache, **MOM)
    for f in FING:
        L = "right_%s_tip" % f; g = sg[L + "__force"] - sg["tare_" + L]; p = sg[L + "__act"][:, :2] - ax; r = np.linalg.norm(p, axis=1); er = p / r[:, None]; et = np.c_[-er[:, 1], er[:, 0]]
        N = -(g[:, :2] * er).sum(1); P = -g[:, 2]; T = MOM[L] / M.R_OUT; out["N_" + f] = N; out["T_" + f] = T; out["P_" + f] = P
        F += P; tau += M.R_OUT * T; Ns += N
    rho = np.where(Ns > 1.0, np.hypot(tau / M.R_OUT, F) / np.maximum(Ns, 0.1), 0.0)
    out.update(F=F, tau=tau, Nsum=Ns, rho=rho)
    if ep["use_left"]:
        from keys import A_L, e_r
        NL = np.zeros(len(t)); TL_ = np.zeros(len(t))
        for f in FING:
            L = "left_%s_tip" % f; g = sg[L + "__force"] - sg["tare_" + L]; er = e_r(A_L[f]); et = np.array([-er[1], er[0], 0.0]); out["LN_" + f] = -(g @ er); out["LT_" + f] = g @ et; out["LP_" + f] = -g[:, 2]
            NL += out["LN_" + f]; TL_ += out["LT_" + f]
        out.update(LNsum=NL, LTsum=TL_)
    return out, ep
