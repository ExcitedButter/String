"""Episode analysis with the GROUND TRUTH (never seen by the policy): plug angle, pin heights, which drivers are trapped above the shear
line, against the policy's events. usage: analyze_lock.py <name> [--quiet]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, sys
import numpy as np
import lock_mesh as M, lock_scene as S
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
H = SP.out("sweep", "lockpick", make=False); nme = sys.argv[1]; RUN = os.path.join(H, "runs", nme); sim = os.path.join(RUN, "sim")   # run directory: $SW_OUT/sweep/lockpick/runs/<name>
ep = _sw.load_json(os.path.join(RUN, "episode.json")); sg = np.load(os.path.join(RUN, "signals.npz")); info = ep["info"]; lp = info["lp"]
t = sg["tr_t"]; steps = sg[ep["LL"] + "__steps"]; rest = {nm: S.to_lock(np.load(os.path.join(info["scene_dir"], nm + "_rest.npy")), info["O"]) for nm in info["order"]}
cache = os.path.join(RUN, "truth.npz")
if os.path.exists(cache) and len(np.load(cache)["t"]) == len(t): T = dict(np.load(cache))
else:
    rows = []; sl = S.body_slices(info)
    for s in steps:
        X = np.load(os.path.join(sim, "x_%d.npy" % s)).astype(np.float64); tr = S.truth(X, info, rest)
        Xl = S.to_lock(X[sl["pick"]], info["O"]); tip = Xl[np.argmax(rest["pick"][:, 1] * 1e3 + rest["pick"][:, 2])]          # a vertex of the pick tip's top
        Rw, _, _ = M.rigid_fit(S.to_lock(X[sl["wrench"]], info["O"]), rest["wrench"]); wang = np.degrees(np.arctan2(Rw[2, 0], Rw[0, 0]))
        rows.append([tr["plug_deg"]] + [tr["kp%d" % i] for i in range(3)] + [tr["dr%d" % i] for i in range(3)] + list(tip / M.MM) + [wang])
    A = np.array(rows); T = dict(t=t, plug=A[:, 0], kp=A[:, 1:4], dr=A[:, 4:7], tip=A[:, 7:10], wrench=A[:, 10]); np.savez_compressed(cache, **T)
F = sg["tr_Fz"] - sg["tare_pick"][2]; tau = (sg["tr_M"] - sg["tare_wm"]) * 1e3
order = [int(i) for i in np.argsort(lp["d"])]; hset = [19.83 - 3.15 - l / M.MM for l in lp["lengths"]]
print("%s: seed %d, mode %s%s | HIDDEN: binding order %s, key pin lengths %s mm (nominal set lifts %s mm), mu_pin %.2f, return preload %.1f mNm" % (
    nme, lp["seed"], ep["args"]["mode"], "" if ep["args"]["tau_fixed"] is None else " tau fixed %.0f mNm" % ep["args"]["tau_fixed"], order, np.round(np.array(lp["lengths"]) / M.MM, 1), np.round(hset, 2), lp["mu_pin"], lp["tau_pre"] * 1e3))
at = lambda tt: int(np.argmin(np.abs(t - tt)))
dr0 = T["dr"][at(1.0)] if t[-1] > 1.0 else T["dr"][0]
def state(i): return "plug %6.2f deg | key pins %s | drivers %s | F_pick %5.2f N tau_w %5.1f mNm" % (T["plug"][i], " ".join("%5.2f" % v for v in T["kp"][i]), " ".join("%5.2f" % v for v in T["dr"][i]), F[i], tau[i])
if "--quiet" not in sys.argv:
    for e in ep["events"]:
        k = e["kind"]; i = at(e["t"])
        if k in ("probe", "lift"): txt = "%s pin %d h %.1f mm: F_bind %.3f N, tau_w %.1f -> %.1f mNm%s" % (k, e["pin"], e["h"], e.get("F_bind", e.get("F_peak", 0.0)), e["tau0"] * 1e3, e["tau1"] * 1e3, "  SET FELT" if e["set"] else "")
        else: txt = k + " " + json.dumps({a: (round(b, 4) if isinstance(b, float) else b) for a, b in e.items() if a not in ("kind", "t", "frame", "supports", "thumb", "pick_sum", "pick_std", "wrench_force")})
        print(" %6.2f s  %-100s || %s" % (e["t"], txt[:100], state(i)))
trapped = [bool(T["dr"][-1][i] - dr0[i] > 0.5) for i in range(3)]
res = dict(name=nme, seed=lp["seed"], plug_final_deg=float(T["plug"][-1]), plug_max_deg=float(T["plug"].max()), drivers_trapped=trapped, opened_truth=bool(T["plug"][-1] > 80.0), policy_result=ep["result"],
           F_pick_max=float(F.max()), tau_w_max=float(tau.max()), segments=ep["runner"]["segments"], steps=ep["runner"]["steps"], solver_wall_s=ep["runner"]["solver_wall_s"], sim_s=float(t[-1]))
json.dump(res, open(os.path.join(RUN, "result.json"), "w"), indent=1)
print("RESULT %s: plug final %.1f deg (max %.1f), drivers trapped above the shear line %s, OPENED (truth) %s | policy: %s | %d segments, %d steps, %.1f s simulated, solver wall %.0f s (%.0f ms/step)" % (
    nme, res["plug_final_deg"], res["plug_max_deg"], trapped, res["opened_truth"], json.dumps(ep["result"]), res["segments"], res["steps"], res["sim_s"], res["solver_wall_s"], 1e3 * res["solver_wall_s"] / max(res["steps"], 1)))
