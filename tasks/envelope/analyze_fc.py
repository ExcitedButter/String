"""Force-controlled thumb of a letter-into-envelope run: fingertip force, tracking error, saturation, and the letter's creep in the grip.
  python analyze_fc.py <name>"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, sys, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
from String_World.FEM.extensions.bimanual import compliant_hand
HERE = SP.out("envelope"); name = sys.argv[1]; run = os.path.join(HERE, name); meta = _sw.load_json(run + "_meta.json")
r = compliant_hand.read_run(run, meta["fc_meta"]); g = np.load(os.path.join(meta["scene_dir"], "grids.npz"), allow_pickle=True); ne, nl = meta["n_env"], meta["n_letter"]
z = np.load(os.path.join(HERE, meta["hand_asset"], "motion.npz"), allow_pickle=True); BQ = z["body_q"]; names = [str(n).split("/")[-1] for n in z["body_names"]]; bi = names.index("right_index_DP")
fps, dt = meta["fps"], meta["dt"]; grip = np.array(meta["grip"]); out = {}
for nm, t in r.items():
    T = t["t"]; ph = {"free before contact (0-0.04 s)": T < 0.05, "closed, letter still scripted (0.36-0.5 s)": (T >= 0.36) & (T < 0.5), "hold by friction (0.5 s - lowering start)": (T >= 0.5) & (T < meta["t_low0"]),
                      "lowering": (T >= meta["t_low0"]) & (T < meta["t_low1"]), "settle before release": (T >= meta["t_low1"]) & (T < meta["t_release"]), "after the thumb has opened (+0.6 s on)": T > meta["t_release"] + 0.6}
    print(nm, "F_max %.2f N per link axis, K %.0f N/m" % (meta["F_max"], meta["K"]))
    for k, m in ph.items():
        if not m.any(): continue
        fw = t["force"][m]; print("  %-44s force |F| mean %.3f max %.3f N (world y mean %+.3f, z mean %+.3f) | tracking error mean %.2f max %.2f mm | saturated families (u, e1, e2) %s" % (
            k, t["force_norm"][m].mean(), t["force_norm"][m].max(), np.nanmean(fw[:, 1]), np.nanmean(fw[:, 2]), t["error_mm"][m].mean(), t["error_mm"][m].max(), np.round(t["saturated"][m].mean(0), 2)))
        out[k] = dict(force_mean=float(t["force_norm"][m].mean()), force_max=float(t["force_norm"][m].max()), err_mean=float(t["error_mm"][m].mean()), err_max=float(t["error_mm"][m].max()))
# grip creep: the letter's grip patch relative to the right index link (rigid, commanded), from the moment the patch is freed to the release
steps = [s for s in r[list(r)[0]]["steps"] if os.path.exists(os.path.join(run, "x_%d.npy" % s))]
rel = []
for s in steps:
    t = s * dt
    if t < meta["release_step"] * dt or t > meta["t_release"]: continue
    f = min(int(round(t * fps)), len(BQ) - 1); X = np.load(os.path.join(run, "x_%d.npy" % s))[ne:ne + nl][grip].mean(0); rel.append([t, *(X - BQ[f, bi, :3] * 0.01)])
rel = np.array(rel)
if len(rel) > 1:
    d = (rel[:, 1:] - rel[0, 1:]) * 1e3; i0 = np.searchsorted(rel[:, 0], meta["t_low0"])
    print("grip creep of the letter relative to the right index link, mm (x, y, z): at lowering start %s, at release %s; largest |dz| %.2f mm" % (np.round(d[min(i0, len(d) - 1)], 2), np.round(d[-1], 2), np.abs(d[:, 2]).max()))
    out["creep_mm_at_lower_start"] = d[min(i0, len(d) - 1)].tolist(); out["creep_mm_at_release"] = d[-1].tolist()
else: print("the letter was not held to the release")
json.dump(out, open(run + "_fc_summary.json", "w"), indent=1)
