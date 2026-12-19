"""Ground truth of a page-turn episode (leaf poses; the policy never sees these).   python analyze_pt.py <name>"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, re, sys
import numpy as np
import pg_common as C
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
OUT = SP.out(os.environ.get("SW_PAGETURN_DIR", "pageturn"))                  # task output dir (outside the repository)
name = sys.argv[1]; RUN = os.path.join(OUT, "runs", name); sim = os.path.join(RUN, "sim"); ep = _sw.load_json(os.path.join(RUN, "episode.json"))
dt, sub = ep["dt"], ep["sub"]; steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)[::2]; t = np.array(steps) * dt
NP, NV, top = len(C.NAMES), C.NV, C.TOP
P = np.stack([np.load(os.path.join(sim, "x_%d.npy" % s))[:NP * NV] for s in steps]).astype(np.float64).reshape(len(steps), NP, C.NX + 1, C.NY + 1, 3)
ref = P[int(np.argmin(np.abs(t - 0.4)))]; lift = (P[..., 2] - ref[None, ..., 2]).reshape(len(steps), NP, -1).max(-1) * 1e3; disp = np.linalg.norm(P - ref[None], axis=-1).reshape(len(steps), NP, -1).max(-1) * 1e3
pinx, pinz = ref[top, 0, :, 0].mean(), ref[top, 0, :, 2].mean()
def angle(k):
    px, pz = ref[k, 0, :, 0].mean(), ref[k, 0, :, 2].mean(); a_ = np.degrees(np.arctan2(P[:, k, -1, :, 2] - pz, P[:, k, -1, :, 0] - px)); return np.where(a_ < -90, a_ + 360, a_).mean(1)
ang = angle(top); ang2 = angle(top - 1); out = dict(name=name, args={k: ep["args"][k] for k in ("mode", "dz", "mu_pp", "mu_pair", "kb")}, result=ep["result"], t_end=float(t[-1]))
print("%s [%s] hidden start: dz %+.1f mm, paper-paper %.2f, top pair %s | policy result: %s | %.1f s simulated" % (name, ep["args"]["mode"], ep["args"]["dz"], ep["args"]["mu_pp"], ep["args"]["mu_pair"] if ep["args"]["mu_pair"] > 0 else "same", ep["result"], t[-1]))
others = [k for k in range(NP) if k != top]
for nm, f0, f1 in ep["phases"]:
    if nm not in ("rub", "drag", "weigh", "carry", "lower", "slip_out", "end", "withdraw"): continue
    m = (t >= f0 / ep["fps"] - 1e-9) & (t <= f1 / ep["fps"] + 1e-9)
    if not m.any(): continue
    print("  %-9s t %5.2f-%5.2f: top leaf rise %5.1f mm, angle %4.0f -> %4.0f | leaf below: rise %5.2f mm, angle %4.0f | the other leaves: max rise %.2f mm, max move %.2f mm" % (
        nm, t[m][0], t[m][-1], lift[m, top].max(), ang[m][0], ang[m][-1], lift[m, top - 1].max(), ang2[m][-1], lift[m][:, [k for k in others if k != top - 1]].max(), disp[m][:, [k for k in others if k != top - 1]].max()))
weigh = [(f0, f1) for nm, f0, f1 in ep["phases"] if nm == "weigh"]; out["weigh"] = []
for f0, f1 in weigh:
    i = int(np.argmin(np.abs(t - f1 / ep["fps"]))); up = [C.NAMES[k] for k in range(C.NR) if lift[i, k] > 3.0]; out["weigh"].append(dict(t=float(t[i]), lifted=up)); print("  truth at the weighing (t %.2f): leaves lifted > 3 mm: %s" % (t[i], up))
w = np.gradient(ang, t); past = (ang > 95) & (ang < 170)
fin = P[-1]; zl = fin[C.NR:, 3:, :, 2].max(); turned = bool(ang[-1] > 170); two = bool(ang2[-1] > 90)
print("  final: top leaf angle %.1f deg, leaf below %.1f deg -> %s; turned leaf highest point %.1f mm above the left stack; max drift of the other leaves %.2f mm (leaf below %.2f); second leaf max rise over the episode %.1f mm" % (
    ang[-1], ang2[-1], "TWO leaves turned" if (turned and two) else ("ONE leaf turned" if turned else "NOT turned"), (fin[top, :, :, 2].max() - zl) * 1e3, disp[-1, [k for k in others if k != top - 1]].max(), disp[-1, top - 1], lift[:, top - 1].max()))
if past.any(): print("  the way down (95..170 deg): %.2f s, peak angular speed %.0f deg/s, mean %.0f deg/s" % (past.sum() * np.median(np.diff(t)), w[past].max(), w[past].mean()))
rel = [p for p in ep["phases"] if p[0] in ("ease", "yield", "lift_off", "retreat", "out", "over", "leave", "weigh")]; car = [p for p in ep["phases"] if p[0] == "carry"]
if rel and car:
    ta, tb = rel[0][1] / ep["fps"], car[0][1] / ep["fps"]; m = (t >= ta) & (t <= tb)
    if m.any():
        out["release"] = dict(t0=float(ta), t1=float(tb), peak_deg_s=float(np.abs(w[m]).max()), max_angle=float(ang[m].max()), angle_at_carry=float(ang[m][-1]), swing_last_0p5s=float(np.ptp(ang[m & (t >= tb - 0.5)])))
        print("  release (first ease .. first carry, t %.2f-%.2f): peak angular speed %.0f deg/s, max angle %.0f deg, angle when the carry starts %.0f deg, swing in its last 0.5 s %.0f deg" % (
            ta, tb, out["release"]["peak_deg_s"], out["release"]["max_angle"], out["release"]["angle_at_carry"], out["release"]["swing_last_0p5s"]))
out.update(final_angle=float(ang[-1]), below_angle=float(ang2[-1]), turned=turned, two=two, success=bool(turned and not two), top_above_left_mm=float((fin[top, :, :, 2].max() - zl) * 1e3), second_leaf_max_rise_mm=float(lift[:, top - 1].max()),
           drift_mm=float(disp[-1, others].max()), down_peak_deg_s=float(w[past].max()) if past.any() else None, down_time_s=float(past.sum() * np.median(np.diff(t))))
np.savez(os.path.join(RUN, "truth.npz"), t=t, angle=ang, angle_below=ang2, lift=lift, disp=disp); json.dump(out, open(os.path.join(RUN, "truth.json"), "w"), indent=1)
