"""Truth analysis of a v2 (bimanual) run_bat.py episode (from x_<step>.npy; the policy never sees these numbers).
Per saved step: the battery's pose in the BOX frame (bat_scene2.truth: seated, end-centre dz/dy, tilt, gap to the + post, lip opening,
plate front x), the box's pose in the world (position change since the box lift, roll/pitch/yaw), the battery's slip in the right hand.
  python analyze_bat2.py <name> [every]   -> table on stdout, runs/<name>/truth.npz"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import glob, json, os, sys
import numpy as np
import bat_geom as G, bat_scene2 as S, bat_robot as BR
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
OUT = SP.out("battery", make=False)     # run outputs: $SW_OUT/battery/runs/<name>
HERE = os.path.dirname(os.path.abspath(__file__)); RUN = os.path.join(OUT, "runs", sys.argv[1]); SIM = os.path.join(RUN, "sim"); every = int(sys.argv[2]) if len(sys.argv) > 2 else 10
ep = _sw.load_json(os.path.join(RUN, "episode.json")); info = ep["info"]; sl = S.slices(info); dt = ep["dt"]
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: cmds = json.loads(str(z["cmd"]))
steps = sorted(int(os.path.basename(f)[2:-4]) for f in glob.glob(os.path.join(SIM, "x_*.npy")))
Vb = np.load(os.path.join(info["scene_dir"], "battery_rest_local.npy")); ph = ep["phases"]
SG = np.load(os.path.join(RUN, "signals.npz")); TS = SG["left_thumb_tip__steps"]
LF = {f: SG["left_%s_tip__force" % f] - SG["free_left_%s_tip" % f] for f in ("thumb", "index", "middle")}           # force of each left fingertip on the box (world N)
def left_at(st):
    i = int(np.argmin(np.abs(TS - st))); N = {f: float(abs(LF[f][i, 0])) for f in LF}; T = {f: float(np.hypot(LF[f][i, 1], LF[f][i, 2])) for f in LF}
    tot = sum(LF[f][i] for f in LF)
    return N, T, tot
def phase_of(fr):
    for nm, f0, f1 in ph:
        if f0 <= fr <= f1: return nm
    return "-"
rows = {k: [] for k in ("t", "lN", "lT", "lratio", "lFz", "lFx", "seated", "dz_m", "dz_p", "dy_m", "dy_p", "tilt", "yaw", "plus_gap", "lip_open", "plate_x", "box_x", "box_y", "box_z", "box_roll", "box_pitch", "box_yaw", "slip_ax", "slip_y", "slip_z", "slip_tilt")}
box0 = None
for k, st in enumerate(steps):
    X = np.load(os.path.join(SIM, "x_%d.npy" % st)).astype(np.float64); tr = S.truth(X, info); t = st * dt
    fr = min(int(round(t * ep["fps"])), len(cmds) - 1); B = cmds[fr]["B"]; R, tb = BR.bat_T(B)
    Rf, tf = G.rigid_fit(Vb, X[sl["battery"]] - np.asarray(info["origin"])); dR = R.T @ Rf; dtv = R.T @ (tf - tb)
    bp = np.array(tr["box_pos"]) - np.asarray(info["origin"])                                         # box frame origin relative to its nominal place (m)
    vals = dict(t=t, seated=tr["seated"], dz_m=tr["dz_mm"][0], dz_p=tr["dz_mm"][1], dy_m=tr["dy_mm"][0], dy_p=tr["dy_mm"][1], tilt=tr["tilt"], yaw=tr["yaw"], plus_gap=tr["plus_gap_to_post_mm"],
                lip_open=tr["lip_open_mm"], plate_x=tr["plate_x_mm"], box_x=1e3 * bp[0], box_y=1e3 * bp[1], box_z=1e3 * bp[2], box_roll=tr["box_rpy"][0], box_pitch=tr["box_rpy"][1], box_yaw=tr["box_rpy"][2],
                slip_ax=1e3 * dtv[0], slip_y=1e3 * dtv[1], slip_z=1e3 * dtv[2], slip_tilt=float(np.degrees(np.arctan2(dR[2, 0], dR[0, 0]))))
    N, T, tot = left_at(st); vals.update(lN=sum(N.values()), lT=sum(T.values()), lratio=max(T[f] / max(N[f], 0.05) for f in N), lFz=float(tot[2]), lFx=float(tot[0]))
    for kk, v in vals.items(): rows[kk].append(v)
    if k % every == 0 or st == steps[-1]:
        print("t %5.2f %-12s seated %d dz -/+ %6.2f %6.2f dy %5.2f %5.2f tilt %5.2f yaw %5.2f +gap %6.2f lips %.2f plate %6.2f | box d %5.1f %5.1f %5.1f mm rpy %5.2f %5.2f %5.2f | slip ax %+.2f y %+.2f z %+.2f tilt %+.2f | left N %.1f T %.1f max T/N %.2f F_on_box z %+.2f x %+.2f" % (
            t, phase_of(fr), tr["seated"], *tr["dz_mm"], *tr["dy_mm"], tr["tilt"], tr["yaw"], tr["plus_gap_to_post_mm"], tr["lip_open_mm"], tr["plate_x_mm"], *(1e3 * bp), *tr["box_rpy"], *(1e3 * dtv), vals["slip_tilt"], vals["lN"], vals["lT"], vals["lratio"], vals["lFz"], vals["lFx"]), flush=True)
np.savez(os.path.join(RUN, "truth.npz"), **{k: np.array(v) for k, v in rows.items()})
print("FINAL:", {k: (round(float(v[-1]), 3) if not isinstance(v[-1], bool) else v[-1]) for k, v in rows.items()})
