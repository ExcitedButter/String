"""Nut pose over time from x_<step>.npy: rotation about the bolt axis (unwrapped), axial position, the lead they imply.
usage: python analyze_nut.py <name> [every]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import json, os, re, sys
import numpy as np
import nut_mesh as M
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
H = SP.out("nut"); n = sys.argv[1]; every = int(sys.argv[2]) if len(sys.argv) > 2 else 10
m = _sw.load_json(os.path.join(H, n + "_meta.json")); run = os.path.join(H, n)
st = sorted(int(x.group(1)) for x in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if x)
V0 = M.read_msh_nodes(m["nut_msh"]); nn = len(V0); dt = m["dt"]; xy = np.array(m.get("nut_xy", [0, 0]))
rows = []; prev = 0.0; acc = 0.0
for s in st:
    ang, org, tilt, res = M.nut_pose(np.load(os.path.join(run, "x_%d.npy" % s))[:nn].astype(np.float64), V0)
    d = ang - prev; d -= 2 * np.pi * np.round(d / (2 * np.pi)); acc += d; prev = ang
    rows.append([s * dt, acc, org[2] - m["z_nut"], np.hypot(*(org[:2] - xy)), tilt, res])
R = np.array(rows); z_first = R[0, 2]; R[:, 1] -= R[0, 1]; R[:, 2] -= R[0, 2]; np.save(os.path.join(H, n + "_pose.npy"), R)
print("%s: %d saved states, t = %.2f s" % (n, len(st), R[-1, 0]))
print("   t(s)  angle(deg)  turns   dz(mm)  P*turns(mm)  dz-P*turns(mm)  lateral(mm)  tilt(deg)  rigid-fit rms(mm)")
for r in R[::every].tolist() + [R[-1].tolist()]:
    tn = r[1] / (2 * np.pi)
    print(" %6.2f  %9.2f  %6.3f  %7.3f  %9.3f  %9.3f  %12.3f  %9.3f  %10.4f" % (r[0], np.degrees(r[1]), tn, r[2] * 1e3, tn * M.P * 1e3, (r[2] - tn * M.P) * 1e3, r[3] * 1e3, np.degrees(r[4]), r[5] * 1e3))
tn = R[:, 1] / (2 * np.pi); dev = (R[:, 2] - tn * M.P) * 1e3
if abs(tn[-1]) > 0.05:
    k = np.polyfit(tn, R[:, 2] * 1e3, 1)[0]
    print("TOTAL: %.1f deg = %.3f turns, axial %.3f mm; pitch x turns = %.3f mm; fitted lead %.3f mm/turn (pitch %.1f)" % (np.degrees(R[-1, 1]), tn[-1], R[-1, 2] * 1e3, tn[-1] * M.P * 1e3, k, M.P * 1e3))
print("deviation dz - P*turns: min %.3f max %.3f mm (axial play of the thread: +-%.2f mm); max tilt %.3f deg; max lateral %.3f mm" % (dev.min(), dev.max(), M.AXIAL_PLAY * 1e3, np.degrees(R[:, 4].max()), R[:, 3].max() * 1e3))
if m.get("strokes"):
    i0 = int(np.argmin(np.abs(R[:, 0] - 0.5))); da = R[-1, 1] - R[i0, 1]; dz = (R[-1, 2] - R[i0, 2]) * 1e3
    print("HANDS, from t = 0.5 s (nut settled on the thread, before the first touch) to the end: nut turned %.1f deg = %.3f turns, axial %.3f mm, pitch x turns = %.3f mm, difference %.3f mm" % (
        np.degrees(da), da / (2 * np.pi), dz, da / (2 * np.pi) * M.P * 1e3, dz - da / (2 * np.pi) * M.P * 1e3))
    print("per stroke (measured between the start of the push and 0.3 s after its end; plan = planned nut rotation):")
    fps = m["fps"]; at = lambda t: int(np.argmin(np.abs(R[:, 0] - t))); pr = np.array(m["planned_rot_deg"])
    for s in m["strokes"]:
        t0, t1 = s["f_push"] / fps, s["f_push_end"] / fps + 0.3
        if t1 > R[-1, 0]: print("   stroke %d (%s): not reached" % (s["stroke"], s["hand"])); continue
        i0, i1 = at(t0), at(t1); da = np.degrees(R[i1, 1] - R[i0, 1]); dz = (R[i1, 2] - R[i0, 2]) * 1e3
        print("   stroke %d (%s) t %.2f-%.2f s: nut turned %7.2f deg (plan %6.1f), moved %7.3f mm axially (pitch x turns %7.3f), tilt max %.2f deg" % (
            s["stroke"], s["hand"], t0, t1, da, -(pr[min(s["f_push_end"], len(pr) - 1)] - pr[s["f_push"]]), dz, da / 360 * M.P * 1e3, np.degrees(R[i0:i1 + 1, 4].max())))
