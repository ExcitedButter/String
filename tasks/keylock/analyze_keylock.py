#!/usr/bin/env python
"""Measure a key-lock run from x_<step>.npy: plug angle about the lock axis, plug shift, key (bow) angle, blade twist, tip depth,
bolt travel. Rigid fits (Kabsch) of each body's rest shape to its current nodes, expressed in the lock frame.
  python analyze_keylock.py <name> [--every N]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--every", type=int, default=10); a = ap.parse_args()
HERE = SP.out("keylock"); meta = _sw.load_json(os.path.join(HERE, a.name + "_meta.json")); AS = meta["asset"]; run = os.path.join(HERE, a.name)
Rz = np.array(meta["Rz"]); P0 = np.array(meta["pos"]); loc = lambda X: (X - P0) @ Rz          # world -> lock frame
B = {b["name"]: b for b in meta["bodies"]}; rest = {n: np.load(os.path.join(AS, n + "_rest.npy")) for n in B if not B[n].get("collider")}
gidx = {n: np.load(os.path.join(AS, n + "_gidx.npy")) for n in rest}
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)


def kabsch(A, Bc):
    ca, cb = A.mean(0), Bc.mean(0); H = (A - ca).T @ (Bc - cb); U, S, Vt = np.linalg.svd(H); d = np.sign(np.linalg.det(Vt.T @ U.T))
    Rm = Vt.T @ np.diag([1, 1, d]) @ U.T; res = np.sqrt((((A - ca) @ Rm.T + cb - Bc) ** 2).sum(1).mean())
    return Rm, cb - ca, res


def sec_angle(Rm):   # rotation about lock Y, positive from x toward z
    return np.degrees(np.arctan2(Rm[2, 0], Rm[0, 0]))


unwrap = lambda v: np.degrees(np.unwrap(np.radians(v)))
has_key = "key" in rest
if has_key:
    bow = np.array(meta["key_bow_nodes"]); kl = np.load(os.path.join(AS, "key_local.npy")); tip = np.where(kl[:, 1] > -1e-9)[0]; KP = np.load(os.path.join(AS, "key_poses.npy")); blade_in = np.where(kl[:, 1] > -0.030)[0]
rows = []
for s in steps:
    X = np.load(os.path.join(run, "x_%d.npy" % s)).astype(np.float64); r = {"step": s, "t": s * meta["dt"]}
    for n in rest:
        x = loc(X[gidx[n]]); x0 = loc(rest[n])
        if n == "plug":
            Rm, tr, res = kabsch(x0, x); r["plug_deg"] = sec_angle(Rm); r["plug_tilt"] = np.degrees(np.arccos(np.clip(Rm[1, 1], -1, 1))); ax = np.array([0, 0.021, -meta["plug_drop"]]); r["plug_shift"] = (Rm @ (ax - x0.mean(0)) + x.mean(0) - ax) * 1e3; r["plug_res"] = res * 1e3
        elif n == "bolt":
            Rm, tr, res = kabsch(x0, x); r["bolt_shift"] = tr * 1e3; r["bolt_tilt"] = np.degrees(np.arccos(np.clip((np.trace(Rm) - 1) / 2, -1, 1)))
        elif n == "key":
            Rm, tr, res = kabsch(x0[bow], x[bow]); r["key_deg"] = sec_angle(Rm)
            f = min(s // meta["substeps"], len(KP) - 1); plan = loc(kl @ KP[f, :3, :3].T + KP[f, :3, 3]); r["key_dev"] = np.linalg.norm(x[bow] - plan[bow], axis=1).max() * 1e3; r["tip_dev"] = np.linalg.norm(x[tip].mean(0) - plan[tip].mean(0)) * 1e3
            Rb, _, _ = kabsch(x0[blade_in], x[blade_in]); r["blade_deg"] = sec_angle(Rb); r["tip_y"] = x[tip, 1].mean() * 1e3; r["tip_xz"] = x[tip][:, [0, 2]].mean(0) * 1e3
    rows.append(r)
for k in ("plug_deg", "key_deg", "blade_deg"):
    if k in rows[0]:
        v = unwrap([r[k] for r in rows])
        for r, vv in zip(rows, v): r[k] = vv
print("run %s: %d saved steps, last step %d (t = %.2f s)" % (a.name, len(steps), steps[-1], steps[-1] * meta["dt"]))
hdr = " step    t   plug_deg tilt  plug axis shift x,y,z   bolt shift x,y,z mm   tilt"
if has_key: hdr += "   key_deg blade_deg  tip_y mm  bow/tip off the hand-fixed pose mm"
print(hdr)
for r in rows[::a.every] + [rows[-1]]:
    ln = "%5d %5.2f %8.2f %5.2f  %6.2f %6.2f %6.2f   %7.2f %6.2f %6.2f  %5.2f" % (r["step"], r["t"], r["plug_deg"], r["plug_tilt"], *r["plug_shift"], *r["bolt_shift"], r["bolt_tilt"])
    if has_key: ln += "  %8.2f %8.2f  %7.2f   %6.2f %6.2f" % (r["key_deg"], r["blade_deg"], r["tip_y"], r["key_dev"], r["tip_dev"])
    print(ln)
pd = np.array([r["plug_deg"] for r in rows]); bs = np.array([r["bolt_shift"] for r in rows]); ps = np.array([r["plug_shift"] for r in rows])
print("\nSUMMARY %s" % a.name)
print("plug: final angle %.2f deg (max |angle| %.2f), final shift x,y,z = %.2f %.2f %.2f mm, max |axial shift| %.2f mm, max tilt %.2f deg" % (pd[-1], np.abs(pd).max(), *ps[-1], np.abs(ps[:, 1]).max(), max(r["plug_tilt"] for r in rows)))
print("bolt: final travel along lock x %.2f mm (max |x| %.2f), y %.2f, z %.2f mm" % (bs[-1, 0], np.abs(bs[:, 0]).max(), bs[-1, 1], bs[-1, 2]))
if has_key:
    kd = np.array([r["key_deg"] for r in rows]); ty = np.array([r["tip_y"] for r in rows]); bd = np.array([r["blade_deg"] for r in rows])
    print("key: bow turned %.2f deg, blade (last 30 mm) %.2f deg, tip depth behind the plug's rest front face %.2f mm (planned %.1f); plug lags the bow by %.2f deg at the end, max lag %.2f deg" % (
        kd[-1] - kd[0], bd[-1] - bd[0], ty[-1], meta["depth"] * 1e3, (kd[-1] - kd[0]) - pd[-1], np.abs((kd - kd[0]) - pd).max()))
    print("key relative to the pose fixed in the hand: bow nodes max %.2f mm, tip max %.2f mm over the run (0 for the bow while it is prescribed)" % (max(r["key_dev"] for r in rows), max(r["tip_dev"] for r in rows)))
    i_ins = int(np.argmax(np.abs(kd - kd[0]) > 0.5)) if (np.abs(kd - kd[0]) > 0.5).any() else len(rows) - 1
    print("at the end of the insertion (step %d): tip depth %.2f mm, plug shift x,y,z = %.2f %.2f %.2f mm, plug angle %.2f deg, bolt x %.2f mm" % (rows[i_ins]["step"], ty[i_ins], *ps[i_ins], pd[i_ins], bs[i_ins, 0]))
np.savez(os.path.join(HERE, a.name + "_trace.npz"), step=np.array([r["step"] for r in rows]), t=np.array([r["t"] for r in rows]), plug_deg=pd, plug_shift=ps, bolt_shift=bs,
         **({"key_deg": kd, "blade_deg": bd, "tip_y": ty} if has_key else {}))
