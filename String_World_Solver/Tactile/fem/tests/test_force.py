#!/usr/bin/env python
"""The force output against two things the ray caster and the penalty rule have no part in.
  python tests/test_force.py <task_run_root> <out_dir>
<task_run_root> holds tactile_task_loudness and tactile_task_tension; <out_dir> holds task_<name>_tacmap.npz.

  bridge   the solver's own record of each string's force on its soundboard anchor (audio.f32, 48 kHz). A string held
           still at a fraction a of its length by a transverse force F loads that anchor with F (1 - a).
  kink     T |t_after - t_before|, the force a string under tension T needs to hold its bend."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
HERE = os.path.dirname(os.path.abspath(__file__)); TASKS = os.path.join(_sw.TACTILE_FEM, "tasks", "assets")
FAILED = []


def check(name, ok, detail=""):
    print("%s  %-58s %s" % ("PASS" if ok else "FAIL", name, detail))
    if not ok: FAILED.append(name)


def main():
    root, outd = sys.argv[1], sys.argv[2]
    # 1. bridge force during the three holds of the loudness task
    run = os.path.join(root, "tactile_task_loudness"); z = np.load(os.path.join(outd, "task_loudness_tacmap.npz")); tk = _sw.load_json(os.path.join(TASKS, "loudness", "task.json"))
    sm = _sw.load_json(os.path.join(run, "strings_meta.json")); s = sm["strings"][0]; rate = sm["audio"]["rate"]
    a = np.fromfile(os.path.join(run, "audio.f32"), np.float32).reshape(-1, len(sm["strings"]), 2)[:, 0, :]
    t = z["time_s"]; F = z["force_N"][:, 0]; Fn = z["force_normal_N"][:, 0]; lever = 1.0 - tk["contact_z"] / s["length"]
    rows = []
    for s0, s1, lab in tk["segments"]:
        m = (t > s1 - 0.06) & (t < s1 - 0.01)                                 # the hold before the release, string at rest
        bridge = np.linalg.norm(a[int((s1 - 0.06) * rate): int((s1 - 0.01) * rate)].mean(0)) / lever
        rows.append((Fn[m].mean(), bridge, F[m].mean(0)))
    ratio = np.array([r[0] / r[1] for r in rows]); cosx = np.array([r[2][0] / np.linalg.norm(r[2]) for r in rows])
    check("force equals the bridge force scaled by the lever", np.all(np.abs(ratio - 1) < 0.2),
          "; ".join("%.1f N vs %.1f N" % (r[0], r[1]) for r in rows) + " (ratios %s)" % ", ".join("%.2f" % v for v in ratio))
    check("it points back along the press direction", np.all(cosx > 0.97), "cosine with +x: %s" % ", ".join("%.3f" % v for v in cosx))
    # 2. the string's own bend in the tension task
    run = os.path.join(root, "tactile_task_tension"); z = np.load(os.path.join(outd, "task_tension_tacmap.npz")); tk = _sw.load_json(os.path.join(TASKS, "tension", "task.json"))
    sm = _sw.load_json(os.path.join(run, "strings_meta.json")); t = z["time_s"]; Fn = z["force_normal_N"][:, 0]; rows = []
    for (s0, s1, lab), s in zip(tk["segments"], sm["strings"]):
        mid = np.nonzero((t > s0 + 0.30) & (t < s0 + 0.50))[0]; f = mid[len(mid) // 2]
        nodes = np.load(os.path.join(run, "strings_%d.npy" % int(z["steps"][f]))).astype(float)[s["first"]: s["first"] + s["n"]]
        i = int(np.argmin(nodes[:, 0])); p = max(i - 10, 0); q = min(i + 10, len(nodes) - 1)
        t1 = nodes[i] - nodes[p]; t2 = nodes[q] - nodes[i]; t1 /= np.linalg.norm(t1); t2 /= np.linalg.norm(t2)
        rows.append((s["tension"], Fn[mid].mean(), s["tension"] * np.linalg.norm(t2 - t1), -nodes[i, 0]))
    ratio = np.array([r[1] / r[2] for r in rows])
    check("force equals tension times the string's bend", np.all(np.abs(ratio - 1) < 0.2),
          "; ".join("%d N string: %.1f N vs %.1f N" % (r[0], r[1], r[2]) for r in rows) + " (ratios %s)" % ", ".join("%.2f" % v for v in ratio))
    check("and rises with tension at the same press", rows[0][1] < rows[1][1] < rows[2][1], "string pushed %s mm" % ", ".join("%.1f" % (r[3] * 1e3) for r in rows))
    # 3. bookkeeping on every task output present
    for name in sorted(os.listdir(outd)):
        if not name.endswith("_tacmap.npz"): continue
        z = np.load(os.path.join(outd, name)); Fn = z["force_normal_N"]; n = z["nodes_in_contact"]; d = z["depth_mm"]; kc = float(z["stiffness_N_per_m"])
        ok = np.array_equal(Fn > 0, n > 0) and not np.isnan(z["force_point_m"][n > 0]).any()
        both = (Fn > 0) & (d > 0); r = (Fn[both] / (kc * d[both] * 1e-3)) if both.any() else np.array([1.0])
        check("%s: force only with nodes in contact" % name[:-11], ok, "%d sensor-frames with force, %d with a non-zero map; force / (k x peak depth) median %.2f" % ((Fn > 0).sum(), (d > 0).sum(), np.median(r)))
    print("\n%d failed" % len(FAILED)); sys.exit(1 if FAILED else 0)


if __name__ == "__main__":
    main()
