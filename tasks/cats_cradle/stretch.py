"""String stretch per saved frame: centre-line edge length / rest centre-line edge length (rest mesh = the string body's obj
in the run's config), plus loop length. Prints run-wide max of the per-frame median and of the per-frame max, and the worst frame.
   python stretch.py <root> <run> [--every 1]"""
import sys, os, argparse, json
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ccio import Run, load_obj
ap = argparse.ArgumentParser(); ap.add_argument("root"); ap.add_argument("run"); ap.add_argument("--every", type=int, default=1); ap.add_argument("--json", default=None)
a = ap.parse_args(); R = Run(a.root, a.run); n = R.n
Vr, _ = load_obj([b for b in R.cfg["bodies"] if b["name"] == "string"][0]["file"]); cr = 0.5 * (Vr[:n] + Vr[n:2 * n])
er = np.linalg.norm(np.roll(cr, -1, 0) - cr, axis=1)
rows = []
for s in R.steps[::a.every]:
    c = R.centre(R.x(s)); e = np.linalg.norm(np.roll(c, -1, 0) - c, axis=1) / er
    rows.append((s, float(np.median(e)), float(e.max()), float(e.min()), float(np.linalg.norm(np.roll(c, -1, 0) - c, axis=1).sum() * 100)))
A = np.array(rows)
i = int(A[:, 2].argmax()); j = int(A[:, 1].argmax())
print("%s: rest loop %.1f cm; %d frames; per-frame median stretch: max %.3f (step %d), min %.3f; per-frame max edge stretch: max %.3f (step %d, t %.2f s); loop length %.1f..%.1f cm; last frame median %.3f max %.3f"
      % (a.run, er.sum() * 100, len(A), A[:, 1].max(), A[j, 0], A[:, 1].min(), A[:, 2].max(), A[i, 0], A[i, 0] * R.dt, A[:, 4].min(), A[:, 4].max(), A[-1, 1], A[-1, 2]))
if a.json: json.dump(rows, open(a.json, "w"))
