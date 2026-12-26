"""Where the simulated string touches the hands: walk the closed centre line, label each point with the finger it lies on
(link surface within --tol mm of the ribbon), and print the cyclic contact sequence plus the free spans between them.
   python anchors.py <root> <run> [step ...] [--tol 1.5]"""
import sys, os, argparse
import numpy as np
from scipy.spatial import cKDTree
import trimesh
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ccio import Run

FINGERS = ("thumb", "index", "middle", "ring", "pinky")


def finger_of(ln):
    s = ln.replace("fc:", "")
    side = "L" if "left" in s else "R"
    for f in FINGERS:
        if "_%s" % f in s: return side + f
    return side + "palm"


def label(run, x, tol=1.5e-3):
    """per centre-line point: finger label or '' and distance (m) to the nearest link of any hand."""
    n = run.n; P = run.ribbon(x); c = run.centre(x)
    best = np.full(n, 1e9); lab = np.array([""] * n, dtype=object)
    for ln, L in run.links.items():
        V = x[L["idx"]]; lo, hi = V.min(0) - 0.01, V.max(0) + 0.01
        sel = np.where(np.all((c > lo) & (c < hi), 1))[0]
        if not len(sel): continue
        m = trimesh.Trimesh(V, L["F"], process=False)
        d = np.minimum(trimesh.proximity.closest_point(m, P[sel])[1], trimesh.proximity.closest_point(m, P[n + sel])[1])
        upd = d < best[sel]; best[sel[upd]] = d[upd]; lab[sel[upd]] = finger_of(ln)
    lab[best > tol] = ""
    return lab, best


def sequence(lab, c):
    """cyclic runs of equal labels: list of (label, i0, i1, x-range)."""
    n = len(lab)
    # rotate so we start at a label change
    k0 = next((i for i in range(n) if lab[i] != lab[i - 1]), 0)
    order = [(k0 + i) % n for i in range(n)]
    runs = []; cur = None
    for i in order:
        if cur is None or lab[i] != cur[0]: cur = [lab[i], i, i]; runs.append(cur)
        else: cur[2] = i
    return runs


def summary(run, x, tol=1.5e-3):
    lab, best = label(run, x, tol); c = run.centre(x); runs = sequence(lab, c)
    seq = [r[0] for r in runs if r[0]]
    # crossings of the plane between the hands (x = mid of the two middle fingertips ~ 0)
    sx = np.sign(c[:, 0]); cross = int((sx != np.roll(sx, -1)).sum())
    return lab, best, runs, seq, cross


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("root"); ap.add_argument("run"); ap.add_argument("steps", nargs="*", type=int); ap.add_argument("--tol", type=float, default=1.5)
    a = ap.parse_args(); run = Run(a.root, a.run)
    steps = a.steps or [run.steps[-1]]
    for s in steps:
        x = run.x(s); lab, best, runs, seq, cross = summary(run, x, a.tol * 1e-3); c = run.centre(x)
        print("%s step %d (t %.2f s): x=0 crossings %d; contact sequence: %s" % (a.run, s, s * run.dt, cross, " ".join(seq)))
        for l, i0, i1 in runs:
            idx = np.arange(i0, i1 + 1) if i1 >= i0 else np.r_[i0:run.n, 0:i1 + 1]
            p = c[idx] * 100
            print("   %-8s pts %3d  x %6.1f..%6.1f  y %5.1f..%5.1f  z %5.1f..%5.1f  min gap %.2f mm" % (l or "-free-", len(idx), p[:, 0].min(), p[:, 0].max(), p[:, 1].min(), p[:, 1].max(), p[:, 2].min(), p[:, 2].max(), best[idx].min() * 1e3))
