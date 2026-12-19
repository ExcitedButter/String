"""How far a tube of radius r drawn on the simulated string centre line (no push-out) would sink into a hand link (exact link
meshes, winding-number sign): sink = r - d outside, r + d inside.   python tubecheck.py <root> <run> [--r 0.6] [--every 2]"""
import os, sys, argparse
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser(); ap.add_argument("root"); ap.add_argument("run"); ap.add_argument("--r", type=float, default=0.6, help="mm"); ap.add_argument("--every", type=int, default=2); ap.add_argument("--np", type=int, default=10)
a = ap.parse_args()


def init():
    global RUN, pc
    from ccio import Run
    import geo  # noqa
    import pencheck as pc_
    pc = pc_; RUN = Run(a.root, a.run)


def frame(s):
    x = RUN.x(s) * 100.0; c = RUN.centre(x); r = a.r / 10.0; worst = (-9.0, ""); dmin = (9.0, "")
    for ln, L in RUN.links.items():
        V = x[L["idx"]]; lo, hi = V.min(0) - 0.3, V.max(0) + 0.3; sel = np.all((c > lo) & (c < hi), 1)
        if not sel.any(): continue
        d = pc.signed_dist(pc.make_mesh(V, pc.orient(V, L["F"])), c[sel], 1.0)
        k = int(np.argmin(d)); sink = r - d[k]
        if sink > worst[0]: worst = (float(sink), ln)
        if d[k] < dmin[0]: dmin = (float(d[k]), ln)
    return s, worst, dmin


if __name__ == "__main__":
    from multiprocessing import Pool
    from ccio import Run
    r0 = Run(a.root, a.run)
    with Pool(a.np, initializer=init) as pool: R = sorted(pool.map(frame, r0.steps[::a.every], chunksize=2))
    s, w, _ = max(R, key=lambda t: t[1][0]); s2, _, dm = min(R, key=lambda t: t[2][0])
    print("%s: centre line to nearest link surface min %.3f mm (step %d, %s); a %.1f mm-radius tube on it would sink up to %.3f mm (step %d, %s); frames with sink > 0: %d of %d"
          % (a.run, dm[0] * 10, s2, dm[1], a.r, max(0.0, w[0] * 10), s, w[1], sum(1 for t in R if t[1][0] > 0), len(R)))
