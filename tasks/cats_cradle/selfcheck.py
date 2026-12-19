"""Same-hand interpenetration (solver geometry as drawn): every pair of links of one hand that belong to DIFFERENT fingers
(thumb, index, middle, ring, pinky), plus each finger's distal links vs the palm (hand_C_MC); links of one finger are
jointed neighbours and are not compared.   python selfcheck.py <root> <run> [--every 5] [--np 10]"""
import os, sys, argparse
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser(); ap.add_argument("root"); ap.add_argument("run"); ap.add_argument("--every", type=int, default=5); ap.add_argument("--np", type=int, default=10)
a = ap.parse_args()
FING = ("thumb", "index", "middle", "ring", "pinky")


def fin(ln):
    s = ln.replace("fc:", "")
    for f in FING:
        if "_%s_" % f in s + "_": return f
    return "palm"


def init():
    global RUN, pc
    from ccio import Run
    import geo  # noqa: F401  # Sets sys.path (pencheck) and Warp to CPU.
    import pencheck as pc_
    pc = pc_; RUN = Run(a.root, a.run)


def frame(s):
    x = RUN.x(s) * 100.0; L = RUN.links; V = {ln: x[l["idx"]] for ln, l in L.items()}; bb = {ln: (v.min(0), v.max(0)) for ln, v in V.items()}
    M = {}; worst = (0.0, "", "")
    def mesh(ln):
        if ln not in M: M[ln] = pc.make_mesh(V[ln], pc.orient(V[ln], L[ln]["F"]))
        return M[ln]
    names = list(L)
    for i, A in enumerate(names):
        for B in names[i + 1:]:
            if L[A]["side"] != L[B]["side"]: continue
            fa, fb = fin(A), fin(B)
            if fa == fb: continue
            if "palm" in (fa, fb):
                other = B if fa == "palm" else A
                if not any(k in other for k in ("DP", "elastomer", "MP", "tip")) or "MCP" in other: continue   # proximal links are jointed to the palm
                if "pinky_MC" in other or "thumb_MC" in other: continue
            (la, ha), (lb, hb) = bb[A], bb[B]
            if np.any(la > hb) or np.any(lb > ha): continue
            d = min(pc.signed_dist(mesh(B), V[A], 1.0).min(), pc.signed_dist(mesh(A), V[B], 1.0).min())
            if -d > worst[0]: worst = (float(-d), A, B)
    return s, worst


if __name__ == "__main__":
    from multiprocessing import Pool
    from ccio import Run
    r0 = Run(a.root, a.run); steps = r0.steps[::a.every]
    with Pool(a.np, initializer=init) as pool: R = sorted(pool.map(frame, steps, chunksize=2))
    s, w = max(R, key=lambda t: t[1][0])
    print("%s same-hand (different fingers / finger tip vs palm): worst %.3f mm at step %d (t %.2f s) %s | frames > 0.5 mm: %d of %d"
          % (a.run, w[0] * 10, s, s * r0.dt, w[1:], sum(1 for _, ww in R if ww[0] * 10 > 0.5), len(R)))
