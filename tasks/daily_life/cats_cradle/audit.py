"""Interpenetration audit of a cat's cradle run, per saved frame, in the SOLVER geometry (what the fixed renderer draws):
rigid hand links = keyframed collider vertices from x_<step>.npy (per-link sub-meshes), force-controlled links = their
simulated tet surfaces, string = the simulated ribbon (430 vertices), arms = IK joint_q (drawn, not colliders).
 hand-hand : left link vertices inside right link meshes and vice versa (winding-number signed distance), all links incl. fc
 arm-other : arm links (link4, link5, wrist, flange; commanded) vs every link of the other side
 hand-string: string ribbon vertices inside any link mesh (depth), and smallest ribbon-to-link distance
 hand-table: lowest hand / arm vertex above the table top z = 0 (negative = below)
   python audit.py <root> <run> [--every 1] [--np 16] [--json out.json]"""
import os, sys, argparse, json
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
ap = argparse.ArgumentParser(); ap.add_argument("root"); ap.add_argument("run"); ap.add_argument("--every", type=int, default=1); ap.add_argument("--np", type=int, default=16)
ap.add_argument("--json", default=None); ap.add_argument("--t0", type=float, default=0.0)
a = ap.parse_args()
RUN = None


def init():
    global RUN, G, pc, Q, MESH
    from ccio import Run
    from geo import Geo
    import pencheck
    pc = pencheck
    RUN = Run(a.root, a.run); G = Geo(); Q = np.load(os.path.join(RUN.M, "motion.npz"))["joint_q"].astype(float)


def frame(s):
    x = RUN.x(s) * 100.0; out = {}
    links = RUN.links
    V = {ln: x[L["idx"]] for ln, L in links.items()}
    bb = {ln: (v.min(0), v.max(0)) for ln, v in V.items()}
    meshes = {}
    def M(ln):
        if ln not in meshes: meshes[ln] = pc.make_mesh(V[ln], pc.orient(V[ln], links[ln]["F"]))
        return meshes[ln]
    # hand-hand
    hh = (0.0, "", ""); Ls = [l for l in links if links[l]["side"] == "left"]; Rs = [l for l in links if links[l]["side"] == "right"]; gap = (1.0, "", "")
    for A in Ls:
        for B in Rs:
            (la, ha), (lb, hb) = bb[A], bb[B]
            if np.any(la > hb + 1.0) or np.any(lb > ha + 1.0): continue
            d = min(pc.signed_dist(M(B), V[A], 1.0).min(), pc.signed_dist(M(A), V[B], 1.0).min())
            if -d > hh[0]: hh = (float(-d), A, B)
            if d < gap[0]: gap = (float(d), A, B)
    out["hand_hand_mm"] = (hh[0] * 10, hh[1], hh[2]); out["hand_gap_mm"] = (gap[0] * 10, gap[1], gap[2])
    # string
    P = x[:2 * RUN.n]; plo, phi = P.min(0) - 0.3, P.max(0) + 0.3; hs = (0.0, ""); near = (9.0, "")
    for ln in links:
        lo, hi = bb[ln]
        if np.any(lo > phi) or np.any(plo > hi): continue
        sel = np.all((P > lo - 0.3) & (P < hi + 0.3), 1)
        if not sel.any(): continue
        d = pc.signed_dist(M(ln), P[sel], 1.0)
        if -d.min() > hs[0]: hs = (float(-d.min()), ln)
        if d.min() < near[0]: near = (float(d.min()), ln)
    out["string_in_link_mm"] = (hs[0] * 10, hs[1]); out["string_min_dist_mm"] = (near[0] * 10, near[1])
    # table
    zmin = min(v[:, 2].min() for v in V.values()); out["hand_min_z_mm"] = float(zmin * 10)
    # arms (commanded, drawn) vs the other side's links (solver geometry) and the table
    f = min(s // RUN.sub, len(Q) - 1); fk = G.fk(Q[f]); arm = (0.0, "", ""); azmin = 1e9
    for key in G.links:
        if key[1] not in ("link4", "link5", "hand_wrist", "hand_flange"): continue
        W = G.world(fk, key); azmin = min(azmin, W[:, 2].min()); lo, hi = W.min(0), W.max(0)
        for ln in links:
            if links[ln]["side"] == key[0]: continue
            l2, h2 = bb[ln]
            if np.any(lo > h2 + 0.05) or np.any(l2 > hi + 0.05): continue
            d = min(pc.signed_dist(M(ln), W, 1.0).min(), G.sd_points(fk, key, V[ln], 1.0).min())
            if -d > arm[0]: arm = (float(-d), key[0] + "_" + key[1], ln)
    out["arm_other_mm"] = (arm[0] * 10, arm[1], arm[2]); out["arm_min_z_mm"] = float(azmin * 10)
    return s, out


if __name__ == "__main__":
    from multiprocessing import Pool
    from ccio import Run
    r0 = Run(a.root, a.run); steps = [s for s in r0.steps if s * r0.dt >= a.t0][::a.every]
    with Pool(a.np, initializer=init) as pool: R = sorted(pool.map(frame, steps, chunksize=2))
    dt = r0.dt
    def worst(key, idx=0):
        i = int(np.argmax([o[key][idx] if isinstance(o[key], (list, tuple)) else o[key] for _, o in R])); return R[i]
    print("%s: %d saved frames audited (t %.2f..%.2f s)" % (a.run, len(R), R[0][0] * dt, R[-1][0] * dt))
    for key, lab in (("hand_hand_mm", "hand-hand penetration"), ("string_in_link_mm", "string inside a link"), ("arm_other_mm", "arm (drawn) into other side")):
        s, o = worst(key); v = o[key]; nbad = sum(1 for _, oo in R if oo[key][0] > 0.5)
        print("  %-30s worst %.3f mm at step %d (t %.2f s) %s | frames > 0.5 mm: %d" % (lab, v[0], s, s * dt, v[1:], nbad))
    g_ = min(R, key=lambda t: t[1]["hand_gap_mm"][0]); print("  %-30s %.3f mm at step %d (t %.2f s) %s" % ("smallest left-right link gap", g_[1]["hand_gap_mm"][0], g_[0], g_[0] * dt, g_[1]["hand_gap_mm"][1:]))
    s = min(R, key=lambda t: t[1]["string_min_dist_mm"][0]); print("  %-30s %.3f mm at step %d (%s)" % ("smallest string-link distance", s[1]["string_min_dist_mm"][0], s[0], s[1]["string_min_dist_mm"][1]))
    zh = min(R, key=lambda t: t[1]["hand_min_z_mm"]); za = min(R, key=lambda t: t[1]["arm_min_z_mm"])
    print("  lowest hand vertex %.1f mm above the table (step %d); lowest drawn arm vertex (link4 on) %.1f mm" % (zh[1]["hand_min_z_mm"], zh[0], za[1]["arm_min_z_mm"]))
    if a.json: json.dump([dict(step=s, t=s * dt, **o) for s, o in R], open(a.json, "w"))
