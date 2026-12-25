"""Per-keyframe re-posing of the middle/ring fingers (no string contact) that removes hand-hand overlap: Powell search over
(MCP_FE, MCP_AA, PIP, DIP) offsets of the involved fingers, warm-started from the previous keyframe, with a string-clearance
penalty; then temporal smoothing and verification. Writes sim/assets/<name>_nsq.npy (joint_q with the re-posed fingers).
   python ns_opt.py --src fd1 --name fd1r"""
import sys, os, argparse, numpy as np
from scipy.optimize import minimize
ARGV = sys.argv; sys.argv = [ARGV[0], "--src", ARGV[ARGV.index("--src") + 1], "--name", ARGV[ARGV.index("--name") + 1]] + (["--root", ARGV[ARGV.index("--root") + 1]] if "--root" in ARGV else [])
import cradle_resim as cr
sys.argv = ARGV
ap = argparse.ArgumentParser(); ap.add_argument("--src", required=True); ap.add_argument("--name", required=True); ap.add_argument("--tol", type=float, default=0.02)
ap.add_argument("--root", default=None); ap.add_argument("--clear", type=float, default=0.05, help="cm target clearance"); ap.add_argument("--str-clear", type=float, default=0.3); ap.add_argument("--win", type=float, default=0.3)
a = ap.parse_args()
FING = cr.FING; JN = ("MCP_FE", "MCP_AA", "PIP", "DIP")
def jidx(i):
    side, f = FING[i]; base = 0 if side == "left" else 28; return [base + cr.KIN[side].jidx["%s_%s" % (f, j)] for j in JN]
LO = {i: np.array([cr.KIN[FING[i][0]].lo[j % 28] for j in jidx(i)]) for i in range(4)}; HI = {i: np.array([cr.KIN[FING[i][0]].hi[j % 28] for j in jidx(i)]) for i in range(4)}
def links_of(i): side, f = FING[i]; return [k for k in cr.LK[side] if k.startswith("%s_%s_" % (side, f))]
def moved(G, q0, q1, i):
    side = FING[i][0]; base = 0 if side == "left" else 28; k = cr.KIN[side]; fo = k.fk(q0[base:base + 28]); fn = k.fk(q1[base:base + 28]); out = {}
    for ln in links_of(i):
        b = k.b(ln[len(side) + 1:]); Rr = fn.R[b] @ fo.R[b].T; pr = fn.p[b] - Rr @ fo.p[b]; out[(side, ln)] = G[(side, ln)] @ Rr.T + pr
    return out
def depth_pairs(G, H, keys):
    tot, mx = 0.0, 0.0
    for kk in keys:
        V = G[kk]
        for k2, V2 in G.items():
            if k2[0] == kk[0] or np.any(V.max(0) + 0.2 < V2.min(0)) or np.any(V.min(0) - 0.2 > V2.max(0)): continue
            d = max(cr.hdepth(V, H.get(k2)), cr.hdepth(V2, H.get(kk)))
            # clearance margin: grow by inflating via offset of hull planes
            if H.get(k2) is not None:
                m = (V @ H[k2][:, :3].T + H[k2][:, 3]).max(1).min(); d = max(d, a.clear - m)
            tot += max(d, 0.0) ** 2; mx = max(mx, d)
    return tot, mx
def frame_geom(f): G = cr.geom(f); return G, {k: cr.hull(V) for k, V in G.items()}
def involved(G, H):
    inv = set()
    for kk, V in G.items():
        i = cr.fing_of(kk)
        for k2, V2 in G.items():
            if k2[0] == kk[0] or np.any(V.max(0) < V2.min(0)) or np.any(V.min(0) > V2.max(0)): continue
            if max(cr.hdepth(V, H.get(k2)), cr.hdepth(V2, H.get(kk))) > a.tol:
                for x in (cr.fing_of(kk), cr.fing_of(k2)):
                    if x >= 0: inv.add(x)
    return sorted(inv)
K = cr.K; Q = cr.Q; fps = 1.0 / (cr.sub * cr.dt)
need = np.zeros(K, bool); INV = {}
for f in range(K):
    G, H = frame_geom(f); iv = involved(G, H)
    if iv: need[f] = True; INV[f] = iv
print("%d keyframes need re-posing; fingers involved: %s" % (need.sum(), sorted({i for v in INV.values() for i in v})), flush=True)
W = int(round(a.win * fps)); act = np.zeros(K, bool)
for f in np.where(need)[0]: act[max(0, f - W):f + W + 1] = True
fings = sorted({i for v in INV.values() for i in v})
D = np.zeros((K, 4, 4))                    # joint offsets per keyframe, finger, joint
prev = np.zeros((4, 4))
for f in range(K):
    if not act[f]: prev = np.zeros((4, 4)); continue
    G, H = frame_geom(f); xs = cr.string_at(f)
    def apply(dv):
        q1 = Q[f].copy(); G2 = dict(G); H2 = dict(H); keys = []
        for n, i in enumerate(fings):
            q1[jidx(i)] = np.clip(Q[f][jidx(i)] + dv[4 * n:4 * n + 4], LO[i] + 0.02, HI[i] - 0.02)
        for i in fings:
            for kk, V in moved(G, Q[f], q1, i).items(): G2[kk] = V; H2[kk] = cr.hull(V); keys.append(kk)
        return q1, G2, H2, keys
    def cost(dv):
        q1, G2, H2, keys = apply(dv); tot, mx = depth_pairs(G2, H2, keys)
        pen = 0.0
        if xs is not None and np.abs(dv).max() > 1e-6:
            sd = cr.sdist(G2, keys, xs); pen = max(0.0, a.str_clear - sd) ** 2 * 100
        return 1e3 * tot + pen + 0.02 * np.sum(dv ** 2) + 0.2 * np.sum((dv - prev[fings].ravel()) ** 2)
    x0 = prev[fings].ravel()
    r = minimize(cost, x0, method="Powell", options={"xtol": 1e-3, "ftol": 1e-6, "maxfev": 600})
    prev = np.zeros((4, 4)); prev[fings] = r.x.reshape(-1, 4); D[f] = prev
    if f % 10 == 0 or need[f]: q1, G2, H2, keys = apply(r.x); print("kf %d need %d cost %.4g max depth %.2f mm dq %s" % (f, need[f], r.fun, depth_pairs(G2, H2, keys)[1] * 10, np.round(r.x, 2)), flush=True)
# temporal smoothing of the offsets
ker = np.hanning(2 * W // 2 + 3); ker /= ker.sum()
Ds = D.copy().reshape(K, -1)
for j in range(Ds.shape[1]): Ds[:, j] = np.convolve(np.pad(Ds[:, j], len(ker) // 2, mode="edge"), ker, mode="same")[len(ker) // 2:-(len(ker) // 2)]
Ds = Ds.reshape(K, 4, 4); Qn = Q.copy()
for f in range(K):
    for i in range(4): Qn[f, jidx(i)] = np.clip(Q[f, jidx(i)] + Ds[f, i], LO[i] + 0.02, HI[i] - 0.02)
# verify
mx = np.zeros(K); sdm = np.full(K, 9.0)
for f in range(K):
    G, H = frame_geom(f); keys = []
    for i in range(4):
        if np.abs(Qn[f, jidx(i)] - Q[f, jidx(i)]).max() > 1e-6:
            for kk, V in moved(G, Q[f], Qn[f], i).items(): G[kk] = V; H[kk] = cr.hull(V); keys.append(kk)
    mx[f] = cr.overlap(G, H)[0]
    xs = cr.string_at(f)
    if keys and xs is not None: sdm[f] = cr.sdist(G, keys, xs)
print("verified: hand-hand overlap max %.2f mm (keyframes > %.1f mm: %d); re-posed fingers to the original string min %.2f mm; max joint change %.2f rad"
      % (mx.max() * 10, a.tol * 10, (mx > a.tol).sum(), sdm.min() * 10, np.abs(Qn - Q).max()), flush=True)
for f in np.argsort(-mx)[:5]: print("   kf %d overlap %.2f mm" % (f, mx[f] * 10))
np.save(os.path.join(cr.OUT, "assets", a.name + "_nsq.npy"), Qn); np.save(os.path.join(cr.OUT, "assets", a.name + "_nsq_overlap.npy"), mx)
