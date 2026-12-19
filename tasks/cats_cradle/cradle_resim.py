"""Re-simulation copy of a cat's cradle run (fd1 / g3c) with ONLY the hand-hand interpenetration removed.
The two kinematic hands do not collide with each other in the solver, and the commanded paths let the left ring finger pass
through the right middle/index fingers (up to 7.7 mm) and the right middle through the left ring (4 mm). The middle and ring
fingers never come within 1 cm of the string, so this script curls them (MCP/PIP/DIP towards a fist, c in [0,1]) only where
the hands would overlap, smoothly in time, keeping them >= --str-clear from the original run's string; everything else
(motion of every other joint, string, force-controlled links, solver settings) is the original's. Optional --index-clear:
also move the LEFT hand away from the right hand where the commanded left index would be inside it (g3c only).
Reads cats_cradle/ (--root) read-only; writes render_audit/cats_cradle/sim/{assets,configs}/<name> ($SW_OUT/render_audit/cats_cradle/sim).
   python cradle_resim.py --src fd1 --name fd1r
   python cradle_resim.py --src g3c --name g3cr --prev fd1r"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, subprocess, sys, glob
import numpy as np
from scipy.spatial import ConvexHull
import trimesh
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
ap = argparse.ArgumentParser(); ap.add_argument("--src", required=True); ap.add_argument("--name", required=True); ap.add_argument("--prev", default=None, help="re-simulated previous run (in sim/) to continue from")
ap.add_argument("--tol", type=float, default=0.02, help="cm overlap allowed"); ap.add_argument("--str-clear", type=float, default=0.3, help="cm")
ap.add_argument("--dilate", type=float, default=0.3, help="s"); ap.add_argument("--index-clear", type=float, default=0.0, help="cm clearance of the left index from the right hand (0: off)")
ap.add_argument("--root", default=SP.out("cats_cradle", make=False), help="where --src lives"); ap.add_argument("--np", type=int, default=16); ap.add_argument("--dry", action="store_true"); ap.add_argument("--q", default=None, help="use this joint_q (.npy) instead of the curl schedule")
a = ap.parse_args()
W = a.root; OUT = SP.out("render_audit", "cats_cradle", "sim")
for _d in ("assets", "configs"): os.makedirs(os.path.join(OUT, _d), exist_ok=True)   # (existed in the original layout)
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "ik")] + [SP.COMMON]   # fc_util
import warp as wp; wp.config.quiet = True
from robot_scene import YamSharpaBench
from yam_kin import ArmKin, Point, Posture
import fc_util
bench = YamSharpaBench(device="cpu", with_table=False); KIN = {s: ArmKin(bench, s) for s in ("left", "right")}
meta = _sw.load_json("%s/assets/%s/meta.json" % (W, a.src)); A1 = meta["args"]; A1 = eval(A1) if isinstance(A1, str) else A1
M = meta["motion"]; Z = dict(np.load(M + "/motion.npz", allow_pickle=True)); Q = Z["joint_q"].astype(float); K = len(Q); sub = A1["sub"]; dt = A1["dt"]; mu = A1["mu"]
hm = _sw.load_json(M + "/hand_meta.json"); LK = hm["links"]
def lo(p):
    V, F = [], []
    for l in open(p):
        if l.startswith("v "): V.append(l.split()[1:4])
        elif l.startswith("f "): F.append([int(t.split("/")[0]) - 1 for t in l.split()[1:4]])
    return np.array(V, float), np.array(F, int)
KF = {s: np.load(M + "/hand_%s_kf.npy" % s, mmap_mode="r") for s in ("left", "right")}
FH = {s: lo(M + "/hand_%s.obj" % s)[1] for s in ("left", "right")}
LF = {s: {ln: FH[s][np.all((FH[s] >= p) & (FH[s] < q), 1)] - p for ln, (p, q) in LK[s].items()} for s in LK}
srun = "%s/runs/%s" % (W, a.src); n_str = meta["n"]
NSF = ("middle", "ring"); CURL = {"MCP_FE": 1.35, "PIP": 1.55, "DIP": 1.15}
FING = [("left", "middle"), ("left", "ring"), ("right", "middle"), ("right", "ring")]
def q_curl(q, cv):
    q = q.copy()
    for (side, f), c in zip(FING, cv):
        if c <= 0: continue
        base = 0 if side == "left" else 28
        for jn, tgt in CURL.items():
            i = base + KIN[side].jidx["%s_%s" % (f, jn)]; q[i] += c * (tgt - q[i])
    return q
def hull(V):
    try: return ConvexHull(V).equations
    except Exception: return None
def hdepth(P, H):
    if H is None: return 0.0
    m = (P @ H[:, :3].T + H[:, 3]).max(1); return float(max(0.0, -m.min()))
def geom(f):
    return {(s, ln): np.asarray(KF[s][f][p:q], float) * 100.0 for s in LK for ln, (p, q) in LK[s].items()}
def curled(G, q, cv):
    qn = q_curl(q, cv); out = {}
    for side in ("left", "right"):
        base = 0 if side == "left" else 28; k = KIN[side]
        if not any(c > 0 for (sd, _), c in zip(FING, cv) if sd == side): continue
        fo = k.fk(q[base:base + 28]); fn = k.fk(qn[base:base + 28])
        for (sd, ln), V in G.items():
            if sd != side or not any(("%s_%s_" % (side, f)) in ln for (s2, f), c in zip(FING, cv) if s2 == side and c > 0): continue
            b = k.b(ln[len(side) + 1:]); Rr = fn.R[b] @ fo.R[b].T; pr = fn.p[b] - Rr @ fo.p[b]; out[(sd, ln)] = V @ Rr.T + pr
    return out
fing_of = lambda k: next((i for i, (sd, f) in enumerate(FING) if k[0] == sd and ("%s_%s_" % (sd, f)) in k[1]), -1)
def overlap(G, H, only=None):
    w = (0.0, "")
    for kl, Vl in G.items():
        if kl[0] != "left": continue
        for kr, Vr in G.items():
            if kr[0] != "right": continue
            if only is not None and not (only(kl) or only(kr)): continue
            if np.any(Vl.max(0) < Vr.min(0)) or np.any(Vl.min(0) > Vr.max(0)): continue
            d = max(hdepth(Vl, H.get(kr)), hdepth(Vr, H.get(kl)))
            if d > w[0]: w = (d, "%s|%s" % (kl[1], kr[1]))
    return w
def string_at(f):
    p = "%s/x_%d.npy" % (srun, max(10, f * sub))
    if not os.path.exists(p): return None
    return np.load(p)[:2 * n_str] * 100.0
def sdist(G, keys, xs):
    d = 9.0
    for k in keys:
        V = G[k]; ins = np.all((xs > V.min(0) - 1.0) & (xs < V.max(0) + 1.0), 1)
        if ins.any(): d = min(d, float(trimesh.proximity.closest_point(trimesh.Trimesh(V, LF[k[0]][k[1]], process=False), xs[ins])[1].min()))
    return d
isNS = lambda k: any("_%s_" % f in k[1] for f in NSF)
def stage1(f):
    """per finger: the smallest curl that takes that finger out of the other hand (others unchanged) and keeps it off the string."""
    G = geom(f); H = {k: hull(V) for k, V in G.items()}; w0 = overlap(G, H, only=isNS); need = np.zeros(4)
    if w0[0] <= a.tol: return f, w0, need
    xs = string_at(f)
    bad = set()
    for kl, Vl in G.items():
        for kr, Vr in G.items():
            if kl[0] == kr[0] or not (isNS(kl) or isNS(kr)) or np.any(Vl.max(0) < Vr.min(0)) or np.any(Vl.min(0) > Vr.max(0)): continue
            if max(hdepth(Vl, H.get(kr)), hdepth(Vr, H.get(kl))) > a.tol: bad.add((kl, kr))
    groups = {}
    for kl, kr in bad:
        groups.setdefault(tuple(sorted({fing_of(kl), fing_of(kr)} - {-1})), []).append((kl, kr))
    for fs, pairs in groups.items():
        best = None
        for i in fs:
            for c in np.linspace(0.1, 1, 10):
                cv = np.zeros(4); cv[i] = c; G2 = dict(G); H2 = dict(H)
                for k, V in curled(G, Q[f], cv).items(): G2[k] = V; H2[k] = hull(V)
                ok = all(max(hdepth(G2[p], H2.get(q_)), hdepth(G2[q_], H2.get(p))) <= a.tol for p, q_ in pairs)
                ok = ok and overlap(G2, H2, only=lambda k: fing_of(k) == i)[0] <= a.tol
                if ok and (xs is None or sdist(G2, [k for k in G2 if fing_of(k) == i], xs) >= a.str_clear):
                    if best is None or c < best[1]: best = (i, c)
                    break
        if best is None: best = (fs[0], 1.0)
        need[best[0]] = max(need[best[0]], best[1])
    return f, w0, need
def stage2(args):
    f, cv = args; G = geom(f)
    if np.any(cv > 0): G.update(curled(G, Q[f], cv))
    H = {k: hull(V) for k, V in G.items()}; xs = string_at(f)
    return f, overlap(G, H), overlap(G, H, only=isNS), (sdist(G, [k for k in G if isNS(k)], xs) if xs is not None else 9.0)
if __name__ == "__main__":
    from multiprocessing import Pool
    if a.q is not None:
        Qn = np.load(a.q); assert Qn.shape == Q.shape; cs = np.zeros((K, 4)); print("joint_q from %s: max change %.3f rad on %d keyframes" % (a.q, np.abs(Qn - Q).max(), (np.abs(Qn - Q).max(1) > 1e-9).sum()))
    else:
        with Pool(a.np) as pool: S1 = sorted(pool.map(stage1, range(K), chunksize=4))
        c = np.array([s[2] for s in S1]); w0 = np.array([s[1][0] for s in S1]); fps = 1.0 / (sub * dt)
        print("per-finger raw need (max): %s, keyframes needing: %s" % (np.round(c.max(0), 2), (c > 0).sum(0)), flush=True)
        print("%s: %d keyframes; middle/ring hand-hand overlap > %.1f mm in %d (max %.2f mm, %s)" % (a.src, K, a.tol * 10, (w0 > a.tol).sum(), w0.max() * 10, S1[int(w0.argmax())][1][1]), flush=True)
        win = int(round(a.dilate * fps)); ker = np.hanning(2 * win + 3); ker /= ker.sum()
        def schedule(c):
            cs = c.copy()
            for i in range(K): cs[i] = c[max(0, i - win):i + win + 1].max(0)
            for j in range(4): cs[:, j] = np.maximum(np.convolve(np.pad(cs[:, j], win + 1, mode="edge"), ker, mode="same")[win + 1:-win - 1], c[:, j])
            return np.clip(cs, 0, 1)
        for rnd in range(6):
            cs = schedule(c)
            with Pool(a.np) as pool: S2 = sorted(pool.map(stage2, [(f, cs[f]) for f in range(K)], chunksize=4), key=lambda t: t[0])
            wa = np.array([s_[1][0] for s_ in S2]); wn = np.array([s_[2][0] for s_ in S2]); sd = np.array([s_[3] for s_ in S2])
            badf = np.where((wn > a.tol) | (sd < a.str_clear))[0]
            print("round %d: curl max %s, frames with a curl %s; middle/ring overlap max %.2f mm (%d keyframes > tol); any hand-hand max %.2f mm at %d (%s); curled fingers to string min %.2f mm"
                  % (rnd, np.round(cs.max(0), 2), (cs > 0).sum(0), wn.max() * 10, (wn > a.tol).sum(), wa.max() * 10, int(wa.argmax()), S2[int(wa.argmax())][1][1], sd.min() * 10), flush=True)
            if len(badf) == 0: break
            for f in badf:                                   # raise the finger(s) of the offending pair at that keyframe, or lower if it touches the string
                pair = S2[f][2][1].split("|") if wn[f] > a.tol else []
                for ln in pair:
                    i = fing_of(("left" if ln.startswith("left") else "right", ln))
                    if i >= 0: c[f, i] = min(1.0, cs[f, i] + 0.1)
                if sd[f] < a.str_clear: c[f] = np.maximum(c[f] - 0.1, 0) * (c[f] > 0)
        Qn = np.stack([q_curl(Q[f], cs[f]) for f in range(K)])
    np.save("%s/assets/%s_curl.npy" % (OUT, a.name), cs)
    if a.dry: raise SystemExit(0)
    adir = os.path.join(OUT, "assets", a.name); dm = os.path.join(adir, "motion"); os.makedirs(dm, exist_ok=True)
    def fk(q): bench.joint_q[:] = q; return np.asarray(bench._fk()).copy()
    Z2 = dict(Z); Z2["joint_q"] = Qn; Z2["body_q"] = np.stack([fk(q) for q in Qn]).astype(np.float32)
    np.savez_compressed(os.path.join(dm, "motion.npz"), **Z2)
    subprocess.run([sys.executable, os.path.join(FEM, "tool", "bake_hand_motion.py"), "--motion", os.path.join(dm, "motion.npz"), "--out", dm], check=True, stdout=subprocess.DEVNULL)
    for s in ("left", "right"):
        assert np.load(os.path.join(dm, "hand_%s_kf.npy" % s), mmap_mode="r").shape == KF[s].shape, "re-bake changed the hand mesh"
        kn = np.load(os.path.join(dm, "hand_%s_kf.npy" % s), mmap_mode="r")
        moved = np.abs(np.asarray(kn) - np.asarray(KF[s])).max(axis=(0, 2)); print("  %s hand: %d of %d collider vertices moved (max %.2f mm)" % (s, (moved > 1e-7).sum(), len(moved), moved.max() * 1e3))
    cfg = _sw.load_json("%s/configs/%s.json" % (W, a.src))
    cfg["bodies"] = [b for b in cfg["bodies"] if b["name"] == "string"]; cfg["springs"] = []; cfg["materials"] = {"string": cfg["materials"]["string"]}
    cfg["colliders"] = [{"name": "hand_" + s, "type": "tri", "file": os.path.join(dm, "hand_%s.obj" % s), "thickness": 0.0, "friction": mu, "scale": [1, 1, 1], "rotation": [0, 0, 0],
                         "translation": [0, 0, 0], "motion": {"type": "keyframes", "file": os.path.join(dm, "hand_%s_kf.npy" % s), "substeps": sub}} for s in ("left", "right")]
    cfg["contact_table"] = {"exclude": [], "friction": [["string", c_["name"], mu] for c_ in cfg["colliders"]]}
    fc_util.install(cfg, __import__("pathlib").Path(dm), sub, 8.0, mu)
    cfg["simulation"]["output_dir"] = os.path.join(OUT, "runs", a.name)
    x_orig_start = np.load("%s/assets/%s/x_start.npy" % (W, a.src))
    if a.prev is None:
        xs0 = fc_util.start_state(cfg, x_orig_start[:2 * n_str])
    else:
        pcfg = _sw.load_json(os.path.join(OUT, "configs", a.prev + ".json")); pm = _sw.load_json(os.path.join(OUT, "assets", a.prev, "meta.json"))
        files = sorted(glob.glob(os.path.join(OUT, "runs", a.prev, "x_*.npy")), key=lambda p: int(re.search(r"x_(\d+)", p).group(1))); x_full = np.load(files[-1]).astype(np.float64)
        ov = fc_util.carried_links(pcfg, os.path.join(pm["motion"], "fc", "compliant_meta.json"), x_full, cfg)
        xs0 = fc_util.start_state(cfg, x_full[:2 * n_str], ov)
    np.save(os.path.join(adir, "x_start.npy"), xs0); cfg["simulation"]["restart"] = {"step": 1, "positions": os.path.join(adir, "x_start.npy")}
    json.dump(cfg, open(os.path.join(OUT, "configs", a.name + ".json"), "w"), indent=1)
    m2 = dict(meta); m2["motion"] = dm; m2["resim_of"] = a.src; m2["prev"] = a.prev or meta.get("prev"); m2["curl"] = cs.tolist()
    json.dump(m2, open(os.path.join(adir, "meta.json"), "w"))
    # what differs from the original scene file
    oc = _sw.load_json("%s/configs/%s.json" % (W, a.src))
    def flat(d, p=""):
        if isinstance(d, dict): return {k2: v2 for k, v in d.items() for k2, v2 in flat(v, p + "/" + str(k)).items()}
        if isinstance(d, list) and len(d) < 50: return {k2: v2 for i, v in enumerate(d) for k2, v2 in flat(v, p + "[%d]" % i).items()}
        return {p: json.dumps(d)[:200]}
    fo, fn_ = flat(oc), flat(cfg); diff = [k for k in set(fo) | set(fn_) if fo.get(k) != fn_.get(k) and not any(t in str(fo.get(k, "")) + str(fn_.get(k, "")) for t in ("/assets/", "/runs/"))]
    print("config keys differing from the original other than file paths: %d %s" % (len(diff), sorted(diff)[:20]))
    print("  springs %d vs %d, bodies %d vs %d, colliders %d vs %d, exclude %d vs %d" % (len(cfg["springs"]), len(oc["springs"]), len(cfg["bodies"]), len(oc["bodies"]), len(cfg["colliders"]), len(oc["colliders"]), len(cfg["contact_table"]["exclude"]), len(oc["contact_table"]["exclude"])))
    print(json.dumps(dict(config=os.path.join(OUT, "configs", a.name + ".json"), frames=cfg["simulation"]["frames"])))
