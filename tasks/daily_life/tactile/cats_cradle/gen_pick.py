#!/usr/bin/env python
"""(H1b: the slanted "across" orientation, pinky hooks; see the path section.)  Cat's cradle with the real hands, step H1: a closed loop of string hung on the two Sharpa hands' thumbs and little
fingers, the hands (prescribed colliders, baked from an IK'd arm motion) moving apart until it is taut.

  python gen_hang.py --name g0 [--a0 18 --stretch 0.003 ...]

The hands: fingers forward (+y), palms facing each other, leaning back --tilt deg; thumb and little finger held forward
of the other fingers as two posts. The string starts as a rounded rectangle in the plane through the two posts, clear
of every link; no string vertex is prescribed. Rig frame, z up; lengths in cm on the command line, metres in the files.
"""
import argparse, json, os, subprocess, sys
from pathlib import Path
import numpy as np

from pathlib import Path as _Path
import sys as _sys
_sys.path.insert(0, str(_Path(__file__).resolve().parents[4]))
from String_World import paths as SP
FEM = SP.FEM
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "ik")]
ap = argparse.ArgumentParser()
ap.add_argument("--name", default="g0"); ap.add_argument("--root", default=SP.out("cats_cradle", make=False), help="assets/, configs/, runs/ of this stage (default $SW_OUT/cats_cradle; the original was a separate cats_cradle/ workspace)")
ap.add_argument("--a0", type=float, default=5.0); ap.add_argument("--a1", type=float, default=8.0)
ap.add_argument("--bow", type=float, default=2.0, help="cm the first palmar strand bows out from the palm"); ap.add_argument("--ring", type=float, default=1.7, help="cm, radius of the first path round the thumb")
ap.add_argument("--stretch", type=float, default=0.003); ap.add_argument("--y", type=float, default=36.0); ap.add_argument("--z", type=float, default=30.0)
ap.add_argument("--tilt", type=float, default=45.0)
ap.add_argument("--set", nargs="*", default="pinky_MCP_FE=0.3 pinky_PIP=1.5 pinky_DIP=1.3 index_MCP_FE=-0.15 middle_MCP_FE=-0.15 ring_MCP_FE=-0.15 thumb_CMC_AA=-0.33".split())
ap.add_argument("--fold", nargs="*", default="index_PIP=1.5 index_DIP=0.5 middle_PIP=1.7 middle_DIP=1.2 ring_PIP=1.7 ring_DIP=1.2".split(), help="finger joints set after the IK (the arm is solved with --set)")
ap.add_argument("--ref", default="g2c", help="finished hang run with the same arm pose: where the left palmar strand is")
ap.add_argument("--depth", type=float, default=1.3, help="cm the hook is behind the strand"); ap.add_argument("--lead", type=float, default=4.6, help="cm the hook starts on the fingertip side"); ap.add_argument("--out", type=float, default=5.0)
ap.add_argument("--tp", nargs=5, type=float, default=[3.6, 5.2, 6.0, 7.0, 9.5], help="s: leave, in front, at depth, engaged, back home")
ap.add_argument("--pull", type=float, default=3.0, help="cm the hook draws the strand back (0: all the way home)")
ap.add_argument("--dip", type=float, default=1.5, help="cm each hand comes in before the pick (slack)"); ap.add_argument("--td", nargs=2, type=float, default=[3.3, 4.5]); ap.add_argument("--ref-t", type=float, default=6.0, help="s, the time in --ref when the hands are dipped")
ap.add_argument("--dz", nargs=2, type=float, default=[-5.5, 3.0], help="cm, range of the picking hand's height change searched")
ap.add_argument("--move", nargs=3, type=float, default=None, help="test: the right hand just goes to this offset (cm) and back")
ap.add_argument("--lopen", nargs="*", default=[], help="left-hand finger joints during the window --tlo (e.g. the thumb opened to lift the palmar strand)")
ap.add_argument("--tlo", nargs=4, type=float, default=[4.8, 5.8, 1e3, 1e3 + 1], help="s: left hand starts / ends changing to --lopen, starts / ends going back")
ap.add_argument("--rest-len", type=float, default=0.0, help="cm, the loop's rest length if shorter than its first path (an elastic loop, started stretched)")
ap.add_argument("--curl", nargs="*", default=[], help="right-hand finger joints reached during --hold after the index is engaged (the hook closes round the strand)")
ap.add_argument("--hold", type=float, default=0.0, help="s the right hand waits, engaged, before drawing back")
ap.add_argument("--fc", type=float, default=0.0, help="N: force cap of the finger links that touch the string (0: rigid hands)")
ap.add_argument("--check", action="store_true", help="stop after the placement report")
ap.add_argument("--clear", type=float, default=0.45, help="cm between the string's first path and the posts")
ap.add_argument("--round", type=float, default=1.0, help="cm, the first path's corner radius")
ap.add_argument("--t0", type=float, default=0.6); ap.add_argument("--t1", type=float, default=3.0); ap.add_argument("--t-end", type=float, default=10.5)
ap.add_argument("--width", type=float, default=0.0015); ap.add_argument("--thick", type=float, default=0.0015); ap.add_argument("--seg", type=float, default=0.004)
ap.add_argument("--E", type=float, default=1e7); ap.add_argument("--k-bend", type=float, default=2e-5); ap.add_argument("--rho", type=float, default=3000.0)
ap.add_argument("--mu", type=float, default=0.5); ap.add_argument("--mu-self", type=float, default=0.3)
ap.add_argument("--dt", type=float, default=0.002); ap.add_argument("--sub", type=int, default=10)
ap.add_argument("--pcg-tol", type=float, default=1e-4); ap.add_argument("--save-every", type=int, default=10)
a = ap.parse_args()
root = Path(a.root); adir = root / "assets" / a.name; adir.mkdir(parents=True, exist_ok=True)

import warp as wp
wp.config.quiet = True
from robot_scene import YamSharpaBench
from yam_kin import ArmKin, Point, Axis, Posture
from hand_points import FINGER_TIP, TIP_DIR, PAD_N

bench = YamSharpaBench(device="cpu", with_table=False)
kins = {s: ArmKin(bench, s) for s in ("left", "right")}


def solve(half, prev=None, dR=(0.0, 0.0, 0.0)):
    """Both hands' joints with the middle fingertips at (+-half, y, z)."""
    q = np.zeros(56); worst = 0.0
    for h, s in enumerate(("left", "right")):
        k = kins[s]; sx = -1.0 if s == "left" else 1.0
        q0 = k.home()
        for jn, i in k.jidx.items():
            if not jn.startswith("arm"): q0[i] = 0.0
        for kv in a.set:
            jn, v = kv.split("="); q0[k.jidx[jn]] = float(np.clip(float(v), k.lo[k.jidx[jn]] + 0.02, k.hi[k.jidx[jn]] - 0.02))
        if prev is not None: q0[:6] = prev[28 * h:28 * h + 6]
        t = np.radians(a.tilt); up = (-sx * np.cos(t), np.sin(t), 0.0); face = (-sx * np.sin(t), -np.cos(t), 0.0)
        off = dR if s == "right" else (0.0, 0.0, 0.0)
        terms = [Point("middle_DP", FINGER_TIP, (sx * half + off[0], a.y + off[1], a.z + off[2])), Axis("middle_DP", TIP_DIR, up, w=1.0), Axis("middle_DP", PAD_N, face, w=1.0), Posture(q0, 0.003)]
        sols = [so for so in k.solve_multi(q0, k.ARM, terms, n_starts=48 if prev is None else 6, seed=2) if so.pos_err < 0.05]
        if not sols: raise SystemExit("%s hand cannot reach half = %.1f cm" % (s, half))
        so = max(sols, key=lambda o: min(o.limit_margin, 0.6) - 0.5 * o.cost) if prev is None else min(sols, key=lambda o: np.abs(o.q[:6] - q0[:6]).max())
        qq = so.q.copy()
        for kv in (a.fold if s == "right" else []):
            jn, v = kv.split("="); qq[k.jidx[jn]] = float(np.clip(float(v), k.lo[k.jidx[jn]] + 0.02, k.hi[k.jidx[jn]] - 0.02))
        q[28 * h:28 * h + 28] = qq; worst = max(worst, so.pos_err)
    return q, worst


def fk(q):
    bench.joint_q[:] = q; return np.asarray(bench._fk()).copy()


def bake(q_frames, sub):
    bq = np.stack([fk(q) for q in q_frames]).astype(np.float32)
    names = ["left_" + n for n in kins["left"].joint_names] + ["right_" + n for n in kins["right"].joint_names]
    d = adir / sub; d.mkdir(exist_ok=True)
    np.savez_compressed(d / "motion.npz", joint_q=np.stack(q_frames), fps=50.0, phase_names=np.array(["all"]), phase_start=np.array([0]), phase_end=np.array([len(q_frames) - 1]),
                        joint_names=np.array(names), body_q=bq, body_names=np.array(bench.body_labels), scene=json.dumps(dict(options=vars(a))))
    subprocess.run([sys.executable, os.path.join(FEM, "tool", "bake_hand_motion.py"), "--motion", str(d / "motion.npz"), "--out", str(d)], check=True, stdout=subprocess.DEVNULL)
    return d


# ---------------------------------------------------------------- the hands at the start, and the string's first path
q_a0, e0 = solve(a.a0); d0 = bake([q_a0, q_a0], "start")
meta_h = json.loads((d0 / "hand_meta.json").read_text())
VL = np.load(d0 / "hand_left_kf.npy")[0].astype(float); VR = np.load(d0 / "hand_right_kf.npy")[0].astype(float)
lk = meta_h["links"]["right"]
def cen(l): i0, i1 = lk["right_" + l]; return VR[i0:i1].mean(0)
R = a.ring / 100.0
pt = cen("thumb_PP"); ax_t = cen("thumb_DP") - cen("thumb_MC"); ax_t /= np.linalg.norm(ax_t)             # the station on the thumb, and its axis
e_back = np.array([1.0, 0, 0]) - ax_t[0] * ax_t; e_back /= np.linalg.norm(e_back); e_front = np.cross(ax_t, e_back); e_front *= np.sign(e_front[1])
mpc = cen("pinky_MP"); crook = 0.5 * (cen("pinky_PP") + cen("pinky_DP")); crook = crook + 0.005 * (crook - mpc) / np.linalg.norm(crook - mpc)
i0, i1 = lk["right_pinky_MP"]; zp0, zp1 = VR[i0:i1, 2].min(), VR[i0:i1, 2].max()
ring = [pt + R * (np.sin(w_) * e_back - np.cos(w_) * e_front) for w_ in np.radians([0, 45, 90, 135, 180])]   # rear (-y), back (+x), front (+y)
top = np.array([crook[0], crook[1], zp1 + 0.012]); t_ = np.radians(a.tilt); face = np.array([-np.sin(t_), -np.cos(t_), 0.0])
right = ring + [0.5 * (ring[-1] + top) + a.bow / 100.0 * face, top, np.array([crook[0], crook[1], zp0 - 0.006]), np.array([crook[0] - 0.03, crook[1], zp0 - 0.009])]
mir = np.array([-1.0, 1.0, 1.0]); way = np.array(right + [p * mir for p in right[::-1]])
for _ in range(3):                                                                  # Chaikin: round the corners
    nxt = np.roll(way, -1, 0); way = np.stack([0.75 * way + 0.25 * nxt, 0.25 * way + 0.75 * nxt], 1).reshape(-1, 3)
poly = np.vstack([way, way[:1]]); sg = np.linalg.norm(np.diff(poly, axis=0), axis=1); s = np.concatenate([[0], np.cumsum(sg)]); length = float(s[-1])
n = int(round(length / a.seg)); si = np.arange(n) * length / n; ctr = np.stack([np.interp(si, s, poly[:, j]) for j in range(3)], 1)
from scipy.spatial import cKDTree
names_v = {}
for side, VV in (("left", VL), ("right", VR)):
    for l, (i0, i1) in meta_h["links"][side].items(): names_v[l] = VV[i0:i1]
print("thumb station %s cm, pinky crook %s cm (pinky z %.1f..%.1f)" % (np.round(pt * 100, 1), np.round(crook * 100, 1), zp0 * 100, zp1 * 100))
near = sorted(((cKDTree(P).query(ctr)[0].min(), l) for l, P in names_v.items()))[:8]
print("first path: length %.2f cm, %d segments; nearest links (mm): %s" % (length * 100, n, ", ".join("%s %.1f" % (l, d_ * 1000) for d_, l in near)), flush=True)
tan = np.roll(ctr, -1, 0) - np.roll(ctr, 1, 0); tan /= np.linalg.norm(tan, axis=1)[:, None]
w = np.zeros_like(ctr); w0 = np.cross(tan[0], [0, 0, 1.0]); w[0] = w0 / np.linalg.norm(w0)
for i in range(1, n):                                                               # parallel transport, then spread the closing twist
    v = w[i - 1] - (w[i - 1] @ tan[i]) * tan[i]; w[i] = v / np.linalg.norm(v)
v = w[-1] - (w[-1] @ tan[0]) * tan[0]; v /= np.linalg.norm(v); tw = np.arctan2(np.cross(v, w[0]) @ tan[0], v @ w[0])
for i in range(n):
    ang = tw * i / n; w[i] = np.cos(ang) * w[i] + np.sin(ang) * np.cross(tan[i], w[i])
V = np.vstack([ctr - 0.5 * a.width * w, ctr + 0.5 * a.width * w]); F = []
for i in range(n):
    j = (i + 1) % n
    F += [[i, j, n + j], [i, n + j, n + i]]
with open(adir / "string.obj", "w") as f:
    for v_ in V: f.write("v %.7f %.7f %.7f\n" % tuple(v_))
    for t_ in F: f.write("f %d %d %d\n" % tuple(np.array(t_) + 1))
restart = None
if a.rest_len > 0:
    V_start = V.astype(np.float64).copy(); sc = a.rest_len / 100.0 / length; cc = ctr.mean(0); cr = cc + sc * (ctr - cc); Vr = np.vstack([cr - 0.5 * a.width * w, cr + 0.5 * a.width * w])
    with open(adir / "string.obj", "w") as f:
        for v_ in Vr: f.write("v %.7f %.7f %.7f\n" % tuple(v_))
        for t_ in F: f.write("f %d %d %d\n" % tuple(np.array(t_) + 1))
    restart = {"step": 1, "positions": str(adir / "x_start.npy")}
    print("elastic loop: rest length %.1f cm, starts stretched by %.0f %% (tension about %.2f N)" % (a.rest_len, (1 / sc - 1) * 100, a.E * a.width * a.thick * (1 / sc - 1)), flush=True)
d = np.zeros(3); nrm = np.zeros(3); pT = pt; pP = crook

# ---------------------------------------------------------------- the motion: open, then the right hand's hooked index picks the left palmar strand
def mj(u):
    u = np.clip(u, 0, 1); return u * u * u * (10 - 15 * u + 6 * u * u)


a_pk = a.a1 - a.dip; q_a1, _ = solve(a_pk, q_a0)
def lopen(q, w):
    q = q.copy()
    for kv in a.lopen:
        jn, v = kv.split("="); i = kins["left"].jidx[jn]; q[i] += w * (float(v) - q[i])
    return q
q_a1o = lopen(q_a1, 1.0); d1 = bake([q_a1o, q_a1o], "end")
m1 = json.loads((d1 / "hand_meta.json").read_text())["links"]; HL = np.load(d1 / "hand_left_kf.npy")[0].astype(float); HR = np.load(d1 / "hand_right_kf.npy")[0].astype(float)
def rc(l): i0, i1 = m1["right"]["right_" + l]; return HR[i0:i1]
hook = np.vstack([rc("index_MP"), rc("index_DP"), rc("index_elastomer")]); Hc = hook.mean(0); cdir = rc("index_DP").mean(0) - rc("index_MP").mean(0); cdir[2] = 0; cdir /= np.linalg.norm(cdir)
t_ = np.radians(a.tilt); nL = np.array([np.sin(t_), -np.cos(t_), 0.0]); fL = np.array([np.cos(t_), np.sin(t_), 0.0])        # the left palm's normal, the left fingers' direction
rmeta = json.loads((root / "assets" / a.ref / "meta.json").read_text()); xr = np.load(root / "runs" / a.ref / ("x_%d.npy" % (int(round(a.ref_t / rmeta["args"]["dt"])))))
cr = 0.5 * (xr[:rmeta["n"]] + xr[rmeta["n"]:2 * rmeta["n"]]); il = lambda l: HL[m1["left"]["left_" + l][0]:m1["left"]["left_" + l][1]]
zt = il("thumb_PP")[:, 2].min(); zpk = il("pinky_MP")[:, 2].max(); strand = cr[(cr[:, 0] < -0.03) & (cr[:, 2] > zpk + 0.003) & (cr[:, 2] < zt)]
from scipy.spatial import cKDTree
tl = cKDTree(HL); ts = cKDTree(strand); idx = np.concatenate([np.arange(*m1["right"][l]) for l in m1["right"] if "index" in l]); oth = np.setdiff1d(np.arange(len(HR)), idx)
def offsets(depth, dz):
    S = strand[np.argmin(np.abs(strand[:, 2] - (Hc[2] + dz)))]; De = (S - depth / 100 * nL) - Hc; De[2] = dz
    D1 = De + a.lead / 100 * fL; return S, D1 + a.out / 100 * nL, D1, De
def clear(D):
    P = HR + D; dl = tl.query(P)[0]; ds = ts.query(P)[0]; return dl[idx].min(), dl[oth].min(), ds[idx].min(), ds[oth].min()
best = None
for depth in np.arange(0.4, 2.61, 0.2):
    for dz in np.arange(a.dz[0], a.dz[1] + 0.01, 0.5) / 100:
        S, D0, D1, De = offsets(depth, dz); ce = clear(De); c1 = clear(D1); c0 = clear(D0)
        behind = ((HR[idx] + De - S) @ nL < -0.002).sum()                           # index vertices behind the strand when engaged
        score = min(ce[0], ce[1], ce[3], c1[0], c1[1], c1[3], c0[0], c0[1]) if behind > 150 else -1.0
        if best is None or score > best[0]: best = (score, depth, dz, behind)
print("hook: centre %s cm, pointing %s; best placement: depth %.1f cm, height offset %.1f cm, worst clearance %.1f mm, %d index vertices behind the strand"
      % (np.round(Hc * 100, 1), np.round(cdir, 2), best[1], best[2] * 100, best[0] * 1e3, best[3]), flush=True)
S, D0, D1, De = offsets(best[1], best[2])
wp_ = [np.zeros(3), D0, D1, De, De + np.array([a.pull / 100, 0, 0]) if a.pull > 0 else np.zeros(3)]; tp = list(a.tp)
for nm, D in (("in front", D0), ("at depth", D1), ("engaged", De)):
    print("  %-9s offset %s cm: to the left hand: index %.1f mm, rest %.1f mm; to the strand: index %.1f mm, rest %.1f mm" % ((nm, np.round(D * 100, 1)) + tuple(v * 1e3 for v in clear(D))), flush=True)
lnk = np.empty(len(HL), dtype=object)
for l, (i0, i1) in m1["left"].items(): lnk[i0:i1] = l[5:]
dd, jj = tl.query(HR[idx] + De); od = np.argsort(dd)[:400]; print("  engaged index is nearest to left links:", {l: "%.1f mm" % (dd[od][lnk[jj[od]] == l].min() * 1e3) for l in sorted(set(lnk[jj[od]]))}, flush=True)
if a.check: raise SystemExit(0)
if a.move is not None: Dm = np.array(a.move) / 100.0; wp_ = [np.zeros(3), Dm, Dm, Dm, np.zeros(3)]
if a.hold > 0: wp_ = wp_[:4] + [wp_[3]] + wp_[4:]; tp = tp[:4] + [tp[3] + a.hold] + tp[4:]
NS = len(wp_) - 1

frames = int(round(a.t_end / a.dt)); K = frames // a.sub + 1; tk = np.arange(K) * a.sub * a.dt
half_k = a.a0 + (a.a1 - a.a0) * mj((tk - a.t0) / (a.t1 - a.t0)) - a.dip * mj((tk - a.td[0]) / (a.td[1] - a.td[0]))
dR = np.zeros((K, 3))
for j in range(NS):
    u = mj((tk - tp[j]) / (tp[j + 1] - tp[j]))[:, None]; m_ = (tk >= tp[j]) & (tk <= tp[j + 1]); dR[m_] = (wp_[j] + u * (wp_[j + 1] - wp_[j]))[m_]
# IK at knots: the opening, then every ~1 cm of the right hand's path
kn = [(a.a0 + (a.a1 - a.a0) * f, np.zeros(3)) for f in np.linspace(0, 1, 5)] + [(a.a1 - a.dip * f, np.zeros(3)) for f in np.linspace(0, 1, 4)[1:]]
for j in range(NS):
    nseg = max(2, int(np.ceil(np.linalg.norm(wp_[j + 1] - wp_[j]) / 0.01)))
    kn += [(a_pk, wp_[j] + f * (wp_[j + 1] - wp_[j])) for f in np.linspace(0, 1, nseg + 1)[1:]]
qk = [q_a0]; errs = [e0]
for h_, D in kn[1:]:
    q_, e_ = solve(h_, qk[-1], tuple(D * 100)); qk.append(q_); errs.append(e_)
qk = np.array(qk); sk = np.concatenate([[0], np.cumsum([abs(kn[i + 1][0] - kn[i][0]) / 100 + np.linalg.norm(kn[i + 1][1] - kn[i][1]) for i in range(len(kn) - 1)])])
print("IK: %d knots, worst position error %.2e, largest joint change between knots %.3f rad" % (len(kn), max(errs), np.abs(np.diff(qk, axis=0)).max()), flush=True)
pathlen = np.concatenate([[0], np.cumsum(np.abs(np.diff(half_k)) / 100 + np.linalg.norm(np.diff(dR, axis=0), axis=1))])
q_frames = [np.array([np.interp(s_, sk, qk[:, j]) for j in range(56)]) for s_ in pathlen]
wlo = mj((tk - a.tlo[0]) / (a.tlo[1] - a.tlo[0])) - mj((tk - a.tlo[2]) / (a.tlo[3] - a.tlo[2]))
q_frames = [lopen(q, w) for q, w in zip(q_frames, wlo)]
if a.curl and a.hold > 0:
    wc = mj((tk - a.tp[3]) / a.hold)
    for q, w_ in zip(q_frames, wc):
        for kv in a.curl:
            jn, v = kv.split("="); i = 28 + kins["right"].jidx[jn]; q[i] += w_ * (float(v) - q[i])
dm = bake(q_frames, "motion")
kfL = np.load(dm / "hand_left_kf.npy"); kfR = np.load(dm / "hand_right_kf.npy")
assert len(kfL) == K, (len(kfL), K)
colliders = [{"name": "hand_" + s, "type": "tri", "file": str(dm / ("hand_%s.obj" % s)), "thickness": 0.0, "friction": a.mu, "scale": [1, 1, 1], "rotation": [0, 0, 0],
              "translation": [0, 0, 0], "motion": {"type": "keyframes", "file": str(dm / ("hand_%s_kf.npy" % s)), "substeps": a.sub}} for s in ("left", "right")]

nu = 0.3
cfg = {
    "simulation": {"dt": a.dt, "frames": frames, "gravity": [0, 0, -9.81], "output_dir": str(root / "runs" / a.name), "save_bgeo": False, "save_npy": True,
                   "save_every": a.save_every, "checkpoint_every": 0, "abort_after_capped_steps": 5},
    "materials": {"string": {"model": "cloth_stvk", "mu_mem": a.E * a.thick / (2 * (1 + nu)), "nu": nu, "density": a.rho, "thickness": a.thick, "k_bend": a.k_bend}},
    "bodies": [{"name": "string", "type": "cloth", "file": str(adir / "string.obj"), "material": "string", "move_to_origin": False, "scale": [1, 1, 1],
                "rotation": [0, 0, 0], "translation": [0, 0, 0], "initial_velocity": [0, 0, 0], "thickness": 2e-4, "friction": a.mu_self,
                "self_collision": True, "dirichlet": []}],
    "colliders": colliders,
    "planes": [{"point": [0, 0, 0], "normal": [0, 0, 1], "friction": 0.5}],
    "contact_table": {"exclude": [], "friction": [["string", c_["name"], a.mu] for c_ in colliders]},
    "contact": {"enable": True, "d_hat": 0.0002, "epsilon": 0.001, "K_min": 2, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01,
                "mu_mode": "diag_max", "mu_scale": 0.1, "alpha_lower_bound": 1e-06,
                "stall": {"iters": 50, "alpha": 0.0001, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
                "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5},
                "inversion_free": "off", "self_collision_default": False, "friction": {"enable": True, "eps_v": 1e-4, "normal_force": "paper"},
                "drop_parallel_edge_pairs": False, "mu_max": 0.03},
    "newton": {"inner_max_iters": 4, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12, "batched": True},
               "early_accept_velocity_tol": 0.0, "increment_velocity_tol": 0.0005},
    "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": a.pcg_tol, "max_iters": 10000, "check_interval": 8, "graph": True,
                      "fused": True, "fused_max_rows": 65536, "rigid_coarse": True},
    "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True, "debug_check_penetration": False},
}
if a.fc > 0:
    from String_World.harness.fem import fc_util; fc_util.install(cfg, dm, a.sub, a.fc, a.mu)
if restart or a.fc > 0:
    from String_World.harness.fem import fc_util; np.save(adir / "x_start.npy", fc_util.start_state(cfg, V_start if restart else V)); cfg["simulation"]["restart"] = {"step": 1, "positions": str(adir / "x_start.npy")}
(root / "configs").mkdir(exist_ok=True); (root / "configs" / (a.name + ".json")).write_text(json.dumps(cfg, indent=1))
meta = dict(kind="pick", dR=dR.tolist(), args=vars(a), n=n, length=length, t=tk.tolist(), half=half_k.tolist(), motion=str(dm), pT=pT.tolist(), pP=pP.tolist(), d=d.tolist(), nrm=nrm.tolist())
(adir / "meta.json").write_text(json.dumps(meta))
print(json.dumps(dict(config=str(root / "configs" / (a.name + ".json")), verts=2 * n, length_cm=round(length * 100, 2), a1=round(a.a1, 3), frames=frames)))
