#!/usr/bin/env python
"""cradle_open copy (2026-12-01) of render_audit/cats_cradle/render_cradle_fix.py: runs may be given as <root>:<run> (fd1r in
render_audit/cats_cradle/sim, the new second pick in cradle_open); output to cradle_open/renders. Original header follows.
RENDER-AUDIT FIX (2026-12-01) of cats_cradle/tools/render_cradle.py (the original is untouched; inputs are read-only).
Three-view video of cat's cradle runs (fd1 -> g3c, or their re-simulated copies fd1r -> g3cr under render_audit/cats_cradle/sim)
drawing exactly what the solver simulated:
  * every rigid hand link as its kinematic collider mesh (hand_<side>_rest vertices from x_<step>.npy, one mesh per link,
    /hand/<link>), the 12 force-controlled finger links (thumb PP+tip, index MP+tip, pinky MP+tip) as their simulated envelope
    surfaces (orange, /fc/<link>); the original drew the commanded Sharpa meshes instead (up to 32 mm off the simulated links);
  * the string as a 1.2 mm tube (the simulated string is a 1.5 mm ribbon with 0.2 mm contact thickness; the original 2.8 mm
    tube sank up to 4 mm into the fingers), its centre line pushed out of every drawn link so it rests on the surfaces;
  * arms from the IK joints (not colliders); robot hand shapes hidden (they are drawn from the solver geometry above).
  python render_cradle_fix.py <out> <run> [<run> ...] [--root DIR] [--frames 0,200 | --stride 2] [--out-dir DIR]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
from pathlib import Path
import numpy as np, trimesh
from scipy.spatial import ConvexHull
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM; HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot")]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog
import imageio.v2 as iio
import warp as wp
from newton.viewer import ViewerGL
from PIL import Image
from robot_scene import YamSharpaBench

ap = argparse.ArgumentParser()
ap.add_argument("out"); ap.add_argument("runs", nargs="+"); ap.add_argument("--root", default=SP.out("cats_cradle", make=False)); ap.add_argument("--out-dir", default=SP.out("cradle_open", "renders", make=False))
ap.add_argument("--frames", default=None, help="comma list of global frames: PNGs only"); ap.add_argument("--stride", type=int, default=1)
ap.add_argument("--panel", type=int, nargs=2, default=[640, 340]); ap.add_argument("--ss", type=int, default=2); ap.add_argument("--iso-size", type=int, nargs=2, default=[1280, 680])
ap.add_argument("--near", type=float, default=5.0); ap.add_argument("--radius", type=float, default=0.06, help="cm, drawn string radius")
ap.add_argument("--note", default="drawn as simulated: string (FEM)  |  orange = 12 force-controlled finger links (cap 8 N), grey = rigid hand colliders  |  arms: IK, not colliders")
ap.add_argument("--cam-dz", type=float, default=0.0, help="cm added to every camera position / target height"); ap.add_argument("--probe", action="store_true"); ap.add_argument("--title", default="open loop (scripted)  ·  YAM + SHARPA  ·  cat's cradle, opening A")
a = ap.parse_args()
root = Path(a.root)
def lo(p):
    V, F = [], []
    for l in open(p):
        if l.startswith("v "): V.append(l.split()[1:4])
        elif l.startswith("f "): F.append([int(t.split("/")[0]) - 1 for t in l.split()[1:4]])
    return np.array(V, float), np.array(F, int)
def nverts(b):
    f = b["file"]
    if f.endswith(".obj"): return sum(1 for l in open(f) if l.startswith("v "))
    L = open(f).read().split("\n"); i = L.index("$Nodes"); h = L[i + 1].split(); return int(h[1]) if len(h) == 4 else int(h[0])
RUNS = {}; seq = []; t0 = 0.0
RROOT = {}
for rr in a.runs:
    rt_, r = (rr.split(":", 1) if ":" in rr else (str(root), rr)); RROOT[r] = Path(rt_)
a.runs = [rr.split(":", 1)[-1] for rr in a.runs]
for r in a.runs:
    root = RROOT[r]
    m = json.loads((root / "assets" / r / "meta.json").read_text()); A = m["args"]; A = eval(A) if isinstance(A, str) else A
    n = m["n"]; M = m["motion"]; Q = np.load(Path(M) / "motion.npz")["joint_q"]; sub, dt = int(A["sub"]), float(A["dt"])
    cfg = _sw.load_json(root / "runs" / r / "resolved_config.json"); off = {}; o = 0
    for b in cfg["bodies"] + cfg["colliders"]: off[b["name"]] = (o, nverts(b)); o += off[b["name"]][1]
    hm = _sw.load_json(Path(M) / "hand_meta.json"); fm = _sw.load_json(Path(M) / "fc" / "compliant_meta.json")
    meshes = []                                                           # (name, vertex indices into x, faces, colour)
    for side in ("left", "right"):
        V, F = lo(Path(M) / ("hand_%s.obj" % side)); links = hm["links"][side]; drop = np.zeros(len(V), bool)
        for nm, g in fm["links"].items():
            if g["side"] == side:
                for p_ in g["parts"]: drop[links[p_][0]:links[p_][1]] = True
        keep = ~drop; rm = -np.ones(len(V), np.int64); rm[keep] = np.arange(keep.sum()); Fr = rm[F[np.all(keep[F], axis=1)]]
        used = np.unique(Fr); kidx = np.where(keep)[0][used]; lab = np.empty(len(V), object)
        for ln, (p_, q_) in links.items(): lab[p_:q_] = ln
        lab = lab[kidx]; Vr, Frest = lo([c["file"] for c in cfg["colliders"] if c["name"] == "hand_" + side][0]); s0, nn = off["hand_" + side]; assert nn == len(Vr) == len(kidx)
        for ln in dict.fromkeys(lab.tolist()):
            mk = lab == ln; fl = Frest[np.all(mk[Frest], axis=1)]
            if len(fl): vi = np.unique(fl); re_ = -np.ones(nn, np.int64); re_[vi] = np.arange(len(vi)); meshes.append(("/hand/" + ln, s0 + vi, re_[fl], (0.20, 0.20, 0.22) if "elastomer" in ln else (0.86, 0.87, 0.89)))
    for nm, g in fm["links"].items():
        P0, S = lo(g["surface"]); s0, nn = off[g["body"]]; assert nn == len(P0); vi = np.unique(S); re_ = -np.ones(nn, np.int64); re_[vi] = np.arange(len(vi))
        meshes.append(("/fc/" + nm, s0 + vi, re_[S], (0.95, 0.45, 0.10)))
    RUNS[r] = dict(n=n, meshes=meshes)
    steps = sorted(int(g.group(1)) for g in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(root / "runs" / r)) if g)
    for s in steps:
        if s % sub == 0 and s // sub < len(Q): seq.append((r, s, Q[s // sub], t0 + s * dt, n))
    t0 = seq[-1][3]
fps = 1.0 / (dt * sub); print("%d frames, %.1f s, %.0f fps" % (len(seq), t0, fps), flush=True)
WMESH = {r: [(nm, vi, wp.array(fl.astype(np.int32).flatten(), dtype=wp.int32), fl, col) for nm, vi, fl, col in R_["meshes"]] for r, R_ in RUNS.items()}
cams = [{"name": "FRONT", "pos": [0.0, 105.0, 44.0], "target": [0.0, 26.0, 33.0], "fov": 30.0},
        {"name": "ROBOT SIDE", "pos": [0.0, -38.0, 62.0], "target": [0.0, 26.0, 32.0], "fov": 36.0},
        {"name": "OVER", "pos": [0.0, 30.0, 118.0], "target": [0.0, 27.0, 30.0], "fov": 32.0}]
for cam in cams: cam["pos"][2] += a.cam_dz; cam["target"][2] += a.cam_dz          # cradle_open: scene height offset
NS = 10; ang = np.arange(NS) * 2 * np.pi / NS; RT = a.radius


def tube(c):
    n = len(c); tan = np.roll(c, -1, 0) - np.roll(c, 1, 0); tan /= np.maximum(np.linalg.norm(tan, axis=1, keepdims=True), 1e-9)
    u = np.cross(tan, [0.0, 1.0, 0.0]); bad = np.linalg.norm(u, axis=1) < 0.2; u[bad] = np.cross(tan[bad], [1.0, 0.0, 0.0]); u /= np.linalg.norm(u, axis=1, keepdims=True); v = np.cross(tan, u)
    V = (c[:, None] + RT * (np.cos(ang)[None, :, None] * u[:, None] + np.sin(ang)[None, :, None] * v[:, None])).reshape(-1, 3)
    i = np.arange(n)[:, None]; j = np.arange(NS)[None]; i2 = (i + 1) % n; j2 = (j + 1) % NS
    F = np.concatenate([np.stack([i * NS + j, i2 * NS + j, i2 * NS + j2], -1).reshape(-1, 3), np.stack([i * NS + j, i2 * NS + j2, i * NS + j2], -1).reshape(-1, 3)])
    return wp.array(V.astype(np.float32), dtype=wp.vec3), wp.array(F.astype(np.int32).flatten(), dtype=wp.int32)


def push_out(c, X, ms):
    """move centre-line points so the tube of radius RT does not cut any drawn link (closest point + convex hull exit)."""
    sink = 0.0
    for it in range(3):
        moved = 0.0
        for nm, vi, _, fl, _ in ms:
            V = X[vi]; lo_, hi_ = V.min(0) - RT - 0.05, V.max(0) + RT + 0.05; sel = np.where(np.all((c > lo_) & (c < hi_), 1))[0]
            if not len(sel): continue
            q, d, _ = trimesh.proximity.closest_point(trimesh.Trimesh(V, fl, process=False), c[sel])
            # cradle_open: no convex-hull "inside" test (it flags points in the links' concave pockets and lifted the drawn
            # string by up to 2.5 mm). tubecheck.py verified with winding numbers that the simulated centre line is outside
            # every link in every frame (>= 0.25 mm), so the closest-point distance is the true distance and the tube is
            # lifted only by RT - d (<= 0.35 mm) where it would touch a surface.
            E = None; inside = np.zeros(len(sel), bool)
            for k, i in enumerate(sel):
                if not inside[k] and d[k] >= RT: continue
                if it == 0: sink = max(sink, RT + d[k] if inside[k] else RT - d[k])
                v = c[i] - q[k]; L = np.linalg.norm(v)
                if inside[k] or L < 1e-9:
                    j = int(np.argmax(c[i] @ E[:, :3].T + E[:, 3])); c[i] = q[k] + RT * E[j, :3]
                else: c[i] = q[k] + v / L * RT
                moved = max(moved, RT - min(L, RT))
        if moved < 1e-4: break
    return c, sink


disable_distance_fog()
pw, ph = a.panel; vw, vh = a.iso_size
bench = YamSharpaBench(with_table=False)
HAND = set(); [HAND.update(_sw.load_json(Path(json.loads((RROOT[r] / "assets" / r / "meta.json").read_text())["motion"]) / "hand_meta.json")["links"][sd].keys()) for r in a.runs for sd in ("left", "right")]
_fl = bench.model.shape_flags.numpy(); _sb = bench.model.shape_body.numpy(); _lb = [str(v).split("/")[-1] for v in bench.body_labels]
for _i, _b in enumerate(_sb):
    if _b >= 0 and _lb[_b] in HAND: _fl[_i] = 0
bench.model.shape_flags.assign(_fl)
viewer = ViewerGL(width=vw * a.ss, height=vh * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c["name"] for c in cams]


SINKS = []
def render(k):
    r, s, q, t, n = seq[k]; bench.joint_q[:] = q; bench._fk()
    X = np.load(RROOT[r] / "runs" / r / ("x_%d.npy" % s)).astype(np.float64) * 100.0; ms = WMESH[r]
    c = 0.5 * (X[:n] + X[n:2 * n]); c, sink = push_out(c, X, ms); SINKS.append(sink); V, F = tube(c); L = np.linalg.norm(np.roll(c, -1, 0) - c, axis=1).sum()
    views = []
    for cam in cams:
        viewer.set_camera(*look_at(cam["pos"], cam["target"])); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = a.near
        viewer.begin_frame(t); viewer.log_state(bench.state)
        for nm, vi, fw, _, col in ms: viewer.log_mesh(nm, wp.array(X[vi].astype(np.float32), dtype=wp.vec3), fw, color=col, roughness=0.6, backface_culling=False)
        viewer.log_mesh("/string", V, F, color=(0.95, 0.78, 0.10), roughness=0.6, backface_culling=False); viewer.end_frame()
        views.append(Image.fromarray(read_frame_gl(viewer)).resize((vw, vh), Image.LANCZOS))
    comp = lay.compose([v.resize((pw, ph), Image.LANCZOS) for v in views], names, a.title, "t = %5.2f s   |   run %s step %d" % (t, r, s), a.note, "loop length %.1f cm" % L)
    return comp, views


if a.probe:
    m_ = float(np.asarray(render(0)[1][0]).mean()); print("probe: EGL_DEVICE=%s mean pixel %.2f" % (os.environ.get("EGL_DEVICE"), m_), flush=True); viewer.close(); sys.exit(0 if m_ > 1.0 else 3)
out = Path(a.out_dir) / a.out; out.mkdir(parents=True, exist_ok=True)
if a.frames:
    for k in [int(s) for s in a.frames.split(",")]:
        k = min(k, len(seq) - 1); comp, views = render(k); comp.save(out / ("tri_%04d.png" % k))
        for nme, v in zip(names, views): v.save(out / ("%s_%04d.png" % (nme.replace(" ", "_"), k)))
        print("frame", k, flush=True)
else:
    wr = lambda p: iio.get_writer(str(p), fps=fps / a.stride, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    w = wr(out / (a.out + ".mp4")); iso = {nme: wr(out / ("%s_%s.mp4" % (a.out, nme.replace(" ", "_")))) for nme in names}; todo = list(range(0, len(seq), a.stride))
    for i, k in enumerate(todo):
        comp, views = render(k); w.append_data(np.asarray(comp))
        for nme, v in zip(names, views): iso[nme].append_data(np.asarray(v))
        if i % 100 == 0: print("frame %d/%d" % (i, len(todo)), flush=True)
    w.close(); [x.close() for x in iso.values()]; print("wrote", out / (a.out + ".mp4"))
if SINKS: print("string tube r %.1f mm: before push-out it would sink up to %.2f mm into a drawn link (frames > 0.1 mm: %d of %d); drawn tube rests on the surfaces" % (RT * 10, max(SINKS) * 10, sum(1 for v in SINKS if v > 0.01), len(SINKS)), flush=True)
viewer.close()
