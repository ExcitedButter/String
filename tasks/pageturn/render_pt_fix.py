#!/usr/bin/env python
"""[render_audit FIXED copy of pageturn/render_pt.py: the robot's IK copies of the force-controlled links are hidden (fixdraw.Hider) and the
simulated envelope bodies are drawn instead (magenta; before, the real link meshes were moved rigidly to the simulated pose). Outputs only
under render_audit/pageturn/.]
Tri-view video of a page-turn episode (closed loop or open-loop control) with the whole robot and a strip of the tactile signals and the
policy's decisions. The three force-controlled fingertip links are drawn at their SIMULATED poses (the robot model's links are moved there).
  python render_pt.py --name pt-c1 [--every 4] [--frames 500,1500,...(steps)] [--pre pt-eD]
Round 2b: the strip is pt_strip.Strip (one quantity per row, left-finger loads on a log axis, probe inset). --pre <run>: the episode is a
--branch continuation of <run>; frames, signals and decisions before the branch point are taken from <run> (the same hidden start)."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
_CODE = os.path.dirname(os.path.abspath(__file__))                            # this task's code (pg_common, pt_strip)
sys.path.insert(0, os.path.join(_CODE, "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
HERE = SP.out(os.environ.get("SW_PAGETURN_DIR", "pageturn"), make=False)                                         # task output directory holding runs/<name> (read only)
OUTD = SP.out("render_audit", "pageturn")                                     # render_audit/pageturn
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [_CODE, SP.COMMON]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image, ImageDraw, ImageFont      # noqa: E402
import pg_common as C                            # noqa: E402
from String_World.FEM.extensions.bimanual import compliant_hand                            # noqa: E402
import pt_strip                                  # noqa: E402
import fixdraw                                   # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True); ap.add_argument("--out", default=None); ap.add_argument("--every", type=int, default=4); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2)
ap.add_argument("--frames", default=None); ap.add_argument("--title", default=None); ap.add_argument("--pre", default=None)
ap.add_argument("--flex", action="store_true", help="re-solve the finger joints of each force-controlled finger so the drawn finger meets its simulated tip body (render-side; the simulated colliders stayed at the commanded pose)")
a = ap.parse_args()
RUN = os.path.join(HERE, "runs", a.name); sim = os.path.join(RUN, "sim"); ep = _sw.load_json(os.path.join(RUN, "episode.json")); args = ep["args"]; out = a.out or os.path.join(OUTD, a.name + "_fix.mp4")
dt, se = ep["dt"], ep["save_every"]; PH = ep["phases"]
lst = lambda d: sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(d)) if m)
SRC = {}
if a.pre:
    psim = os.path.join(HERE, "runs", a.pre, "sim"); pep = _sw.load_json(os.path.join(HERE, "runs", a.pre, "episode.json")); b0 = ep["runner"]["log"][0]["start"]
    steps = [q for q in lst(psim) if q < b0] + [q for q in lst(sim) if q >= b0]; SRC = {q: psim for q in steps if q < b0}; TB = b0 * dt
else: steps = lst(sim)
flat = lambda F: wp.array(np.asarray(F).astype(np.int32).flatten(), dtype=wp.int32)
NP, NV = len(C.NAMES), C.NV; Fp = [flat(C.page_mesh(nm)[1]) for nm in C.NAMES]
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z:
    Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"]); bnames = [str(n).split("/")[-1] for n in z["body_names"]]
meta = _sw.load_json(ep["meta_file"]); x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64); links = []; off = NP * NV
for nm, g in meta["links"].items():                # the simulated envelope body of each force-controlled link (its vertex block, its surface)
    P0, SF = compliant_hand.load_obj(g["surface"]); first = int(np.argmin(np.linalg.norm(x0 - np.array(g["anchors"][0]), axis=1))); k = int(np.argmin(np.linalg.norm(P0 - np.array(g["anchors"][0]), axis=1)))
    links.append((nm, first - k, g["n_vertices"], flat(SF)))
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
HIDE = fixdraw.Hider(bench, fixdraw.Hider.compliant_parts(ep["meta_file"]))   # the IK copies of the force-controlled links are not drawn
FLEX = fixdraw.TipFixer(bench, ep["meta_file"], x0, Q[0]) if a.flex else None
Vb, Fb = compliant_hand.load_obj(os.path.join(RUN, "scene", "book.obj")); block = (wp.array((Vb * 100).astype(np.float32), dtype=wp.vec3), flat(Fb))
bx, by, bz = C.XS * 100, (C.Y0 + C.PH / 2) * 100, C.HB * 100
cams = [{"name": "ROBOT (front)", "pos": [0.0, -52.0, 60.0], "target": [bx + 4, by - 4, bz + 4.0], "fov": 40.0},
        {"name": "CLOSE-UP (from behind the book, low)", "pos": [bx + 9.0, by + 34.0, bz + 9.0], "target": [bx + 1.0, by, bz + 3.0], "fov": 32.0},
        {"name": "FROM ABOVE", "pos": [bx, by - 12.0, bz + 62.0], "target": [bx, by, bz], "fov": 30.0}]
disable_distance_fog(); pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c["name"] for c in cams]
COL = {nm: ((0.93, 0.90, 0.80) if i % 2 == 0 else (0.86, 0.83, 0.74)) for i, nm in enumerate(C.NAMES)}; COL[C.NAMES[C.TOP]] = (0.95, 0.45, 0.10); COL[C.NAMES[C.TOP - 1]] = (0.45, 0.65, 0.95)
bench.joint_q[:] = Q[0]; bq0 = np.asarray(bench._fk()).copy()

# ---------------------------------------------------------------- the tactile strip (pt_strip.py)
sgz = dict(np.load(os.path.join(RUN, "signals.npz"))); EVS = ep["events"]
if a.pre:
    pz = dict(np.load(os.path.join(HERE, "runs", a.pre, "signals.npz"))); keep = pz["right_index_tip__t"] <= TB + 1e-9
    for k in list(sgz):
        if k.startswith("tare_"): continue
        L = k.split("__")[0]; m_ = pz[L + "__t"] <= TB + 1e-9; sgz[k] = np.concatenate([pz[k][m_], sgz[k]], 0)
    EVS = [e for e in pep["events"] if e["t"] <= TB + 1e-9 and e["kind"] != "end"] + EVS
t_end = steps[-1] * dt
STRIP = pt_strip.Strip(pt_strip.signals(sgz), EVS, PH, ep["fps"], args, t_end); SH = STRIP.H
def strip(t): return STRIP.frame(t)


def phase_at(f):
    for nm, f0, f1 in PH:
        if f0 <= f <= f1: return nm
    return "-"


def quat_mul_R(R, q):
    M = R @ C.quat_R(q); w = np.sqrt(max(0.0, 1 + M[0, 0] + M[1, 1] + M[2, 2])) / 2
    if w > 1e-6: return np.array([(M[2, 1] - M[1, 2]) / (4 * w), (M[0, 2] - M[2, 0]) / (4 * w), (M[1, 0] - M[0, 1]) / (4 * w), w])
    i = int(np.argmax(np.diag(M))); j, k = (i + 1) % 3, (i + 2) % 3; s = np.sqrt(max(1e-12, 1 + M[i, i] - M[j, j] - M[k, k])) * 2
    qq = np.zeros(4); qq[i] = s / 4; qq[j] = (M[j, i] + M[i, j]) / s; qq[k] = (M[k, i] + M[i, k]) / s; qq[3] = (M[k, j] - M[j, k]) / s; return qq


TITLE = a.title or "YAM + SHARPA  ·  turning one page by feel (%s)" % ("closed loop" if args["mode"] == "closed" else "OPEN-LOOP control")
HID = "hidden start: book %+.1f mm, paper-paper friction %.2f%s" % (args["dz"], args["mu_pp"], (", top pair %.2f" % args["mu_pair"]) if args["mu_pair"] > 0 else "")
if a.pre: HID += "   |   0-%.1f s = episode %s, then continued from its own checkpoint" % (TB, a.pre)


def render(step):
    X = np.load(os.path.join(SRC.get(step, sim), "x_%d.npy" % step)).astype(np.float64); Xc = (X * 100.0).astype(np.float32)
    f = min(int(round(step * dt * fps_rec)), len(Q) - 1); bench.joint_q[:] = Q[f]; bench._fk()
    if FLEX: FLEX.apply(X)            # re-pose the finger so it meets the simulated tip body (--flex)
    HIDE.apply(); views = []
    for cam in cams:
        viewer.set_camera(*look_at(cam["pos"], cam["target"])); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 5.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        viewer.log_mesh("/book", block[0], block[1], color=(0.22, 0.20, 0.30), roughness=0.9, backface_culling=False)
        for nm_, s0, cnt, SFw in links: viewer.log_mesh("/fc_" + nm_, wp.array(np.ascontiguousarray(Xc[s0:s0 + cnt]), dtype=wp.vec3), SFw, color=(1.0, 0.10, 0.75), roughness=0.6, backface_culling=False)
        for i, nm in enumerate(C.NAMES): viewer.log_mesh("/" + nm, wp.array(np.ascontiguousarray(Xc[i * NV:(i + 1) * NV]), dtype=wp.vec3), Fp[i], color=COL[nm], roughness=0.9, backface_culling=False)
        viewer.end_frame(); im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    top = lay.compose(views, names, TITLE, "t = %5.2f s" % (step * dt), "magenta: the simulated force-controlled finger bodies, no pads", "phase: %s   |   %s   |   orange: the leaf to turn, blue: the leaf below it" % (phase_at(f), HID))
    img = Image.new("RGB", (top.width, top.height + SH), pt_strip.BG); img.paste(top, (0, 0)); img.paste(strip(step * dt), (0, top.height)); return img


if a.frames:
    for s in [int(v) for v in a.frames.split(",")]:
        s = min(steps, key=lambda q: abs(q - s)); os.makedirs(os.path.join(OUTD, "frames"), exist_ok=True); render(s).save(os.path.join(OUTD, "frames", "%s_fix_%05d.png" % (a.name, s))); print("frame", s)
else:
    todo = steps[::a.every]; w = iio.get_writer(out, fps=1.0 / (dt * se * a.every), codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for k, s in enumerate(todo):
        w.append_data(np.asarray(render(s)))
        if k % 50 == 0: print("[pt] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", out)
viewer.close()
