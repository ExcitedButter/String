#!/usr/bin/env python
"""[render_audit FIXED copy of sweep/jenga/render_loop.py: IK copies of the force-controlled links hidden (fixdraw.Hider), only the simulated
bodies (magenta) drawn there; outputs only under render_audit/jenga/.]
Tri-view video of a closed-loop Jenga episode with the whole robot and a strip of the tactile signals and the policy's decisions.
The arms and hands replay the episode's joint trajectory (runs/<name>/motion.npz); the simulated blocks and the force-controlled
links AT THEIR SIMULATED POSES (magenta, exact simulated geometry) are drawn on top.
  EGL_DEVICE=<gpu> python render_loop.py --name <episode> [--every 4] [--frames step,step,...]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
HERE = SP.out("sweep", "jenga", make=False)                                   # task directory holding runs/<name> (read only; the shown c9r: --runs $SW_OUT/render_audit/jenga/resim)
OUTD = SP.out("render_audit", "jenga")                                        # render_audit/jenga
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [SP.COMMON]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402,F401
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image, ImageDraw, ImageFont      # noqa: E402
from String_World.FEM.extensions.bimanual import compliant_hand                            # noqa: E402
import fixdraw                                   # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True); ap.add_argument("--out", default=None); ap.add_argument("--every", type=int, default=4); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2)
ap.add_argument("--frames", default=None, help="comma list of simulation steps: PNGs only")
ap.add_argument("--runs", default=None, help="directory holding runs/<name> (default: the task directory)")
ap.add_argument("--skip", default="", help="t0:t1[,t0:t1] seconds of simulation NOT rendered (e.g. an open-loop poke whose finger links overlap)")
ap.add_argument("--flex", action="store_true", help="re-solve the finger joints of each force-controlled finger so the drawn finger meets its simulated tip body (render-side; the simulated colliders stayed at the commanded pose)")
a = ap.parse_args()
if a.runs: HERE = a.runs
RUN = os.path.join(HERE, "runs", a.name); sim = os.path.join(RUN, "sim"); ep = _sw.load_json(os.path.join(RUN, "episode.json")); out = a.out or os.path.join(OUTD, a.name + "_fix.mp4")
dt, se = ep["dt"], ep["save_every"]; nb, nv = ep["n_blocks"], ep["n_block_vertices"]; args = ep["args"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
for w_ in [w for w in a.skip.split(",") if w]: t0_, t1_ = map(float, w_.split(":")); steps = [q for q in steps if not (t0_ <= q * dt <= t1_)]
F = np.load(os.path.join(sim, "surface_faces.npy")).astype(np.int32)
faces = [wp.array((F[(F >= i * nv).all(1) & (F < (i + 1) * nv).all(1)] - i * nv).flatten(), dtype=wp.int32) for i in range(nb)]
thin = {int(k): v for k, v in ep["thin"].items()}; cands = [int(x) for x in args["cands"].split(",")]
WOODS = [(0.80, 0.62, 0.38), (0.72, 0.53, 0.30), (0.86, 0.70, 0.46)]
col = []
for nm in ep["blocks"]:
    l, k = int(nm[1:3]), int(nm[4]); col.append((0.85, 0.30, 0.22) if (l in cands and k == 1 and thin[l] == 1) else ((0.35, 0.45, 0.75) if (l in cands and k == 1) else WOODS[(l + k) % 3]))
meta = _sw.load_json(ep["meta_file"]); x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64); links = []
for nm, g in meta["links"].items():
    P0, SF = compliant_hand.load_obj(g["surface"]); first = int(np.argmin(np.linalg.norm(x0 - np.array(g["anchors"][0]), axis=1))); k = int(np.argmin(np.linalg.norm(P0 - np.array(g["anchors"][0]), axis=1)))
    links.append((nm, first - k, g["n_vertices"], wp.array(np.asarray(SF).astype(np.int32).flatten(), dtype=wp.int32)))
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"])
PH = ep["phases"]
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
HIDE = fixdraw.Hider(bench, fixdraw.Hider.compliant_parts(ep["meta_file"]))   # the IK copies of the force-controlled links are not drawn
FLEX = fixdraw.TipFixer(bench, ep["meta_file"], x0, Q[0]) if a.flex else None
ty = ep["tower_y"] * 100
cams = [{"name": "FRONT", "pos": [0.0, -62.0, 62.0], "target": [0.0, ty - 4, 20.0], "fov": 42.0},
        {"name": "SIDE", "pos": [96.0, ty - 46.0, 44.0], "target": [0.0, ty - 2, 20.0], "fov": 38.0},
        {"name": "BACK", "pos": [-58.0, ty + 86.0, 58.0], "target": [0.0, ty - 4, 20.0], "fov": 40.0}]
disable_distance_fog()
pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c["name"] for c in cams]

# ---------------------------------------------------------------- the tactile strip (drawn once; a cursor moves over it)
sg = np.load(os.path.join(RUN, "signals.npz")); t_end = steps[-1] * dt
def S(link, comp):
    return (sg[link + "__t"], sg[link + "__force"][:, comp]) if (link + "__t") in sg.files else (np.zeros(1), np.zeros(1))
T_, _ = S("right_thumb_tip", 0)
push = np.maximum(np.abs(S("left_index_tip", 0)[1]), np.abs(S("right_index_tip", 0)[1]))
if len(push) != len(T_): push = np.zeros(len(T_))     # rigid poking fingertips: no push signal
Nt = np.maximum(-S("left_thumb_tip", 2)[1], -S("right_thumb_tip", 2)[1]); Tt = np.maximum(np.abs(S("left_thumb_tip", 0)[1]), np.abs(S("right_thumb_tip", 0)[1]))
rho = np.where(Nt > 0.3, Tt / np.maximum(Nt, 1e-6), np.nan)
sup = lambda s: sum(S("%s_%s" % (s, f), 2)[1] for f in ("index_MP", "middle_MP", "index_tip", "middle_tip") if ("%s_%s__t" % (s, f)) in sg.files)
Sup = np.maximum(sup("left"), sup("right")) if len(T_) > 1 else np.zeros(1)
W, SH = 3 * pw, 240; ML, MR, MT, MB = 64, 500, 26, 30; PW_, PH_ = W - ML - MR, SH - MT - MB
BG = (14, 17, 20); GRID = (48, 56, 62); TXT = (205, 214, 218); DIM = (128, 142, 148); C_P, C_N, C_T, C_R, C_S = (120, 220, 120), (90, 170, 255), (255, 170, 60), (240, 240, 240), (200, 120, 220)
def font(nm, sz):
    try: return ImageFont.truetype(nm, sz)
    except Exception: return ImageFont.load_default()
f_s, f_b, f_m = font("DejaVuSans.ttf", 12), font("DejaVuSans-Bold.ttf", 13), font("DejaVuSansMono.ttf", 12)
YMAX = 3.0
X_ = lambda t: ML + PW_ * t / t_end; Y_ = lambda v: MT + PH_ * (1 - (np.clip(v, 0, YMAX) / YMAX))
strip0 = Image.new("RGB", (W, SH), BG); d0 = ImageDraw.Draw(strip0)
for v in (0.0, 1.0, 2.0, 3.0): d0.line([ML, Y_(v), ML + PW_, Y_(v)], fill=GRID, width=1); d0.text((ML - 6, Y_(v)), "%.0f N" % v, font=f_s, fill=DIM, anchor="rm")
tick = 5.0 if t_end > 40 else 1.0
for t in np.arange(0, t_end + 1e-9, tick): d0.line([X_(t), MT, X_(t), MT + PH_], fill=GRID, width=1); d0.text((X_(t), MT + PH_ + 4), "%d s" % t, font=f_s, fill=DIM, anchor="mt")
d0.line([ML, Y_(args["f_tight"]), ML + PW_, Y_(args["f_tight"])], fill=(150, 90, 90), width=1); d0.text((ML + PW_ - 4, Y_(args["f_tight"]) - 2), "probe threshold %.2f N" % args["f_tight"], font=f_s, fill=(200, 120, 120), anchor="rb")
def curve(v, col_, w=2):
    seg = []
    for t, x in zip(T_, v):
        if np.isfinite(x): seg.append((X_(t), Y_(x)))
        else:
            if len(seg) > 1: d0.line(seg, fill=col_, width=w)
            seg = []
    if len(seg) > 1: d0.line(seg, fill=col_, width=w)
if len(T_) > 1:
    curve(Sup, C_S, 1); curve(Nt, C_N); curve(Tt, C_T); curve(rho * 2.0, C_R, 1); curve(push, C_P)
lx = ML + PW_ + 18
for i, (txt, c_) in enumerate((("push force of the poking index tip (N)", C_P), ("N  thumb press (N)", C_N), ("T  thumb force along the pull (N)", C_T), ("slip ratio T/N (x 2 on this axis)", C_R), ("upward force of the supporting fingers (N)", C_S))):
    d0.line([lx, MT + 6 + 16 * i, lx + 22, MT + 6 + 16 * i], fill=c_, width=3); d0.text((lx + 30, MT + 6 + 16 * i), txt, font=f_s, fill=TXT, anchor="lm")
d0.text((ML, 6), "TACTILE SIGNAL  (tie forces of the force-controlled links, free-motion tare removed)  and the policy's decisions", font=f_b, fill=TXT)
def ev_text(e):
    w = e["what"]
    if w == "probe": return "PROBE layer %d: push force %.2f N" % (e["layer"], e["push_force"])
    if w == "tight": return "layer %d is LOAD-BEARING -> back off" % e["layer"]
    if w == "loose": return "layer %d gives way -> LOOSE, extract" % e["layer"]
    if w == "jammed": return "layer %d jammed -> back off" % e["layer"]
    if w == "pull": return "pull: T/N %.2f, resist %.2f N" % (e["rho"], e["resist"]) + ("  " + e["decision"] if "decision" in e else "")
    if w == "touch": return "TABLE FELT (support %.2f -> %.2f N): open" % (e["carry_level"], e["support_up"])
    if w == "no touch": return "no touch felt: release at the plan's end"
    if w == "released": return ("layer %d release command (open)" if args["mode"] == "open" else "layer %d block released") % e["layer"]
    if w == "done": return ("done: commanded layers %s" if args["mode"] == "open" else "done: extracted layers %s") % e["extracted"]
    return None
EVT = [e for e in ep["events"] if ev_text(e)]
for e in EVT:
    if e["what"] in ("tight", "loose", "touch") or "decision" in e: d0.line([X_(e["t"]), MT, X_(e["t"]), MT + PH_], fill=(200, 120, 120) if e["what"] == "tight" else (110, 150, 110), width=1)


def strip(t):
    im = strip0.copy(); d = ImageDraw.Draw(im); d.line([X_(t), MT - 2, X_(t), MT + PH_ + 2], fill=(255, 255, 255), width=1)
    past = [e for e in EVT if e["t"] <= t + 1e-9][-6:]
    for i, e in enumerate(past):
        d.text((lx, MT + 92 + 16 * i), ("%5.1f s  %s" % (e["t"], ev_text(e)))[:64], font=f_m, fill=(255, 220, 120) if (e is past[-1]) else DIM, anchor="lm")
    if len(T_) > 1:
        i = int(np.clip(np.searchsorted(T_, t), 0, len(T_) - 1))
        d.text((ML + 6, MT + 4), "push %.2f   N %.2f   T %.2f   T/N %s   support %.2f" % (push[i], Nt[i], Tt[i], ("%.2f" % rho[i]) if np.isfinite(rho[i]) else " -- ", Sup[i]), font=f_m, fill=TXT)
    return im


def phase_at(f):
    for p in PH:
        if p["f0"] <= f <= p["f1"]: return p["phase"] + (" (layer %d)" % p["cand"] if p.get("cand") is not None else "")
    return "-"


MODE = {"closed": "tactile closed loop", "open": "OPEN-LOOP control"}[args["mode"]] + (", rigid poke" if args["rigid_poke"] else "")
TITLE = "YAM + SHARPA  ·  Jenga by feel  (%s)" % MODE
NOTE = "magenta: force-controlled links, simulated (no pads)"


def render(step):
    XA = np.load(os.path.join(sim, "x_%d.npy" % step)).astype(np.float32) * 100.0; X = XA[:nb * nv]
    f = min(int(round(step * dt * fps_rec)), len(Q) - 1); bench.joint_q[:] = Q[f]; bench._fk()
    if FLEX: FLEX.apply(XA / 100.0)            # re-pose the finger so it meets the simulated tip body (--flex)
    HIDE.apply()
    views = []
    for cam in cams:
        viewer.set_camera(*look_at(cam["pos"], cam["target"])); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 5.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        for i in range(nb):
            viewer.log_mesh("/block_%d" % i, wp.array(np.ascontiguousarray(X[i * nv:(i + 1) * nv]), dtype=wp.vec3), faces[i], color=col[i], roughness=0.8, backface_culling=False)
        for nm, s0, cnt, SFw in links:
            P = XA[s0:s0 + cnt]; c = P.mean(0); viewer.log_mesh("/fc_" + nm, wp.array(np.ascontiguousarray(P.astype(np.float32)), dtype=wp.vec3), SFw, color=(1.0, 0.10, 0.75), roughness=0.5, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    top = lay.compose(views, names, TITLE, "t = %5.1f s" % (step * dt), NOTE,
                      "phase: %s   |   red = loose centre blocks, blue = load-bearing centre blocks (colours for the viewer only: the policy does not know)" % phase_at(f))
    img = Image.new("RGB", (top.width, top.height + SH), BG); img.paste(top, (0, 0)); img.paste(strip(step * dt), (0, top.height))
    return img


if a.frames:
    os.makedirs(os.path.join(OUTD, "frames"), exist_ok=True)
    for s in [int(v) for v in a.frames.split(",")]:
        s = min(steps, key=lambda q: abs(q - s)); render(s).save(os.path.join(OUTD, "frames", "%s_fix_%05d.png" % (a.name, s))); print("frame", s)
else:
    todo = steps[::a.every]
    w = iio.get_writer(out, fps=1.0 / (dt * se * a.every), codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for k, s in enumerate(todo):
        w.append_data(np.asarray(render(s)))
        if k % 100 == 0: print("[loop] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", out)
viewer.close()
