#!/usr/bin/env python
"""Tri-view video of a card-pyramid episode: the whole robot (YAM arms + Sharpa hands replayed from motion.npz), the simulated
cards (x_<step>.npy), the stands / pedestal, the force-controlled fingertip links AT THEIR SIMULATED POSES (orange), and a strip
of the tactile signals (contact force on each force-controlled link, tare removed) with the policy's events.
  python render_cp.py --name <run> [--every 2] [--frames 100,300,...] [--chain run1,run2,...]
RENDER-AUDIT FIX (render_audit/cardpyr_table/render_cp_fix.py, copy of the task's original render_cp.py): force-controlled fingertips drawn as their
simulated ENVELOPE (solver surface at the simulated vertex positions); the robot's own commanded DP + elastomer copies of those links are
removed from the drawing (audit/fixcommon.TipHider); every other hand link stays at its IK = kinematic-collider pose. Output default:
render_audit/<task>/<episode>_fix.mp4"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
HERE = str(_sw_root / "tasks/daily_life/tactile/cardtable"); sys.path.insert(0, HERE)
import cpt_paths as CPT                          # noqa: E402  runs root, render-audit output root; puts common/ on sys.path
FEM = CPT.SP.FEM
OUTD = CPT.AUDIT                                 # output root (the original wrote next to this script in render_audit/cardpyr_table)
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [HERE, CPT.SP.COMMON]   # cp_geom, compliant_hand
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image, ImageDraw, ImageFont      # noqa: E402
from String_World.solvers.FEM.extensions.bimanual import compliant_hand                            # noqa: E402
import cp_geom as G                              # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True); ap.add_argument("--out", default=None); ap.add_argument("--every", type=int, default=2); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2)
ap.add_argument("--frames", default=None, help="comma list of simulation steps: PNGs only"); ap.add_argument("--title", default=None)
ap.add_argument("--runs-root", default=None, help="directory holding runs/<name> (default: cpt_paths.ROOT; $SW_OUT/render_audit/cardpyr_table/sim for the re-simulations)")
a = ap.parse_args()
RUN = os.path.join(a.runs_root or CPT.ROOT, "runs", a.name); sim = os.path.join(RUN, "sim"); ep = _sw.load_json(os.path.join(RUN, "episode.json")); out = a.out or os.path.join(OUTD, a.name + "_fix.mp4")
dt, sub, se = ep["dt"], ep["sub"], ep["save_every"]; args = ep["args"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
both = lambda F: np.asarray(F).astype(np.int32).flatten()
NC = 165; cards = list(ep["cards"]); Fw = wp.array(both(G.card_faces()), dtype=wp.int32)
from Rendering.harness.bimanual.audit import fixcommon                                 # noqa: E402
x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64)
links = [(nm, s0, n, wp.array(both(SF), dtype=wp.int32)) for nm, s0, n, SF in fixcommon.envelope_meshes(ep["meta_file"], x0)]
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"])
PH = ep["phases"]
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=False)          # the table is drawn from the episode's table box (its near edge at y = ye)
hider = fixcommon.TipHider(bench, ep["meta_file"])
BOX = []
for bn, b in ep["boxes"].items():
    V, F = G.obox_mesh({k: np.array(v) for k, v in b.items()}); BOX.append((bn, wp.array(V.astype(np.float32), dtype=wp.vec3), wp.array(both(F), dtype=wp.int32)))
# rig: the bench's rail plate (top z 2.54) on its own stand in front of the table; the table as simulated (box, near edge at y = ye)
for bn, b in (("rig_plate", G.abox(-45.5, 45.5, -13.0, 13.0, 0.0, 2.54)), ("rig_stand", G.abox(-40.0, 40.0, -12.0, 12.0, -75.0, 0.0)),
              ("table_leg1", G.abox(-62.0, -58.0, args["ye"] + 2.0, args["ye"] + 6.0, -75.0, -5.0)), ("table_leg2", G.abox(58.0, 62.0, args["ye"] + 2.0, args["ye"] + 6.0, -75.0, -5.0))):
    V, F = G.obox_mesh(b); BOX.append((bn, wp.array(V.astype(np.float32), dtype=wp.vec3), wp.array(both(F), dtype=wp.int32)))
FULL = args.get("layout") == "full"
xc, yc, ye = args["xc"], args["yc"], args["ye"]
cams = [{"name": "FRONT (whole robot)", "pos": [0.0, -55.0, 50.0], "target": [0.0, 22.0, 2.0], "fov": 46.0},
        {"name": "CLOSE-UP: LEFT CARD AT THE TABLE EDGE + HOUSE (from the left)", "pos": [xc - 44.0, ye + 12.0, 11.0], "target": [xc - 9.0, ye + 2.0, 2.0], "fov": 42.0},
        {"name": "CLOSE-UP: HOUSE + RIGHT CARD (from behind-right)", "pos": [xc + 24.0, yc + 22.0, 14.0], "target": [xc + 3.0, yc - 3.0, 2.0], "fov": 46.0}]
disable_distance_fog()
pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c["name"] for c in cams]
COL = [(0.20, 0.45, 0.90), (0.20, 0.72, 0.35), (0.80, 0.86, 0.78), (0.93, 0.80, 0.70), (0.78, 0.78, 0.88), (0.88, 0.88, 0.70), (0.7, 0.8, 0.8)]

# ---------------------------------------------------------------- tactile strip
sg = np.load(os.path.join(RUN, "signals.npz")); LN = [n for n in ("left_thumb_tip", "left_index_tip", "right_thumb_tip", "right_index_tip") if n + "__t" in sg]
T_ = sg[LN[0] + "__t"]; FN = {n: np.linalg.norm(-(sg[n + "__force"] - sg["tare__" + n]), axis=1) for n in LN}
FZ = {s: sum(-(sg["%s_%s_tip__force" % (s, f)] - sg["tare__%s_%s_tip" % (s, f)])[:, 2] for f in ("thumb", "index")) for s in ("left", "right") if "%s_thumb_tip__t" % s in sg}
t_end = steps[-1] * dt
W, SH = 3 * pw, 230; ML, MR, MT, MB = 64, 430, 26, 30; PW_, PH_ = W - ML - MR, SH - MT - MB
BG = (14, 17, 20); GRID = (48, 56, 62); TXT = (205, 214, 218); DIM = (128, 142, 148)
CC = {"left_thumb_tip": (90, 170, 255), "left_index_tip": (120, 220, 255), "right_thumb_tip": (255, 170, 60), "right_index_tip": (255, 220, 120)}
def font(nm, sz):
    try: return ImageFont.truetype(nm, sz)
    except Exception: return ImageFont.load_default()
f_s, f_b, f_m = font("DejaVuSans.ttf", 12), font("DejaVuSans-Bold.ttf", 13), font("DejaVuSansMono.ttf", 12)
YMAX = 4.0; YMIN = -0.2
X_ = lambda t: ML + PW_ * t / t_end; Y_ = lambda v: MT + PH_ * (1 - (np.clip(v, YMIN, YMAX) - YMIN) / (YMAX - YMIN))
strip0 = Image.new("RGB", (W, SH), BG); d0 = ImageDraw.Draw(strip0)
for v in (0.0, 1.0, 2.0, 3.0, 4.0):
    d0.line([ML, Y_(v), ML + PW_, Y_(v)], fill=GRID, width=1); d0.text((ML - 6, Y_(v)), "%.1f" % v, font=f_s, fill=DIM, anchor="rm")
for t in np.arange(0, t_end + 1e-9, 2.0): d0.line([X_(t), MT, X_(t), MT + PH_], fill=GRID, width=1); d0.text((X_(t), MT + PH_ + 4), "%d s" % t, font=f_s, fill=DIM, anchor="mt")
def curve(v, col, w=2):
    pts = [(X_(t), Y_(x)) for t, x in zip(T_, v) if np.isfinite(x)]
    if len(pts) > 1: d0.line(pts, fill=col, width=w)
for n in LN: curve(FN[n], CC[n])
for s, col in (("left", (200, 200, 255)), ("right", (255, 200, 200))):
    if s in FZ: curve(10 * FZ[s], col, 1)
lx = ML + PW_ + 18
leg = [("|F| %s (N)" % n.replace("_tip", "").replace("_", " "), CC[n]) for n in LN] + [("10 x vertical force on a hand's links (N)", (220, 220, 220))]
for i, (txt, col) in enumerate(leg):
    d0.line([lx, MT + 8 + 16 * i, lx + 22, MT + 8 + 16 * i], fill=col, width=3); d0.text((lx + 30, MT + 8 + 16 * i), txt, font=f_s, fill=TXT, anchor="lm")
d0.text((ML, 6), "TACTILE SIGNAL  (contact force on the force-controlled thumb / index links, free-motion tare removed)  and the policy's events", font=f_b, fill=TXT)
EVT = [e for e in ep["events"] if e["kind"] in ("pinch", "touch", "lean_contact", "op_end")]
def ev_text(e):
    if e["kind"] == "pinch": return "%s pinch: thumb %.2f N, index %.2f N" % (e["side"], np.linalg.norm(e["thumb_N"]), np.linalg.norm(e["index_N"]))
    if e["kind"] == "touch": return "%s: TABLE FELT after %.1f mm (dFz %.3f N)" % (e["side"], e["lowered_mm"], e["dF"][2] if "dF" in e else float("nan"))
    if e["kind"] == "lean_contact": return "%s: PARTNER FELT at lean +%.1f deg (across-card %.3f N)" % (e["side"], e["deg"], e.get("across_N", float("nan")))
    return "released after the nominal lean; hands retreat"
for e in EVT:
    if e["kind"] in ("touch", "lean_contact"): d0.line([X_(e["t"]), MT, X_(e["t"]), MT + PH_], fill=(200, 120, 120), width=1)

def strip(t):
    im = strip0.copy(); d = ImageDraw.Draw(im); d.line([X_(t), MT - 2, X_(t), MT + PH_ + 2], fill=(255, 255, 255), width=1)
    past = [e for e in EVT if e["t"] <= t + 1e-9][-6:]
    for i, e in enumerate(past):
        d.text((lx, MT + 104 + 15 * i), "%5.2f s  %s" % (e["t"], ev_text(e)), font=f_m, fill=(255, 220, 120) if (e is past[-1]) else DIM, anchor="lm")
    i = int(np.clip(np.searchsorted(T_, t), 0, len(T_) - 1))
    d.text((ML + 6, MT + 4), "   ".join("%s %.2f" % (n.replace("_tip", "").replace("left_", "L ").replace("right_", "R "), FN[n][i]) for n in LN), font=f_m, fill=TXT)
    return im

def phase_at(f):
    for nm, f0, f1 in PH:
        if f0 <= f <= f1: return nm
    return "-"
STAGE = {"one": "stage 1: one card, FIXED red stand-in partner", "f0": "stage 2: A-frame of two free cards", "f0,f1": "stage 3a: bottom level (two A-frames)", "f0,f1,cross": "bottom level + cross card", "f0,f1,cross,top": "2-level pyramid"}.get(args.get("ops", args.get("stage", "")), args.get("ops", ""))
TITLE = a.title or "cards from the table edge · %s · %s%s" % (STAGE, ("tactile lowering + lean" if args.get("lean_tactile") else "tactile lowering") if args["mode"] == "closed" else "OPEN LOOP (fixed heights/angle)", (" · unknown start du %+.0f mm" % (10 * args.get("du", 0))) if args.get("du", 0) else "")
NOTE = "blue/green: free FEM cards | orange: force-controlled tip envelopes as simulated | other links: IK = collider pose"

def render(step):
    X = np.load(os.path.join(sim, "x_%d.npy" % step)).astype(np.float32) * 100.0
    f = min(int(round(step * dt * fps_rec)), len(Q) - 1); bench.joint_q[:] = Q[f]; bench._fk(); hider.apply()
    views = []
    for cam in cams:
        viewer.set_camera(*look_at(cam["pos"], cam["target"])); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 2.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        for bn, V, F in BOX: viewer.log_mesh("/box_" + bn, V, F, color=(0.60, 0.15, 0.15) if "partner" in bn else ((0.92, 0.90, 0.86) if bn == "table" else ((0.25, 0.26, 0.28) if bn.startswith("rig") else (0.35, 0.33, 0.30))), roughness=0.9, backface_culling=False)
        for k, cn in enumerate(cards):
            viewer.log_mesh("/card_" + cn, wp.array(np.ascontiguousarray(X[k * NC:(k + 1) * NC]), dtype=wp.vec3), Fw, color=COL[k % len(COL)], roughness=0.9, backface_culling=False)
        for nm, s0, cnt, SFw in links:
            P = X[s0:s0 + cnt]; c = P.mean(0); viewer.log_mesh("/fc_" + nm, wp.array(np.ascontiguousarray(P), dtype=wp.vec3), SFw, color=(0.95, 0.45, 0.10), roughness=0.6, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    top = lay.compose(views, names, TITLE, "t = %5.2f s" % (step * dt), NOTE, "phase: %s   |   card friction 0.8 (card-card, card-table, card-finger)   |   cards start flat, overhanging the table edge; index under / inside, thumb on top / outside" % phase_at(f))
    img = Image.new("RGB", (top.width, top.height + SH), BG); img.paste(top, (0, 0)); img.paste(strip(step * dt), (0, top.height))
    return img

if a.frames:
    os.makedirs(os.path.join(OUTD, "frames"), exist_ok=True)
    for s in [int(v) for v in a.frames.split(",")]:
        s = min(steps, key=lambda q: abs(q - s)); render(s).save(os.path.join(OUTD, "frames", "%s_%05d.png" % (a.name, s))); print("frame", s)
else:
    todo = steps[::a.every]
    w = iio.get_writer(out, fps=1.0 / (dt * se * a.every), codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for k, s in enumerate(todo):
        w.append_data(np.asarray(render(s)))
        if k % 50 == 0: print("[cp] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", out)
viewer.close()
