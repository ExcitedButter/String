#!/usr/bin/env python
"""[render_audit FIXED copy of sweep/onesheet/render_one.py: the robot's IK copies of the force-controlled links are hidden
(fixdraw.Hider); only the simulated envelope bodies are drawn there (actual size); outputs only under render_audit/onesheet/.]
Tri-view video of a one-sheet episode with the whole robot + a strip of the tactile signals and the policy's decisions.
The two YAM arms and Sharpa hands replay the episode's joint trajectory (runs/<name>/motion.npz); the simulated sheets (x_<step>.npy),
the platform and the two force-controlled links AT THEIR SIMULATED POSES (orange) are drawn on top. Modelled on envelope/render_envelope.py.
  python render_one.py --name <episode> [--every 2] [--frames 100,300,...]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
_CODE = os.path.dirname(os.path.abspath(__file__))                            # this task's code (one_scene.py)
sys.path.insert(0, os.path.join(_CODE, "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
HERE = SP.out(os.environ.get("SW_ONESHEET_DIR", "sweep/onesheet"), make=False)  # the task output directory holding runs/<name> (read only)
OUTD = SP.out("render_audit", "onesheet")                                     # render_audit/onesheet: every output goes here
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [_CODE, SP.COMMON]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image, ImageDraw, ImageFont      # noqa: E402
import one_scene as S                            # noqa: E402
from String_World.FEM.extensions.bimanual import compliant_hand                            # noqa: E402
import fixdraw                                   # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True); ap.add_argument("--out", default=None); ap.add_argument("--every", type=int, default=2); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2)
ap.add_argument("--frames", default=None, help="comma list of simulation steps: PNGs only"); ap.add_argument("--title", default=None)
ap.add_argument("--runs", default=None, help="directory holding runs/<name> (default: the task directory)")
ap.add_argument("--qtrack", default="", help="comma list of idle-finger posture tracks (onesheet/tools/idle_track.py npz)")
ap.add_argument("--qfix", default="", help="render-side posture change of fingers that touch nothing, e.g. left_ring_MCP_AA+0.2 (fixdraw.QFix)")
ap.add_argument("--flex", action="store_true", help="re-solve the finger joints of each force-controlled finger so the drawn finger meets its simulated tip body (render-side; the simulated colliders stayed at the commanded pose)")
a = ap.parse_args()
if a.runs: HERE = a.runs
RUN = os.path.join(HERE, "runs", a.name); sim = os.path.join(RUN, "sim"); ep = _sw.load_json(os.path.join(RUN, "episode.json")); out = a.out or os.path.join(OUTD, a.name + "_fix.mp4")
dt, sub, se = ep["dt"], ep["sub"], ep["save_every"]; n, nv = ep["n_sheets"], ep["n_sheet_vertices"]; args = ep["args"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
both = lambda F: np.asarray(F).astype(np.int32).flatten()
Vs, Fs = S.sheet_mesh(); Fw = wp.array(both(Fs), dtype=wp.int32)
meta = _sw.load_json(ep["meta_file"]); x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64); links = []
for nm, g in meta["links"].items():
    P0, SF = compliant_hand.load_obj(g["surface"]); first = int(np.argmin(np.linalg.norm(x0 - np.array(g["anchors"][0]), axis=1))); k = int(np.argmin(np.linalg.norm(P0 - np.array(g["anchors"][0]), axis=1)))
    links.append((nm, first - k, g["n_vertices"], wp.array(both(SF), dtype=wp.int32)))
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"])
PH = ep["phases"]
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
HIDE = fixdraw.Hider(bench, fixdraw.Hider.compliant_parts(ep["meta_file"]))   # the robot's IK copies of the force-controlled links are not drawn
QFIX = fixdraw.QFix(bench, a.qfix)
QTR = fixdraw.QTrack(bench, a.qtrack)
FLEX = fixdraw.TipFixer(bench, ep["meta_file"], x0, Q[0]) if a.flex else None
Vp, Fp = S.box(S.PLAT["x0"], S.PLAT["x1"], S.PLAT["y0"], S.PLAT["y1"], 0.0, S.Z_PLAT); plat = (wp.array((Vp * 100).astype(np.float32), dtype=wp.vec3), wp.array(both(Fp), dtype=wp.int32))
xp, yp, zp = S.X_P * 100, S.Y_P * 100, S.Z_PLAT * 100
cams = [{"name": "FRONT (whole robot)", "pos": [0.0, -62.0, 60.0], "target": [0.0, 30.0, 18.0], "fov": 42.0},
        {"name": "PINCH CLOSE-UP (from the robot's side, between the hands)", "pos": [xp + 7.5, yp - 10.0, zp + 1.5], "target": [xp + 1.2, yp + 0.3, zp + 0.3], "fov": 30.0},
        {"name": "PILE (from above, robot side)", "pos": [1.0, yp - 16.0, zp + 30.0], "target": [0.0, yp + 5.0, zp], "fov": 34.0}]
disable_distance_fog()
pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c["name"] for c in cams]
COL = [(0.96, 0.93, 0.80), (0.55, 0.75, 0.95), (0.80, 0.86, 0.78), (0.93, 0.80, 0.70), (0.78, 0.78, 0.88), (0.88, 0.88, 0.70), (0.7, 0.8, 0.8), (0.8, 0.7, 0.8)]

# ---------------------------------------------------------------- the tactile strip (drawn once; a cursor moves over it)
sg = np.load(os.path.join(RUN, "signals.npz")); T_ = sg["left_thumb_tip__t"]; Fl = -(sg["left_thumb_tip__force"] - sg["tare_left_thumb_tip"]); Fr = -(sg["right_index_tip__force"] - sg["tare_right_index_tip"])
Nn, Tt = Fl[:, 2], Fl[:, 1]; ratio = np.where(Nn > 0.1, Tt / np.maximum(Nn, 1e-6), np.nan); t_end = steps[-1] * dt
W, SH = 3 * pw, 230; ML, MR, MT, MB = 64, 420, 26, 30; PW_, PH_ = W - ML - MR, SH - MT - MB
BG = (14, 17, 20); GRID = (48, 56, 62); TXT = (205, 214, 218); DIM = (128, 142, 148); C_N, C_T, C_R, C_H = (90, 170, 255), (255, 170, 60), (240, 240, 240), (120, 200, 140)
def font(nm, sz):
    try: return ImageFont.truetype(nm, sz)
    except Exception: return ImageFont.load_default()
f_s, f_b, f_m = font("DejaVuSans.ttf", 12), font("DejaVuSans-Bold.ttf", 13), font("DejaVuSansMono.ttf", 12)
YMAX = 1.0
X_ = lambda t: ML + PW_ * t / t_end; Y_ = lambda v: MT + PH_ * (1 - np.clip(v, -0.1, YMAX) / YMAX * (YMAX / (YMAX + 0.1)) - 0.1 / (YMAX + 0.1))
strip0 = Image.new("RGB", (W, SH), BG); d0 = ImageDraw.Draw(strip0)
for v in (0.0, 0.25, 0.5, 0.75, 1.0):
    d0.line([ML, Y_(v), ML + PW_, Y_(v)], fill=GRID, width=1); d0.text((ML - 6, Y_(v)), "%.2f" % v, font=f_s, fill=DIM, anchor="rm")
for t in np.arange(0, t_end + 1e-9, 1.0): d0.line([X_(t), MT, X_(t), MT + PH_], fill=GRID, width=1); d0.text((X_(t), MT + PH_ + 4), "%d s" % t, font=f_s, fill=DIM, anchor="mt")
d0.line([ML, Y_(args["r_one"]), ML + PW_, Y_(args["r_one"])], fill=(150, 90, 90), width=1); d0.text((ML + PW_ - 4, Y_(args["r_one"]) - 2), "decision threshold T/N = %.2f" % args["r_one"], font=f_s, fill=(200, 120, 120), anchor="rb")
def curve(v, col, w=2):
    pts = [(X_(t), Y_(x)) for t, x in zip(T_, v) if np.isfinite(x)]
    seg = []
    for (t, x), nxt in zip(zip(T_, v), list(v[1:]) + [np.nan]):
        if np.isfinite(x): seg.append((X_(t), Y_(x)))
        if (not np.isfinite(x) or not np.isfinite(nxt)) and len(seg) > 1: d0.line(seg, fill=col, width=w); seg = []
        elif not np.isfinite(x): seg = []
    if len(seg) > 1: d0.line(seg, fill=col, width=w)
curve(Fr[:, 2], C_H, 1); curve(Nn, C_N); curve(Tt, C_T); curve(ratio, C_R)
lx = ML + PW_ + 18
for i, (txt, col) in enumerate((("N  thumb normal force (N)", C_N), ("T  thumb shear force (N)", C_T), ("T/N  friction ratio (thumb)", C_R), ("hold-down force, right index (N)", C_H))):
    d0.line([lx, MT + 8 + 18 * i, lx + 22, MT + 8 + 18 * i], fill=col, width=3); d0.text((lx + 30, MT + 8 + 18 * i), txt, font=f_s, fill=TXT, anchor="lm")
d0.text((ML, 6), "TACTILE SIGNAL  (tie force of the force-controlled fingertip links, free-motion tare removed)  and the policy's decisions", font=f_b, fill=TXT)
EVT = [e for e in ep["events"] if e["kind"] in ("hold", "pinch", "decision", "drag", "end")]
def ev_text(e):
    if e["kind"] == "hold": return "hold-down reached %.2f N" % e["N_h"]
    if e["kind"] == "pinch": return "pinch %d: N = %.2f N" % (e["iter"] + 1, e["N"])
    if e["kind"] == "decision": return "RUB TEST %d: T/N = %.2f  ->  %s" % (e["iter"] + 1, e["r_at_decision"] or 0, {"one": "ONE sheet", "two": "TWO or more", None: "characterisation"}.get(e["verdict"], str(e["verdict"])))
    if e["kind"] == "drag": return "dragged the top sheet %.0f mm off (T/N %.2f)" % (e["thumb_moved_mm"], e["r"])
    return "end: %s; %d separation(s)" % (str(e["decision"]).split(" (")[0], e["feedback_iterations"])
for e in EVT:
    if e["kind"] == "decision": d0.line([X_(e["t"]), MT, X_(e["t"]), MT + PH_], fill=(200, 120, 120), width=1)


def strip(t):
    im = strip0.copy(); d = ImageDraw.Draw(im); d.line([X_(t), MT - 2, X_(t), MT + PH_ + 2], fill=(255, 255, 255), width=1)
    past = [e for e in EVT if e["t"] <= t + 1e-9][-5:]
    for i, e in enumerate(past):
        d.text((lx, MT + 86 + 17 * i), "%5.2f s  %s" % (e["t"], ev_text(e)), font=f_m, fill=(255, 220, 120) if (e is past[-1]) else DIM, anchor="lm")
    i = int(np.clip(np.searchsorted(T_, t), 0, len(T_) - 1))
    d.text((ML + 6, MT + 4), "N %.2f   T %+.2f   T/N %s   hold %.2f" % (Nn[i], Tt[i], ("%.2f" % ratio[i]) if np.isfinite(ratio[i]) else " -- ", Fr[i, 2]), font=f_m, fill=TXT)
    return im


def phase_at(f):
    for nm, f0, f1 in PH:
        if f0 <= f <= f1: return nm
    return "-"


TITLE = a.title or "YAM + SHARPA  ·  one sheet (%s)" % {"closed": "closed loop", "open": "open loop", "char": "rub characterisation", "plate": "sensor calibration"}[args["mode"]]
NOTE = "orange: force-controlled fingertips = simulated bodies (no pads)  |  robot: IK replay"


def render(step):
    X = np.load(os.path.join(sim, "x_%d.npy" % step)).astype(np.float32) * 100.0
    f = min(int(round(step * dt * fps_rec)), len(Q) - 1); bench.joint_q[:] = Q[f]; QFIX.apply(bench.joint_q); QTR.apply(bench.joint_q, f); bench._fk()
    if FLEX: FLEX.apply(X / 100.0)            # re-pose the finger so it meets the simulated tip body (--flex)
    HIDE.apply()
    views = []
    for cam in cams:
        viewer.set_camera(*look_at(cam["pos"], cam["target"])); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 2.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        if n: viewer.log_mesh("/platform", plat[0], plat[1], color=(0.25, 0.27, 0.32), roughness=0.9, backface_culling=False)
        for k in range(n):
            viewer.log_mesh("/sheet%d" % k, wp.array(np.ascontiguousarray(X[k * nv:(k + 1) * nv]), dtype=wp.vec3), Fw, color=COL[k % len(COL)], roughness=0.9, backface_culling=False)
        for nm, s0, cnt, SFw in links:                 # the force-controlled links = their simulated envelope bodies, actual size
            viewer.log_mesh("/fc_" + nm, wp.array(np.ascontiguousarray(X[s0:s0 + cnt]), dtype=wp.vec3), SFw, color=(0.95, 0.45, 0.10), roughness=0.6, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    top = lay.compose(views, names, TITLE, "t = %5.2f s" % (step * dt), NOTE, "phase: %s   |   sheets: simulated, friction paper-paper %.2f, finger-paper %.2f   |   left hand: index under the overhang, thumb pinches from above   |   right hand: fingertip holds the pile down" % (phase_at(f), args["mu_pp"], args["mu_fp"]))
    img = Image.new("RGB", (top.width, top.height + SH), BG); img.paste(top, (0, 0)); img.paste(strip(step * dt), (0, top.height))
    return img


if a.frames:
    os.makedirs(os.path.join(OUTD, "frames"), exist_ok=True)
    for s in [int(v) for v in a.frames.split(",")]:
        s = min(steps, key=lambda q: abs(q - s)); render(s).save(os.path.join(OUTD, "frames", "%s_fix%s_%05d.png" % (a.name, "_qfix" if (a.qfix or a.qtrack) else "", s))); print("frame", s)
else:
    todo = steps[::a.every]
    w = iio.get_writer(out, fps=1.0 / (dt * se * a.every), codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for k, s in enumerate(todo):
        w.append_data(np.asarray(render(s)))
        if k % 50 == 0: print("[one] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", out)
viewer.close()
