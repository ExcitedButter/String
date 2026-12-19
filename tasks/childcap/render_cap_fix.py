#!/usr/bin/env python
"""[render_audit FIXED copy of sweep/childcap/render_cap.py: IK copies of the force-controlled links hidden (fixdraw.Hider), the simulated
bodies drawn; cut-away = exact clip of the outer cap at the plane through its centroid (stable); outputs only under render_audit/childcap/.]
Tri-view video of a child-proof-cap episode: the whole robot (IK replay) + the simulated bottle / inner cap / outer cap + the six
force-controlled fingertip links at their SIMULATED poses (orange) + a cutaway copy of the cap (near half of the outer cap removed: the
dog teeth) + a strip of the tactile signals and the policy's decisions. Modelled on onesheet/render_one.py.
  python render_cap.py --name <episode> [--every 2] [--frames 100,300,...]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
CODE = os.path.dirname(os.path.abspath(__file__))                              # this task folder (cap_mesh, cap_scene, cap_signals)
sys.path.insert(0, os.path.join(CODE, "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
HERE = SP.out("sweep", "childcap", make=False)                                # task run directory (read only): runs/<name>
OUTD = SP.out("render_audit", "childcap")                                     # outputs of this renderer: $SW_OUT/render_audit/childcap
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [CODE, SP.COMMON]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image, ImageDraw, ImageFont      # noqa: E402
import cap_mesh as M, cap_scene as S, cap_signals  # noqa: E402
from String_World.FEM.extensions.bimanual import compliant_hand                            # noqa: E402
import fixdraw                                   # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True); ap.add_argument("--out", default=None); ap.add_argument("--every", type=int, default=2); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2)
ap.add_argument("--frames", default=None, help="comma list of simulation steps: PNGs only"); ap.add_argument("--title", default=None); ap.add_argument("--t1", type=float, default=None)
ap.add_argument("--runs", default=None, help="directory holding runs/<name> (default: the task directory)")
ap.add_argument("--qfix", default="", help="render-side posture change of fingers that touch nothing, e.g. left_ring_MCP_AA+0.2 (fixdraw.QFix)")
ap.add_argument("--flex", action="store_true", help="re-solve the finger joints of each force-controlled finger so the drawn finger meets its simulated tip body (render-side; the simulated colliders stayed at the commanded pose)")
a = ap.parse_args()
if a.runs: HERE = a.runs
RUN = os.path.join(HERE, "runs", a.name); sim = os.path.join(RUN, "sim"); out = a.out or os.path.join(OUTD, a.name + "_fix.mp4")
sgn, ep = cap_signals.series(RUN); info = ep["info"]; dt, sub, se = ep["dt"], ep["sub"], ep["save_every"]; args = ep["args"]
tr = np.load(os.path.join(RUN, "truth.npz")); TT = tr["t"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
if a.t1: steps = [s for s in steps if s * dt <= a.t1]
both = lambda F: np.asarray(F).astype(np.int32).flatten()
sl = S.body_slices(info); ax = np.array([info["xy"][0], info["xy"][1], 0.0]) * 100
surf = {}
for b in ("bottle", "inner", "outer"):
    V, F = compliant_hand.load_obj(os.path.join(info["scene_dir"], b + "_surface.obj")); surf[b] = (V, F, wp.array(both(F), dtype=wp.int32))
Vb_static = (surf["bottle"][0] + [info["xy"][0], info["xy"][1], 0.0]) * 100
neckF = surf["bottle"][1][(surf["bottle"][0][surf["bottle"][1]][:, :, 2] > M.Z_BODY - 1e-6).all(1)]; neckFw = wp.array(both(neckF), dtype=wp.int32)
meta = _sw.load_json(ep["meta_file"]); x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64); links = []
for nm, g in meta["links"].items():
    P0, SF = compliant_hand.load_obj(g["surface"]); first = int(np.argmin(np.linalg.norm(x0 - np.array(g["anchors"][0]), axis=1))); k = int(np.argmin(np.linalg.norm(P0 - np.array(g["anchors"][0]), axis=1)))
    links.append((nm, first - k, g["n_vertices"], wp.array(both(SF), dtype=wp.int32)))
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"])
PH = ep["phases"]
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
HIDE = fixdraw.Hider(bench, fixdraw.Hider.compliant_parts(ep["meta_file"]))   # the IK copies of the force-controlled links are not drawn
QFIX = fixdraw.QFix(bench, a.qfix)
FLEX = fixdraw.TipFixer(bench, ep["meta_file"], x0, Q[0]) if a.flex else None
cap0 = (surf["outer"][0].mean(0) + [info["xy"][0], info["xy"][1], info["zlift"] + info.get("rise0", 0.0)]) * 100      # outer cap centroid at t = 0 (cm)
CUT = np.array([0.0, 0.0, 160.0])                 # the cutaway copy floats here, out of the other cameras' view
zc = 100 * M.Z_IP1
cams = [{"name": "FRONT (whole robot)", "pos": [0.0, -62.0, 60.0], "target": [0.0, 30.0, 16.0], "fov": 42.0},
        {"name": "CAP AND HANDS (close-up)", "pos": [ax[0] + 17.0, ax[1] - 17.0, 27.0], "target": [ax[0] + 0.3, ax[1], 9.8], "fov": 32.0},
        {"name": "CUTAWAY OF THE CAP (near half of the outer cap removed)", "pos": [ax[0] + 2.0, ax[1] - 13.0, zc + 3.2 + CUT[2]], "target": [ax[0], ax[1], zc + 0.2 + CUT[2]], "fov": 30.0}]
disable_distance_fog()
pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c["name"] for c in cams]
C_BOT, C_IN, C_OUT, C_FC = (0.80, 0.55, 0.20), (0.92, 0.92, 0.88), (0.25, 0.50, 0.85), (0.95, 0.45, 0.10)

# ---------------------------------------------------------------- the tactile strip
T_ = sgn["t"]; t_end = steps[-1] * dt
W, SH = 3 * pw, 250; ML, MR, MT, MB = 64, 600, 26, 30; PW_, PH_ = W - ML - MR, SH - MT - MB
BG = (14, 17, 20); GRID = (48, 56, 62); TXT = (205, 214, 218); DIM = (128, 142, 148); C_F, C_T, C_N, C_R, C_L = (90, 170, 255), (255, 170, 60), (120, 200, 140), (235, 235, 235), (200, 120, 200)
def font(nm, sz):
    try: return ImageFont.truetype(nm, sz)
    except Exception: return ImageFont.load_default()
f_s, f_b, f_m = font("DejaVuSans.ttf", 12), font("DejaVuSans-Bold.ttf", 13), font("DejaVuSansMono.ttf", 12)
YMIN, YMAX = -2.0, 5.0
X_ = lambda t: ML + PW_ * t / t_end; Y_ = lambda v: MT + PH_ * (1 - (np.clip(v, YMIN, YMAX) - YMIN) / (YMAX - YMIN))
strip0 = Image.new("RGB", (W, SH), BG); d0 = ImageDraw.Draw(strip0)
for v in range(int(YMIN), int(YMAX) + 1):
    d0.line([ML, Y_(v), ML + PW_, Y_(v)], fill=(90, 100, 106) if v == 0 else GRID, width=1); d0.text((ML - 6, Y_(v)), "%d" % v, font=f_s, fill=DIM, anchor="rm")
for t in np.arange(0, t_end + 1e-9, 2.0): d0.line([X_(t), MT, X_(t), MT + PH_], fill=GRID, width=1); d0.text((X_(t), MT + PH_ + 4), "%d s" % t, font=f_s, fill=DIM, anchor="mt")
d0.line([ML, Y_(args["tau_on"] * 100), ML + PW_, Y_(args["tau_on"] * 100)], fill=(150, 110, 60), width=1); d0.text((ML + PW_ - 4, Y_(args["tau_on"] * 100) - 2), "torque threshold: dogs engaged", font=f_s, fill=(200, 150, 90), anchor="rb")
def curve(v, col, w=2):
    pts = [(X_(t), Y_(x)) for t, x in zip(T_, v) if t <= t_end]
    if len(pts) > 1: d0.line(pts, fill=col, width=w)
from scipy.signal import medfilt
for k_ in ("F", "tau", "Nsum", "LNsum"):
    if k_ in sgn: sgn[k_ + "_raw"] = sgn[k_]; sgn[k_] = medfilt(sgn[k_], 7)          # 70 ms median: every solver restart (segment boundary) puts a one-step spike on the friction components
curve(sgn["Nsum"] / 3.0, C_N, 1)
if "LNsum" in sgn: curve(sgn["LNsum"] / 3.0, C_L, 1)
curve(sgn["F"], C_F); curve(sgn["tau"] * 100, C_T)
lx = ML + PW_ + 18
LEG = [("P  axial force of the 3 cap fingertips (N): push +, pull -", C_F), ("tau  resisting torque about the cap axis (x 10 mN m)", C_T), ("N  mean squeeze per cap fingertip (N)", C_N)] + ([("mean squeeze per bottle-hand fingertip (N)", C_L)] if "LNsum" in sgn else [])
for i, (txt, col) in enumerate(LEG):
    d0.line([lx, MT + 8 + 17 * i, lx + 22, MT + 8 + 17 * i], fill=col, width=3); d0.text((lx + 30, MT + 8 + 17 * i), txt, font=f_s, fill=TXT, anchor="lm")
d0.text((ML, 6), "TACTILE SIGNALS (tie force of the force-controlled fingertip links, tare removed, resolved about the grasp axis, 70 ms median) and the policy's decisions", font=f_b, fill=TXT)
EVT = [e for e in ep["events"] if e["kind"] in ("hold", "grasp", "push", "engaged", "free_spin", "lost", "slip", "tug", "landed", "end", "localise", "hold_slip")]
def ev_text(e):
    k = e["kind"]
    if k == "hold": return "bottle hand closed: N = %s N" % "/".join("%.1f" % e["N"][f] for f in ("thumb", "index", "middle"))
    if k == "grasp": return "stroke %d: cap grasped, N = %s N" % (e["stroke"], "/".join("%.1f" % e["N"][f] for f in ("thumb", "index", "middle")))
    if k == "push": return "stroke %d: pushed down to P = %.2f N (target %.2f)" % (e["stroke"], e["F"], e["target"])
    if k == "engaged": return "DOGS ENGAGED: torque %.0f mNm at P = %.2f N -> hold P* = %.2f N" % (e["tau"] * 1e3, e["F"], e["F_target"])
    if k == "free_spin": return "cap spins freely (torque %.0f mNm) -> push harder: P* = %.2f N" % (e["tau"] * 1e3, e["F_target"])
    if k == "lost": return "torque lost -> P* = %.2f N" % e["F_target"]
    if k == "slip": return "SLIP: friction ratio %.2f -> grip target %.2f N" % (e["rho"], e["new_grip"])
    if k == "tug": return "tug test %d: pull %.2f N -> %s" % (e["stroke"], e["pull"], {"thread holds": "THREAD HOLDS: re-grasp", "cap is free": "CAP IS FREE (its weight %.2f N): lift" % e.get("cap_weight", 0.5), "grip lost": "grip lost: re-grasp harder"}[e["verdict"]])
    if k == "localise": return "stroke %d: cap axis felt %.1f mm off%s" % (e["stroke"], float(np.hypot(*e["offset_mm"])), " -> re-centre" if np.hypot(*e["offset_mm"]) >= 0.5 else "")
    if k == "hold_slip": return "bottle hand near slip (%.2f) -> hold harder" % e["rho"]
    if k == "landed": return "cap landed on the table (axial force +%.2f N): let go" % e["dF"]
    if e.get("free") is None: return "end: open-loop replay complete; no tactile outcome verdict"
    return "end: cap %s after %d stroke(s)" % ("off and put down" if e["free"] else "NOT off", e["strokes"])
for e in EVT:
    col = {"engaged": (200, 150, 90), "tug": (120, 160, 220), "slip": (220, 110, 110), "free_spin": (150, 150, 150)}.get(e["kind"])
    if col: d0.line([X_(e["t"]), MT, X_(e["t"]), MT + PH_], fill=col, width=1)


def strip(t):
    im = strip0.copy(); d = ImageDraw.Draw(im); d.line([X_(t), MT - 2, X_(t), MT + PH_ + 2], fill=(255, 255, 255), width=1)
    past = [e for e in EVT if e["t"] <= t + 1e-9][-7:]
    for i, e in enumerate(past):
        d.text((lx, MT + 82 + 16 * i), "%5.2f s  %s" % (e["t"], ev_text(e)), font=f_m, fill=(255, 220, 120) if (e is past[-1]) else DIM, anchor="lm")
    i = int(np.clip(np.searchsorted(T_, t), 0, len(T_) - 1)); j = int(np.argmin(np.abs(TT - t)))
    d.text((ML + 6, MT + 4), "P %+.2f N   torque %+.1f mNm   squeeze %.1f/%.1f/%.1f N   |   simulated (not seen by the policy): outer cap %+.0f deg, inner cap %+.0f deg, cap rise %.1f mm, bottle %+.1f deg" % (
        sgn["F"][i], sgn["tau"][i] * 1e3, sgn["N_thumb"][i], sgn["N_index"][i], sgn["N_middle"][i], tr["outer_deg"][j], tr["inner_deg"][j], tr["inner_dz_mm"][j], tr["bottle_deg"][j]), font=f_m, fill=TXT)
    return im


def phase_at(f):
    for nm, f0, f1 in PH:
        if f0 <= f <= f1: return nm
    return "-"


TITLE = a.title or "YAM + SHARPA  ·  child-proof cap: push down and turn, by feel (%s)" % {"closed": "closed loop", "below": "CONTROL: push below F_engage", "replay": "OPEN LOOP: recorded commands"}[args["mode"]]
NOTE = "orange: the simulated force-controlled fingertip bodies (no pads)  |  robot: IK replay"
wpv = lambda P: wp.array(np.ascontiguousarray(P.astype(np.float32)), dtype=wp.vec3)


def render(step):
    X = np.load(os.path.join(sim, "x_%d.npy" % step)).astype(np.float32) * 100.0
    f = min(int(round(step * dt * fps_rec)), len(Q) - 1); bench.joint_q[:] = Q[f]; QFIX.apply(bench.joint_q); bench._fk()
    if FLEX: FLEX.apply(X / 100.0)            # re-pose the finger so it meets the simulated tip body (--flex)
    HIDE.apply()
    Pb = X[sl["bottle"]] if "bottle" in sl else Vb_static.astype(np.float32); Pi = X[sl["inner"]]; Po = X[sl["outer"]]
    # cutaway: the far half of the outer cap as seen from the cutaway camera (-y side)
    # EXACT clip of the outer cap at the vertical plane through its centroid, facing the cut-away camera (-y): no whole-triangle selection,
    # so the cut edge does not pop while the cap turns
    c0 = 0.5 * (Po.min(0) + Po.max(0))                                                   # axis centre = bounding-box centre of the round cap
    Pcut, Fc_ = fixdraw.clip_mesh(Po, surf["outer"][1], [0.0, 1.0, 0.0], -float(c0[1])); Fcut = wp.array(both(Fc_), dtype=wp.int32)
    views = []
    co = Po.mean(0); d = co - cap0                                                       # the close-up and the cutaway follow the outer cap
    for ci, cam in enumerate(cams):
        pos, tgt = np.array(cam["pos"], float), np.array(cam["target"], float)
        if ci == 1: tgt = tgt + [d[0], d[1], 0.6 * d[2]]; pos = np.array([co[0] - 9.0, co[1] - 23.0, max(co[2], 6.0) + 15.0]) if np.hypot(d[0], d[1]) > 3.0 else pos
        if ci == 2: pos, tgt = pos + d, tgt + d
        viewer.set_camera(*look_at(pos, tgt)); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 2.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        if ci == 0:
            fixdraw.reset_mesh(viewer, "/cut_outer")                 # its topology changes every frame (exact clip)
        viewer.log_mesh("/bottle", wpv(Pb), surf["bottle"][2], color=C_BOT, roughness=0.6, backface_culling=False)
        viewer.log_mesh("/inner", wpv(Pi), surf["inner"][2], color=C_IN, roughness=0.7, backface_culling=False)
        viewer.log_mesh("/outer", wpv(Po), surf["outer"][2], color=C_OUT, roughness=0.6, backface_culling=False)
        viewer.log_mesh("/cut_neck", wpv(Pb + CUT), neckFw, color=C_BOT, roughness=0.6, backface_culling=False)
        viewer.log_mesh("/cut_inner", wpv(Pi + CUT), surf["inner"][2], color=C_IN, roughness=0.7, backface_culling=False)
        viewer.log_mesh("/cut_outer", wpv(Pcut + CUT), Fcut, color=C_OUT, roughness=0.6, backface_culling=False)
        for nm, s0, cnt, SFw in links:
            P = X[s0:s0 + cnt]; c = P.mean(0); viewer.log_mesh("/fc_" + nm, wpv(P), SFw, color=C_FC, roughness=0.6, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    top = lay.compose(views, names, TITLE, "t = %5.2f s" % (step * dt), NOTE, "phase: %s   |   scale about 2x: outer cap 60 mm, two-start thread lead 20 mm   |   right hand: thumb + index + middle on the outer cap   |   left hand: thumb + index + middle hold the bottle%s" % (
        phase_at(f), "" if ep["use_left"] else " (NOT in this run: bottle fixed)"))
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
        if k % 50 == 0: print("[cap] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", out)
viewer.close()
