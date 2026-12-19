#!/usr/bin/env python
"""[render_audit FIXED copy of sweep/lockpick/render_lock.py: IK copies of the force-controlled links hidden (fixdraw.Hider), the simulated
bodies drawn; cut-away = exact clip at the fixed plane y = O_y (stable); outputs only under render_audit/lockpick/.]
Tri-view video of a lock-picking episode: the whole robot (IK replay) + the simulated lock (plug, key pins, drivers, housing collider),
wrench and pick + the six force-controlled finger links at their SIMULATED poses (orange) + a cut-away copy of the lock (near half of the
plug and of the housing removed: the pin stacks and the shear line) + a strip of the tactile signals and the policy's decisions.
  python render_lock.py --name <episode> [--every 2] [--frames 100,300,...]"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
CODE = os.path.dirname(os.path.abspath(__file__))                              # this task folder (lock_mesh, lock_scene)
sys.path.insert(0, os.path.join(CODE, "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
HERE = SP.out("sweep", "lockpick", make=False)                                # task run directory (read only): runs/<name>
OUTD = SP.out("render_audit", "lockpick")                                     # outputs of this renderer: $SW_OUT/render_audit/lockpick
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [CODE, SP.COMMON]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image, ImageDraw, ImageFont      # noqa: E402
import lock_mesh as M, lock_scene as S           # noqa: E402
from String_World.FEM.extensions.bimanual import compliant_hand                            # noqa: E402
import fixdraw                                   # noqa: E402
from scipy.signal import medfilt                 # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True); ap.add_argument("--out", default=None); ap.add_argument("--every", type=int, default=2); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2)
ap.add_argument("--frames", default=None, help="comma list of simulation steps: PNGs only"); ap.add_argument("--title", default=None); ap.add_argument("--t1", type=float, default=None)
ap.add_argument("--runs", default=None, help="directory holding runs/<name> (default: the task directory)")
ap.add_argument("--flex", action="store_true", help="re-solve the finger joints of each force-controlled finger so the drawn finger meets its simulated tip body (render-side; the simulated colliders stayed at the commanded pose)")
a = ap.parse_args()
if a.runs: HERE = a.runs
RUN = os.path.join(HERE, "runs", a.name); sim = os.path.join(RUN, "sim"); out = a.out or os.path.join(OUTD, a.name + "_fix.mp4")
ep = _sw.load_json(os.path.join(RUN, "episode.json")); sg = np.load(os.path.join(RUN, "signals.npz")); info = ep["info"]; dt, sub, se = ep["dt"], ep["sub"], ep["save_every"]; args = ep["args"]; lp = info["lp"]
tr = np.load(os.path.join(RUN, "truth.npz")); TT = tr["t"]; T_ = sg["tr_t"]
Fp = medfilt(sg["tr_Fz"] - sg["tare_pick"][2], 5); Tw = medfilt((sg["tr_M"] - sg["tare_wm"]) * 1e3, 5)          # N, mN m (50 ms median)
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
if a.t1: steps = [s for s in steps if s * dt <= a.t1]
both = lambda F: np.asarray(F).astype(np.int32).flatten()
sl = S.body_slices(info); O = np.array(info["O"]) * 100
surf = {}
for b in info["order"]:
    V, F = compliant_hand.load_obj(os.path.join(info["scene_dir"], b + "_surface.obj")); surf[b] = (V, F, wp.array(both(F), dtype=wp.int32))
Vh, Fh = compliant_hand.load_obj(os.path.join(info["scene_dir"], "housing.obj")); Vh = Vh * 100; Fhw = wp.array(both(Fh), dtype=wp.int32)
# cut-away: EXACT clip at the fixed plane y = O_y (keep the far half); the housing once, the plug every frame (no whole-triangle selection -> no popping)
Vh_cut, Fh_cut = fixdraw.clip_mesh(Vh, Fh, [0.0, 1.0, 0.0], -O[1]); Fh_farw = wp.array(both(Fh_cut), dtype=wp.int32)
def box(lo, hi):
    lo, hi = np.array(lo, float), np.array(hi, float); V = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    F = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]; return V, wp.array(both(F), dtype=wp.int32)
POST = box([O[0] - 4.6, O[1] + 1.1, 0.0], [O[0] - 3.1, O[1] + 2.0, O[2] - 2.1]);   # decorative stand (not simulated): moved under the back-left corner, out of the left index finger's path (render_audit)
BASE = box([O[0] - 8.0, O[1] - 5.0, 0.0], [O[0] + 0.5, O[1] + 5.0, 0.6])
meta = _sw.load_json(ep["meta_file"]); x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64); links = []
for nm, g in meta["links"].items():
    P0, SF = compliant_hand.load_obj(g["surface"]); first = int(np.argmin(np.linalg.norm(x0 - np.array(g["anchors"][0]), axis=1))); k = int(np.argmin(np.linalg.norm(P0 - np.array(g["anchors"][0]), axis=1)))
    links.append((nm, first - k, g["n_vertices"], wp.array(both(SF), dtype=wp.int32)))
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"])
PH = ep["phases"]
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
HIDE = fixdraw.Hider(bench, fixdraw.Hider.compliant_parts(ep["meta_file"]))   # the IK copies of the force-controlled links are not drawn
FLEX = fixdraw.TipFixer(bench, ep["meta_file"], x0, Q[0]) if a.flex else None
CUT = np.array([0.0, 0.0, 160.0])                 # the cut-away copy floats here, out of the other cameras' view
cams = [{"name": "FRONT (whole robot)", "pos": [0.0, -62.0, 60.0], "target": [0.0, 30.0, 16.0], "fov": 42.0},
        {"name": "LOCK AND HANDS (close-up)", "pos": [O[0] + 21.0, O[1] - 19.0, O[2] + 13.0], "target": [O[0] + 1.5, O[1] - 1.0, O[2] - 0.5], "fov": 30.0},
        {"name": "CUT-AWAY (near half of plug and housing removed): key pins red, drivers blue", "pos": [O[0] - 1.6, O[1] - 15.5, O[2] + 1.6 + CUT[2]], "target": [O[0] - 1.6, O[1], O[2] + 1.0 + CUT[2]], "fov": 30.0}]
disable_distance_fog()
pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c["name"] for c in cams]
C_PLUG, C_KP, C_DR, C_HOUSE, C_FC, C_PICK, C_WR, C_STAND = (0.85, 0.66, 0.25), (0.90, 0.28, 0.22), (0.25, 0.50, 0.92), (0.50, 0.54, 0.58), (0.95, 0.45, 0.10), (0.90, 0.92, 0.95), (0.35, 0.75, 0.40), (0.30, 0.32, 0.34)

# ---------------------------------------------------------------- the tactile strip
t_end = steps[-1] * dt
W, SH = 3 * pw, 250; ML, MR, MT, MB = 64, 640, 26, 30; PW_, PH_ = W - ML - MR, SH - MT - MB
BG = (14, 17, 20); GRID = (48, 56, 62); TXT = (205, 214, 218); DIM = (128, 142, 148); C_F, C_T = (90, 170, 255), (255, 170, 60)
def font(nm, sz):
    try: return ImageFont.truetype(nm, sz)
    except Exception: return ImageFont.load_default()
f_s, f_b, f_m = font("DejaVuSans.ttf", 12), font("DejaVuSans-Bold.ttf", 13), font("DejaVuSansMono.ttf", 12)
YMIN, YMAX = -0.2, 1.0; TSC = 20.0 if (args["tau_fixed"] or 0) < 25 else 50.0       # mN m per 1.0 of the axis
X_ = lambda t: ML + PW_ * t / t_end; Y_ = lambda v: MT + PH_ * (1 - (np.clip(v, YMIN, YMAX) - YMIN) / (YMAX - YMIN))
strip0 = Image.new("RGB", (W, SH), BG); d0 = ImageDraw.Draw(strip0)
for v in np.arange(YMIN, YMAX + 1e-9, 0.2):
    d0.line([ML, Y_(v), ML + PW_, Y_(v)], fill=(90, 100, 106) if abs(v) < 1e-9 else GRID, width=1); d0.text((ML - 6, Y_(v)), "%.1f" % v, font=f_s, fill=DIM, anchor="rm")
tick = 2.0 if t_end < 40 else 5.0
for t in np.arange(0, t_end + 1e-9, tick): d0.line([X_(t), MT, X_(t), MT + PH_], fill=GRID, width=1); d0.text((X_(t), MT + PH_ + 4), "%d s" % t, font=f_s, fill=DIM, anchor="mt")
def curve(v, col, w=2):
    pts = [(X_(t), Y_(x)) for t, x in zip(T_, v) if t <= t_end]
    if len(pts) > 1: d0.line(pts, fill=col, width=w)
curve(Tw / TSC, C_T); curve(Fp, C_F)
lx = ML + PW_ + 18
LEG = [("F_pick  force of the pick tip on a pin (N) = vertical sum of the 5 ties holding the pick", C_F), ("tau_w  torque of the wrench finger about the plug axis (x %.0f mN m)" % TSC, C_T)]
for i, (txt, col) in enumerate(LEG):
    d0.line([lx, MT + 8 + 17 * i, lx + 22, MT + 8 + 17 * i], fill=col, width=3); d0.text((lx + 30, MT + 8 + 17 * i), txt, font=f_s, fill=TXT, anchor="lm")
d0.text((ML, 6), "TACTILE SIGNALS (tie forces of the force-controlled finger links, tare removed, 50 ms median) and the policy's decisions", font=f_b, fill=TXT)
EVT = [e for e in ep["events"] if e["kind"] in ("tare", "touch_wrench", "tension", "yield_test", "not_binding", "recount", "probe", "lift", "decide", "torque_up", "torque_down", "SET", "YIELD", "fail", "turn", "blocked", "wrench_lost", "end")]
def ev_text(e):
    k = e["kind"]
    if k == "tare": return "pick grasped (thumb closed), tare taken in the air"
    if k == "touch_wrench": return "wrench handle touched (%.1f mNm)" % (e["tau"] * 1e3)
    if k == "tension": return "torque regulated: %.1f mNm (target %.1f)%s" % (e["tau"] * 1e3, e["target"] * 1e3, "  PLUG YIELDS" if e["result"] == "yield" else "")
    if k == "not_binding": return "pin %d ran into its end stop without a set: it was not the binder" % (e["pin"] + 1)
    if k == "recount": return "all pins counted as set, plug not free: probe all again"
    if k == "yield_test": return "finger advanced (pick %s): torque comes back by %s%s" % (e.get("pick", "in"), "/".join("%.0f%%" % (100 * g) for g in e["gains"]), " -> PLUG FREE" if e["yields"] else " -> a pin still binds")
    if k in ("probe", "lift"): return "%s pin %d to %.1f mm: feels %.2f N, torque %.1f -> %.1f%s" % ("probe" if k == "probe" else "PUMP", e["pin"] + 1, e["h"], e.get("F_bind", e.get("F_peak", 0.0)), e["tau0"] * 1e3, e["tau1"] * 1e3, "  = SET" if e["set"] else "")
    if k == "decide": return ("pin %d is STIFF: it binds (%s N)" % (e["binder"] + 1, "/".join("%.2f" % v for v in e["peaks"].values()))) if e["binder"] is not None else "no pin stands out (%s N)" % "/".join("%.2f" % v for v in e["peaks"].values())
    if k == "torque_up": return "no pin binds -> MORE torque: target %.1f mNm" % (e["tau_target"] * 1e3)
    if k == "torque_down": return "JAM (%s) -> LESS torque: %.1f mNm" % (e["reason"].split(":")[-1].strip(), e["tau_target"] * 1e3)
    if k == "SET": return "PIN %d SET (torque dropped: the plug turned a step); left: %s" % (e["pin"] + 1, ",".join(str(j + 1) for j in e["unset"]) or "none")
    if k == "YIELD": return "THE PLUG YIELDS: all pins set -> pick out, turn"
    if k == "fail": return "FAILED: %s" % e["reason"]
    if k == "turn": return "turning: finger at %.0f deg, torque %.1f mNm" % (e["cmd_deg"], e["tau"] * 1e3)
    if k == "blocked": return "turn BLOCKED at %.0f deg" % e["cmd_deg"]
    if k == "wrench_lost": return "WRENCH LOST at %.0f deg: torque %.1f < %.1f mNm needed, finger force %.2f N" % (e["cmd_deg"], e["tau"] * 1e3, e["tau_need"] * 1e3, e["finger_force"])
    return "end: %s" % ("lock OPEN, plug turned" if e.get("opened") else ("replay finished" if e.get("mode") == "replay" else "lock NOT opened"))
for e in EVT:
    col = {"SET": (120, 220, 140), "YIELD": (255, 255, 255), "torque_up": (200, 150, 90), "torque_down": (220, 110, 110), "fail": (220, 80, 80), "wrench_lost": (220, 80, 80)}.get(e["kind"])
    if col: d0.line([X_(e["t"]), MT, X_(e["t"]), MT + PH_], fill=col, width=1)


def strip(t):
    im = strip0.copy(); d = ImageDraw.Draw(im); d.line([X_(t), MT - 2, X_(t), MT + PH_ + 2], fill=(255, 255, 255), width=1)
    past = [e for e in EVT if e["t"] <= t + 1e-9][-8:]
    for i, e in enumerate(past):
        d.text((lx, MT + 52 + 16 * i), "%5.2f s  %s" % (e["t"], ev_text(e)), font=f_m, fill=(255, 220, 120) if (e is past[-1]) else DIM, anchor="lm")
    i = int(np.clip(np.searchsorted(T_, t), 0, len(T_) - 1)); j = int(np.argmin(np.abs(TT - t)))
    d.text((ML + 6, MT + 4), "F_pick %+.2f N   tau_w %+.1f mNm   |   simulated (NOT seen by the policy): plug %+.1f deg, key pins %s mm, drivers %s mm" % (
        Fp[i], Tw[i], tr["plug"][j], "/".join("%.1f" % v for v in tr["kp"][j]), "/".join("%.1f" % v for v in tr["dr"][j])), font=f_m, fill=TXT)
    return im


def phase_at(f):
    for nm, f0, f1 in PH:
        if f0 <= f <= f1: return nm
    return "-"


mode = "closed loop" if args["mode"] == "closed" and args["tau_fixed"] is None else ("CONTROL: torque fixed %.0f mN m" % args["tau_fixed"] if args["mode"] == "closed" else "CONTROL: open loop replay of %s" % args["ref"])
TITLE = a.title or "YAM + SHARPA  ·  lock picking by feel (%s, lock %d)" % (mode, lp["seed"])
NOTE = "orange: the simulated force-controlled finger bodies (no pads)  |  robot: IK replay"
wpv = lambda P: wp.array(np.ascontiguousarray(P.astype(np.float32)), dtype=wp.vec3)
pins = ["kp%d" % i for i in range(3)] + ["dr%d" % i for i in range(3)]


def render(step):
    X = np.load(os.path.join(sim, "x_%d.npy" % step)).astype(np.float32) * 100.0
    f = min(int(round(step * dt * fps_rec)), len(Q) - 1); bench.joint_q[:] = Q[f]; bench._fk()
    if FLEX: FLEX.apply(X / 100.0)            # re-pose the finger so it meets the simulated tip body (--flex)
    HIDE.apply()
    Pp = X[sl["plug"]]; Pcut, Fc_ = fixdraw.clip_mesh(Pp, surf["plug"][1], [0.0, 1.0, 0.0], -O[1]); Fcut = wp.array(both(Fc_), dtype=wp.int32)
    views = []
    for ci, cam in enumerate(cams):
        viewer.set_camera(*look_at(np.array(cam["pos"], float), np.array(cam["target"], float))); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 2.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        if ci == 0:
            fixdraw.reset_mesh(viewer, "/cut_plug")                 # its topology changes every frame (exact clip)
        viewer.log_mesh("/plug", wpv(Pp), surf["plug"][2], color=C_PLUG, roughness=0.5, backface_culling=False)
        viewer.log_mesh("/housing", wpv(Vh), Fhw, color=C_HOUSE, roughness=0.7, backface_culling=False)
        viewer.log_mesh("/post", wpv(POST[0]), POST[1], color=C_STAND, roughness=0.8, backface_culling=False); viewer.log_mesh("/base", wpv(BASE[0]), BASE[1], color=C_STAND, roughness=0.8, backface_culling=False)
        viewer.log_mesh("/cut_plug", wpv(Pcut + CUT), Fcut, color=C_PLUG, roughness=0.5, backface_culling=False)
        viewer.log_mesh("/cut_housing", wpv(Vh_cut + CUT), Fh_farw, color=C_HOUSE, roughness=0.7, backface_culling=False)
        for nm in pins:
            col = C_KP if nm.startswith("kp") else C_DR
            viewer.log_mesh("/" + nm, wpv(X[sl[nm]]), surf[nm][2], color=col, roughness=0.6, backface_culling=False); viewer.log_mesh("/cut_" + nm, wpv(X[sl[nm]] + CUT), surf[nm][2], color=col, roughness=0.6, backface_culling=False)
        for nm, col in (("pick", C_PICK), ("wrench", C_WR)):
            viewer.log_mesh("/" + nm, wpv(X[sl[nm]]), surf[nm][2], color=col, roughness=0.5, backface_culling=False); viewer.log_mesh("/cut_" + nm, wpv(X[sl[nm]] + CUT), surf[nm][2], color=col, roughness=0.5, backface_culling=False)
        for nm, s0, cnt, SFw in links:
            P = X[s0:s0 + cnt]; c = P.mean(0); viewer.log_mesh("/fc_" + nm, wpv(P), SFw, color=C_FC, roughness=0.6, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    top = lay.compose(views, names, TITLE, "t = %5.2f s" % (step * dt), NOTE, "phase: %s   |   scale about 2.5x: plug 40 mm, pins 6 mm   |   left index finger presses the tension wrench (in the keyway)   |   right hand holds the pick: thumb on top, index + middle below" % phase_at(f))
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
        if k % 50 == 0: print("[lock] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", out)
viewer.close()
