#!/usr/bin/env python
"""Tri-view video of a battery episode (v2 bimanual): the whole robot (IK replay of both arms + hands, YamSharpaBench + ViewerGL
log_state) + every simulated body (battery, box incl. snap tabs and handle, spring plate) + the static cradle and pedestal + the six
force-controlled fingertip links at their SIMULATED poses (orange, fc_<side>_<finger>_tip) + a cut-away copy of the box (its near (-y)
half removed: V-groove, plate, tabs, battery) + a strip of the tactile signals and the policy's decisions. Pattern of childcap/render_cap.py.
  python render_bat.py --name <episode> [--every 2] [--frames 100,300,...] [--title ...]

RENDER-AUDIT FIX (render_audit/battery/render_bat_fix.py, copy of battery/render_bat.py; the task directory is not modified):
  * force-controlled fingertips drawn as their simulated ENVELOPE at actual size (the old copy enlarged them 3 %); the robot's own commanded
    DP + elastomer copies of those six links are removed (tools/fixcommon.TipHider); other hand links stay at their IK = collider pose.
  * cut-away: the cut copy (battery, plate, box without its near half) is drawn in the BOX's frame (rigid fit to its t = 0 pose), so the
    held box does not rise or tilt through the fixed cut-away camera; only motion relative to the box remains.
  * output default: render_audit/battery/<episode>_fix.mp4"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
CODE = os.path.dirname(os.path.abspath(__file__))                              # this task folder (bat_geom, bat_scene2, ...)
sys.path.insert(0, os.path.join(CODE, "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
HERE = SP.out("render_audit", "battery")                                      # outputs of this renderer: $SW_OUT/render_audit/battery
TD = SP.out("battery", make=False)                                            # task run directory (read only): runs/<name>
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [CODE, os.path.join(SP.task_dir("buckle"), "tools"), SP.COMMON]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402,F401
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image, ImageDraw, ImageFont      # noqa: E402
import bat_geom as G, bat_scene2 as S            # noqa: E402
from String_World.FEM.extensions.bimanual import compliant_hand                            # noqa: E402
import fixcommon                                 # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True); ap.add_argument("--out", default=None); ap.add_argument("--every", type=int, default=2); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2)
ap.add_argument("--frames", default=None, help="comma list of simulation steps: PNGs only"); ap.add_argument("--title", default=None); ap.add_argument("--t0", type=float, default=0.0); ap.add_argument("--t1", type=float, default=None)
ap.add_argument("--frames-dir", default=os.path.join(HERE, "frames"))
a = ap.parse_args()
RUN = os.path.join(TD, "runs", a.name); sim = os.path.join(RUN, "sim"); out = a.out or os.path.join(HERE, a.name + "_fix.mp4")
ep = _sw.load_json(os.path.join(RUN, "episode.json")); info = ep["info"]; dt, sub, se = ep["dt"], ep["sub"], ep["save_every"]; args = ep["args"]
tr = np.load(os.path.join(RUN, "truth.npz")); TT = tr["t"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
steps = [s for s in steps if s * dt >= a.t0 and (a.t1 is None or s * dt <= a.t1)]
both = lambda F: np.asarray(F).astype(np.int32).flatten()
sl = S.slices(info); surf = {}
for b in ("battery", "plate", "box"):
    V, F = compliant_hand.load_obj(os.path.join(info["scene_dir"], b + "_surface_local.obj")); surf[b] = (V, F, wp.array(both(F), dtype=wp.int32))
Vx_loc, Fx = surf["box"][0], surf["box"][1]
Fcut = wp.array(both(Fx[Vx_loc[Fx][:, :, 1].mean(1) > -0.0005]), dtype=wp.int32)          # cut-away: the box's near (-y) half removed
statics = []
for nm in ("cradle_v_p", "cradle_v_m", "pedestal"):
    p = os.path.join(info["scene_dir"], nm + ".obj")
    if os.path.exists(p): V, F = compliant_hand.load_obj(p); statics.append((nm, (V * 100).astype(np.float32), wp.array(both(F), dtype=wp.int32)))
x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64)
links = [(nm, s0, n, wp.array(both(SF), dtype=wp.int32)) for nm, s0, n, SF in fixcommon.envelope_meshes(ep["meta_file"], x0)]
PX0 = x0[sl["box"]] * 100.0                                                                     # box at t = 0 (cut-away reference frame)
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"])
PH = ep["phases"]
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
hider = fixcommon.TipHider(bench, ep["meta_file"])
O = np.array(info["origin"]) * 100; BOXC = O + [4.0, 0.0, 1.0]                              # cm: nominal box centre (camera target)
CUT = np.array([0.0, 0.0, 160.0])                                                           # the cut-away copy floats here, out of the other cameras' view
cams = [{"name": "FRONT (whole robot)", "pos": [0.0, -62.0, 60.0], "target": [0.0, 30.0, 14.0], "fov": 42.0},
        {"name": "BOX, BATTERY AND HANDS (close-up)", "pos": [BOXC[0] + 16.0, BOXC[1] - 24.0, BOXC[2] + 16.0], "target": [BOXC[0], BOXC[1] - 1.0, BOXC[2] - 1.0], "fov": 36.0},
        {"name": "CUT-AWAY OF THE BOX (near half removed): groove, spring plate, snap tabs", "pos": [BOXC[0], BOXC[1] - 19.0, BOXC[2] + 4.0 + CUT[2]], "target": [BOXC[0], BOXC[1], BOXC[2] + 0.3 + CUT[2]], "fov": 34.0}]
disable_distance_fog()
pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c["name"] for c in cams]
C_BAT, C_BOX, C_PLATE, C_STAT, C_FC = (0.15, 0.62, 0.30), (0.25, 0.50, 0.85), (0.85, 0.80, 0.30), (0.45, 0.45, 0.48), (0.95, 0.45, 0.10)

# ---------------------------------------------------------------- tactile series (the policy's quantities, every saved step)
sg = np.load(os.path.join(RUN, "signals.npz")); T_ = sg["right_thumb_tip__t"]
RL = ["right_%s_tip" % f for f in ("thumb", "index", "middle")]; LL = ["left_%s_tip" % f for f in ("thumb", "index", "middle")]
Sr = sum(sg[L + "__force"] - sg["free_" + L] for L in RL); Fenv = -(Sr - sg["hold_S"])
t_hold = float(np.load(os.path.join(RUN, "hold_tare_t.npy"))[0]) if os.path.exists(os.path.join(RUN, "hold_tare_t.npy")) and len(np.load(os.path.join(RUN, "hold_tare_t.npy"))) else 1e9
NL = sum(np.abs((sg[L + "__force"] - sg["free_" + L])[:, 0]) for L in LL)
from scipy.signal import medfilt
NL = medfilt(NL, 7)                                   # 70 ms median: every solver restart (segment boundary) puts a one-step spike on the tie forces
Fenv = np.c_[[medfilt(Fenv[:, i], 5) for i in range(3)]].T
t_end = steps[-1] * dt; t_beg = steps[0] * dt
W, SH = 3 * pw, 270; ML, MR, MT, MB = 64, 600, 26, 30; PW_, PH_ = W - ML - MR, SH - MT - MB
BG = (14, 17, 20); GRID = (48, 56, 62); TXT = (205, 214, 218); DIM = (128, 142, 148); C_R, C_U, C_Y, C_L = (90, 170, 255), (255, 170, 60), (120, 200, 140), (200, 120, 200)
def font(nm, sz):
    try: return ImageFont.truetype(nm, sz)
    except Exception: return ImageFont.load_default()
f_s, f_b, f_m = font("DejaVuSans.ttf", 12), font("DejaVuSans-Bold.ttf", 13), font("DejaVuSansMono.ttf", 12)
YMIN, YMAX = -3.0, 13.0
X_ = lambda t: ML + PW_ * (t - t_beg) / max(t_end - t_beg, 1e-6); Y_ = lambda v: MT + PH_ * (1 - (np.clip(v, YMIN, YMAX) - YMIN) / (YMAX - YMIN))
strip0 = Image.new("RGB", (W, SH), BG); d0 = ImageDraw.Draw(strip0)
for v in range(-2, int(YMAX) + 1, 2):
    d0.line([ML, Y_(v), ML + PW_, Y_(v)], fill=(90, 100, 106) if v == 0 else GRID, width=1); d0.text((ML - 6, Y_(v)), "%d" % v, font=f_s, fill=DIM, anchor="rm")
for t in np.arange(np.ceil(t_beg), t_end + 1e-9, 1.0): d0.line([X_(t), MT, X_(t), MT + PH_], fill=GRID, width=1); d0.text((X_(t), MT + PH_ + 4), "%d s" % t, font=f_s, fill=DIM, anchor="mt")
def curve(v, col, w=2, after=None):
    pts = [(X_(t), Y_(x)) for t, x in zip(T_, v) if t_beg <= t <= t_end and (after is None or t >= after)]
    if len(pts) > 1: d0.line(pts, fill=col, width=w)
curve(NL / 10.0, C_L, 1)
curve(Fenv[:, 0], C_R, 2, t_hold); curve(Fenv[:, 2], C_U, 2, t_hold); curve(Fenv[:, 1], C_Y, 1, t_hold)
lx = ML + PW_ + 18
LEG = [("R_ax  axial resistance to the push (N)", C_R), ("F_up  upward push of the box on the battery (N)", C_U), ("F_lat  lateral force (N)", C_Y), ("left-hand squeeze on the handle (sum, / 10, N)", C_L)]
for i, (txt, col) in enumerate(LEG):
    d0.line([lx, MT + 8 + 15 * i, lx + 22, MT + 8 + 15 * i], fill=col, width=3); d0.text((lx + 30, MT + 8 + 15 * i), txt, font=f_s, fill=TXT, anchor="lm")
d0.text((ML, 6), "TACTILE SIGNALS of the right hand (tie forces of its force-controlled fingertips, minus the in-air hold tare) and the policy's decisions", font=f_b, fill=TXT)
KINDS = ("box_grasp", "grasp", "hold_tare", "settle_lateral", "settled", "contact", "push_blocked", "pushed", "click", "lower_blocked_yaw", "lower_blocked_push", "lower_blocked_lat", "lowered", "seat", "seated_felt", "tug", "end", "replay_done")
EVT = [e for e in ep["events"] if e["kind"] in KINDS]
def ev_text(e):
    k = e["kind"]
    if k == "box_grasp": return "left hand holds the box: squeeze %s N" % "/".join("%.1f" % e["N"][f] for f in ("thumb", "index", "middle"))
    if k == "grasp": return "battery grasped: %s N" % "/".join("%.1f" % e["N"][f] for f in ("thumb", "index", "middle"))
    if k == "hold_tare": return "held over the box: tare"
    if k == "settle_lateral": return "- end on one V face (F_lat %.2f N) -> move %.1f mm" % (e["F_lat"], e["dy_mm"])
    if k == "settled": return "- end resting in the groove" if e["ok"] else "- end: no groove felt"
    if k == "contact": return "spring contact felt at %.1f mm" % e["travel_mm"]
    if k == "push_blocked": return "BLOCKED (slope %.1f N/mm): back off, shift sideways" % e["k_fit"]
    if k == "pushed": return "pushed %.1f mm into the spring: %.2f N, slope %.2f N/mm (%s)" % (e["comp"], e.get("R_ax", 0.0), e["k_fit"], "spring" if e.get("spring") else "not a spring")
    if k == "click": return "CLICK: F_up %.2f -> %.2f N at tilt %.0f deg" % (e["peak"], e["F_up"], e["tilt"])
    if k == "lower_blocked_yaw": return "+ end blocked, lateral %.2f N -> yaw %+.1f deg" % (e["F_lat"], e["dyaw"])
    if k == "lower_blocked_push": return "+ end blocked -> push 1 mm further into the spring"
    if k == "lower_blocked_lat": return "- end on a V face (lateral %.2f N) -> move it %.1f mm" % (e["F_lat"], e["dy_mm"])
    if k == "lowered": return "flat: %s" % ("clicked" if e["clicked"] else "no click felt (tug decides)")
    if k == "seated_felt": return "pressed, unloaded"
    if k == "seat": return "hand gave way %.1f mm: + post %s" % (e["moved_mm"], "FELT" if e["post_felt"] else "not felt")
    if k == "tug": return "tug: pull %.2f N -> %s" % (e["pull"], "RETAINED" if e["retained"] else "NOT retained")
    if k == "replay_done": return "open-loop replay finished"
    return "end: release, retreat"
for e in EVT:
    col = {"click": (200, 150, 90), "tug": (120, 160, 220), "push_blocked": (220, 110, 110), "lower_blocked_yaw": (220, 110, 110), "lower_blocked_push": (220, 110, 110)}.get(e["kind"])
    if col and t_beg <= e["t"] <= t_end: d0.line([X_(e["t"]), MT, X_(e["t"]), MT + PH_], fill=col, width=1)


def strip(t):
    im = strip0.copy(); d = ImageDraw.Draw(im); d.line([X_(t), MT - 2, X_(t), MT + PH_ + 2], fill=(255, 255, 255), width=1)
    past = [e for e in EVT if e["t"] <= t + 1e-9][-9:]
    for i, e in enumerate(past):
        d.text((lx, MT + 100 + 14 * i), "%5.2f s  %s" % (e["t"], ev_text(e)), font=f_m, fill=(255, 220, 120) if (e is past[-1]) else DIM, anchor="lm")
    i = int(np.clip(np.searchsorted(T_, t), 0, len(T_) - 1)); j = int(np.argmin(np.abs(TT - t)))
    sig = "R_ax %+.2f  F_up %+.2f  F_lat %+.2f N" % tuple(Fenv[i][[0, 2, 1]]) if t >= t_hold else "(before the hold tare)"
    d.text((ML + 6, MT + 4), sig, font=f_m, fill=TXT)
    d.text((lx, MT + 66), "truth (not seen by the policy): battery %s, tilt %.1f deg," % ("SEATED" if tr["seated"][j] else "not seated", tr["tilt"][j]), font=f_m, fill=(150, 200, 160))
    d.text((lx, MT + 80), "+ end %.1f mm from the post, lips open %.2f mm, box pitch %.1f deg" % (tr["plus_gap"][j], tr["lip_open"][j], tr["box_pitch"][j]), font=f_m, fill=(150, 200, 160))
    return im


def phase_at(f):
    for nm, f0, f1 in PH:
        if f0 <= f <= f1: return nm
    return "-"


TITLE = a.title or "YAM + SHARPA  ·  battery into a hand-held box, by feel (%s)" % ("OPEN-LOOP replay of the nominal commands" if args.get("replay") else "closed loop")
NOTE = "orange: force-controlled fingertip envelopes as simulated (no pads) | other links: IK = collider pose | cut-away in the box frame"
wpv = lambda P: wp.array(np.ascontiguousarray(P.astype(np.float32)), dtype=wp.vec3)


def render(step):
    X = np.load(os.path.join(sim, "x_%d.npy" % step)).astype(np.float32) * 100.0
    f = min(int(round(step * dt * fps_rec)), len(Q) - 1); bench.joint_q[:] = Q[f]; bench._fk(); hider.apply()
    Pb, Pp, Px = X[sl["battery"]], X[sl["plate"]], X[sl["box"]]
    Rb_, tb_ = fixcommon.kabsch(PX0, Px.astype(np.float64)); to_b = lambda P: ((P.astype(np.float64) - tb_) @ Rb_).astype(np.float32)   # into the box's t = 0 frame
    views = []
    for ci, cam in enumerate(cams):
        viewer.set_camera(*look_at(np.array(cam["pos"], float), np.array(cam["target"], float))); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 2.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        viewer.log_mesh("/battery", wpv(Pb), surf["battery"][2], color=C_BAT, roughness=0.5, backface_culling=False)
        viewer.log_mesh("/plate", wpv(Pp), surf["plate"][2], color=C_PLATE, roughness=0.6, backface_culling=False)
        viewer.log_mesh("/box", wpv(Px), surf["box"][2], color=C_BOX, roughness=0.6, backface_culling=False)
        for nm, V, Fw in statics: viewer.log_mesh("/" + nm, wpv(V), Fw, color=C_STAT, roughness=0.8, backface_culling=False)
        viewer.log_mesh("/cut_battery", wpv(to_b(Pb) + CUT), surf["battery"][2], color=C_BAT, roughness=0.5, backface_culling=False)
        viewer.log_mesh("/cut_plate", wpv(to_b(Pp) + CUT), surf["plate"][2], color=C_PLATE, roughness=0.6, backface_culling=False)
        viewer.log_mesh("/cut_box", wpv(to_b(Px) + CUT), Fcut, color=C_BOX, roughness=0.6, backface_culling=False)
        for nm, s0, cnt, SFw in links:
            P = X[s0:s0 + cnt]; viewer.log_mesh("/fc_" + nm, wpv(P), SFw, color=C_FC, roughness=0.6, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    top = lay.compose(views, names, TITLE, "t = %5.2f s" % (step * dt), NOTE, "phase: %s   |   battery 2x AA (D 29 mm, L 101 mm)   |   left hand: thumb + index + middle hold the box by its handle   |   right hand: thumb + index + middle hold the battery" % phase_at(f))
    img = Image.new("RGB", (top.width, top.height + SH), BG); img.paste(top, (0, 0)); img.paste(strip(step * dt), (0, top.height))
    return img


if a.frames:
    os.makedirs(a.frames_dir, exist_ok=True)
    for s in [int(v) for v in a.frames.split(",")]:
        s = min(steps, key=lambda q: abs(q - s)); render(s).save(os.path.join(a.frames_dir, "%s_fix_%05d.png" % (a.name, s))); print("frame", s)
else:
    todo = steps[::a.every]
    w = iio.get_writer(out, fps=1.0 / (dt * se * a.every), codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for k, s in enumerate(todo):
        w.append_data(np.asarray(render(s)))
        if k % 50 == 0: print("[bat] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", out)
viewer.close()
