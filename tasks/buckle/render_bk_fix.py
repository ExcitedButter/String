#!/usr/bin/env python
"""Tri-view video of a buckle episode: the whole robot (IK replay) + the simulated male / female parts and straps + the six
force-controlled fingertip links at their SIMULATED poses (orange) + a cut-away copy of the buckle (the housing's plate facing the camera
removed: prongs, hooks, catch bars) + a strip of the tactile signals and the policy's decisions. Modelled on childcap/render_cap.py.
  python render_bk.py --name <episode> [--every 2] [--frames 100,300,...]

RENDER-AUDIT FIX (render_audit/buckle/render_bk_fix.py, copy of buckle/render_bk.py; the task directory is not modified):
  * force-controlled fingertips drawn as their simulated ENVELOPE (solver surface, simulated vertices, no enlargement); the robot's own
    commanded DP + elastomer copies of those six links are removed from the drawing (tools/fixcommon.TipHider); every other hand link stays
    at its IK = kinematic-collider pose.
  * cut-away: the cut copy (male, housing without its front plate, fingertip envelopes) is drawn in the HOUSING's frame (rigid fit of the
    housing to its t = 0 pose), so the housing is still in that panel and only motion relative to it remains (no global wobble).
  * close-up camera target smoothed (Gaussian, 0.15 s) instead of following the per-frame centroid jitter.
  * --armq <npz>: arm joints re-solved for a rigid display placement of the scene (tools/arm_replace.py), --placement yaw,dx,dy,dz.
  * output default: render_audit/buckle/<episode>_fix.mp4"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, re, sys
import numpy as np
CODE = os.path.dirname(os.path.abspath(__file__))                              # this task folder (bk_geom, bk_scene, bk_signals, tools/)
sys.path.insert(0, os.path.join(CODE, "..", "..", "Rendering", "bimanual", "common")); import swpaths as SP  # noqa: E402
FEM = SP.FEM
HERE = SP.out("render_audit", "buckle")                                       # outputs of this renderer: $SW_OUT/render_audit/buckle
BK = SP.out("buckle", make=False)                                             # task run directory (read only): runs/<name>
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [CODE, os.path.join(CODE, "tools"), SP.COMMON]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image, ImageDraw, ImageFont      # noqa: E402
import bk_geom as G, bk_scene as S, bk_signals   # noqa: E402
from String_World.FEM.extensions.bimanual import compliant_hand                            # noqa: E402
import fixcommon                                 # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True); ap.add_argument("--out", default=None); ap.add_argument("--every", type=int, default=2); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2)
ap.add_argument("--frames", default=None, help="comma list of simulation steps: PNGs only"); ap.add_argument("--title", default=None); ap.add_argument("--t1", type=float, default=None)
ap.add_argument("--t0", type=float, default=None); ap.add_argument("--armq", default=None, help="npz from tools/make_armq.py (steps, q, placement)")
ap.add_argument("--frames-dir", default=os.path.join(HERE, "frames"))
ap.add_argument("--hide-arms", action="store_true", help="draw only the two hands (from the flange): the recorded YAM arm IK intersects at the wrists")
a = ap.parse_args()
RUN = os.path.join(BK, "runs", a.name); sim = os.path.join(RUN, "sim"); out = a.out or os.path.join(HERE, a.name + "_fix.mp4")
sgn, ep = bk_signals.series(RUN); info = ep["info"]; dt, sub, se = ep["dt"], ep["sub"], ep["save_every"]; args = ep["args"]
tr = np.load(os.path.join(RUN, "truth.npz")); TT = tr["t"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(sim)) if m)
if a.t1: steps = [s for s in steps if s * dt <= a.t1]
if a.t0: steps = [s for s in steps if s * dt >= a.t0]
# ---- display placement (rigid motion of the whole simulated scene; the simulation is invariant to it) + re-solved arm joints
PLC_R, PLC_P, PLC_D = np.eye(3), np.zeros(3), np.zeros(3); ARMQ = None; PLC_TXT = ""
if a.armq:
    zq = np.load(a.armq, allow_pickle=True); pl = json.loads(str(zq["placement"]))
    ang = np.radians(pl["yaw_deg"]); PLC_R = np.array([[np.cos(ang), -np.sin(ang), 0], [np.sin(ang), np.cos(ang), 0], [0, 0, 1.0]]); PLC_P = np.array(pl["pivot"]); PLC_D = np.array(pl["d"])
    ARMQ = {int(s_): q_ for s_, q_ in zip(zq["steps"], zq["q"])}
    PLC_TXT = " | scene placed %+.0f deg / (%+.0f,%+.0f,%+.0f) cm for display (rigid; physics unchanged), arm IK re-solved" % (pl["yaw_deg"], *PLC_D)
def place(P):
    return ((P - PLC_P) @ PLC_R.T + PLC_P + PLC_D).astype(np.float32) if a.armq else P
def load_X(step):
    return place(np.load(os.path.join(sim, "x_%d.npy" % step)).astype(np.float32) * 100.0)
both = lambda F: np.asarray(F).astype(np.int32).flatten()
sl = S.slices(info); surf = {}
for b in ("male", "female"):
    V, F = compliant_hand.load_obj(os.path.join(info["scene_dir"], b + "_surface.obj")); surf[b] = (V, F, wp.array(both(F), dtype=wp.int32))
Vf_loc = np.load(os.path.join(info["scene_dir"], "female_rest_local.npy")); Ff = surf["female"][1]
keep = Vf_loc[Ff][:, :, 2].mean(1) > -0.0065                    # cut-away: the plate at local z = -TH (world +y, toward the cut-away camera) removed
Fcut = wp.array(both(Ff[keep]), dtype=wp.int32)
straps = {}
for b in ("strap_m", "strap_f"):
    if b in sl: V, F = compliant_hand.load_obj(os.path.join(info["scene_dir"], b + ".obj")); straps[b] = wp.array(both(np.vstack([F, F[:, ::-1]])), dtype=wp.int32)
x0 = np.load(os.path.join(sim, "x_0.npy")).astype(np.float64)
links = [(nm, s0, n, wp.array(both(SF), dtype=wp.int32)) for nm, s0, n, SF in fixcommon.envelope_meshes(ep["meta_file"], x0)]
# housing frame for the cut-away: rigid fit of the (placed) housing to its t = 0 pose
X0p = load_X(0).astype(np.float64); PF0 = X0p[S.slices(info)["female"]]
def housing_inv(Pf):
    R, t = fixcommon.kabsch(PF0, Pf.astype(np.float64)); return R, t        # Pf ~ R PF0 + t
# smoothed close-up camera target (all saved steps' centroids)
_sl = S.slices(info); _C = []
for s_ in steps:
    Xs_ = load_X(s_); _C.append(np.concatenate([Xs_[_sl["female"]].mean(0), Xs_[_sl["male"]].mean(0)]))
CSM = dict(zip(steps, fixcommon.smooth_series(np.array(steps) * dt, np.array(_C), 0.15)))
with np.load(os.path.join(RUN, "motion.npz"), allow_pickle=True) as z: Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"])
PH = ep["phases"]
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
hider = fixcommon.TipHider(bench, ep["meta_file"])
if a.hide_arms:                                   # arms are not simulated; their recorded IK puts link4/link5 of both arms 26-28 mm into each other
    _lab = [str(x).split("/")[-1] for x in bench.model.body_label]
    hider.idx = np.concatenate([hider.idx, [i for i, b in enumerate(_lab) if re.search(r"_(base|link\d|wrist_mount)$", b)]]).astype(np.int64)
CUT = np.array([0.0, 0.0, 160.0])
cams = [{"name": "FRONT (whole robot)", "pos": [0.0, -62.0, 60.0], "target": [0.0, 30.0, 16.0], "fov": 42.0},
        {"name": "BUCKLE AND HANDS (seen from behind the buckle, robot in the back)", "fov": 34.0},
        {"name": "CUT-AWAY (housing plate removed: prongs, hooks, catch bars)", "fov": 30.0}]
disable_distance_fog()
pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c["name"] for c in cams]
C_M, C_F, C_FC, C_ST = (0.92, 0.80, 0.25), (0.25, 0.50, 0.85), (0.95, 0.45, 0.10), (0.35, 0.38, 0.36)

# ---------------------------------------------------------------- the tactile strip
T_ = sgn["t"]; t_end = steps[-1] * dt
W, SH = 3 * pw, 250; ML, MR, MT, MB = 64, 640, 26, 30; PW_, PH_ = W - ML - MR, SH - MT - MB
BG = (14, 17, 20); GRID = (48, 56, 62); TXT = (205, 214, 218); DIM = (128, 142, 148); C_A, C_Y, C_Z, C_T, C_MD = (90, 170, 255), (200, 120, 200), (120, 200, 140), (255, 170, 60), (240, 90, 90)
def font(nm, sz):
    try: return ImageFont.truetype(nm, sz)
    except Exception: return ImageFont.load_default()
f_s, f_b, f_m = font("DejaVuSans.ttf", 12), font("DejaVuSans-Bold.ttf", 13), font("DejaVuSansMono.ttf", 12)
YMIN, YMAX = -4.0, 6.0
X_ = lambda t: ML + PW_ * t / t_end; Y_ = lambda v: MT + PH_ * (1 - (np.clip(v, YMIN, YMAX) - YMIN) / (YMAX - YMIN))
strip0 = Image.new("RGB", (W, SH), BG); d0 = ImageDraw.Draw(strip0)
for v in range(int(YMIN), int(YMAX) + 1, 2):
    d0.line([ML, Y_(v), ML + PW_, Y_(v)], fill=(90, 100, 106) if v == 0 else GRID, width=1); d0.text((ML - 6, Y_(v)), "%d N" % v, font=f_s, fill=DIM, anchor="rm")
for t in np.arange(0, t_end + 1e-9, 2.0): d0.line([X_(t), MT, X_(t), MT + PH_], fill=GRID, width=1); d0.text((X_(t), MT + PH_ + 4), "%d s" % t, font=f_s, fill=DIM, anchor="mt")
from scipy.signal import medfilt
def curve(v, col, w=2):
    v = medfilt(np.asarray(v, float), 5); pts = [(X_(t), Y_(x)) for t, x in zip(T_, v) if t <= t_end]
    if len(pts) > 1: d0.line(pts, fill=col, width=w)
curve(sgn["fy"], C_Y, 1); curve(sgn["fz"], C_Z, 1); curve(sgn["N_right_thumb"], C_T, 1); curve(sgn["N_right_middle"], C_MD, 1); curve(sgn["R"], C_A)
lx = ML + PW_ + 18
LEG = [("axial force between the parts (N): + resists insertion, - pull (after the re-grasp: left hand only)", C_A), ("lateral force on the male part, thickness direction (N)", C_Y), ("lateral force on the male part, squeeze direction (N)", C_Z),
       ("right thumb normal force (N): grip, then squeeze on the top button", C_T), ("right middle finger normal force (N): support, then squeeze on the bottom button", C_MD)]
for i, (txt, col) in enumerate(LEG):
    d0.line([lx, MT + 6 + 15 * i, lx + 22, MT + 6 + 15 * i], fill=col, width=3); d0.text((lx + 30, MT + 6 + 15 * i), txt, font=f_s, fill=TXT, anchor="lm")
d0.text((ML, 6), "TACTILE SIGNALS (tie forces of the force-controlled fingertip links, both hands; 50 ms median) and the policy's decisions", font=f_b, fill=TXT)
KINDS = ("grasp", "hold_tare", "lateral", "click", "stop", "tug", "fastened", "replay_done", "touch", "rib_found", "seated", "clear_candidate", "probe", "held", "cleared", "squeeze_stop", "apart", "pull_out", "end", "index_press", "squeezed", "recentre", "thumb_scan_pick", "verify")
EVT = []; nlat = 0
for e in ep["events"]:
    if e["kind"] not in KINDS: continue
    if e["kind"] == "lateral":
        nlat += 1
        if EVT and EVT[-1]["kind"] == "lateral": EVT[-1] = dict(e, n=EVT[-1]["n"] + 1, corr_mm=[EVT[-1]["corr_mm"][0] + e["corr_mm"][0], EVT[-1]["corr_mm"][1] + e["corr_mm"][1]]); continue
        e = dict(e, n=1)
    EVT.append(e)
def ev_text(e):
    k = e["kind"]
    if k == "grasp": return "thumbs closed by feel: grip %.1f / %.1f N" % (e["N"]["left"]["thumb"], e["N"]["right"]["thumb"])
    if k == "hold_tare": return "both parts held in the air: force tare taken"
    if k == "lateral": return "LATERAL force felt (%+.2f, %+.2f N) -> male part moved along it (%+.1f, %+.1f mm)" % (e["f_y"], e["f_z"], e["corr_mm"][0], e["corr_mm"][1])
    if k == "click": return "CLICK: axial force fell from %.2f to %.2f N -> stop pushing" % (e["R_peak"], e["R_now"])
    if k == "stop": return "axial force %.1f N: stop pushing" % e["R"]
    if k == "tug": return "tug test (%.1f mm in one move): largest pull %.2f N -> %s" % (e["travel_mm"], e["P_peak"], "LATCHED" if e["latched"] else "NOT latched")
    if k == "fastened": return "fastened (felt), pull relieved" if e["felt"] else "fasten FAILED (felt)"
    if k == "replay_done": return "open-loop replay of the nominal trajectory done (no feedback)"
    if k == "touch": return "right hand at the buttons: touch %s N" % "/".join("%.2f" % v for v in e["N"].values())
    if k == "seated": return ("seating pull %.2f N after %.1f mm: catch felt" % (e["P"], e["travel_mm"])) if e["P"] >= args.get("p_seat", 0.5) else ("seating pull: catch NOT felt after %.1f mm (%.2f N; buckle slides along)" % (e["travel_mm"], e["P"]))
    if k == "rib_found": return ("index felt the housing rib (%.2f N) after %.1f mm: hand placed by feel" % (e["Fx"], e["travel_mm"])) if e["found"] else "rib NOT found (%.1f mm)" % e["travel_mm"]
    if k == "clear_candidate": return "probe pull only %.2f N: clear? -> squeeze one more level and probe again" % e["P_max"]
    if k == "probe" and e.get("lag_mm") is None and "squeeze_mm" not in e:
        return "force-only probe: peak pull %.2f N, final pull %.2f N, right hand %.2f N" % (e["P_max"], e.get("P_end", float("nan")), e.get("fR_x_max", float("nan")))
    if k == "cleared" and args.get("force_only"):
        return "PRONGS CLEAR (force decision): probe %.2f N -> pull apart and verify" % e["P_max"]
    if k == "probe" and "squeeze_mm" not in e: return "force-capped probe pull (squeeze %s N, male z %+.1f mm): largest pull %.2f N, links lag %.1f mm, right hand felt %.2f N" % ("/".join("%.1f" % v for v in e["N"].values()), e.get("z_mm", 0.0), e["P_max"], e.get("lag_mm", float("nan")), e.get("fR_x_max", float("nan")))   # round 3 (run_bk3.py)
    if k == "probe": return "probe pull at squeeze %.1f mm (%s N): largest pull %.2f N" % (e["squeeze_mm"], "/".join("%.1f" % v for v in e["N"].values()), e["P_max"])
    if k == "held": return "prongs still hold (%.2f N): back off the pull, squeeze more" % e["P_max"]
    if k == "cleared" and "squeeze_mm" not in e: return "PRONGS CLEAR: probe pull only %.2f N, links followed, housing felt no pull -> pull apart" % e["P_max"]
    if k == "cleared": return "PRONGS CLEAR: probe pull only %.2f N at squeeze %.1f mm -> pull apart" % (e["P_max"], e["squeeze_mm"])
    if k == "squeeze_stop": return "squeeze stopped (%s): %s N after %.1f mm" % (e["why"], "/".join("%.1f" % v for v in e["N"].values()), e["travel_mm"])
    if k == "apart": return ("pull-out 8 mm with the squeeze kept: largest pull %.2f N" if "squeeze" in e and args.get("sq_mode") else "pull-out 12 mm with the squeeze kept: largest pull %.2f N") % e["P_max"]
    if k == "pull_out": return "right hand holds the housing, left hand pulls 28 mm: largest pull %.2f N" % e["P_max"]
    if k == "index_press": return "index pushes the housing up (%.2f N)" % e["N"]
    if k == "bottomed": return "%s: squeeze stops (%s) at %.1f mm, %.2f N" % (e["finger"], e["why"], e["travel_mm"], e["N"])
    if k == "squeezed": return "squeezed by feel: travel %s mm, force %s N (targets %s N)" % ("/".join("%.1f" % v for v in e["travel_mm"].values()), "/".join("%.1f" % v for v in e["N"].values()), "/".join("%.1f" % v for v in e["target"].values()))
    if k == "loaded": return ("both buttons still pushed (%s N): probe" % "/".join("%.1f" % v for v in e["N"].values())) if e["ok"] else "buttons NOT loaded (%s N): no probe" % "/".join("%.1f" % v for v in e["N"].values())
    if k == "recentre": return "held -> male moved sideways to z %+.1f mm, squeeze raised" % e["z_mm"]
    if k == "thumb_scan": return "thumb scan at x %+.1f mm: touch at %.1f mm" % (e["dx_mm"], e["touch_gap_mm"])
    if k == "thumb_scan_pick": return "thumb stays at x %+.1f mm (highest touch = button)" % e["dx_mm"]
    if k == "verify": return "right hand holds the housing, left hand pulls 28 mm: largest pull %.2f N -> %s" % (e["P_max"], "RELEASED (felt)" if e["released"] else "NOT released (felt)")
    return "end: latched felt %s, released felt %s" % (e.get("latched_felt"), e.get("released_felt"))
for e in EVT:
    col = {"click": (200, 150, 90), "tug": (120, 160, 220), "held": (220, 110, 110), "cleared": (120, 220, 140), "probe": (120, 160, 220)}.get(e["kind"])
    if col: d0.line([X_(e["t"]), MT, X_(e["t"]), MT + PH_], fill=col, width=1)


def strip(t):
    im = strip0.copy(); d = ImageDraw.Draw(im); d.line([X_(t), MT - 2, X_(t), MT + PH_ + 2], fill=(255, 255, 255), width=1)
    past = [e for e in EVT if e["t"] <= t + 1e-9][-7:]
    for i, e in enumerate(past):
        d.text((lx, MT + 86 + 16 * i), "%5.2f s  %s" % (e["t"], ev_text(e)), font=f_m, fill=(255, 220, 120) if (e is past[-1]) else DIM, anchor="lm")
    i = int(np.clip(np.searchsorted(T_, t), 0, len(T_) - 1)); j = int(np.argmin(np.abs(TT - t)))
    d.text((ML + 6, MT + 4), "felt: axial %+.2f N  lateral %+.2f %+.2f N  right thumb/middle %.1f/%.1f N" % (sgn["R"][i], sgn["fy"][i], sgn["fz"][i], sgn["N_right_thumb"][i], sgn["N_right_middle"][i]), font=f_m, fill=TXT)
    d.text((ML + 6, MT + 20), "simulated, NOT seen by the policy: male origin %+.1f mm (catch -2.0, click -0.6, end wall +2.8)  prongs in %.1f/%.1f mm  hooks behind bars %d/%d" % (
        tr["ins_mm"][j], tr["defl_top_mm"][j], tr["defl_bot_mm"][j], tr["eng_top"][j], tr["eng_bot"][j]), font=f_m, fill=(150, 200, 150))
    return im


def phase_at(f):
    for nm, f0, f1 in PH:
        if f0 <= f <= f1: return nm
    return "-"


MODE = "closed loop" if (args["fasten"] == "closed" or (args["fasten"] == "none" and args["release"] == "closed")) else "CONTROL"
if args.get("replay"): MODE = "release replay" if args.get("fork") else "open-loop replay"
elif args["release"] == "onesided": MODE = "CONTROL: one-sided squeeze"
elif args["release"] == "insufficient": MODE = "CONTROL: insufficient squeeze"
SCENE = "pre-latched release" if args.get("start") == "latched" else "fasten/release"
TITLE = a.title or "YAM + SHARPA  ·  buckle: %s (%s)" % (SCENE, MODE)
NOTE = "orange: force-controlled fingertip envelopes as simulated (no pads) | other links: IK = collider pose" + PLC_TXT + (" | arms hidden (not simulated)" if a.hide_arms else "")
if args.get("fork"):
    NOTE = "orange: simulated fingertip envelopes (no pads) | IK = collider pose | shared fasten to %.2fs" % (args["fork_step"] * dt) + PLC_TXT
wpv = lambda P: wp.array(np.ascontiguousarray(P.astype(np.float32)), dtype=wp.vec3)


def render(step):
    X = load_X(step)
    f = min(int(round(step * dt * fps_rec)), len(Q) - 1); bench.joint_q[:] = ARMQ[step] if ARMQ is not None else Q[f]; bench._fk(); hider.apply()
    Pm, Pf = X[sl["male"]], X[sl["female"]]; cs = CSM[step]; cf = cs[:3]; cm = cs[3:]; mid = 0.5 * (cf + cm) - [1.5, 0, 0]
    Rh, th = housing_inv(Pf); to_h = lambda P: ((P.astype(np.float64) - th) @ Rh).astype(np.float32)      # into the housing's t = 0 frame
    cf0 = PF0.mean(0)
    views = []
    for ci, cam in enumerate(cams):
        if ci == 0: pos, tgt = np.array(cam["pos"], float), np.array(cam["target"], float)
        elif ci == 1: tgt = np.array([mid[0], cf[1], 0.5 * (cf[2] + cm[2])]); pos = tgt + [3.0, 30.0, 13.0]
        else: tgt = np.array([cf0[0] - 2.2, cf0[1], cf0[2]]) + CUT; pos = tgt + [0.0, 17.0, 1.0]
        viewer.set_camera(*look_at(pos, tgt)); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 2.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        viewer.log_mesh("/male", wpv(Pm), surf["male"][2], color=C_M, roughness=0.6, backface_culling=False)
        viewer.log_mesh("/female", wpv(Pf), surf["female"][2], color=C_F, roughness=0.6, backface_culling=False)
        for b, Fw in straps.items(): viewer.log_mesh("/" + b, wpv(X[sl[b]]), Fw, color=C_ST, roughness=0.9, backface_culling=False)
        viewer.log_mesh("/cut_male", wpv(to_h(Pm) + CUT), surf["male"][2], color=C_M, roughness=0.6, backface_culling=False)
        viewer.log_mesh("/cut_female", wpv(to_h(Pf) + CUT), Fcut, color=C_F, roughness=0.6, backface_culling=False)
        for nm, s0, cnt, SFw in links:
            P = X[s0:s0 + cnt]; c = P.mean(0); viewer.log_mesh("/fc_" + nm, wpv(P), SFw, color=C_FC, roughness=0.6, backface_culling=False)
            viewer.log_mesh("/cut_fc_" + nm, wpv(to_h(P) + CUT), SFw, color=C_FC, roughness=0.6, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    top = lay.compose(views, names, TITLE, "t = %5.2f s" % (step * dt), NOTE, "phase: %s   |   buckle about 2x a 25 mm side-release buckle (male 145 x 50 x 19 mm, housing 80 x 41 x 19 mm)   |   left hand: male part   |   right hand: housing, then the release buttons (thumb + middle)" % phase_at(f))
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
        if k % 50 == 0: print("[bk] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", out)
viewer.close()
