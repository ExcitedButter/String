#!/usr/bin/env python
"""[render_audit FIXED copy of button/render_button5.py: the robot's IK copies of the force-controlled thumb tips are hidden (fixdraw.Hider);
only the simulated tip bodies (orange) are drawn there. Reads the task directory (BUTTON_DIR), writes only to --out.]
Tri-view video of a button run with the whole robot: the two YAM arms and Sharpa hands replay the recorded joint trajectory (the hand
asset's motion.npz); the simulated panels and the stud (x_<step>.npy) are drawn on top. Modelled on jenga/render_jenga.py.
  EGL_DEVICE=<gpu> python render_button.py --name <run name> --out out.mp4 [--every 2] [--frames 0,100,...]"""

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
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")] + [SP.COMMON]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image                            # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True); ap.add_argument("--out", required=True)
ap.add_argument("--every", type=int, default=2); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2)
ap.add_argument("--frames", default=None, help="comma list of saved-frame indices: PNGs next to --out only")
ap.add_argument("--strip", action="store_true", help="plotted tactile strip under the views: both thumbs' tie forces and the fraction of the rim beyond panel B over time, a cursor at the current time, the policy's decisions as ticks")
ap.add_argument("--t-axis", type=float, default=None, help="s: length of the strip's time axis (same for two videos shown side by side)")
ap.add_argument("--hold-to", type=float, default=None, help="s: repeat the last frame until this time (side-by-side videos of different length)")
ap.add_argument("--labels", default=None, help="json {phase: caption} overriding the phase captions")
ap.add_argument("--title", default="YAM + SHARPA - sewn button held by a two-finger friction pinch (NOT fully through)")
ap.add_argument("--flex", action="store_true", help="re-solve the finger joints of each force-controlled finger so the drawn finger meets its simulated tip body (render-side; the simulated colliders stayed at the commanded pose)")
a = ap.parse_args()
HERE = os.environ.get("BUTTON_DIR", SP.out(os.environ.get("SW_BUTTON_DIR", "button"), make=False))   # task directory (read only)
meta = _sw.load_json(os.path.join(HERE, a.name + "_meta.json")); cfg = _sw.load_json(os.path.join(HERE, a.name + ".json"))
run = os.path.join(HERE, a.name); AS = meta["asset"]; dt = meta["dt"]; n_sub = int(cfg["simulation"]["save_every"]); fps_out = 1.0 / (dt * n_sub); sub = meta["substeps"]
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
tr = np.load(os.path.join(HERE, a.name + "_trace.npz")) if os.path.exists(os.path.join(HERE, a.name + "_trace.npz")) else None
L = lambda n: np.load(os.path.join(AS, n))
pin = np.load(os.path.join(HERE, a.name + "_pinch.npz")) if os.path.exists(os.path.join(HERE, a.name + "_pinch.npz")) else None
parts = []
for nm, col in (("panel_a", (0.25, 0.42, 0.70)), ("panel_b", (0.82, 0.74, 0.55)), ("stud", (0.80, 0.18, 0.15)), ("shank", (0.95, 0.95, 0.95))):
    if not os.path.exists(os.path.join(AS, nm + "_faces.npy")): continue
    Fc = L(nm + "_faces.npy").astype(np.int32)
    parts.append((nm, L(nm + "_gidx.npy"), np.ascontiguousarray(Fc).flatten(), wp.array(np.arange(Fc.size, dtype=np.int32), dtype=wp.int32), col))   # flat shading
OBS = [(L(nm_ + "_gidx.npy"), L(nm_ + "_faces.npy").astype(np.int64)) for nm_ in ("panel_a", "panel_b", "stud") if os.path.exists(os.path.join(AS, nm_ + "_faces.npy"))]
def obstacles(Xc):                                   # cloth + button surface points (cm): the --flex finger must not go deeper into them than commanded
    return np.vstack([np.vstack([Xc[g], Xc[g][F_].mean(1)]) for g, F_ in OBS]).astype(np.float64)
have_hands = bool(meta.get("hand_asset")); fc = []
if meta.get("fc_meta"):
    sys.path.insert(0, SP.COMMON)
    from String_World.FEM.extensions.bimanual import compliant_hand
    fcm = _sw.load_json(meta["fc_meta"])
    for nm_, g in fcm["links"].items():
        Vf, Ff = compliant_hand.load_obj(g["surface"]); fc.append((nm_, np.ascontiguousarray(Ff.astype(np.int32)).flatten(), wp.array(np.arange(Ff.size, dtype=np.int32), dtype=wp.int32)))
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
import fixdraw                                    # noqa: E402
HIDE = fixdraw.Hider(bench, fixdraw.Hider.compliant_parts(meta["fc_meta"]) if meta.get("fc_meta") else [])   # the IK copies of the force-controlled links are not drawn
if have_hands:
    with np.load(os.path.join(meta["hand_asset"], "motion.npz"), allow_pickle=True) as z:
        Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"])
FLEX = fixdraw.TipFixer(bench, meta["fc_meta"], np.load(os.path.join(run, "x_0.npy")).astype(np.float64), Q[0]) if (a.flex and have_hands and meta.get("fc_meta")) else None
ZC, YB = meta["ZC"], meta["YB"]
cams = [{"name": "FRONT", "pos": [0.0, -58.0, 58.0], "target": [0.0, YB - 6, ZC - 2], "fov": 42.0},
        {"name": "BACK CLOSE-UP (far side of panel B)", "pos": [-13.0, YB + 30.0, ZC + 9.0], "target": [0.5, YB, ZC + 0.5], "fov": 30.0},
        {"name": "TOP CLOSE-UP", "pos": [5.0, YB - 9.0, ZC + 32.0], "target": [0.0, YB - 0.5, ZC], "fov": 30.0}]
disable_distance_fog()
pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
lay = Layout(pw, ph); names = [c_["name"] for c_ in cams]; rs = meta["release_step"]
NOTE = "simulated: cloth, button, thread, both thumb tips (orange: the simulated force-controlled bodies) | no pads | robot: IK replay"
ZH = {"pass": "pinch pushes the button into the slit", "open": "left thumb opens", "back": "left hand slides out", "repos": "index fingertip goes to the trailing rim", "push": "index fingertip pushes the trailing rim", "withdraw": "hands back off", "pull_1": "pull test 1: peel toward the robot", "hold_1": "hold", "pull_2": "pull test 2: panel A pulled down", "hold_2": "hold", "tilt": "tilt the pinched button", "settle": "fingers close (button fixed for 0.5 s only)", "rest": "free"}
ZH_OLD = {"settle": "grasp", "tilt": "tilt the button edge-first", "pass": "push it through the slit", "flatten": "lay it flat behind panel B", "hold": "hold", "open": "release: thumbs open",
      "retreat": "hands back off", "rest": "free: nothing held", "pull_x": "pull test 1: panel A's edge pulled right (in plane)", "hold_x": "hold", "pull_y": "pull test 2: panel A's edge pulled toward the robot (peel)", "hold_y": "hold"}


if a.labels: ZH.update(json.loads(a.labels))


from PIL import ImageDraw, ImageFont   # noqa: E402
_strip = {}
def _clean(key):
    """the force series of the strip without the segment-boundary readings: at each restart of a segmented (closed-loop) run the solver
    rewrites springs_<boundary step>.npy with about twice the tension (the policy read the original value during the run; see REPORT)"""
    v = np.asarray(pin[key], dtype=float).copy(); st = np.asarray(pin["step"])
    lg = os.path.join(HERE, "tac_" + a.name, "tactile_log.json")
    if os.path.exists(lg):
        ends = {int(r["end"]) for r in _sw.load_json(lg)["runner"]["log"]} | {int(r["start"]) for r in _sw.load_json(lg)["runner"]["log"]}
        bad = np.isin(st, list(ends)) & (st > 0)
        if bad.any() and (~bad).sum() > 1: v[bad] = np.interp(st[bad], st[~bad], v[~bad])
    return v
def add_strip(im, step):
    """Tactile strip (plotted): left thumb force (orange), right thumb force (blue), rim beyond panel B in % (green, right axis), decisions as ticks."""
    if pin is None or tr is None: return im
    Wd, Hd = im.size; SH = 190; out = Image.new("RGB", (Wd, Hd + SH), (8, 10, 14)); out.paste(im, (0, 0)); d = ImageDraw.Draw(out)
    if not _strip:
        try: _strip["font"] = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 13)
        except Exception: _strip["font"] = ImageFont.load_default()
        _strip["L"] = _clean("force_left_thumb_tip"); _strip["R"] = _clean("force_right_thumb_tip")
        _strip["fmax"] = max(5.0, float(np.nanmax(_strip["L"])), float(np.nanmax(_strip["R"]))) * 1.08
        lg = os.path.join(HERE, "tac_" + a.name, "tactile_log.json"); _strip["ev"] = _sw.load_json(lg)["log"] if os.path.exists(lg) else []
    ft = _strip["font"]; x0, x1, y0, y1 = 70, Wd - 70, Hd + 14, Hd + SH - 46; T = float(a.t_axis or tr["step"][-1] * dt); fm = _strip["fmax"]
    X = lambda t_: x0 + (x1 - x0) * t_ / T; YF = lambda f_: y1 - (y1 - y0) * min(max(f_, 0.0), fm) / fm; YP = lambda p_: y1 - (y1 - y0) * p_
    d.rectangle([x0, y0, x1, y1], outline=(70, 80, 90))
    for fv in range(0, int(fm) + 1, 5): d.line([x0, YF(fv), x1, YF(fv)], fill=(34, 40, 48)); d.text((x0 - 30, YF(fv) - 7), "%d N" % fv, fill=(170, 175, 180), font=ft)
    for pv in (0.0, 0.5, 1.0): d.text((x1 + 6, YP(pv) - 7), "%d %%" % (100 * pv), fill=(110, 200, 120), font=ft)
    ts = pin["step"] * dt
    for key, col in (("R", (90, 150, 255)), ("L", (255, 150, 40))):
        d.line([(X(t_), YF(f_)) for t_, f_ in zip(ts, _strip[key])], fill=col, width=2)
    d.line([(X(t_), YP(p_)) for t_, p_ in zip(tr["step"] * dt, tr["rim_frac_far"])], fill=(110, 200, 120), width=2)
    row = 0
    for e in _strip["ev"]:
        ph_ = e.get("phase", ""); lab = None
        if ph_ == "C slit sensed": lab = "slit felt: dx %+.1f mm" % e["dx_mm"]
        elif ph_ == "E edge felt": lab = "rim felt"
        elif ph_ == "F through test": lab = "through test: %s" % ("HELD" if e["held_by_the_slit"] else "not held")
        elif ph_ == "F re-pinch": lab = "re-pinch"
        elif ph_ == "H tug": lab = "check: %s" % ("RETAINED" if e["retained_by_touch"] else "not retained")
        if lab is None or e["t"] > step * dt: continue
        xe = X(e["t"]); yy = y1 + 4 + 14 * (row % 2); row += 1
        d.line([xe, y1, xe, yy + 4], fill=(230, 230, 120)); d.text((min(xe + 2, Wd - 220), yy), lab, fill=(230, 230, 120), font=ft)
    xc = X(step * dt); d.line([xc, y0 - 4, xc, y1 + 4], fill=(255, 255, 255), width=2)
    d.text((x0 + 6, y0 + 2), "TACTILE: left thumb (orange), right thumb (blue) tie force; green: rim beyond panel B (measured, not used by the policy)", fill=(215, 220, 225), font=ft)
    return out


def phase_at(step):
    for p in meta["phases"]:
        if p["start"] * sub <= step <= (p["end"] + 1) * sub: return ZH.get(p["name"], p["name"])
    return "-"


def render(j):
    step = steps[j]; X = np.load(os.path.join(run, "x_%d.npy" % step)).astype(np.float32) * 100.0
    if have_hands: f = min(int(round(step * dt * fps_rec)), len(Q) - 1); bench.joint_q[:] = Q[f]; bench._fk()
    if FLEX: FLEX.apply(X / 100.0, obstacles=obstacles(X))   # re-pose the finger so it meets the simulated tip body (--flex), without entering the cloth
    HIDE.apply()
    views = []
    for cam in cams:
        viewer.set_camera(*look_at(cam["pos"], cam["target"])); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = 5.0
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        for nm, g, Fi, Fw, col in parts:
            viewer.log_mesh("/" + nm, wp.array(np.ascontiguousarray(X[g][Fi]), dtype=wp.vec3), Fw, color=col, roughness=0.7, backface_culling=False)
        for nm_, Fi, Fw in fc:                                   # the force-controlled link where the SIMULATION has it (orange); the robot model shows the commanded one
            _, _, Vf = compliant_hand.link_pose(run, meta["fc_meta"], nm_, step)
            viewer.log_mesh("/fc_" + nm_, wp.array(np.ascontiguousarray((np.asarray(Vf, dtype=np.float32) * 100.0)[Fi]), dtype=wp.vec3), Fw, color=(1.0, 0.55, 0.05), roughness=0.6, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    cap = phase_at(step)
    if tr is not None:
        i = int(np.argmin(np.abs(tr["step"] - step)))
        cap += "   |   rim beyond panel B: %3.0f %%, nearest %+5.1f mm; slit open %4.1f mm; thread %4.2f N" % (tr["rim_frac_far"][i] * 100, tr["rim_sd_min"][i] * 1e3, tr["slit_gap"][i] * 1e3, tr["thread_force_sum"][i])
        if "grip_force" in tr.files: cap += "; TACTILE: left thumb %4.1f N" % tr["grip_force"][i]
        if pin is not None: cap += ", right thumb %4.1f N" % pin["force_right_thumb_tip"][min(i, len(pin["force_right_thumb_tip"]) - 1)]
    im_ = lay.compose(views, names, a.title, "t = %5.2f s" % (step * dt), NOTE, cap)
    return add_strip(im_, step) if a.strip else im_


if a.frames:
    for j in [int(s) for s in a.frames.split(",")]:
        render(min(j, len(steps) - 1)).save(os.path.splitext(a.out)[0] + "_%04d.png" % j); print("frame", j)
else:
    w = iio.get_writer(a.out, fps=fps_out / a.every, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    todo = list(range(0, len(steps), a.every))
    for k, j in enumerate(todo):
        im_last = np.asarray(render(j)); w.append_data(im_last)
        if k % 50 == 0: print("[button] frame %d/%d" % (k, len(todo)), flush=True)
    if a.hold_to:
        for _ in range(max(0, int(round((a.hold_to - steps[todo[-1]] * dt) * fps_out / a.every)))): w.append_data(im_last)
    w.close(); print("wrote", a.out)
viewer.close()
