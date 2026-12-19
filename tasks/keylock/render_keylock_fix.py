#!/usr/bin/env python
"""Tri-view video of a key-lock run with the whole robot: the two YAM arms and Sharpa hands replay the recorded joint trajectory
(the asset's motion.npz); the simulated plug, bolt and key (x_<step>.npy) are drawn on top; the static housing is drawn CUT OPEN
(lower half of the bore and of the face plate, the guide's floor) so that the plug, the cam pin and the bolt can be seen. The
pedestal is a visual prop only. Modelled on jenga/render_jenga.py.
  EGL_DEVICE=<gpu> python render_keylock.py --name <run name> --asset <baked hand dir> --out out.mp4 [--every 2] [--frames 0,100,...]

RENDER-AUDIT COPY (2026-12-01, render_audit/keylock/render_keylock_fix.py; task dir read only). Recommended run: f000 (key held by
finger friction from t = 0.2 s, no pads, physics clean: max hand/key overlap 0.27 mm) instead of k1 (key bow glued to the hand,
hand-key contact switched off). Changes: reads the task directory explicitly, fixes the NameError of the NOTE line for runs
without a release step (k1), --vcam for verification close-ups. Drawing unchanged (no compliant links in these runs)."""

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
sys.path[:0] = [os.path.join(FEM, "tool", d) for d in ("render", "robot", "")]
os.environ.setdefault("EGL_DEVICE", "0")
import render_triview as rt                      # noqa: E402
from render_triview import look_at, read_frame_gl, Layout, disable_distance_fog   # noqa: E402
import imageio.v2 as iio                         # noqa: E402
import warp as wp                                # noqa: E402
from newton.viewer import ViewerGL               # noqa: E402
from PIL import Image                            # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--name", required=True); ap.add_argument("--asset", required=True); ap.add_argument("--out", required=True)
ap.add_argument("--every", type=int, default=2); ap.add_argument("--panel", type=int, nargs=2, default=[640, 440]); ap.add_argument("--ss", type=int, default=2)
ap.add_argument("--frames", default=None, help="comma list of saved-frame indices: PNGs next to --out only")
ap.add_argument("--dbgcam", action="store_true"); ap.add_argument("--dbgq", action="store_true"); ap.add_argument("--near", type=float, default=5.0); ap.add_argument("--debug", type=int, default=3, help="1: robot only, 2: + static housing, 3: everything"); ap.add_argument("--title", default="YAM + SHARPA  -  key and lock: insert, turn 90 deg, the cam pin pushes the bolt"); ap.add_argument("--vcam", default=None)
a = ap.parse_args()
HERE = SP.out("keylock", make=False); cfg = _sw.load_json(os.path.join(HERE, a.name + ".json")); meta = _sw.load_json(os.path.join(HERE, a.name + "_meta.json"))
run = os.path.join(HERE, a.name); AS = meta["asset"]; D = meta["dims"]; mir = meta["mirror"]
n_sub = int(cfg["simulation"]["save_every"]); dt = float(cfg["simulation"]["dt"]); fps_out = 1.0 / (dt * n_sub)
steps = sorted(int(m.group(1)) for m in (re.match(r"x_(\d+)\.npy$", f) for f in os.listdir(run)) if m)
Rz = np.array(meta["Rz"]); P0 = np.array(meta["pos"]); W = lambda X: ((np.asarray(X, float) @ Rz.T + P0) * 100.0).astype(np.float32)     # lock frame (m) -> world (cm)
tr = np.load(os.path.join(HERE, a.name + "_trace.npz")) if os.path.exists(os.path.join(HERE, a.name + "_trace.npz")) else None

# ---- simulated bodies
bod = {}
for n in ("plug", "bolt", "key"):
    if not os.path.exists(os.path.join(AS, n + "_gidx.npy")): continue
    bod[n] = dict(g=np.load(os.path.join(AS, n + "_gidx.npy")), F=np.load(os.path.join(AS, n + "_faces.npy")).astype(np.int32), rest=np.load(os.path.join(AS, n + "_rest.npy")))
# the plug in two colours (a stripe along its top and bottom at rest) so that its rotation is visible
r0 = (bod["plug"]["rest"] - P0) @ Rz; c = r0[bod["plug"]["F"]].mean(1); ang = np.degrees(np.arctan2(c[:, 2] + meta["plug_drop"], c[:, 0]))
stripe = (np.abs(np.abs(ang) - 90) < 24) & (np.hypot(c[:, 0], c[:, 2]) > 0.004)
parts = [("plug_a", "plug", bod["plug"]["F"][~stripe], (0.78, 0.62, 0.20)), ("plug_b", "plug", bod["plug"]["F"][stripe], (0.15, 0.25, 0.55)),
         ("bolt", "bolt", bod["bolt"]["F"], (0.80, 0.22, 0.18))]
if "key" in bod: parts.append(("key", "key", bod["key"]["F"], (0.75, 0.77, 0.80)))
# flat shading: every triangle gets its own three vertices
parts = [(nm, b, np.ascontiguousarray(F).flatten(), wp.array(np.arange(F.size, dtype=np.int32), dtype=wp.int32), col) for nm, b, F, col in parts]


# ---- the static housing, cut open (lock frame, metres)
def arc_strip(r0, r1, y0, y1, th0, th1, n=32, square=None):
    th = np.linspace(th0, th1, n + 1); c_, s_ = np.cos(th), np.sin(th)
    ro = (square / np.maximum(np.abs(c_), np.abs(s_))) if square else np.full(n + 1, r1)
    V = np.vstack([np.c_[r0 * c_, np.full(n + 1, y0), r0 * s_], np.c_[ro * c_, np.full(n + 1, y1), ro * s_]]); F = []
    for i in range(n): F += [[i, i + 1, n + 2 + i], [i, n + 2 + i, n + 1 + i]]
    return V, np.array(F)


def box(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float); V = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    F = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]; return V, np.array(F)


def merge(ps):
    Vs, Fs, off = [], [], 0
    for V, F in ps: Vs.append(V); Fs.append(F + off); off += len(V)
    return np.vstack(Vs), np.vstack(Fs)


G = D["GUIDE"]; pi = np.pi; e = 0.0004
shell = merge([arc_strip(D["RB"] + e, D["RB"] + e, D["Y0"], D["Y1"], pi, 2 * pi), arc_strip(D["R_HOLE"], 0, D["Y0"] - e, D["Y0"] - e, pi, 2 * pi, square=D["HOUSE_X"]),
               arc_strip(D["RC"] + D["RP"] + 0.0015, D["RB"], D["Y1"] + e, D["Y1"] + e, pi, 2 * pi)])
gx = sorted([G[0] * mir, G[1] * mir])
cradle = merge([box([gx[0], G[2], G[4] - 0.006], [gx[1], G[3], G[4] - 0.0004]), box([-D["HOUSE_X"], D["Y0"], -D["HOUSE_X"]], [D["HOUSE_X"], G[3], G[4] - 0.006])])
zt = -P0[2]                                                                   # the table in the lock frame
post = box([-0.02, 0.005, zt], [0.02, 0.045, -D["HOUSE_X"]])
statics = [("shell", shell, (0.42, 0.45, 0.50)), ("cradle", cradle, (0.30, 0.32, 0.36)), ("post", post, (0.22, 0.23, 0.25))]
statics = [(nm, wp.array(np.ascontiguousarray(W(V)[F.flatten()]), dtype=wp.vec3), wp.array(np.arange(F.size, dtype=np.int32), dtype=wp.int32), col) for nm, (V, F), col in statics]

with np.load(os.path.join(a.asset, "motion.npz"), allow_pickle=True) as z:
    Q = np.asarray(z["joint_q"], dtype=np.float64); fps_rec = float(z["fps"]); sc = json.loads(str(z["scene"]))
phases = sc.get("left_phases", [])
from robot_scene import YamSharpaBench           # noqa: E402
bench = YamSharpaBench(with_table=True)
Lc = lambda v: (np.asarray(v, float) @ Rz.T + P0) * 100.0; ctr = Lc([0, 0.02, 0])
cams = [{"name": "FRONT", "pos": [4.0, -80.0, 66.0], "target": [2.0, 26.0, 20.0], "fov": 44.0},
        {"name": "TOP CLOSE-UP (housing cut open)", "pos": list(Lc([0.10 * 1, -0.14, 0.26])), "target": list(Lc([0.0, 0.0, 0.0])), "fov": 36.0},
        {"name": "BACK CLOSE-UP (cam pin + bolt)", "pos": list(Lc([0.05 * -mir, 0.30, 0.10])), "target": list(Lc([0.0, 0.045, -0.008])), "fov": 26.0}]
if a.dbgcam: cams = [{"name": "FRONT", "pos": [0.0, -62.0, 62.0], "target": [0.0, 42.0, 20.0], "fov": 42.0}, {"name": "SIDE", "pos": [96.0, 0.0, 44.0], "target": [0.0, 44.0, 20.0], "fov": 38.0}, {"name": "BACK", "pos": [-58.0, 132.0, 58.0], "target": [0.0, 42.0, 20.0], "fov": 40.0}]
if a.vcam:
    _v = [float(x) for x in a.vcam.split(",")]; cams[1] = {"name": "VERIFY CLOSE-UP", "pos": _v[:3], "target": _v[3:6], "fov": _v[6]}
disable_distance_fog()
pw, ph = a.panel
viewer = ViewerGL(width=pw * a.ss, height=ph * a.ss, headless=True); viewer.set_model(bench.model)
rnd = viewer.renderer; rnd.draw_sky = False; rnd.sky_upper = rnd.sky_lower = rnd.background_color = (0.0, 0.0, 0.0); rnd.draw_shadows = True; rnd.spotlight_enabled = False
try: rnd.shadow_extents = 220.0
except AttributeError: rnd._shadow_extents = 220.0
viewer.begin_frame(0.0); viewer.log_state(bench.state); viewer.end_frame()
NOTE = ("plug, bolt, key blade: simulated (contact + friction)  |  robot: IK replay; key bow rides the hand (scripted grasp)") if meta.get("release_step", -1) < 0 else "plug, bolt, whole key: simulated; key held by finger friction after t = %.1f s  |  robot: IK replay" % (meta["release_step"] * dt)
lay = Layout(pw, ph); names = [c_["name"] for c_ in cams]


rs = meta.get("release_step", -1)
RIGHT = ("plug, bolt, key blade: simulated (contact + friction)  |  robot: IK replay; key bow rides the hand (scripted grasp)" if rs < 0 else
         "plug, bolt, key: simulated; the key is held by finger friction alone from t = %.1f s  |  robot: IK replay" % (rs * dt))


def phase_at(f):
    for p in phases:
        if p["start"] <= f <= p["end"]: return p["name"]
    return "-"


def render(j):
    step = steps[j]; X = np.load(os.path.join(run, "x_%d.npy" % step)).astype(np.float32) * 100.0
    f = min(int(round(step * dt * fps_rec)), len(Q) - 1);
    if not a.dbgq: bench.joint_q[:] = Q[f]; bench._fk()
    views = []
    for cam in cams:
        viewer.set_camera(*look_at(cam["pos"], cam["target"])); viewer.camera.fov = float(cam["fov"]); viewer.camera.near = a.near
        viewer.begin_frame(step * dt); viewer.log_state(bench.state)
        for nm, b, Fi, Fw, col in (parts if a.debug >= 3 else []):
            viewer.log_mesh("/" + nm, wp.array(np.ascontiguousarray(X[bod[b]["g"]][Fi]), dtype=wp.vec3), Fw, color=col, roughness=0.6, backface_culling=False)
        for nm, Vw, Fw, col in (statics if a.debug >= 2 else []): viewer.log_mesh("/" + nm, Vw, Fw, color=col, roughness=0.8, backface_culling=False)
        viewer.end_frame()
        im = Image.fromarray(read_frame_gl(viewer)); views.append(im.resize((pw, ph), Image.LANCZOS) if a.ss > 1 else im)
    cap = "left hand: %s" % phase_at(f)
    if tr is not None:
        i = int(np.argmin(np.abs(tr["step"] - step)))
        cap += "   |   measured: key %.1f deg, plug %.1f deg, bolt %.1f mm" % (tr["key_deg"][i] - tr["key_deg"][0], tr["plug_deg"][i], abs(tr["bolt_shift"][i, 0])) if "key_deg" in tr.files else ""
    return lay.compose(views, names, a.title, "t = %5.2f s" % (step * dt), NOTE, cap)


if a.frames:
    for j in [int(s) for s in a.frames.split(",")]:
        render(min(j, len(steps) - 1)).save(os.path.splitext(a.out)[0] + "_%04d.png" % j); print("frame", j)
else:
    w = iio.get_writer(a.out, fps=fps_out / a.every, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    todo = list(range(0, len(steps), a.every))
    for k, j in enumerate(todo):
        w.append_data(np.asarray(render(j)))
        if k % 50 == 0: print("[keylock] frame %d/%d" % (k, len(todo)), flush=True)
    w.close(); print("wrote", a.out)
viewer.close()
