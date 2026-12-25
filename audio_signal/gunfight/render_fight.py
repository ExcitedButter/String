#!/usr/bin/env python
"""render_fight.py CLIP --view front|verify --out FILE.mp4 [--gpu 0] : coloured render of a gunfight clip (silent), with the robot.
  front   the robot's head camera (the G1's d435): the ground-floor room it stands in. No shooter is in this picture and nothing in
          it moves, so it is the same for every clip (rendered once and held for the clip's length).
  verify  the room from outside and above, ceiling removed: the shooters (drawn figures), a flash at the muzzle for each shot, and
          the spent cases of the simulated run (gen_casings.py), one per shot. After the last shot the robot acts: it turns to
          face the place the last shot came from (taken from scene.py, i.e. the true place and not a model's estimate).
The robot is a Unitree G1 with Sharpa hands (robot/g1viz.py), drawn, not simulated."""
import argparse, json, os, sys
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument("clip"); ap.add_argument("--view", default="verify"); ap.add_argument("--out", required=True)
ap.add_argument("--gpu", default="0"); ap.add_argument("--fps", type=float, default=50.0); ap.add_argument("--frames", default=None); ap.add_argument("--stance-only", action="store_true")
ap.add_argument("--cam", type=float, nargs=7, default=None, help="override: camera position, target, fov")
a = ap.parse_args(); os.environ.update(CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu, EGL_DEVICE=a.gpu)
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(os.path.dirname(HERE), "robot"), os.path.join(os.path.dirname(HERE), "dice"), HERE]
from dice import RUNS, surface                                                  # noqa: E402
from g1viz import G1, SceneView, box                                           # noqa: E402
import scene as sc                                                              # noqa: E402
import imageio.v2 as iio                                                        # noqa: E402
from PIL import ImageDraw                                                       # noqa: E402

g1 = G1(base=[0.0, 0.0, 0.0]); hd = g1.head(); print("head camera", np.round(hd["camera"], 3), "ears", np.round(hd["ears"], 3))
json.dump(dict(camera=hd["camera"].tolist(), ears=hd["ears"].tolist(), note="the robot's head as it stands: head camera = the G1's d435, ears = centre of the head"), open(f"{HERE}/stance.json", "w"), indent=1)
if a.stance_only: sys.exit(0)
x0, x1, y0, y1 = -sc.LISTENER[0], sc.ROOM[0] - sc.LISTENER[0], -sc.LISTENER[1], sc.ROOM[1] - sc.LISTENER[1]; front = a.view == "front"; top = sc.CEIL
CONC, WALL, WOOD, CRATE, DARK = (0.34, 0.35, 0.37), (0.56, 0.54, 0.50), (0.52, 0.38, 0.24), (0.60, 0.45, 0.25), (0.22, 0.22, 0.24)
sv = SceneView(960, 540, g1, shadow=14.0, ground=14.0, ground_col=CONC, shadows=not front, bg=(0.04, 0.045, 0.055))
def static(nm, lo, hi, col): V, F = box(lo, hi); sv.add_static(nm, V, F, col)
static("wall_far", [x0 - 0.15, y1, 0], [x1 + 0.15, y1 + 0.15, top], WALL); static("wall_left", [x0 - 0.15, y0, 0], [x0, y1, top], WALL)
if front:
    static("wall_right", [x1, y0, 0], [x1 + 0.15, y1, top], WALL); static("wall_back", [x0 - 0.15, y0 - 0.15, 0], [x1 + 0.15, y0, top], WALL); static("ceiling", [x0, y0, sc.CEIL], [x1, y1, sc.CEIL + 0.15], WOOD)
    for i, yj in enumerate(np.arange(y0 + 0.6, y1, 1.2)): static("joist%d" % i, [x0, yj - 0.04, sc.CEIL - 0.16], [x1, yj + 0.04, sc.CEIL], DARK)
else:
    static("wall_right", [x1, y0, 0], [x1 + 0.15, y1, 1.0], WALL); static("wall_back", [x0 - 0.15, y0 - 0.15, 0], [x1 + 0.15, y0, 0.5], WALL)        # low, so that the room shows
for i, (cx, cy, s_, h_) in enumerate([(-2.6, 3.6, 0.5, 1.0), (-1.9, 3.9, 0.4, 0.8), (2.2, 4.2, 0.5, 1.0), (2.2, 4.2, 0.35, 1.7), (-4.3, -1.6, 0.45, 0.9), (4.2, -1.8, 0.4, 0.8), (1.7, 4.5, 0.3, 0.6)]):
    static("crate%d" % i, [cx - s_, cy - s_, 0 if h_ < 1.5 else 1.0], [cx + s_, cy + s_, h_], CRATE if i % 2 else (0.36, 0.42, 0.30))
for i in range(13): static("stair%d" % i, [x1 - 1.1, 0.4 + 0.28 * i, 0], [x1, 0.68 + 0.28 * i, 0.2 * (i + 1)], DARK)
cam = (hd["camera"], [0.0, 4.0, 1.45], 72.0) if front else ([3.2, -9.6, 7.6], [0.0, 0.3, 0.6], 40.0)
if a.cam: cam = (a.cam[0:3], a.cam[3:6], a.cam[6])
shots = sc.CLIPS[a.clip]; dt_f = 1.0 / a.fps; nfr = int(round(sc.DURATION * a.fps)); g1.apply()

if not front:
    cc = json.load(open(f"{HERE}/configs/casings.json")); C = cc["_casings"]; dts = cc["simulation"]["dt"]; nsim = cc["simulation"]["frames"]; nv = C["n_case_vertices"]; Fc = surface(np.load(C["case_rest_file"])["T"])
    def frame_of(who):                                                         # shooter's frame: origin, forward, left
        aim = sc.aim_of(a.clip, who); return np.array(sc.POS[who]), aim, np.array([-aim[1], aim[0]])
    def to_w(P, who):
        o, f, l = frame_of(who); P = np.asarray(P, float); out = np.empty_like(P); out[..., 0] = o[0] + f[0] * P[..., 0] + l[0] * P[..., 1]; out[..., 1] = o[1] + f[1] * P[..., 0] + l[1] * P[..., 1]; out[..., 2] = P[..., 2]; return out
    parts = [box([-0.09, s * 0.10 - 0.06, 0.0], [0.09, s * 0.10 + 0.06, 0.88]) for s in (-1, 1)] + [box([-0.11, -0.19, 0.88], [0.11, 0.19, 1.45]), box([-0.09, -0.09, 1.50], [0.09, 0.09, 1.72]), box([0.05, -0.05, 1.33], [0.34, 0.05, 1.43])]
    Vf = np.vstack([p_[0] for p_ in parts]); Ff = np.vstack([p_[1] + sum(len(q_[0]) for q_ in parts[:i]) for i, p_ in enumerate(parts)]); Vg, Fg = box([0.30, -0.025, 1.34], [0.45, 0.025, 1.42]); Vfl, Ffl = box([0.45, -0.09, 1.29], [0.75, 0.09, 1.47])
    places = list(dict.fromkeys(w for w, _ in shots)); last = shots[-1][0]; t_last = shots[-1][1]; pl = np.array(sc.POS[last]); dyaw = (float(np.rad2deg(np.arctan2(pl[1], pl[0]))) - 90.0 + 180.0) % 360.0 - 180.0
    COLS = [(0.85, 0.45, 0.12), (0.20, 0.55, 0.75)]

def render(i):
    t = i * dt_f; meshes = []
    if not front:
        u = float(np.clip((t - t_last - 0.35) / 0.8, 0, 1)); u = u * u * (3 - 2 * u); g1.place([0.0, 0.0, 0.0], 90.0 + dyaw * u); g1.apply()
        for j, who in enumerate(places):
            fl = any(w == who and 0 <= t - ts < 0.05 for w, ts in shots)
            meshes += [("shooter%d" % j, to_w(Vf, who), Ff, COLS[j % 2]), ("gun%d" % j, to_w(Vg, who), Fg, (0.08, 0.08, 0.09)), ("flash%d" % j, to_w(Vfl, who) - ([0, 0, 0] if fl else [0, 0, 30.0]), Ffl, (1.0, 0.85, 0.25))]
        for k, (who, ts) in enumerate(shots):
            ci = k % C["n"]; st = int(np.clip(round((t - ts) / dts), 0, nsim)); X = np.load(f"{RUNS}/casings/x_{st}.npy")[ci * nv:(ci + 1) * nv].astype(np.float64); X[:, 0] -= C["thrown"][ci]["lane_x"]
            c = X.mean(0); X = c + (X - c) * 4.0                                 # drawn four times its size, to be seen from here
            meshes.append(("case%d" % k, to_w(X, who) - ([0, 0, 0] if t >= ts else [0, 0, 30.0]), Fc, (0.85, 0.68, 0.25)))
    im = sv.frame(t, cam, meshes, near=0.15 if front else None)
    if not front:
        k = sum(1 for _, ts in shots if ts <= t); ImageDraw.Draw(im).text((14, im.height - 26), "%s   t = %.2f s   shots so far: %d%s" % (a.clip, t, k, "   the robot turns to the last shot" if t > t_last + 0.35 else ""), fill=(240, 240, 240))
    return im

if a.frames:
    for t in [float(x) for x in a.frames.split(",")]: render(int(round(t * a.fps))).save("%s_%.2f.png" % (os.path.splitext(a.out)[0], t))
else:
    w = iio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    if front:
        im = np.asarray(render(0))
        for _ in range(nfr): w.append_data(im)
    else:
        for i in range(nfr): w.append_data(np.asarray(render(i)))
    w.close()
sv.close(); print("wrote", a.out)
