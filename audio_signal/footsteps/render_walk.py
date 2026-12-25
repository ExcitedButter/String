#!/usr/bin/env python
"""render_walk.py DIR SEED --view front|verify --out FILE.mp4 [--gpu 0] : coloured render of the footsteps scene (silent), with the robot.
  front   the robot's head camera (the G1's d435): the ground-floor room it stands in. Nothing in it moves and the upper floor is
          closed, so this picture is the same for every path and seed (it is rendered once and held for the clip's length)
  verify  (then the robot acts: once the steps have stopped it turns and walks to the place under the last footfall (kept clear of the stairs), taken from
          labels.json, i.e. the true place and not a model's estimate; the walk is a drawn gait, --act seconds, 0 for none)
          the building cut open, from outside and above: the robot downstairs, and upstairs the boots of the simulated walk (laid
          along the path DIR of scene.py) with a figure drawn over them. The upper floor is drawn as spaced boards so that the robot
          shows through; the simulated floor is closed.
The robot is a Unitree G1 with Sharpa hands (robot/g1viz.py), drawn, not simulated; it stands and listens.
The figure upstairs is a drawing aid: only its boots are simulated bodies (one per footfall; a foot is drawn at its last footfall's
resting place, moved over to the start of its next simulated swing, and then follows the solver)."""
import argparse, json, os, sys
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument("dir"); ap.add_argument("seed", type=int); ap.add_argument("--view", default="verify"); ap.add_argument("--out", required=True)
ap.add_argument("--gpu", default="0"); ap.add_argument("--fps", type=float, default=50.0); ap.add_argument("--frames", default=None); ap.add_argument("--stance-only", action="store_true")
ap.add_argument("--act", type=float, default=4.0, help="verify view: seconds of the robot walking to the place under the last footfall, after the clip")
ap.add_argument("--cam", type=float, nargs=7, default=None, help="override: camera position, target, fov")
a = ap.parse_args(); os.environ.update(CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu, EGL_DEVICE=a.gpu)
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(os.path.dirname(HERE), "robot"), os.path.join(os.path.dirname(HERE), "dice"), HERE]
from dice import RUNS, surface                                                  # noqa: E402
from g1viz import G1, SceneView, box                                           # noqa: E402
import scene as sc                                                              # noqa: E402
import imageio.v2 as iio                                                        # noqa: E402
from PIL import ImageDraw                                                       # noqa: E402

name = f"walk_s{a.seed}"; cfg = json.load(open(f"{HERE}/configs/{name}.json")); Wk = cfg["_walk"]; dt = cfg["simulation"]["dt"]; n = cfg["simulation"]["frames"]; run = f"{RUNS}/{name}"
g1 = G1(base=sc.ROBOT); hd = g1.head(); print("head camera", np.round(hd["camera"], 3), "ears", np.round(hd["ears"], 3))
json.dump(dict(camera=hd["camera"].tolist(), ears=hd["ears"].tolist(), note="the robot's head as it stands: head camera = the G1's d435, ears = centre of the head"), open(f"{HERE}/stance.json", "w"), indent=1)
if a.stance_only: sys.exit(0)
x0, x1, y0, y1 = -sc.LISTENER[0], sc.ROOM[0] - sc.LISTENER[0], -sc.LISTENER[1], sc.ROOM[1] - sc.LISTENER[1]; front = a.view == "front"; top = sc.CEIL if front else 2 * sc.UPPER - 0.2
CONC, WALL, WOOD, CRATE, DARK = (0.34, 0.35, 0.37), (0.56, 0.54, 0.50), (0.52, 0.38, 0.24), (0.60, 0.45, 0.25), (0.22, 0.22, 0.24)
sv = SceneView(960, 540, g1, shadow=14.0, ground=14.0, ground_col=CONC, shadows=not front, bg=(0.04, 0.045, 0.055))
def static(nm, lo, hi, col): V, F = box(lo, hi); sv.add_static(nm, V, F, col)
static("wall_far", [x0 - 0.15, y1, 0], [x1 + 0.15, y1 + 0.15, top], WALL); static("wall_left", [x0 - 0.15, y0, 0], [x0, y1, top], WALL)
if front:
    static("wall_right", [x1, y0, 0], [x1 + 0.15, y1, top], WALL); static("wall_back", [x0 - 0.15, y0 - 0.15, 0], [x1 + 0.15, y0, top], WALL); static("ceiling", [x0, y0, sc.CEIL], [x1, y1, sc.UPPER], WOOD)
    for i, yj in enumerate(np.arange(y0 + 0.6, y1, 1.2)): static("joist%d" % i, [x0, yj - 0.04, sc.CEIL - 0.16], [x1, yj + 0.04, sc.CEIL], DARK)
else:
    for i, yb in enumerate(np.arange(y0 + 0.07, y1, 0.62)): static("board%d" % i, [x0, yb - 0.07, sc.CEIL], [x1, yb + 0.07, sc.UPPER], WOOD)      # spaced boards: the robot shows through
    static("rim_l", [x0, y0, sc.CEIL - 0.1], [x0 + 0.08, y1, sc.UPPER], DARK); static("rim_r", [x1 - 0.08, y0, sc.CEIL - 0.1], [x1, y1, sc.UPPER], DARK); static("rim_n", [x0, y0, sc.CEIL - 0.1], [x1, y0 + 0.08, sc.UPPER], DARK)
for i, (cx, cy, s_, h_) in enumerate([(-2.6, 3.6, 0.5, 1.0), (-1.9, 3.9, 0.4, 0.8), (2.2, 4.2, 0.5, 1.0), (2.2, 4.2, 0.35, 1.7), (-4.3, -1.6, 0.45, 0.9), (4.2, -1.8, 0.4, 0.8), (1.7, 4.5, 0.3, 0.6)]):
    static("crate%d" % i, [cx - s_, cy - s_, 0 if h_ < 1.5 else 1.0], [cx + s_, cy + s_, h_], CRATE if i % 2 else (0.36, 0.42, 0.30))
for i in range(13): static("stair%d" % i, [x1 - 1.1, 0.4 + 0.28 * i, 0], [x1, 0.68 + 0.28 * i, 0.2 * (i + 1)], DARK)             # stairs up along the right wall
cam = (hd["camera"], [0.0, 4.0, 1.45], 72.0) if front else ([6.0, -9.5, 4.3], [0.0, 1.0, 1.7], 42.0)
if a.cam: cam = (a.cam[0:3], a.cam[3:6], a.cam[6])
g1.apply(); T_clip = n * dt; every = int(round(1 / a.fps / dt)); label = f"steps_{a.dir}_s{a.seed}"

if not front:
    nb = Wk["n_boot_vertices"]; R0 = np.load(Wk["boot_rest_file"]); Fb = surface(R0["T"]); steps = Wk["steps"]; start, hdg = sc.path(a.dir, a.seed); speed = Wk["speed_mps"]
    n_have = max(int(f[2:-4]) for f in os.listdir(run) if f.startswith("x_")); n = min(n, n_have); Xend = np.load(f"{run}/x_{n}.npy").astype(np.float64); rest = [Xend[k * nb:(k + 1) * nb] for k in range(len(steps))]   # an unfinished run is drawn as far as it got
    stand = {"right": R0["V"] + [0.0, -0.09, np.ptp(R0["V"][:, 2]) / 2], "left": R0["V"] + [0.0, 0.09, np.ptp(R0["V"][:, 2]) / 2]}                 # where the feet stand before the first steps
    lead = 0.20
    def foot(side, Xn, t):
        """Vertices of one foot (walk frame) at time t."""
        ks = [k for k, s in enumerate(steps) if s["foot"] == side]; prev = stand[side]
        for k in ks:
            ts = steps[k]["swing_start_s"]; X0k = np.load(f"{run}/x_0.npy")[k * nb:(k + 1) * nb].astype(np.float64)
            if t < ts - lead: return prev
            if t < ts: u = (t - (ts - lead)) / lead; u = u * u * (3 - 2 * u); return prev + (X0k - prev) * u + [0, 0, 0.04 * np.sin(np.pi * u)]    # lifted over to where the simulated swing starts
            if k == ks[-1] or t < steps[ks[ks.index(k) + 1]]["swing_start_s"] - lead: return Xn[k * nb:(k + 1) * nb]
            prev = rest[k]
        return prev
    def limb(p, q, w):                                                          # a box from p to q
        d = q - p; L = np.linalg.norm(d); ez = d / L; ex = np.cross([0, 1.0, 0], ez); ex /= np.linalg.norm(ex); ey = np.cross(ez, ex); V, F = box([-w, -w, 0], [w, w, L]); return p + V @ np.stack([ex, ey, ez], 0), F
    x_first, x_last = steps[0]["land"][0], steps[-1]["land"][0]
    goal = None
    if a.act > 0:
        lab = next(c for c in json.load(open(f"{HERE}/out/labels.json"))["clips"] if c["file"] == label + ".wav"); goal = np.clip(np.array(lab["footfalls"][-1]["p"][:2]), [-4.5, -2.5], [3.4, 4.5]); base0 = np.array(sc.ROBOT[:2], float)
        yaw1 = float(np.rad2deg(np.arctan2(goal[1] - base0[1], goal[0] - base0[0]))); dyaw = (yaw1 - 90.0 + 180.0) % 360.0 - 180.0; dist = float(np.linalg.norm(goal - base0)); T_turn = 0.7

    def act(ta):
        """The robot's drawn action ta seconds after the clip: turn to face the place, then walk to it."""
        u = min(1.0, ta / T_turn); u = u * u * (3 - 2 * u); w = float(np.clip((ta - T_turn) / max(a.act - T_turn - 0.3, 1e-6), 0, 1)); ws = w * w * (3 - 2 * w)
        g1.place([*(base0 + (goal - base0) * ws), 0.0], 90.0 + dyaw * u); g1.gait(2 * np.pi * dist * ws / 0.62, amount=float(np.clip(min(w, 1 - w) * 8, 0, 1)) if 0 < w < 1 else 0.0); g1.apply()

def render(step):
    t = step * dt; meshes = []
    if not front:
        if goal is not None and step > n: act((step - n) * dt)
        step = min(step, n); Xn = np.load(f"{run}/x_{step}.npy").astype(np.float64); feet = {s: foot(s, Xn, t) for s in ("right", "left")}
        xw = float(np.clip(x_first - 0.15 + (t - steps[0]["release_s"]) * speed, 0.0, x_last - 0.1)); hip = np.array([xw, 0.0, 0.88]); parts = []
        for s, sg in (("right", -1), ("left", 1)):
            ank = feet[s].mean(0) + [-0.05, 0, 0.03]; hp = hip + [0, sg * 0.09, 0]; knee = (hp + ank) / 2 + [0.10, 0, 0.0]; parts += [limb(knee, hp, 0.06), limb(ank, knee, 0.05)]
        tv, tf = box(hip + [-0.11, -0.17, 0.0], hip + [0.11, 0.17, 0.52]); hv, hf = box(hip + [-0.09, -0.09, 0.57], hip + [0.09, 0.09, 0.78]); parts += [(tv, tf), (hv, hf)]
        V = np.vstack([p_[0] for p_ in parts]); F = np.vstack([p_[1] + sum(len(q_[0]) for q_ in parts[:i]) for i, p_ in enumerate(parts)])
        meshes = [("figure", sc.to_world(V, start, hdg), F, (0.85, 0.45, 0.12))] + [("boot_" + s, sc.to_world(feet[s], start, hdg), Fb, (0.10, 0.10, 0.11)) for s in feet]
    im = sv.frame(t, cam, meshes, near=0.15 if front else None)
    if not front:
        k = sum(1 for s in steps if s["release_s"] <= t); ImageDraw.Draw(im).text((14, im.height - 26), "%s   upstairs, heading %s   t = %.2f s   footfalls so far: %d%s" % (label, a.dir, t, k, "   the robot goes to the place under the last one" if t > T_clip else ""), fill=(240, 240, 240))
    return im

if a.frames:
    for t in [float(x) for x in a.frames.split(",")]: render(int(round(t / dt))).save("%s_%.2f.png" % (os.path.splitext(a.out)[0], t))
else:
    w = iio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    if front:
        im = np.asarray(render(0))
        for _ in range(0, n + 1, every): w.append_data(im)
    else:
        for step in range(0, n + 1 + (int(round(a.act / dt)) if goal is not None else 0), every): w.append_data(np.asarray(render(step)))
    w.close()
sv.close(); print("wrote", a.out)
