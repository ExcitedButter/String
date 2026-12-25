#!/usr/bin/env python
"""render_scene.py NAME --view front|verify --out FILE.mp4 [--gpu 0] : coloured render of a drop_* run (silent), with the robot.
  front   the robot's head camera (the G1's d435, where the posed robot carries it; near plane 15 cm, so the head shell is not drawn): its hand,
          the die, the table; the floor at its feet is below the picture
  verify  from the robot's right and in front, raised: the robot, the floor on its side of the table, the board, the die's whole path
The robot is a Unitree G1 with Sharpa hands (robot/g1viz.py), drawn, not simulated. Its right hand is wrapped round the die (palm on
the die's right face, fingers round the far face, thumb over the near face) and draws it back with the scripted carry; just before
the release the grip loosens and the die slips out downward.
Colours: die red with white pips, table wood, board dark red, floor dark grey."""
import argparse, json, os, sys
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--view", default="front"); ap.add_argument("--out", required=True)
ap.add_argument("--gpu", default="0"); ap.add_argument("--fps", type=float, default=50.0); ap.add_argument("--label", default=""); ap.add_argument("--frames", default=None)
ap.add_argument("--cam", type=float, nargs=7, default=None, help="override: camera position, target, fov")
ap.add_argument("--stance-only", action="store_true", help="only pose the robot for the grasp and write stance.json (where its head camera and ears are)")
a = ap.parse_args(); os.environ.update(CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu, EGL_DEVICE=a.gpu)
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(os.path.dirname(HERE), "robot"), os.path.join(os.path.dirname(HERE), "dice")]
from dice import RUNS, DIE_COL, PIP_COL, pips, pose                             # noqa: E402
from g1viz import G1, SceneView, Box                                           # noqa: E402
import imageio.v2 as iio                                                        # noqa: E402
from PIL import ImageDraw                                                       # noqa: E402

cfg = json.load(open(f"{HERE}/configs/{a.name}.json")); d = cfg["_drop"]; dt = cfg["simulation"]["dt"]; n = cfg["simulation"]["frames"]; run = f"{RUNS}/{a.name}"
F = np.load(f"{run}/surface_faces.npy").astype(np.int32); nb = d["n_die_vertices"]; V0 = np.load(d["die_rest_file"])["V"]; Vp, Fp = pips(d["side"])
counts = [sum(1 for l in open(c["file"]) if l.startswith("v ")) for c in cfg["colliders"]]; starts = np.cumsum([nb] + counts)
COL = {"die": DIE_COL, "table": (0.62, 0.44, 0.27), "ramp": (0.55, 0.16, 0.18)}
groups = [("die", F[(F < nb).all(1)])] + [(c["name"], F[((F >= starts[i]) & (F < starts[i + 1])).all(1)]) for i, c in enumerate(cfg["colliders"])]
def obj_faces(path): return np.array([[int(t.split("/")[0]) - 1 for t in l.split()[1:4]] for l in open(path) if l.startswith("f ")], np.int32)
groups = [(nm, obj_faces(c["file"]) + starts[i] if nm == "table" else g) for (nm, g), i, c in zip(groups, [-1] + list(range(len(cfg["colliders"]))), [None] + cfg["colliders"])]   # the table is drawn from its mesh file: one run (drop_right_s0) saved it without the apron's faces
groups = [(nm, g[(np.load(f"{run}/x_0.npy")[g][:, :, 1] > d["robot"][1] + 0.16).all(1)] if nm == "ramp" else g) for nm, g in groups]      # the board is drawn only in front of the robot's toes (the sloping plane itself has no edge)
g1 = G1(base=d["robot"]); start = np.array(d["start"]); push = np.array(d["push"]); s_hand = np.load(d["hand_path_file"]); rel = int(round(d["release_s"] / dt)); h = d["side"] / 2
grip = g1.plan_grasp("right", Box(start, np.eye(3), [h, h, h]), palm_face=(1, 0, 0), fingers=(0, 1, 0))      # palm on the die's right face, fingers forward and round it
hd = g1.head(); print("grip: fingers touching", grip["touching"], "palm error %.2f mm" % (grip["palm_err"] * 1000), "| head camera", np.round(hd["camera"], 3), "ears", np.round(hd["ears"], 3))
json.dump(dict(camera=hd["camera"].tolist(), ears=hd["ears"].tolist(), note="the robot's head once it has leaned to its farthest reach (the waist is then held): head camera = the G1's d435, ears = centre of the head"),
          open(f"{HERE}/stance.json", "w"), indent=1)
if a.stance_only: sys.exit(0)
cam = d["camera"]; VIEWS = {"front": (hd["camera"], cam["target"], cam["fov_deg"], (720, 540), 0.15), "verify": ([2.1, 1.5, 1.9], [0.0, -0.05, 0.45], 42.0, (960, 540), None)}
pos, tgt, fov, (W, H), near = VIEWS[a.view]
if a.cam: pos, tgt, fov = a.cam[0:3], a.cam[3:6], a.cam[6]
sv = SceneView(W, H, g1, shadow=5.0, ground=6.0)

def render(step):
    Xn = np.load(f"{run}/x_{step}.npy").astype(np.float64); c, R = pose(Xn[:nb], V0); t = step * dt
    loose = float(np.clip((t - (d["release_s"] - 0.05)) / 0.12, 0, 1)); loose = loose * loose * (3 - 2 * loose)         # the grip gives way around the release
    g1.hold("right", grip, start + push * s_hand[step], np.eye(3), open_frac=0.55 * loose, waist=False); g1.apply()
    meshes = [(nm, Xn, g, COL[nm]) for nm, g in groups if len(g)] + [("pips", c + Vp @ R.T, Fp, PIP_COL)]
    im = sv.frame(t, (pos, tgt, fov), meshes, near=near)
    if a.label: ImageDraw.Draw(im).text((14, H - 26), "%s   t = %.2f s" % (a.label, t), fill=(235, 235, 235))
    return im

every = int(round(1 / a.fps / dt))
if a.frames:
    for t in [float(x) for x in a.frames.split(",")]: render(int(round(t / dt))).save("%s_%.2f.png" % (os.path.splitext(a.out)[0], t))
else:
    w = iio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for step in range(0, n + 1, every): w.append_data(np.asarray(render(step)))
    w.close()
sv.close(); print("wrote", a.out, g1.report())
