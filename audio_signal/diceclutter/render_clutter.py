#!/usr/bin/env python
"""render_clutter.py NAME --view front|verify --out FILE.mp4 [--gpu 0] : coloured render of an acc_* run (silent), with the robot.
  front   what the robot's head camera shows (the G1's d435, where the posed robot carries it): the whole table until t_before, only the
          tray and the die in its hand (narrow) while the accidents happen, the whole table again from t_after on
  verify  the whole table all the time, from a raised camera behind the robot, with a time label: which die fell when
The robot is a Unitree G1 with Sharpa hands (robot/g1viz.py), drawn, not simulated. Its right hand holds the scripted die over the
tray, wrapped in the fingers (palm on the die's right face, fingers round the far face, thumb over the near face).
Colours: dice red with white pips, the boxes as in the config."""
import argparse, json, os, sys
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--view", default="front"); ap.add_argument("--out", required=True)
ap.add_argument("--gpu", default="0"); ap.add_argument("--fps", type=float, default=50.0); ap.add_argument("--frames", default=None); ap.add_argument("--stance-only", action="store_true")
a = ap.parse_args(); os.environ.update(CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu, EGL_DEVICE=a.gpu)
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(os.path.dirname(HERE), "robot"), os.path.join(os.path.dirname(HERE), "dice")]
from dice import RUNS, DIE_COL, PIP_COL, pips, pose                             # noqa: E402
from g1viz import G1, SceneView, Box                                           # noqa: E402
import imageio.v2 as iio                                                        # noqa: E402
from PIL import ImageDraw                                                       # noqa: E402

cfg = json.load(open(f"{HERE}/configs/{a.name}.json")); S = cfg["_scene"]; dt = cfg["simulation"]["dt"]; n = cfg["simulation"]["frames"]; run = f"{RUNS}/{a.name}"
nb = S["n_die_vertices"]; V0 = np.load(S["die_rest_file"])["V"]; Vp, Fp = pips(S["die_side"]); nd = len(S["bodies"]) + 1; h = S["die_side"] / 2       # the three dice on the boxes, then the one in the hand
g1 = G1(base=S["robot"]); held0 = next(b for b in cfg["bodies"] if b["name"] == S["held"])["translation"]; kf = np.load(f"{HERE}/assets/die_hand_kf.npy", mmap_mode="r")
low = np.array(kf[:, :, 2].mean(1)).argmin()                                    # the waist is set for the lowest point of the hand's path, then held
grip = g1.plan_grasp("right", Box(np.array(kf[low]).mean(0), np.eye(3), [h, h, h]), palm_face=(1, 0, 0), fingers=(0, 1, 0))
hd = g1.head(); print("grip: fingers touching", grip["touching"], "palm error %.2f mm" % (grip["palm_err"] * 1000), "| head camera", np.round(hd["camera"], 3), "ears", np.round(hd["ears"], 3))
json.dump(dict(camera=hd["camera"].tolist(), ears=hd["ears"].tolist(), note="the robot's head while it works over the tray (the waist is held): head camera = the G1's d435, ears = centre of the head"),
          open(f"{HERE}/stance.json", "w"), indent=1)
if a.stance_only: sys.exit(0)
F = np.load(f"{run}/surface_faces.npy").astype(np.int32); names = [c["name"] for c in cfg["colliders"]]
counts = [sum(1 for l in open(c["file"]) if l.startswith("v ")) for c in cfg["colliders"]]; st = np.concatenate([[nd * nb], nd * nb + np.cumsum(counts)])
groups = [("dice", F[(F < nd * nb).all(1)], DIE_COL)] + [(nm, F[((F >= st[i]) & (F < st[i + 1])).all(1)], tuple(S["colours"][nm])) for i, nm in enumerate(names)]
W, H = 720, 540
def cam_at(t):
    if a.view == "verify": return ([0.0, -0.95, 2.75], [0.0, 0.40, 0.75], 42.0), None
    c = S["cameras"]["narrow" if S["t_before"] <= t < S["t_after"] else "wide"]; return (hd["camera"], c["target"], c["fov_deg"]), 0.15
sv = SceneView(W, H, g1, shadow=4.0, ground=5.0)

def render(step):
    t = step * dt; cam, near = cam_at(t); Xn = np.load(f"{run}/x_{step}.npy").astype(np.float64)
    g1.hold("right", grip, Xn[(nd - 1) * nb: nd * nb].mean(0), np.eye(3), waist=False); g1.apply(); pv = []
    for i in range(nd): c, R = pose(Xn[i * nb:(i + 1) * nb], V0); pv.append(c + Vp @ R.T)
    meshes = [(nm, Xn, g, col) for nm, g, col in groups if len(g)] + [("pips", np.vstack(pv), np.vstack([Fp + i * len(Vp) for i in range(nd)]), PIP_COL)]
    im = sv.frame(t, cam, meshes, near=near)
    if a.view == "verify": ImageDraw.Draw(im).text((14, H - 26), "%s   order: %s   t = %.2f s" % (a.name, " > ".join(S["order"]), t), fill=(240, 240, 240))
    return im

every = int(round(1 / a.fps / dt))
if a.frames:
    for t in [float(x) for x in a.frames.split(",")]: render(int(round(t / dt))).save("%s_%.2f.png" % (os.path.splitext(a.out)[0], t))
else:
    w = iio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for step in range(0, n + 1, every): w.append_data(np.asarray(render(step)))
    w.close()
sv.close(); print("wrote", a.out, g1.report())
