#!/usr/bin/env python
"""render_roll.py NAME --out FILE.mp4 [--cut] [--gpu 0] : coloured render of a roll_* run (silent), with the robot.
The robot is a Unitree G1 with Sharpa hands (robot/g1viz.py), drawn, not simulated: its right hand is wrapped round the end of the tin
and follows the tin's scripted pose.
  default  the robot's head camera: the closed tin in its hand. The tin's motion is the same in every run, so this picture is too.
  --cut    a camera level with the tin at the robot's chest, the wall facing it removed, to see the die. Each face's cap has its
           material's colour (the config's "cap_colours"), with the pips on it; the number shown is printed."""
import argparse, json, os, sys
import numpy as np
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--out", required=True); ap.add_argument("--cut", action="store_true")
ap.add_argument("--gpu", default="0"); ap.add_argument("--fps", type=float, default=50.0); ap.add_argument("--frames", default=None); ap.add_argument("--stance-only", action="store_true")
ap.add_argument("--cam", type=float, nargs=7, default=None, help="override: camera position, target, fov")
a = ap.parse_args(); os.environ.update(CUDA_DEVICE_ORDER="PCI_BUS_ID", CUDA_VISIBLE_DEVICES=a.gpu, EGL_DEVICE=a.gpu)
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(os.path.dirname(HERE), "robot"), os.path.join(os.path.dirname(HERE), "dice")]
from dice import RUNS, DIE_COL, PIP_COL, FACES, pips, pose, top_face                             # noqa: E402
from g1viz import G1, SceneView, Box                                           # noqa: E402
from PIL import ImageDraw                                                       # noqa: E402
import imageio.v2 as iio                                                        # noqa: E402
cfg = json.load(open(f"{HERE}/configs/{a.name}.json")); sh = cfg["_shake"]; dt = cfg["simulation"]["dt"]; n = cfg["simulation"]["frames"]; run = f"{RUNS}/{a.name}"
P = np.load(sh["pose"]); half = P["half"]; nd, nv = sh["parts"], sh["n_part_vertices"]; npart = nd * nv; V0 = np.load(sh["die_rest_file"])["V"]; Vp, Fp = pips(sh["side"], lift=0.0003)
g1 = G1(base=sh["robot"]); C0 = P["p"][0]; R0 = P["R"][0]; wall = 0.002; bx = Box(C0, R0, half + wall)
grips = [g1.plan_grasp("right", bx, palm_face=R0[:, 0], fingers=R0[:, 1])]      # one hand: two Sharpa hands on a 10 cm box would run their fingers into each other behind it
hd = g1.head(); print("grips:", [(g["side"], g["touching"], "%.2f mm" % (g["palm_err"] * 1000)) for g in grips], "| head camera", np.round(hd["camera"], 3), "ears", np.round(hd["ears"], 3))
json.dump(dict(camera=hd["camera"].tolist(), ears=hd["ears"].tolist(), note="the robot's head while it holds the box (the waist is held): head camera = the G1's d435, ears = centre of the head"),
          open(f"{HERE}/stance.json", "w"), indent=1)
if a.stance_only: sys.exit(0)
F = np.load(f"{run}/surface_faces.npy").astype(np.int32); X0 = np.load(f"{run}/x_0.npy"); Fd = F[(F < npart).all(1)]; Fb = F[(F >= npart).all(1)]
if a.cut: Fb = Fb[X0[Fb][:, :, 1].mean(1) > X0[npart:, 1].min() + 0.002]         # drop the wall nearest the robot
cam = (C0 + [0.0, -0.21, 0.035], C0, 38.0) if a.cut else (hd["camera"], C0, sh["camera"]["fov_deg"]); near = 0.07 if a.cut else 0.15
if a.cam: cam = (a.cam[0:3], a.cam[3:6], a.cam[6])
sv = SceneView(960, 540, g1, shadow=3.0, ground=4.0)
h = sh["side"] / 2; caps = []; k0 = 0                                           # one square per face, just above it, and that face's pips
for num, (ax, sg) in FACES.items():
    u, v = (ax + 1) % 3, (ax + 2) % 3; Q = np.zeros((4, 3)); Q[:, ax] = sg * (h + 0.00015); Q[:, u] = np.array([-1, 1, 1, -1]) * 0.80 * h; Q[:, v] = np.array([-1, -1, 1, 1]) * 0.80 * h
    npip = num * 15; col = tuple(sh["cap_colours"][str(num)]); dark = sum(col) / 3 > 0.5
    caps.append((num, Q, np.array([[0, 1, 2], [0, 2, 3], [0, 2, 1], [0, 3, 2]]), col, Vp[k0:k0 + npip], Fp[num * 14 * 0 + sum(n_ * 14 for n_ in range(1, 7) if list(FACES).index(n_) < list(FACES).index(num)):][:num * 14] - k0, (0.05, 0.05, 0.05) if dark else (0.97, 0.97, 0.95))); k0 += npip

def render(step):
    Xn = np.load(f"{run}/x_{step}.npy").astype(np.float64); R = P["R"][step]; p = P["p"][step]
    for g in grips: g1.hold(g["side"], g, p, R, waist=False)
    g1.apply(); c, Rd = pose(Xn[:nv], V0)
    meshes = [("dice", Xn, Fd, (0.86, 0.86, 0.84)), ("box", Xn, Fb, (0.62, 0.66, 0.70))]
    for num, Q, Fq, col, Vq, Fq2, pc in caps: meshes += [("cap%d" % num, c + Q @ Rd.T, Fq, col), ("pips%d" % num, c + Vq @ Rd.T, Fq2, pc)]
    im = sv.frame(step * dt, cam, meshes, near=near)
    if a.cut: ImageDraw.Draw(im).text((14, im.height - 26), "%s   t = %.2f s   number shown: %d   face down: %d (%s)" % (a.name, step * dt, top_face(Rd), 7 - top_face(Rd), sh["caps"][str(7 - top_face(Rd))]), fill=(240, 240, 240))
    return im

every = int(round(1 / a.fps / dt))
if a.frames:
    for t in [float(x) for x in a.frames.split(",")]: render(int(round(t / dt))).save("%s_%.2f.png" % (os.path.splitext(a.out)[0], t))
else:
    w = iio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for step in range(0, n + 1, every): w.append_data(np.asarray(render(step)))
    w.close()
sv.close(); print("wrote", a.out, g1.report())
