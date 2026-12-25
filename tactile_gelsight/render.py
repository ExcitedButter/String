#!/usr/bin/env python
"""Draw a simulated scene: the robot (a Unitree G1 with Sharpa hands, posed by IK so each hand wraps a sensor's grip) holding the
two handheld sensors, the table and the objects in their solved states; views: robot, top, wrist_L, wrist_R.
    render.py pusht --view top --out out/pusht/top.mp4 [--frames 1.0,3.0] [--size 640 480]"""
import argparse, json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [HERE, f"{HERE}/../audio_signal/robot"]
ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--view", default="robot"); ap.add_argument("--out", default=None); ap.add_argument("--frames", default=None)
ap.add_argument("--size", type=int, nargs=2, default=None); ap.add_argument("--fps", type=int, default=25); ap.add_argument("--gpu", default="0"); a = ap.parse_args()
os.environ.setdefault("CUDA_VISIBLE_DEVICES", a.gpu); os.environ.setdefault("EGL_DEVICE", a.gpu)
import gel, hardware                                                            # noqa: E402
from scenes import rotz                                                         # noqa: E402
from g1viz import G1, SceneView, Box                                           # noqa: E402
import imageio.v2 as iio                                                        # noqa: E402

TZ = float(os.environ.get("GS_TZ", 0.80)); ROBOT = (0.0, float(os.environ.get("GS_RY", 0.10)), -TZ)                                             # table top above the floor; where the robot stands (the table frame has z = 0 on the table top)
HANDLE = {"L": (-0.97, -0.26), "R": (0.97, -0.26)}                              # the grips point outward and a little back, like the bars of a bicycle
sc = json.load(open(f"{HERE}/configs/gs_{a.name}.json"))["_scene"]; S = np.load(sc["scene_file"], allow_pickle=True); D = np.load(f"{HERE}/out/{a.name}/tactile.npz"); t = D["t"]; pad = gel.Pad(**sc["pad"])


def surface(T):
    """Outward boundary triangles of a tet mesh."""
    f = np.vstack([T[:, [1, 2, 3]], T[:, [0, 3, 2]], T[:, [0, 1, 3]], T[:, [0, 2, 1]]]); key = np.sort(f, 1); _, idx, cnt = np.unique(key, axis=0, return_index=True, return_counts=True); return f[idx[cnt == 1]]


padV, padF = gel.box_mesh([-pad.size[0] / 2, -pad.size[1] / 2, 0.0002], [pad.size[0] / 2, pad.size[1] / 2, pad.thick]); HW = {s: hardware.parts(HANDLE[s]) for s in sc["sides"]}
bodies = []
for b in sc["bodies"]:
    F = surface(S[f"tets_{b['name']}"]); rest = S[f"rest_{b['name']}"]
    if b["name"] == "rope":
        end = (np.abs(rest[F][:, :, 0] - rest[:, 0].mean()) > sc["length"] / 2 - 0.018).all(1); bodies += [("rope", F[~end], b["colour"]), ("rope_ends", F[end], (0.06, 0.06, 0.07))]
    else: bodies.append((b["name"], F, b["colour"]))
static = [("table", *gel.box_mesh([-0.42, 0.215, -0.03], [0.42, 0.66, -0.0003]), (0.72, 0.60, 0.44))] + [(f"leg{i}", *gel.box_mesh([x - 0.02, y - 0.02, -TZ], [x + 0.02, y + 0.02, -0.03]), (0.30, 0.30, 0.32)) for i, (x, y) in enumerate([(-0.39, 0.245), (0.39, 0.245), (-0.39, 0.63), (0.39, 0.63)])]
if "parts" in S.files: static += [(f"part_{nm}", S[f"partV_{nm}"], S[f"partF_{nm}"], tuple(c)) for nm, c in zip(S["parts"], S["part_col"])]
if "goal_V" in S.files:
    g = sc["goal"]; V = S["goal_V"].copy(); V[:, 2] = np.where(V[:, 2] > 0.001, 0.0004, 0.0); T_ = S["tets_tee"]; static.append(("goal", V @ rotz(g["yaw"]).T + [g["c"][0], g["c"][1], 0], surface(T_), (0.35, 0.75, 0.40)))

g1 = G1(base=ROBOT); grips = {}
def pose(s, k): return rotz(D_yaw[s][k]), S[f"p{s}"][k]
D_yaw = {s: S[f"yaw{s}"] for s in sc["sides"]}
for s in sc["sides"]:
    R, p = pose(s, 0); c, B, half = hardware.grip_box(HANDLE[s]); side = {"L": "left", "R": "right"}[s]
    grips[s] = g1.plan_grasp(side, Box(p + R @ c, R @ B, half), palm_face=(0, 0, 1), fingers=R @ np.array([0, 1.0, 0]), multi=32)
    print(s, "grip: fingers touching", grips[s]["touching"], "palm error %.1f mm" % (grips[s]["palm_err"] * 1e3))
VIEWS = {"robot": (([0.95, 1.25, 0.62], [0.0, 0.22, 0.02], 34.0), (960, 540), None), "top": (([0.0, 0.325, 0.80], [0.0, 0.33, 0.0], 36.0), (640, 480), None),
         "side": (([0.55, 0.05, 0.30], [0.0, 0.33, 0.02], 34.0), (960, 540), None), "close": (([0.30, 0.52, 0.16], [0.07, 0.31, 0.035], 30.0), (960, 540), 0.02), "wrist_L": (None, (480, 480), 0.008), "wrist_R": (None, (480, 480), 0.008)}
cam0, (W, H), near = VIEWS[a.view]
if a.size: W, H = a.size
sv = SceneView(W, H, g1, shadow=1.6, ground=6.0, ground_z=-TZ, bg=(0.16, 0.17, 0.19), ground_col=(0.33, 0.34, 0.36))
for m in static: sv.add_static(*m)


def render(k):
    meshes = []
    for s in sc["sides"]:
        R, p = pose(s, k); c, B, half = hardware.grip_box(HANDLE[s]); g1.hold({"L": "left", "R": "right"}[s], grips[s], p + R @ c, R @ B, waist=False)
        meshes += [(f"hw{s}_{nm}", V @ R.T + p, F, col) for nm, V, F, col in HW[s]] + [(f"gel{s}", padV @ R.T + p, padF, (0.20, 0.21, 0.20))]
    g1.apply()
    meshes += [(nm, D[f"x_{nm.split('_')[0]}"][k].astype(np.float64), F, col) for nm, F, col in bodies]
    if a.view.startswith("wrist"):
        s = a.view[-1]; R, p = pose(s, k); cp, ct, fov = hardware.camera(HANDLE[s]); cam = (p + R @ cp, p + R @ ct, fov)
    else: cam = cam0
    return sv.frame(float(t[k]), cam, meshes, near=near)


step = max(1, int(round(1 / a.fps / (t[1] - t[0]))))
if a.frames:
    for x in [float(v) for v in a.frames.split(",")]: render(int(np.argmin(np.abs(t - x)))).save("%s_%.2f.png" % (os.path.splitext(a.out)[0], x))
else:
    w = iio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p")
    for k in range(0, len(t), step): w.append_data(np.asarray(render(k)))
    w.close()
sv.close(); print("wrote", a.out, g1.report())
