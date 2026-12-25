"""compare.py SEG NAME : the replay out/<seg>/<name>/sim.npz beside the real recording, frame by frame at 15 fps.
Top: the real middle camera with the T's outline as tracked and driven in the replay (yellow) and the two gel pads' faces as placed (orange, blue).
Middle: per sensor, the real tactile frame and the tactile image drawn from the solved gel on that sensor's real untouched frame.
Bottom: recorded and solved normal force. Writes compare.mp4 and prints the errors: the force is held to the recorded one by the
replay's loop, so its error only shows how well the loop tracks; the tactile images (where and what shape the contact is) and the shear
are outputs, compared by the correlation of the real and solved change maps (|frame - untouched frame|)."""
import sys, os, json, subprocess, numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import zoom, gaussian_filter
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, f"{H}/.."); import gel   # noqa: E402
SEG, NAME = sys.argv[1], sys.argv[2]; D = f"{H}/out/{SEG.replace('/', '_')}"; O = f"{D}/{NAME}"; S = np.load(f"{O}/sim.npz"); real = np.load(f"{D}/real.npz"); den = np.load(f"{D}/t_dense.npz")
VID = f"{H}/data/pushT/videos/{SEG}"; t0 = float(S["t0"]); tk = S["t"]; sz = S["sizes"]; z0 = sz[5]; pad = gel.Pad(**json.loads(str(S["pad"]))); FPS = 15; nf = int((tk[-1] - t0) * FPS) + 1
cam = json.load(open(f"{H}/data/pushT/calibration/epoch_2026-09-09/T_mocap_to_cam_middle.json")); Tc = np.array(cam["T_mocap_to_cam"]); Kc = cam["intrinsics"]
W, Hh = 320, 240                                                                 # tactile tiles (the frames are 640 x 480)


def frames(stream, size, t_a, n, fps):
    raw = subprocess.run(["ffmpeg", "-v", "error", "-ss", "%.4f" % t_a, "-i", f"{VID}/{stream}.mp4", "-vf", f"fps={fps},scale={size[0]}:{size[1]}", "-frames:v", str(n), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], capture_output=True).stdout
    return np.frombuffer(raw, np.uint8).reshape(-1, size[1], size[0], 3)


def kabsch(X, V):                                                                # pose (x, y, yaw) of the T from its solved vertices
    a = V[:, :2] - V[:, :2].mean(0); b = X[:, :2] - X[:, :2].mean(0); Hm = a.T @ b; yaw = np.arctan2(Hm[0, 1] - Hm[1, 0], Hm[0, 0] + Hm[1, 1]); c, s = np.cos(yaw), np.sin(yaw)
    return np.array([*(X[:, :2].mean(0) - np.array([[c, -s], [s, c]]) @ V[:, :2].mean(0)), yaw])


def outline(pose, z):
    a, b, c, d = sz[:4]; P = np.array([[-a / 2, 0], [-a / 2, b], [a / 2, b], [a / 2, 0], [d / 2, 0], [d / 2, -c], [-d / 2, -c], [-d / 2, 0]]); co, si = np.cos(pose[2]), np.sin(pose[2])
    Wd = np.concatenate([P @ np.array([[co, si], [-si, co]]) + pose[:2], np.full((8, 1), z)], 1) * 1000; q = Wd @ Tc[:3, :3].T + Tc[:3, 3]; return [(Kc["fx"] * x / zz + Kc["ppx"], Kc["fy"] * y / zz + Kc["ppy"]) for x, y, zz in q]


def tactile(h, bg, flip):
    Hm = zoom(np.asarray(h, float), (W / h.shape[0], Hh / h.shape[1]), order=3); Hm = gaussian_filter(Hm, 1.5).T                # image rows = pad y, columns = pad x
    if flip[0]: Hm = Hm[:, ::-1]
    if flip[1]: Hm = Hm[::-1]
    gy, gx = np.gradient(Hm, pad.size[0] / W); im = bg.astype(float).copy()
    for (dx, dy), c in gel.LIGHTS: im += gel.AMP * np.tanh(-(gx * dx + gy * dy) / gel.SLOPE0)[..., None] * np.array(c)
    return np.clip(gaussian_filter(im, (1.0, 1.0, 0)), 0, 255).astype(np.uint8)


tr = np.arange(len(real["force_L"])) / 30.0; tj = t0 + np.arange(nf) / FPS; kj = np.clip(np.round((tj - t0) / (tk[1] - tk[0])).astype(int), 0, len(tk) - 1)
sim_pose = np.array([kabsch(S["x_tee"][k], S["tee_rest"]) for k in range(len(tk))]); real_pose = np.stack([np.interp(tj, den["t"], den["pose_s"][:, i]) for i in range(3)], 1)
scene = frames("view_middle", (640, 480), t0, nf, FPS); rt, bg, flip = {}, {}, {}
for s, Sd in (("left", "L"), ("right", "R")):
    rt[Sd] = frames(f"tactile_{s}", (W, Hh), t0, nf, FPS); allf = frames(f"tactile_{s}", (W, Hh), 0, 2000, 5); f5 = np.interp(np.arange(len(allf)) / 5.0, tr, real[f"force_{Sd}"])
    bg[Sd] = np.median(allf[f5 < 0.3], 0) if (f5 < 0.3).sum() >= 5 else np.median(allf, 0)
    best = None                                                                  # which way round the image is: the one of four that best matches where the real frames change
    for fl in [f for f in ((0, 0), (1, 0), (0, 1), (1, 1)) if f"flip_y_{Sd}" not in S or f[1] == int(S[f"flip_y_{Sd}"])]:
        sc = np.mean([np.corrcoef(np.abs(tactile(S[f"height_{Sd}"][kj[j]], bg[Sd], fl).astype(float) - bg[Sd]).sum(2).ravel(), np.abs(rt[Sd][j].astype(float) - bg[Sd]).sum(2).ravel())[0, 1] for j in range(0, nf, 4) if S[f"height_{Sd}"][kj[j]].max() > 1e-4] or [0])
        if best is None or sc > best[0]: best = (sc, fl)
        print(Sd, "flip", fl, "match %.3f" % sc)
    flip[Sd] = best[1]
font = ImageFont.load_default(); FW, FH = 1280, 880; p = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{FW}x{FH}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", f"{O}/compare.mp4"], stdin=subprocess.PIPE)
col = {"L": (255, 150, 80), "R": (90, 170, 255)}
(fx0, fy0), (fx1, fy1) = pad.V[:, :2].min(0), pad.V[:, :2].max(0)


def face_px(Sd, k):
    R, p = S[f"R_{Sd}"][k], S[f"g_{Sd}"][k] + S[f"w_{Sd}"][k] * S[f"n_{Sd}"][k]; P = (np.array([[fx0, fy0, 0], [fx1, fy0, 0], [fx1, fy1, 0], [fx0, fy1, 0]]) @ R.T + p + [0, 0, z0]) * 1000
    q = P @ Tc[:3, :3].T + Tc[:3, 3]; return [(Kc["fx"] * x / zz + Kc["ppx"], Kc["fy"] * y / zz + Kc["ppy"]) for x, y, zz in q]


fmax = max(real["force_L"].max(), real["force_R"].max(), S["force_L"][:, 2].max(), S["force_R"][:, 2].max()) * 1.05
for j in range(nf):
    im = Image.new("RGB", (FW, FH), (12, 13, 16)); d = ImageDraw.Draw(im); sc = Image.fromarray(scene[j]); ds = ImageDraw.Draw(sc)
    ds.polygon(outline(sim_pose[kj[j]], z0 + sz[4]), outline=(255, 255, 0))
    for Sd in "LR": ds.polygon(face_px(Sd, kj[j]), outline=col[Sd])
    im.paste(sc, (0, 24)); d.text((6, 6), "real middle camera; T as tracked and driven (yellow); gel faces as placed    t = %.2f s" % (tj[j] - t0), fill=(220, 220, 220), font=font)
    for i, Sd in enumerate("LR"):
        x = 660 + 0; y = 24 + i * (Hh + 22); im.paste(Image.fromarray(rt[Sd][j]), (x, y)); im.paste(Image.fromarray(tactile(S[f"height_{Sd}"][kj[j]], bg[Sd], flip[Sd])), (x + W - 20, y)) if False else im.paste(Image.fromarray(tactile(S[f"height_{Sd}"][kj[j]], bg[Sd], flip[Sd])), (x + W, y))
        d.text((x + 4, y + 4), f"real tactile {Sd}  %.1f N" % np.interp(tj[j], tr, real[f"force_{Sd}"]), fill=(255, 255, 255), font=font); d.text((x + W + 4, y + 4), f"solved tactile {Sd}  %.1f N" % S[f"force_{Sd}"][kj[j], 2], fill=(255, 255, 255), font=font)
    x0, y0, pw, ph = 50, 560, 1200, 280; d.rectangle([x0, y0, x0 + pw, y0 + ph], outline=(70, 72, 78)); d.text((x0, y0 - 16), "normal force (N): recorded (thin) and solved (thick); left orange, right blue", fill=(200, 200, 200), font=font)
    for v in range(0, int(fmax) + 1, 5): yy = y0 + ph - v / fmax * ph; d.line([x0, yy, x0 + pw, yy], fill=(40, 42, 46)); d.text((x0 - 22, yy - 5), str(v), fill=(160, 160, 160), font=font)
    X = lambda t: x0 + (t - t0) / (tk[-1] - t0) * pw; Y = lambda f: y0 + ph - np.clip(f, 0, fmax) / fmax * ph
    for Sd in "LR":
        m = (tr >= t0) & (tr <= tk[-1]); d.line([(X(a), Y(b)) for a, b in zip(tr[m], real[f"force_{Sd}"][m])], fill=col[Sd], width=1); d.line([(X(a), Y(b)) for a, b in zip(tk, S[f"force_{Sd}"][:, 2])], fill=col[Sd], width=3)
    d.line([X(tj[j]), y0, X(tj[j]), y0 + ph], fill=(255, 255, 255)); p.stdin.write(np.asarray(im).tobytes())
p.stdin.close(); p.wait()
e = sim_pose[kj] - real_pose; print("check: solved T vs tracked T (driven) max %.2f mm" % (np.hypot(e[:, 0], e[:, 1]).max() * 1e3))
print("real T moved %.0f mm and turned %.0f deg in the window" % (np.hypot(*(real_pose[-1, :2] - real_pose[0, :2])) * 1e3, np.degrees(real_pose[-1, 2] - real_pose[0, 2])))
for Sd in "LR":
    cc = [np.corrcoef(np.abs(tactile(S[f"height_{Sd}"][kj[j]], bg[Sd], flip[Sd]).astype(float) - bg[Sd]).sum(2).ravel(), np.abs(rt[Sd][j].astype(float) - bg[Sd]).sum(2).ravel())[0, 1] for j in range(nf) if S[f"height_{Sd}"][kj[j]].max() > 1e-4 and np.interp(tj[j], tr, real[f"force_{Sd}"]) > 1.0]
    print(Sd, "tactile change maps, frames with recorded > 1 N and solved contact: %d of %d, correlation median %.2f, p25 %.2f, p75 %.2f" % (len(cc), nf, *(np.percentile(cc, [50, 25, 75]) if cc else (np.nan,) * 3)))
    fr = np.interp(tk, tr, real[f"force_{Sd}"]); fs = S[f"force_{Sd}"][:, 2]; print(Sd, "force: recorded mean %.1f N, solved mean %.1f N, mean |difference| %.2f N, correlation %.2f; solved shear mean %.1f N; indentation max %.2f mm" % (fr.mean(), fs.mean(), np.abs(fr - fs).mean(), np.corrcoef(fr, fs)[0, 1], np.linalg.norm(S[f"force_{Sd}"][:, :2], axis=1).mean(), S[f"height_{Sd}"].max() * 1e3))
print("wrote", f"{O}/compare.mp4", nf, "frames")
