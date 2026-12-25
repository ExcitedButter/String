"""Per-frame (30 Hz) pose of the T over a time window, with the sizes already fitted by track_t.py.
    track_dense.py SEG T0 T1
Each frame is fitted to the blue silhouettes of the three calibrated scene cameras, starting from the previous frame's pose,
then (x, y, yaw) are smoothed with a 5-frame median and a 0.1 s Gaussian (hands and sensors occlude parts of the T).
Writes out/<seg>/t_dense.npz: t (s), pose [n, 3] (raw), pose_s [n, 3] (smoothed), iou [n]."""
import sys, os, json, glob, subprocess, numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage, optimize, spatial
H = os.path.dirname(os.path.abspath(__file__)); CAL = f"{H}/data/pushT/calibration/epoch_2026-09-09"; SC = 2   # masks at half size
CAMS = {}
for c in ("middle", "left", "right"):
    d = json.load(open(f"{CAL}/T_mocap_to_cam_{c}.json")); assert d["up_axis"] == "z"; CAMS[c] = (np.array(d["T_mocap_to_cam"]), d["intrinsics"])


def blue(path):
    a = np.asarray(Image.open(path).convert("RGB").resize((640 // SC, 480 // SC), Image.BILINEAR), float) / 255; r, g, b = a[..., 0], a[..., 1], a[..., 2]
    m = (b > r * 1.6) & (b > g * 1.25) & (b > 0.25); lab, n = ndimage.label(m)
    if n == 0: return m
    return lab == (1 + np.argmax(ndimage.sum(m, lab, range(1, n + 1))))


def project(c, P):                                                              # world points (m) -> pixels of the half-size image
    T, K = CAMS[c]; q = (P * 1000) @ T[:3, :3].T + T[:3, 3]; return np.stack([K["fx"] * q[:, 0] / q[:, 2] + K["ppx"], K["fy"] * q[:, 1] / q[:, 2] + K["ppy"]], 1) / SC


def boxes(sz):                                                                  # the T's two boxes in its own frame: origin at the middle of the bar's inner edge
    a, b, c, d, th, z0 = sz; return [np.array([[x, y, z] for x in (-a / 2, a / 2) for y in (0, b) for z in (z0, z0 + th)]), np.array([[x, y, z] for x in (-d / 2, d / 2) for y in (-c, 0) for z in (z0, z0 + th)])]


def render(c, sz, pose):
    x, y, yaw = pose; R = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]); im = Image.new("1", (640 // SC, 480 // SC)); dr = ImageDraw.Draw(im)
    for B in boxes(sz):
        W = B.copy(); W[:, :2] = B[:, :2] @ R.T + [x, y]; p = project(c, W); dr.polygon([tuple(v) for v in p[spatial.ConvexHull(p).vertices]], fill=1)
    return np.asarray(im)


def cost(sz, pose, masks):
    s = 0.0
    for c, m in masks.items():
        r = render(c, sz, pose); s += 1 - (r & m).sum() / max((r | m).sum(), 1)
    return s / len(masks)


def guess(k, z):                                                                # centroid and principal axis of the middle view's mask, on the plane at height z
    T, K = CAMS["middle"]; ys, xs = np.nonzero(M[k]["middle"]); C = -T[:3, :3].T @ T[:3, 3] / 1000
    d = np.stack([(xs * SC - K["ppx"]) / K["fx"], (ys * SC - K["ppy"]) / K["fy"], np.ones(len(xs))], 1) @ T[:3, :3]; P = C + d * ((z - C[2]) / d[:, 2])[:, None]
    q = P[:, :2] - P[:, :2].mean(0); w, v = np.linalg.eigh(np.cov(q.T)); return P[:, :2].mean(0), np.arctan2(v[1, 1], v[0, 1])


def fit_pose(sz, k, p0=None):
    best = None
    starts = [p0] if p0 is not None else []
    c0, ang = guess(k, sz[5] + sz[4])
    if p0 is None or cost(sz, p0, M[k]) > 0.25:
        starts += [np.array([c0[0] + dx * np.cos(ang + a) , c0[1] + dx * np.sin(ang + a), ang + a - np.pi / 2 + o]) for a in (0, np.pi / 2) for o in (0, np.pi) for dx in (0.0,)]
    for s in starts:
        r = optimize.minimize(lambda p: cost(sz, p, M[k]), s, method="Nelder-Mead", options=dict(xatol=2e-4, fatol=1e-4, maxiter=300, initial_simplex=s + np.vstack([np.zeros(3), np.diag([0.01, 0.01, 0.08])])))
        if best is None or r.fun < best.fun: best = r
    return best.x, best.fun
M = {}
SEG, T0, T1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
H = os.path.dirname(os.path.abspath(__file__)); D = f"{H}/out/{SEG.replace('/', '_')}"; VID = f"{H}/data/pushT/videos/{SEG}"


def frames(cam, t0, n):
    raw = subprocess.run(["ffmpeg", "-v", "error", "-ss", "%.4f" % t0, "-i", f"{VID}/view_{cam}.mp4", "-frames:v", str(n), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], capture_output=True).stdout
    return np.frombuffer(raw, np.uint8).reshape(-1, 480, 640, 3)


def mask(a):
    from PIL import Image
    a = np.asarray(Image.fromarray(a).resize((640 // SC, 480 // SC), Image.BILINEAR), float) / 255; r, g, b = a[..., 0], a[..., 1], a[..., 2]
    m = (b > r * 1.6) & (b > g * 1.25) & (b > 0.25); lab, n = ndimage.label(m)
    return m if n == 0 else lab == (1 + np.argmax(ndimage.sum(m, lab, range(1, n + 1))))


trk = np.load(f"{D}/t_track.npz"); sz = trk["sizes"]; n = int(round((T1 - T0) * 30)) + 1
F = {c: frames(c, T0, n) for c in CAMS}; n = min(len(v) for v in F.values()); t = T0 + np.arange(n) / 30.0
prev = np.array([np.interp(T0, trk["t"], trk["pose"][:, i]) for i in range(3)]); out, io = [], []
for k in range(n):
    M[-1] = {c: mask(F[c][k]) for c in CAMS}; p, f = fit_pose(sz, -1, prev); out.append(p); io.append(1 - f); prev = p
    if k % 30 == 0: print("t %.2f  pose %s  IoU %.3f" % (t[k], np.round(p * [1000, 1000, 57.3], 1), 1 - f), flush=True)
out = np.array(out); out[:, 2] = np.unwrap(out[:, 2]); sm = ndimage.gaussian_filter1d(ndimage.median_filter(out, size=(5, 1), mode="nearest"), 3.0, axis=0, mode="nearest")
np.savez(f"{D}/t_dense.npz", t=t, pose=out, pose_s=sm, iou=np.array(io))
print("frames", n, "IoU median %.3f min %.3f" % (np.median(io), np.min(io)), "| step after smoothing: max %.1f mm, %.1f deg" % (np.abs(np.diff(sm[:, :2], axis=0)).max() * 1000, np.degrees(np.abs(np.diff(sm[:, 2])).max())))
