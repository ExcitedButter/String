"""Size and pose of the T in a real React pushT segment, from the three calibrated scene cameras.
    track_t.py SEG   (frames/<cam>_<k>.png = video frame (k - 1) * 15 of data/pushT/videos/SEG/view_<cam>.mp4)
The T is the largest blue region. A prism (bar a x b, stem c x d, thickness th, standing on a table at height z0) is fitted
to its silhouette in all three views: first the six sizes on a few frames, then (x, y, yaw) on every frame.
Writes out/<seg>/t_track.npz: sizes (m), t (s), pose [n, 3] (m, m, rad), iou [n]."""
import sys, os, json, glob, numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage, optimize, spatial
H = os.path.dirname(os.path.abspath(__file__)); SEG = sys.argv[1]; CAL = f"{H}/data/pushT/calibration/epoch_2026-09-09"; SC = 2   # masks at half size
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


idx = sorted(int(os.path.basename(f)[7:10]) for f in glob.glob(f"{H}/frames/middle_*.png")); M = {k: {c: blue(f"{H}/frames/{c}_{k:03d}.png") for c in CAMS} for k in idx}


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


sz = np.array([0.20, 0.05, 0.15, 0.05, 0.045, 0.0]); sub = idx[::9]; poses = {k: fit_pose(sz, k)[0] for k in sub}
for it in range(3):                                                             # alternate: sizes with the poses held, poses with the sizes held
    r = optimize.minimize(lambda s: np.mean([cost(s, poses[k], M[k]) for k in sub]), sz, method="Nelder-Mead", options=dict(xatol=3e-4, fatol=1e-4, maxiter=400, initial_simplex=sz + np.vstack([np.zeros(6), np.eye(6) * 0.008])))
    sz = r.x; poses = {k: fit_pose(sz, k, poses[k])[0] for k in sub}; print("round", it, "sizes mm", (sz * 1000).round(1), "mean 1-IoU %.3f" % r.fun, flush=True)
out, io, prev = [], [], None
for k in idx:
    p, f = fit_pose(sz, k, prev); out.append(p); io.append(1 - f); prev = p
out = np.array(out); out[:, 2] = np.unwrap(out[:, 2]); os.makedirs(f"{H}/out/{SEG.replace('/', '_')}", exist_ok=True)
np.savez(f"{H}/out/{SEG.replace('/', '_')}/t_track.npz", sizes=sz, t=(np.array(idx) - 1) * 15 / 30.0, pose=out, iou=np.array(io))
print("frames", len(idx), "IoU median %.3f min %.3f" % (np.median(io), np.min(io)))
k = idx[len(idx) // 2]; row = []
for c in CAMS:
    a = np.asarray(Image.open(f"{H}/frames/{c}_{k:03d}.png").convert("RGB").resize((640 // SC, 480 // SC))).copy(); r = render(c, sz, out[len(idx) // 2]); e = r ^ ndimage.binary_erosion(r, iterations=1); a[e] = [255, 255, 0]; row.append(a)
Image.fromarray(np.concatenate(row, 1)).save(f"{H}/out/{SEG.replace('/', '_')}/t_fit_check.png")
