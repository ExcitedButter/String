"""Calibrate Taxim's optical table for the GelSight Mini sensors of the React recordings, from the recordings themselves.
    mini_calib.py   ->  taxim_calibs/gelsight_mini_react_{L,R}/ (polycalib.npz, real_bg.npy, info.json)

Taxim's table maps the gel surface's slope at a pixel (magnitude and direction) and the pixel's position to the colour change from
the untouched frame. It is normally fitted to presses of a ball of known size. There are no ball presses in React, so the slopes
come from GelSight's own GelSight Mini model instead: nnmini.pt from github.com/gelsightinc/gsrobotics (GPL-3.0; only its
weights are used, exported to numpy, and not kept in this repository; pass their path with NNMINI=...). It maps a pixel's colour and
position to the surface normal. Each real contact frame then gives, per pixel, a slope (nnmini, minus its reading on this sensor's
untouched frame, since this unit's gel and lights differ from GelSight's) and a colour change: the pairs Taxim's table is fitted to.
Frames are cropped and resized as gsrobotics does (15 % off each border, 320 x 240), so the table covers the middle of the gel.
Every 4th contact frame is held out to test the table."""
import os, json, subprocess, numpy as np
from PIL import Image
HERE = os.path.dirname(os.path.abspath(__file__)); R = f"{HERE}/replay"
NN = np.load(os.environ.get("NNMINI", "/tmp/claude-1005/s/729487991776/scratchpad/nnmini_weights.npz"))
SEGS = [("pushT/2026-09-11/episode_002_seg01", f"{R}/out/2026-09-11_episode_002_seg01/real.npz"), ("rope/2026-09-11/episode_000_seg00", f"{R}/out/rope_2026-09-11_episode_000_seg00_real.npz")]
BINS, MAXMAG, SMOOTH = 60, np.radians(60.0), 1.5; PIXMM = 18.6 * 0.70 / 320                    # GelSight Mini: 18.6 mm across the full frame, 70 % kept


def prep(a):
    H, W = a.shape[:2]; bx, by = int(H * 0.15), int(W * 0.15); return np.asarray(Image.fromarray(a[bx:H - bx, by:W - by]).resize((320, 240), Image.BILINEAR)).astype(float)


def slopes(img):
    H, W = img.shape[:2]; r, c = np.mgrid[0:H, 0:W]; x = np.concatenate([img.reshape(-1, 3) / 255.0, r.reshape(-1, 1) / H, c.reshape(-1, 1) / W], 1)
    for i in (1, 2, 3): x = np.maximum(x @ NN[f"fc{i}_weight"].T + NN[f"fc{i}_bias"], 0)
    o = x @ NN["fc4_weight"].T + NN["fc4_bias"]; nx, ny = o[:, 0].reshape(H, W), o[:, 1].reshape(H, W); nz = np.sqrt(np.clip(1 - nx ** 2 - ny ** 2, 1e-6, None)); return -nx / nz, -ny / nz


def video(path, fps=5):
    raw = subprocess.run(["ffmpeg", "-v", "error", "-i", path, "-vf", f"fps={fps}", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], capture_output=True).stdout
    return np.frombuffer(raw, np.uint8).reshape(-1, 480, 640, 3), fps


def force_at(real, side, n, fps):
    """Recorded normal force at the decoded frames. real: an export_real.py npz (force_L / force_R), or a npz of the parquet columns
    force_left_normal_n / force_right_normal_n."""
    d = np.load(real); f = np.nan_to_num(d[f"force_{side}"] if f"force_{side}" in d.files else d[f"force_{'left' if side == 'L' else 'right'}_normal_n"])
    return np.interp(np.arange(n) / fps, np.arange(len(f)) / 30.0, f)


def table(mag, dirn, X, Y, dC):
    """Least squares per (slope magnitude, direction) cell of Taxim's polynomial in the pixel position; empty cells take the nearest filled one."""
    binm = BINS - 1; ix = np.clip(np.floor(mag / (0.5 * np.pi / binm)).astype(int), 0, binm); iy = np.clip(np.floor((dirn + np.pi) / (2 * np.pi / binm)).astype(int), 0, binm)
    A = np.stack([X * X, Y * Y, X * Y, X, Y, np.ones_like(X)], 1); G = np.zeros((3, BINS, BINS, 6)); filled = np.zeros((BINS, BINS), bool); key = ix * BINS + iy; order = np.argsort(key); ks, starts = np.unique(key[order], return_index=True)
    for k, s, e in zip(ks, starts, list(starts[1:]) + [len(order)]):
        if e - s < 200: continue
        sel = order[s:e]; sol, *_ = np.linalg.lstsq(A[sel], dC[sel], rcond=None); G[:, k // BINS, k % BINS] = sol.T; filled[k // BINS, k % BINS] = True
    fi, fj = np.nonzero(filled)
    for i in range(BINS):
        for j in range(BINS):
            if not filled[i, j]:
                dj = np.minimum(np.abs(fj - j), BINS - 1 - np.abs(fj - j)); n = np.argmin((fi - i) ** 2 * 4 + dj ** 2); G[:, i, j] = G[:, fi[n], fj[n]]
    from scipy.ndimage import gaussian_filter                                    # neighbouring cells fitted on few pixels disagree: smooth the table over (magnitude, direction)
    G = gaussian_filter(G, (0, SMOOTH, SMOOTH, 0), mode=("nearest", "nearest", "wrap", "nearest"))
    return G, filled


def main():
    for side, s in (("L", "left"), ("R", "right")):
        fit, test, bgs = [], [], []
        for seg, real in SEGS:
            F, fps = video(f"{R}/data/{seg.split('/')[0]}/videos/{'/'.join(seg.split('/')[1:])}/tactile_{s}.mp4")
            f = force_at(real, side, len(F), fps)
            bg = np.median([prep(F[i]) for i in np.flatnonzero(f < 0.2)[::5][:60]], 0); gx0, gy0 = slopes(bg); bgs.append(bg)
            idx = np.flatnonzero(f > 1.0)[::2]
            for n, i in enumerate(idx):
                im = prep(F[i]); gx, gy = slopes(im); gx -= gx0; gy -= gy0; (test if n % 4 == 3 else fit).append((gx, gy, im - bg))
            print(side, seg, "frames", len(F), "contact frames used", len(idx), flush=True)
        def stack(L):
            yy, xx = np.mgrid[0:240:2, 0:320:2]; gx = np.concatenate([a[0][::2, ::2].ravel() for a in L]); gy = np.concatenate([a[1][::2, ::2].ravel() for a in L]); dC = np.concatenate([a[2][::2, ::2].reshape(-1, 3) for a in L])   # every 2nd pixel
            X = np.tile(xx.ravel(), len(L)).astype(float); Y = np.tile(yy.ravel(), len(L)).astype(float); m = np.hypot(gx, gy); return np.arctan(m), np.arctan2(gx, gy), X, Y, dC
        mag, dirn, X, Y, dC = stack(fit); keep = mag < MAXMAG; G, filled = table(mag[keep], dirn[keep], X[keep], Y[keep], dC[keep])
        mag, dirn, X, Y, dC = stack(test); binm = BINS - 1; ix = np.clip(np.floor(mag / (0.5 * np.pi / binm)).astype(int), 0, binm); iy = np.clip(np.floor((dirn + np.pi) / (2 * np.pi / binm)).astype(int), 0, binm)
        A = np.stack([X * X, Y * Y, X * Y, X, Y, np.ones_like(X)], 1); pred = np.stack([np.einsum("ij,ij->i", A, G[c][ix, iy]) for c in range(3)], 1)
        act = np.abs(dC).sum(1) > 15; r2 = 1 - ((pred - dC)[act] ** 2).sum() / ((dC[act] - dC[act].mean(0)) ** 2).sum()
        O = f"{HERE}/taxim_calibs/gelsight_mini_react_{side}"; os.makedirs(O, exist_ok=True); bg = bgs[0]
        np.savez_compressed(f"{O}/polycalib.npz", bins=BINS, grad_r=G[0], grad_g=G[1], grad_b=G[2]); np.save(f"{O}/real_bg.npy", bg.astype(np.uint8))
        info = dict(pixmm=PIXMM, fit_frames=len(fit), test_frames=len(test), cells_fitted=int(filled.sum()), cells=BINS * BINS, test_R2_on_changed_pixels=float(r2), segments=[s for s, _ in SEGS], nnmini="github.com/gelsightinc/gsrobotics models/nnmini.pt (GPL-3.0), weights only")
        json.dump(info, open(f"{O}/info.json", "w"), indent=1); print(side, info, flush=True)


if __name__ == "__main__": main()
