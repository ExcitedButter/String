"""The gel's deformation in a replay against the one in the real recording, without any image model on the simulated side.
    depth_compare.py SEG NAME   (after replay.py and compare.py for SEG, NAME, and ../mini_calib.py)

Real: each tactile frame is cropped as gsrobotics does (the middle 70 %, 320 x 240), GelSight's GelSight Mini model nnmini.pt
(gsrobotics, GPL-3.0, weights only; NNMINI=path) gives the surface slope at each pixel, minus its reading on this sensor's
untouched frame, and the slopes are integrated (Poisson, Neumann boundary) into a depth map, set to zero where the frame
does not change. Its scale rests on nnmini having been fitted to another unit of the same sensor model.
Solved: the solver's face indentation over the same 13 x 10 mm window (the image orientation as chosen by compare.py).
Writes out/<seg>/<name>/depth_compare.mp4, depth_compare.png and depth_compare.json."""
import os, sys, json, subprocess, numpy as np
from scipy.fft import dctn, idctn
from scipy.ndimage import gaussian_filter
from PIL import Image, ImageDraw, ImageFont
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, f"{H}/.."); from taxim import Taxim; from mini_calib import prep, slopes   # noqa: E402
SEG, NAME = sys.argv[1], sys.argv[2]; D = f"{H}/out/{SEG.replace('/', '_')}"; O = f"{D}/{NAME}"; S = np.load(f"{O}/sim.npz"); real = np.load(f"{D}/real.npz")
t0 = float(S["t0"]); size = json.loads(str(S["pad"]))["size"]; FLIP = {"L": (1, 0), "R": (0, 1)}; FPS = 10; THR = 0.05      # mm: counted as pressed


def poisson(gx, gy):
    f = np.zeros_like(gx); f[1:, :] += gx[1:, :] - gx[:-1, :]; f[:, 1:] += gy[:, 1:] - gy[:, :-1]; f[0, :] += gx[0, :]; f[:, 0] += gy[:, 0]
    F = dctn(f, norm="ortho"); n, m = f.shape; k = np.arange(n)[:, None]; l = np.arange(m)[None, :]; den = 2 * np.cos(np.pi * k / n) + 2 * np.cos(np.pi * l / m) - 4; den[0, 0] = 1
    Dd = F / den; Dd[0, 0] = 0; return idctn(Dd, norm="ortho")


def frames(path, t_a, n):
    raw = subprocess.run(["ffmpeg", "-v", "error", "-ss", "%.4f" % t_a, "-i", path, "-vf", f"fps={FPS}", "-frames:v", str(n), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], capture_output=True).stdout
    return np.frombuffer(raw, np.uint8).reshape(-1, 480, 640, 3)


tk = S["t"]; n = int((tk[-1] - t0) * FPS); tj = np.arange(n) / FPS; tr = np.arange(len(real["force_L"])) / 30.0; res = {}; V = {}
for side, s in (("L", "left"), ("R", "right")):
    tx = Taxim(f"gelsight_mini_react_{side}"); px = tx.pixmm; bg = tx.bg; gx0, gy0 = slopes(bg)
    F = frames(f"{H}/data/pushT/videos/{SEG}/tactile_{s}.mp4", t0, n); fr = np.interp(t0 + tj, tr, real[f"force_{side}"])
    dr, ds, im = [], [], []
    for j in range(len(F)):
        a = prep(F[j]); gx, gy = slopes(a); gx -= gx0; gy -= gy0; z = poisson(gx, gy)
        still = gaussian_filter(np.abs(a - bg).sum(2), 2) < 12                  # pixels where the frame does not change: depth 0 there
        z = (z - (np.median(z[still]) if still.sum() > 500 else np.percentile(z, 5))) * px; dr.append(np.clip(z, 0, None))
        k = int(round(tj[j] / (tk[1] - tk[0]))); h = S[f"height_{side}"][min(k, len(tk) - 1)]; fx, fy = FLIP[side]; h = h[::-1] if fx else h; h = h[:, ::-1] if fy else h
        ds.append(tx.height_px(h, size) * px); im.append(a.astype(np.uint8))
    dr, ds = np.array(dr), np.array(ds); inc = fr > 1.0
    prof_r = dr.mean(2); prof_s = ds.mean(2)                                    # depth averaged along the image's long axis (the T's edge runs along it): a profile across the edge
    cc = [np.corrcoef(dr[j].ravel(), ds[j].ravel())[0, 1] for j in np.flatnonzero(inc) if ds[j].max() > 1e-3 and dr[j].max() > 1e-3]
    res[side] = dict(frames_in_contact=int(inc.sum()), max_depth_mm=dict(real_median=float(np.median(dr[inc].max((1, 2)))), solved_median=float(np.median(ds[inc].max((1, 2))))),
                     pressed_area_frac=dict(real_median=float(np.median((dr[inc] > THR).mean((1, 2)))), solved_median=float(np.median((ds[inc] > THR).mean((1, 2))))),
                     mean_depth_mm=dict(real_median=float(np.median(dr[inc].mean((1, 2)))), solved_median=float(np.median(ds[inc].mean((1, 2))))),
                     depth_map_correlation=dict(median=float(np.median(cc)), p25=float(np.percentile(cc, 25)), p75=float(np.percentile(cc, 75)), n=len(cc)),
                     profile_correlation_median=float(np.median([np.corrcoef(prof_r[j], prof_s[j])[0, 1] for j in np.flatnonzero(inc) if prof_s[j].std() > 0 and prof_r[j].std() > 0])))
    V[side] = (im, dr, ds, prof_r, prof_s, fr, inc); print(side, json.dumps(res[side]), flush=True)
json.dump(res, open(f"{O}/depth_compare.json", "w"), indent=1)

# figure: time series and mean profiles
fig, ax = plt.subplots(2, 3, figsize=(15, 7.5))
for r, side in enumerate("LR"):
    im, dr, ds, pr, ps, fr, inc = V[side]
    ax[r, 0].plot(tj, dr.max((1, 2)), c="#d9822b", label="real (from the tactile frame)"); ax[r, 0].plot(tj, ds.max((1, 2)), c="#2a6fdb", label="String World (solved)"); ax[r, 0].set_ylabel(f"{side}: max depth (mm)"); ax[r, 0].legend(fontsize=8)
    ax[r, 1].plot(tj, (dr > THR).mean((1, 2)), c="#d9822b"); ax[r, 1].plot(tj, (ds > THR).mean((1, 2)), c="#2a6fdb"); ax[r, 1].set_ylabel(f"{side}: pressed fraction of the window")
    y = np.arange(pr.shape[1]) * Taxim(f"gelsight_mini_react_{side}").pixmm
    ax[r, 2].plot(y, pr[inc].mean(0), c="#d9822b", label="real"); ax[r, 2].plot(y, ps[inc].mean(0), c="#2a6fdb", label="String World"); ax[r, 2].set_xlabel("across the edge: image row (mm from the top)"); ax[r, 2].set_ylabel("depth, averaged along the edge (mm)")
    for a in ax[r, :2]: a.set_xlabel("t (s)"); a.grid(alpha=0.3)
    ax[r, 2].grid(alpha=0.3)
fig.suptitle("Gel deformation, PushT replay: real (GelSight Mini frames through nnmini) vs String World; frames with recorded force > 1 N in the profiles"); fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(f"{O}/depth_compare.png", dpi=80)

# video: per side, real frame | real depth | solved depth | profiles
font = ImageFont.load_default(); vmax = max(np.percentile(V[s][1], 99.5) for s in "LR"); vmax = 1.5                                       # mm; the integration of a few frames at contact onset blows up past this
cmap = plt.get_cmap("viridis"); col = lambda z: (cmap(np.clip(z / vmax, 0, 1))[..., :3] * 255).astype(np.uint8)
FW, FH = 4 * 320, 2 * (240 + 20); p = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{FW}x{FH}", "-r", str(FPS), "-i", "-", "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", f"{O}/depth_compare.mp4"], stdin=subprocess.PIPE)
for j in range(n):
    canvas = Image.new("RGB", (FW, FH), (14, 15, 17)); d = ImageDraw.Draw(canvas)
    for r, side in enumerate("LR"):
        im, dr, ds, pr, ps, fr, inc = V[side]; y0 = r * 260 + 20
        canvas.paste(Image.fromarray(im[j]), (0, y0)); canvas.paste(Image.fromarray(col(dr[j])), (320, y0)); canvas.paste(Image.fromarray(col(ds[j])), (640, y0))
        g = Image.new("RGB", (320, 240), (24, 25, 28)); gd = ImageDraw.Draw(g); yy = np.arange(240); sc = 200 / vmax
        gd.line([(20 + pr[j][i] * sc, i) for i in yy], fill=(217, 130, 43), width=2); gd.line([(20 + ps[j][i] * sc, i) for i in yy], fill=(42, 111, 219), width=2); gd.text((150, 4), "profile across the edge", fill=(200, 200, 200), font=font)
        canvas.paste(g, (960, y0))
        d.text((4, y0 - 14), f"{side}: real tactile frame (middle 70 %)   recorded {fr[j]:.1f} N", fill=(230, 230, 230), font=font); d.text((324, y0 - 14), "real depth (nnmini, integrated)", fill=(230, 230, 230), font=font)
        d.text((644, y0 - 14), "String World solved depth", fill=(230, 230, 230), font=font); d.text((964, y0 - 14), f"orange real, blue solved; 0 to {vmax:.2f} mm   t = {tj[j]:.1f} s", fill=(230, 230, 230), font=font)
    p.stdin.write(np.asarray(canvas).tobytes())
p.stdin.close(); p.wait(); print("wrote", f"{O}/depth_compare.mp4", "colour scale 0 to %.2f mm" % vmax)
