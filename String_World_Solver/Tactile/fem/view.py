#!/usr/bin/env python
"""Look at a tacmap.npz.

  python view.py sheet <tacmap.npz> --out sheet.png [--sensor left_ring] [--episode 0]
      one contact episode of one sensor: its deform maps at ten instants and the depth over time
  python view.py video <tacmap.npz> --out tactile.mp4 [--render run.mp4] [--fps 50]
      the ten fingertips' deform maps over the whole run; with --render, stacked under that clip (its sound is kept)"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, os, subprocess, sys, tempfile
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from String_World_Solver.Tactile.fem.tacmap import deform_dequantize

for f in ("Helvetica", "Liberation Sans", "Arial"):
    if any(f == x.name for x in font_manager.fontManager.ttflist): plt.rcParams["font.family"] = f; break
CMAP = "magma"; VMAX = 130                                            # level 130 is 1.4 mm; a pluck reaches about 100 (0.5 mm)


def episodes(depth):
    """Runs of consecutive frames with contact: list of (first, last)."""
    on = np.nonzero(depth > 0)[0]
    if len(on) == 0: return []
    cut = np.nonzero(np.diff(on) > 1)[0]
    return list(zip(np.r_[on[0], on[cut + 1]], np.r_[on[cut], on[-1]]))


def crop(img, valid, pad=6):
    r = np.nonzero(valid.any(1))[0]; c = np.nonzero(valid.any(0))[0]
    return img[max(r[0] - pad, 0): r[-1] + pad, max(c[0] - pad, 0): c[-1] + pad]


def show(ax, img, valid):
    rgba = plt.get_cmap(CMAP)(np.clip(img / VMAX, 0, 1)); rgba[~valid] = (0.93, 0.93, 0.93, 1.0)
    ax.imshow(crop(rgba, valid), interpolation="nearest"); ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values(): s.set_visible(False)


def sheet(a):
    z = np.load(a.npz); names = list(z["sensors"]); depth = z["depth_mm"]; t = z["time_s"]; deform = z["deform"]
    j = names.index(a.sensor) if a.sensor else int(np.argmax((depth > 0).sum(0)))
    ep = episodes(depth[:, j]); assert ep, "sensor %s is never touched" % names[j]
    f0, f1 = ep[min(a.episode, len(ep) - 1)]; k = int(z["string"][f0, j]); sname = str(z["strings"][k])
    frames = np.unique(np.linspace(f0, f1, 10).round().astype(int)); valid = z["valid"][j]
    acc = deform[f0: f1 + 1, j].max(0); rr, cc = np.nonzero(acc > 0)                # a square window around everything touched
    half = int(max(np.ptp(rr), np.ptp(cc)) / 2 + 8)
    r0 = int(np.clip((rr.min() + rr.max()) / 2 - half, 0, 240 - 2 * half)); c0 = int(np.clip((cc.min() + cc.max()) / 2 - half, 0, 240 - 2 * half))
    fig = plt.figure(figsize=(1.5 * len(frames), 7.0))
    gs = fig.add_gridspec(3, len(frames), height_ratios=[1.0, 1.0, 1.25], hspace=0.22, wspace=0.06, left=0.06, right=0.86, top=0.90, bottom=0.09)
    for c, f in enumerate(frames):
        ax = fig.add_subplot(gs[0, c]); show(ax, deform[f, j], valid); ax.set_title("%.0f ms" % ((t[f] - t[f0]) * 1e3), fontsize=10)
        if c == 0: ax.set_ylabel("Whole Pad", fontsize=10)
        ax = fig.add_subplot(gs[1, c]); win = deform[f, j][r0: r0 + 2 * half, c0: c0 + 2 * half]
        ax.imshow(win, cmap=CMAP, vmin=0, vmax=VMAX, interpolation="nearest"); ax.set_xticks([]); ax.set_yticks([])
        if c == 0: ax.set_ylabel("%.0f mm Window" % (2 * half * 0.1), fontsize=10)
    ax = fig.add_subplot(gs[2, :]); lo = max(f0 - 8, 0); hi = min(f1 + 8, len(t) - 1)
    ms = (t[lo: hi + 1] - t[f0]) * 1e3
    ax.plot(ms, depth[lo: hi + 1, j], color="#b5367a", lw=2); ax.plot((t[frames] - t[f0]) * 1e3, depth[frames, j], "o", color="#b5367a", ms=5)
    ax.set_xlabel("Time Since First Contact (ms)"); ax.set_ylabel("Peak Depth (mm)", color="#b5367a"); ax.set_ylim(0, None); ax.grid(alpha=0.25)
    ax2 = ax.twinx(); kc = float(z["stiffness_N_per_m"]); y0, y1 = ax.get_ylim(); ax2.set_ylim(y0 * 1e-3 * kc, y1 * 1e-3 * kc); ax2.set_ylabel("Contact Stiffness x Depth (N)", color="#b5367a")
    ax3 = ax.twinx(); ax3.spines["right"].set_position(("outward", 58)); ax3.plot(ms, z["area_px"][lo: hi + 1, j], color="#3b7fb6", lw=1.3, alpha=0.8)
    ax3.set_ylabel("Pixels In Contact", color="#3b7fb6"); ax3.set_ylim(0, None)
    fig.suptitle("%s On String %s: Deform Map (Sharpa Tacmap Levels, 0 To %d)" % (names[j].replace("_", " ").title(), sname, VMAX), fontsize=12)
    fig.savefig(a.out, dpi=120); print(a.out)


def video(a):
    """The figure (titles, axes, the depth curves) is drawn once; per frame only the ten maps and the time cursor are
    pasted into its pixels."""
    import imageio.v2 as imageio
    z = np.load(a.npz); names = list(z["sensors"]); depth = z["depth_mm"]; t = z["time_s"]; n = len(t); ns = len(names)
    deform = z["deform"]; valid = z["valid"]                      # read once: indexing an npz member decompresses all of it
    step = max(int(round((1.0 / a.fps) / (t[1] - t[0]))), 1) if a.realtime else 1
    fig = plt.figure(figsize=(12.8, 4.0), dpi=100)
    gs = fig.add_gridspec(2, ns, height_ratios=[1.0, 0.62], hspace=0.22, wspace=0.05, left=0.045, right=0.99, top=0.90, bottom=0.13)
    lut = (plt.get_cmap(CMAP)(np.linspace(0, 1, 256))[:, :3] * 255).astype(np.uint8); boxes = []
    for j in range(ns):
        ax = fig.add_subplot(gs[0, j]); v = valid[j]
        ax.imshow(crop(np.zeros(v.shape + (3,)), v)); ax.set_xticks([]); ax.set_yticks([]); ax.set_title(names[j].replace("_", " ").title(), fontsize=9)
        for sp in ax.spines.values(): sp.set_visible(False)
        boxes.append(ax)
    ax = fig.add_subplot(gs[1, :]); cols = plt.get_cmap("tab10")(np.arange(ns) % 10)
    for j in range(ns):
        if (depth[:, j] > 0).any(): ax.plot(t, depth[:, j], color=cols[j], lw=1.0, label=names[j].replace("_", " ").title())
    ax.set_xlim(t[0], t[-1]); ax.set_ylim(0, max(depth.max() * 1.1, 0.1)); ax.set_xlabel("Time (s)"); ax.set_ylabel("Peak Depth (mm)")
    ax.legend(fontsize=7, ncol=6, loc="upper right", frameon=False)
    fig.canvas.draw(); base = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy(); H, Wd = base.shape[:2]
    slots = []
    for j, bx in enumerate(boxes):                                  # pixel rectangle of each map in the figure
        p = bx.get_window_extent(); x0, x1 = int(round(p.x0)), int(round(p.x1)); y0, y1 = H - int(round(p.y1)), H - int(round(p.y0))
        v = valid[j]; cv = crop(v, v); ri = np.linspace(0, cv.shape[0] - 1, y1 - y0).round().astype(int); ci = np.linspace(0, cv.shape[1] - 1, x1 - x0).round().astype(int)
        slots.append((y0, y1, x0, x1, ri, ci, cv[np.ix_(ri, ci)]))
    p = ax.get_window_extent(); px0, px1 = p.x0, p.x1; py0, py1 = H - int(round(p.y1)), H - int(round(p.y0))
    tmp = a.out if not a.render else tempfile.mktemp(suffix=".mp4", dir=os.path.dirname(os.path.abspath(a.out)))
    w = imageio.get_writer(tmp, fps=a.fps, codec="libx264", quality=7, macro_block_size=None)
    for f in range(0, n, step):
        img = base.copy()
        for j, (y0, y1, x0, x1, ri, ci, cv) in enumerate(slots):
            m = crop(deform[f, j], valid[j])[np.ix_(ri, ci)]
            rgb = lut[np.clip(m.astype(int) * 255 // VMAX, 0, 255)]; rgb[~cv] = 237
            img[y0:y1, x0:x1] = rgb
        cx = int(round(px0 + (px1 - px0) * (t[f] - t[0]) / (t[-1] - t[0]))); img[py0:py1, max(cx - 1, 0): cx + 1] = 0
        w.append_data(img)
    w.close()
    if a.render:
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", a.render, "-i", tmp, "-filter_complex",
                        "[0:v]scale=1280:-2[a];[1:v]scale=1280:-2[b];[a][b]vstack=shortest=1[v]", "-map", "[v]", "-map", "0:a?", "-c:a", "copy", "-c:v", "libx264", "-crf", "20", a.out], check=True)
        os.remove(tmp)
    print(a.out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("sheet"); p.add_argument("npz"); p.add_argument("--out", required=True); p.add_argument("--sensor", default=None); p.add_argument("--episode", type=int, default=0)
    p = sub.add_parser("video"); p.add_argument("npz"); p.add_argument("--out", required=True); p.add_argument("--render", default=None)
    p.add_argument("--fps", type=float, default=50.0); p.add_argument("--realtime", action="store_true", help="drop frames so that the clip plays at the run's speed")
    a = ap.parse_args(); {"sheet": sheet, "video": video}[a.cmd](a)
