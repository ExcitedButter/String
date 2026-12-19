"""One clip per scene: the rendered MuJoCo view, the touching fingertips' deform maps (whole pad and a close window), and
Tacmap peak depth next to the contact force MuJoCo reports. The figure is drawn once; per frame only pixels are pasted."""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import imageio.v2 as imageio

for f in ("Helvetica", "Liberation Sans", "Arial"):
    if any(f == x.name for x in font_manager.fontManager.ttflist): plt.rcParams["font.family"] = f; break
CMAP = "magma"; VMAX = 255
LUT = (plt.get_cmap(CMAP)(np.linspace(0, 1, 256))[:, :3] * 255).astype(np.uint8)
COL = ["#b5367a", "#2f6fb3", "#3a9a5c", "#d08a1f", "#6b5bb5"]


def _crop(img, valid, pad=6):
    r = np.nonzero(valid.any(1))[0]; c = np.nonzero(valid.any(0))[0]
    return img[max(r[0] - pad, 0): r[-1] + pad, max(c[0] - pad, 0): c[-1] + pad]


def _paste(canvas, ax, rgb, smooth=False):
    H = canvas.shape[0]; p = ax.get_window_extent(); x0, x1 = int(round(p.x0)), int(round(p.x1)); y0, y1 = H - int(round(p.y1)), H - int(round(p.y0))
    if smooth:
        from PIL import Image
        canvas[y0:y1, x0:x1] = np.asarray(Image.fromarray(rgb).resize((x1 - x0, y1 - y0), Image.LANCZOS)); return
    ri = np.linspace(0, rgb.shape[0] - 1, y1 - y0).round().astype(int); ci = np.linspace(0, rgb.shape[1] - 1, x1 - x0).round().astype(int)
    canvas[y0:y1, x0:x1] = rgb[np.ix_(ri, ci)]


def _window(stack):
    acc = stack.max(0); rr, cc = np.nonzero(acc > 0)
    if len(rr) == 0: return 90, 90, 30
    half = int(np.clip(max(np.ptp(rr), np.ptp(cc)) / 2 + 8, 20, 120))
    return int(np.clip((rr.min() + rr.max()) / 2 - half, 0, 240 - 2 * half)), int(np.clip((cc.min() + cc.max()) / 2 - half, 0, 240 - 2 * half)), half


def compose(out, title, subtitle, frames, t, deform, depth, fn, ft, valid, names, extra=None, extra_label=None, fps=50, tips=None):
    t = np.asarray(t); n = len(t)
    if tips is None: tips = list(np.argsort(-depth.max(0))[:2]); tips = [i for i in tips if depth[:, i].max() > 0] or [1]
    tips = sorted(tips)[:2]
    vmax = int(np.clip(deform[:, tips].max() * 1.15, 40, 255)); lut = LUT[np.clip(np.arange(256) * 255 // vmax, 0, 255)]   # colour scale to this scene's range
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    fig.text(0.5, 0.955, title, ha="center", fontsize=17, weight="bold"); fig.text(0.5, 0.915, subtitle, ha="center", fontsize=10.5, color="0.3")
    axr = fig.add_axes([0.015, 0.33, 0.56, 0.565]); axr.axis("off")
    axc = fig.add_axes([0.06, 0.075, 0.26 if extra is not None else 0.47, 0.20]); axf = axc.twinx()
    for k, i in enumerate(tips):
        axc.plot(t, depth[:, i], color=COL[k], lw=1.8, label="%s Depth" % names[i]); axf.plot(t, fn[:, i], color=COL[k], lw=1.3, ls="--", label="%s Normal Force" % names[i])
        if ft[:, i].max() > 0.05: axf.plot(t, ft[:, i], color=COL[k], lw=1.0, ls=":", label="%s Tangential Force" % names[i])
    axc.set_xlim(t[0], t[-1]); axc.set_ylim(0, max(depth[:, tips].max() * 1.15, 0.1)); axf.set_ylim(0, max(fn[:, tips].max(), ft[:, tips].max(), 0.05) * 1.15)
    axc.set_xlabel("Time (s)"); axc.set_ylabel("Tacmap Peak Depth (mm)"); axf.set_ylabel("Contact Force (N)"); axc.grid(alpha=0.25)
    h1, l1 = axc.get_legend_handles_labels(); h2, l2 = axf.get_legend_handles_labels()
    fig.legend(h1 + h2, l1 + l2, loc="lower left", bbox_to_anchor=(0.02, 0.275), ncol=3, fontsize=7.5, frameon=False)
    cursors = [axc]
    if extra is not None:
        axe = fig.add_axes([0.405, 0.075, 0.165, 0.20]); axe.plot(t, extra, color="0.2", lw=1.6); axe.set_xlim(t[0], t[-1]); axe.set_xlabel("Time (s)"); axe.set_title(extra_label, fontsize=9.5); axe.grid(alpha=0.25); cursors.append(axe)
    pads = []
    for k, i in enumerate(tips):
        y = 0.50 - 0.455 * k
        ap = fig.add_axes([0.605, y, 0.18, 0.32]); az = fig.add_axes([0.80, y, 0.18, 0.32]); r0, c0, half = _window(deform[:, i])
        for ax, ttl in ((ap, "%s: Whole Pad" % names[i]), (az, "Close Window (%.0f mm)" % (2 * half * 0.1))):
            ax.set_xticks([]); ax.set_yticks([]); ax.set_title(ttl, fontsize=10.5, color=COL[k])
            for sp in ax.spines.values(): sp.set_visible(False)
        pads.append((i, ap, az, r0, c0, half))
    fig.text(0.79, 0.022, "Deform Map In Sharpa Tacmap Levels; Colour Scale 0 To %d (%.2f mm)" % (vmax, (vmax * 0.005 if vmax < 100 else 0.5 + (vmax - 100) * 0.03)), ha="center", fontsize=8.5, color="0.35")
    fig.canvas.draw(); base = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy(); H = base.shape[0]
    boxes = []
    for ax in cursors:
        p = ax.get_window_extent(); boxes.append((p.x0, p.x1, H - int(round(p.y1)), H - int(round(p.y0))))
    w = imageio.get_writer(out, fps=fps, codec="libx264", quality=8, macro_block_size=None)
    for f in range(n):
        img = base.copy(); _paste(img, axr, frames[f], smooth=True)
        for i, ap, az, r0, c0, half in pads:
            rgb = lut[deform[f, i]]; rgb[~valid[i]] = 237
            _paste(img, ap, _crop(rgb, valid[i])); _paste(img, az, lut[deform[f, i][r0: r0 + 2 * half, c0: c0 + 2 * half]])
        for x0, x1, y0, y1 in boxes:
            cx = int(round(x0 + (x1 - x0) * (t[f] - t[0]) / max(t[-1] - t[0], 1e-9))); img[y0:y1, max(cx - 1, 0): cx + 1] = 30
        w.append_data(img)
    w.close(); plt.close(fig)
