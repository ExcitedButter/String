#!/usr/bin/env python
"""Clips for showing the tactile result (written to out/share/).

  python make_clips.py slowmo <run_dir> <tacmap.npz> --render <clip of the same run> --out plucks_slowmo.mp4
      every pluck of a run saved at each step, 20x slower: the rendered scene, the plucking fingertip's deform map
      (whole pad and a close window) and its depth / force curve
  python make_clips.py pad3d <run_dir> <tacmap.npz> --sensor left_ring --out pluck_3d.mp4
      one pluck seen on the pad itself: the sensing surface coloured by depth with the string lying across it"""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import argparse, os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import imageio.v2 as imageio

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from String_World_Solver.Tactile.fem.view import episodes, crop, CMAP, VMAX

for f in ("Helvetica", "Liberation Sans", "Arial"):
    if any(f == x.name for x in font_manager.fontManager.ttflist): plt.rcParams["font.family"] = f; break
LUT = (plt.get_cmap(CMAP)(np.linspace(0, 1, 256))[:, :3] * 255).astype(np.uint8)
PINK = "#b5367a"


def colour(img, valid=None):
    rgb = LUT[np.clip(img.astype(int) * 255 // VMAX, 0, 255)]
    if valid is not None: rgb[~valid] = 237
    return rgb


def paste(canvas, ax, rgb, smooth=False):
    """Paste an image into an axes' pixel rectangle: nearest neighbour for sensor pixels, resampled for a photo."""
    H = canvas.shape[0]; p = ax.get_window_extent(); x0, x1 = int(round(p.x0)), int(round(p.x1)); y0, y1 = H - int(round(p.y1)), H - int(round(p.y0))
    if smooth:
        from PIL import Image
        canvas[y0:y1, x0:x1] = np.asarray(Image.fromarray(rgb).resize((x1 - x0, y1 - y0), Image.LANCZOS)); return
    ri = np.linspace(0, rgb.shape[0] - 1, y1 - y0).round().astype(int); ci = np.linspace(0, rgb.shape[1] - 1, x1 - x0).round().astype(int)
    canvas[y0:y1, x0:x1] = rgb[np.ix_(ri, ci)]


def plucks(z, min_frames=8):
    """(sensor index, first frame, last frame) of every contact episode long enough to be a pluck, in time order."""
    out = []
    for j in range(len(z["sensors"])):
        out += [(j, a, b) for a, b in episodes(z["depth_mm"][:, j]) if b - a + 1 >= min_frames]
    return sorted(out, key=lambda e: e[1])


def window(deform_ep):
    acc = deform_ep.max(0); rr, cc = np.nonzero(acc > 0); half = int(max(np.ptp(rr), np.ptp(cc)) / 2 + 8)
    r0 = int(np.clip((rr.min() + rr.max()) / 2 - half, 0, 240 - 2 * half)); c0 = int(np.clip((cc.min() + cc.max()) / 2 - half, 0, 240 - 2 * half))
    return r0, c0, half


def slowmo(a):
    z = np.load(a.npz); deform = z["deform"]; valid = z["valid"]; depth = z["depth_mm"]; t = z["time_s"]; kc = float(z["stiffness_N_per_m"])
    names = [str(s).replace("_", " ").title() for s in z["sensors"]]; dt = float(t[1] - t[0]); slow = (1.0 / a.fps) / dt
    rd = imageio.get_reader(a.render); rfps = rd.get_meta_data()["fps"]
    w = imageio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=None)
    for j, f0, f1 in plucks(z):
        sname = str(z["strings"][int(z["string"][f0, j])]); lo = max(f0 - a.pad, 0); hi = min(f1 + a.pad, len(t) - 1)
        r0, c0, half = window(deform[f0: f1 + 1, j])
        fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
        axr = fig.add_axes([0.0, 0.575, 1.0, 0.345]); axr.axis("off")
        axp = fig.add_axes([0.035, 0.07, 0.22, 0.39]); axz = fig.add_axes([0.275, 0.07, 0.22, 0.39]); axc = fig.add_axes([0.565, 0.10, 0.37, 0.36])
        for ax, ttl in ((axp, "Whole Pad (24 mm)"), (axz, "Close Window (%.0f mm)" % (2 * half * 0.1))):
            ax.set_xticks([]); ax.set_yticks([]); ax.set_title(ttl, fontsize=11)
            for sp in ax.spines.values(): sp.set_visible(False)
        ms = (t[lo: hi + 1] - t[f0]) * 1e3
        axc.plot(ms, depth[lo: hi + 1, j], color=PINK, lw=2.2); axc.set_xlim(ms[0], ms[-1]); axc.set_ylim(0, max(depth[:, :].max() * 1.05, 0.1)); axc.grid(alpha=0.25)
        axc.set_xlabel("Time Since First Contact (ms)"); axc.set_ylabel("Peak Depth (mm)", color=PINK)
        ax2 = axc.twinx(); y0, y1 = axc.get_ylim(); ax2.set_ylim(y0 * 1e-3 * kc, y1 * 1e-3 * kc); ax2.set_ylabel("Contact Force (N)", color=PINK)
        fig.text(0.5, 0.955, "%s Plucks String %s" % (names[j], sname), ha="center", fontsize=17, weight="bold")
        fig.text(0.5, 0.51, "Simulated Tactile Image (Sharpa Tacmap Deform Map)   |   %.0fx Slow Motion" % slow, ha="center", fontsize=11, color="0.3")
        fig.canvas.draw(); base = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy(); H = base.shape[0]
        p = axc.get_window_extent(); px0, px1 = p.x0, p.x1; py0, py1 = H - int(round(p.y1)), H - int(round(p.y0))
        v = valid[j]; last_idx = -1; rframe = None
        for f in range(lo, hi + 1):
            img = base.copy()
            idx = int(t[f] * rfps)
            if idx != last_idx: rframe = rd.get_data(idx); last_idx = idx
            paste(img, axr, rframe, smooth=True)
            paste(img, axp, crop(colour(deform[f, j], v), v)); paste(img, axz, colour(deform[f, j][r0: r0 + 2 * half, c0: c0 + 2 * half]))
            cx = int(round(px0 + (px1 - px0) * (t[f] - t[lo]) / (t[hi] - t[lo]))); img[py0:py1, max(cx - 1, 0): cx + 1] = 30
            w.append_data(img)
        plt.close(fig)
    w.close(); print(a.out)


def pad3d(a):
    from String_World_Solver.Tactile.fem.hand import load_run
    z = np.load(a.npz); deform = z["deform"]; depth = z["depth_mm"]; t = z["time_s"]; kc = float(z["stiffness_N_per_m"])
    sensors = [str(s) for s in z["sensors"]]; j = sensors.index(a.sensor)
    f0, f1 = [e for e in episodes(depth[:, j]) if e[1] - e[0] >= 8][a.episode]; k = int(z["string"][f0, j]); sname = str(z["strings"][k])
    cfg, smeta, hands = load_run(a.run_dir); tips = [(h, tp) for h in hands for tp in h.tips]; hand, tip = tips[j]
    s = smeta["strings"][k]; r = s["radius"]
    G = np.full((240, 240, 3), np.nan); G[tip.valid] = tip.start * 1e3                        # sensing surface, fingertip frame, mm
    n0 = -tip.dir.mean(0); n0 /= np.linalg.norm(n0)
    e1 = np.nanmean(G[:, 200] - G[:, 40], axis=0); e1 -= (e1 @ n0) * n0; e1 /= np.linalg.norm(e1); e2 = np.cross(n0, e1)
    c = np.nanmean(G.reshape(-1, 3), axis=0); B = np.stack([e1, e2, n0], 1)                    # pad axes: along, across, out
    Gp = (G - c) @ B; sub = 3; X, Y, Zs = Gp[::sub, ::sub, 0], Gp[::sub, ::sub, 1], Gp[::sub, ::sub, 2]
    lo = max(f0 - a.pad, 0); hi = min(f1 + a.pad, len(t) - 1); ms = (t[lo: hi + 1] - t[f0]) * 1e3
    r0, c0, half = window(deform[f0: f1 + 1, j])
    w = imageio.get_writer(a.out, fps=a.fps, codec="libx264", quality=8, macro_block_size=None)
    cm = plt.get_cmap(CMAP); title = "%s Plucks String %s: The String On The Sensing Surface" % (a.sensor.replace("_", " ").title(), sname)
    for n, f in enumerate(range(lo, hi + 1)):
        st = int(z["steps"][f]); V = hand.verts(st); R, tr = tip.pose(V)
        nodes = np.load(os.path.join(a.run_dir, "strings_%d.npy" % st)).astype(np.float64)[s["first"]: s["first"] + s["n"]]
        L = ((nodes - tr) @ R * 1e3 - c) @ B; near = np.linalg.norm(L[:, :2], axis=1) < 16; L = L[near]
        fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
        ax = fig.add_axes([0.0, 0.02, 0.60, 0.90], projection="3d")
        lev = deform[f, j][::sub, ::sub].astype(float); zn = (np.nan_to_num(Zs, nan=np.nanmin(Zs)) - np.nanmin(Zs)) / np.ptp(Zs[~np.isnan(Zs)])
        col = np.dstack([0.50 + 0.38 * zn] * 3 + [np.ones_like(zn)])                          # the pad in grey, lighter where it stands higher
        hot = plt.get_cmap("inferno")(0.45 + 0.55 * np.clip(lev / 100.0, 0, 1)); m = lev > 0; col[m] = hot[m]
        col[np.isnan(Zs)] = (1, 1, 1, 0)
        ax.plot_surface(np.nan_to_num(X), np.nan_to_num(Y), np.nan_to_num(Zs, nan=np.nanmin(Zs)), facecolors=col, rstride=1, cstride=1, linewidth=0, antialiased=False, shade=False)
        ax.plot(L[:, 0], L[:, 1], L[:, 2], color="#2f6fb3", lw=2 * r * 1e3 * 13, solid_capstyle="round", alpha=0.38)
        ax.plot(L[:, 0], L[:, 1], L[:, 2], color="#1d4f86", lw=1.2, alpha=0.9)
        ax.set_xlim(-10, 10); ax.set_ylim(-10, 10); ax.set_zlim(-8, 8); ax.set_box_aspect((1, 1, 0.8)); ax.view_init(elev=50, azim=-70 + 30 * n / max(hi - lo, 1)); ax.set_axis_off()
        fig.text(0.30, 0.955, title, ha="center", fontsize=14, weight="bold")
        fig.text(0.31, 0.04, "Grey: The Pad. Bright: Where The String Presses In. Blue: The String (Radius %.2f mm), Drawn Where The Solver Has It" % (r * 1e3), ha="center", fontsize=10, color="0.3")
        az = fig.add_axes([0.63, 0.50, 0.34, 0.40]); az.imshow(colour(deform[f, j][r0: r0 + 2 * half, c0: c0 + 2 * half]), interpolation="nearest"); az.set_xticks([]); az.set_yticks([])
        az.set_title("Tactile Image, %.0f mm Window" % (2 * half * 0.1), fontsize=11)
        ac = fig.add_axes([0.665, 0.11, 0.27, 0.28]); ac.plot(ms, depth[lo: hi + 1, j], color=PINK, lw=2); ac.axvline(ms[n], color="0.1", lw=1)
        ac.set_xlim(ms[0], ms[-1]); ac.set_ylim(0, depth[lo: hi + 1, j].max() * 1.15); ac.grid(alpha=0.25); ac.set_xlabel("Time Since First Contact (ms)"); ac.set_ylabel("Peak Depth (mm)", color=PINK)
        a2 = ac.twinx(); y0, y1 = ac.get_ylim(); a2.set_ylim(y0 * 1e-3 * kc, y1 * 1e-3 * kc); a2.set_ylabel("Contact Force (N)", color=PINK)
        fig.canvas.draw(); img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy(); plt.close(fig)
        for _ in range(a.hold): w.append_data(img)
    w.close(); print(a.out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("slowmo"); p.add_argument("run_dir"); p.add_argument("npz"); p.add_argument("--render", required=True); p.add_argument("--out", required=True)
    p.add_argument("--fps", type=float, default=25.0); p.add_argument("--pad", type=int, default=14)
    p = sub.add_parser("pad3d"); p.add_argument("run_dir"); p.add_argument("npz"); p.add_argument("--sensor", default="left_ring"); p.add_argument("--episode", type=int, default=0)
    p.add_argument("--out", required=True); p.add_argument("--fps", type=float, default=25.0); p.add_argument("--pad", type=int, default=10); p.add_argument("--hold", type=int, default=2)
    a = ap.parse_args(); {"slowmo": slowmo, "pad3d": pad3d}[a.cmd](a)
