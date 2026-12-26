#!/usr/bin/env python
"""Clip of one probe task: what a camera sees, the cross-section at the contact, the tactile image, and depth / force.

  python make_task_clip.py <task> [--stride 5] [--fps 50] [--audio]
Reads the probe assets named by the scene config, the FEM run and the recorded tactile map.
Writes out/share/task_<task>.mp4 below the harp tactile output directory."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World").is_dir() and (p / "tasks").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import argparse, json, os, subprocess, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from PIL import Image, ImageDraw
from scipy.spatial import ConvexHull
import imageio.v2 as imageio
HERE = str(_sw_root / "tasks/daily_life/harp/tactile/probes"); ROOT = os.path.dirname(HERE); sys.path.insert(0, ROOT)
from Rendering.harness.tactile.fem import crop, CMAP, VMAX
FEM = os.environ.get("STRING_WORLD_FEM", (_sw.FEM))
for f in ("Helvetica", "Liberation Sans", "Arial"):
    if any(f == x.name for x in font_manager.fontManager.ttflist): plt.rcParams["font.family"] = f; break
LUT = (plt.get_cmap(CMAP)(np.linspace(0, 1, 256))[:, :3] * 255).astype(np.uint8)
PINK = "#b5367a"; BLUE = "#2f6fb3"; FINGER = (196, 203, 222); FEDGE = (92, 104, 140); STR = (38, 92, 150); BAND = ("#f3eef2", "#e9f0f6")
TITLES = {"tension": "Which String Is Tighter?", "thickness": "Which String Is Thicker?", "count": "How Many Strings Did The Finger Cross?",
          "vibration": "Is This String Still Ringing?", "loudness": "How Loud Will This Pluck Be?", "two_strings": "One String Or Two Under The Pad?",
          "slip_off": "Is The String About To Slip Off?"}


class Box:
    """Pixel rectangle of an axes with data limits, for drawing straight into the frame."""
    def __init__(self, ax, H):
        p = ax.get_window_extent(); self.x0, self.x1 = p.x0, p.x1; self.y0, self.y1 = H - p.y1, H - p.y0
        self.xl = ax.get_xlim(); self.yl = ax.get_ylim()
    def px(self, x, y):
        return (self.x0 + (np.asarray(x) - self.xl[0]) / (self.xl[1] - self.xl[0]) * (self.x1 - self.x0),
                self.y1 - (np.asarray(y) - self.yl[0]) / (self.yl[1] - self.yl[0]) * (self.y1 - self.y0))
    def scale(self):
        return (self.x1 - self.x0) / (self.xl[1] - self.xl[0])
    def clip(self, im):
        return (int(self.x0), int(self.y0), int(self.x1), int(self.y1))


def colour(img, valid=None):
    rgb = LUT[np.clip(img.astype(int) * 255 // VMAX, 0, 255)]
    if valid is not None: rgb[~valid] = 237
    return rgb


def paste(canvas, box, rgb):
    x0, x1, y0, y1 = int(round(box.x0)), int(round(box.x1)), int(round(box.y0)), int(round(box.y1))
    ri = np.linspace(0, rgb.shape[0] - 1, y1 - y0).round().astype(int); ci = np.linspace(0, rgb.shape[1] - 1, x1 - x0).round().astype(int)
    canvas[y0:y1, x0:x1] = rgb[np.ix_(ri, ci)]


def hull(P):
    return P[ConvexHull(P).vertices] if len(P) >= 3 else P


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("task"); ap.add_argument("--stride", type=int, default=5); ap.add_argument("--fps", type=float, default=50.0)
    ap.add_argument("--audio", action="store_true", help="add the strings' bridge force as sound (only sensible at real speed: stride x fps x dt = 1)")
    ap.add_argument("--t0", type=float, default=None); ap.add_argument("--t1", type=float, default=None); ap.add_argument("--suffix", default=""); ap.add_argument("--title", default=None); ap.add_argument("--note", default=None)
    a = ap.parse_args()
    config = _sw.load_json(_sw.scene_config(HERE, a.task))
    A = _Path(config["colliders"][0]["file"]).parent
    task = _sw.load_json(f"{A}/task.json")
    run = f"{_sw.FEM_OUTPUT}/tactile_task_{a.task}"
    z = np.load(f"{_sw.task_output(ROOT)}/task_{a.task}_tacmap.npz"); deform = z["deform"][:, 0]; valid = z["valid"][0]; depth = z["depth_mm"][:, 0]; t = z["time_s"]
    kf = np.load(A / "probe_kf.npy", mmap_mode="r")
    smeta = _sw.load_json(f"{run}/strings_meta.json")["strings"]
    zc = task["contact_z"]; ys = [s["y"] for s in task["strings"]]; speed = a.stride * a.fps * task["dt"]
    acc = deform.max(0); rr, cc = np.nonzero(acc > 0)
    if len(rr): half = int(min(max(max(np.ptp(rr), np.ptp(cc)) / 2 + 8, 24), 118)); r0 = int(np.clip((rr.min() + rr.max()) / 2 - half, 0, 240 - 2 * half)); c0 = int(np.clip((cc.min() + cc.max()) / 2 - half, 0, 240 - 2 * half))
    else: half, r0, c0 = 24, 96, 96
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    fig.text(0.5, 0.945, a.title or TITLES[a.task], ha="center", fontsize=19, weight="bold"); fig.text(0.5, 0.905, a.note or task["note"], ha="center", fontsize=11, color="0.3")
    span = max(0.075, max(abs(y) for y in ys) + 0.04)
    axv = fig.add_axes([0.035, 0.09, 0.17, 0.70]); axv.set_xlim(-span, span); axv.set_ylim(zc - span * 504 / 218, zc + span * 504 / 218); axv.set_xticks([]); axv.set_yticks([]); axv.set_title("What A Camera Sees", fontsize=11)
    axs = fig.add_axes([0.225, 0.09, 0.245, 0.70]); axs.set_xticks([]); axs.set_yticks([]); axs.set_title("Cross-Section At The Contact (True Scale)", fontsize=11)
    wpx = axs.get_window_extent(); hw = 0.011; hh = hw * wpx.height / wpx.width; axs.set_xlim(-hw, hw); axs.set_ylim(-hh * 0.62, hh * 1.38)
    axp = fig.add_axes([0.50, 0.50, 0.215, 0.215 * 16 / 9 * 0.76]); axz = fig.add_axes([0.745, 0.50, 0.215, 0.215 * 16 / 9 * 0.76])
    for ax, ttl in ((axp, "Tactile Image, Whole Pad"), (axz, "Close Window (%.0f mm)" % (2 * half * 0.1))):
        ax.set_xticks([]); ax.set_yticks([]); ax.set_title(ttl, fontsize=11)
        for sp in ax.spines.values(): sp.set_visible(False)
    axc = fig.add_axes([0.545, 0.10, 0.37, 0.30]); sel = np.ones(len(t), bool)
    if a.t0 is not None: sel &= t >= a.t0
    if a.t1 is not None: sel &= t <= a.t1
    idx = np.nonzero(sel)[0]; ta, tb = t[idx[0]], t[idx[-1]]
    for k, (s0, s1, lab) in enumerate(task["segments"]): axc.axvspan(max(s0, ta), min(s1, tb), color=BAND[k % 2], lw=0) if s1 > ta and s0 < tb else None
    axc.plot(t[idx], depth[idx], color=PINK, lw=1.8); axc.set_xlim(ta, tb); axc.set_ylim(0, max(depth.max() * 1.12, 0.05)); axc.grid(alpha=0.25)
    axc.set_xlabel("Time (s)"); axc.set_ylabel("Peak Depth (mm)", color=PINK)
    force = z["force_normal_N"][:, 0]; ax2 = axc.twinx(); ax2.plot(t[idx], force[idx], color=BLUE, lw=1.4, alpha=0.9)
    ax2.set_ylim(0, max(force.max() * 1.12, 0.5)); ax2.set_ylabel("Contact Force (N)", color=BLUE)
    cap = fig.text(0.735, 0.445, "", ha="center", fontsize=12.5, weight="bold", color="#1d4f86")
    fig.text(0.985, 0.012, "%s" % ("Real Speed" if abs(speed - 1) < 0.02 else ("%.3gx Slow Motion" % (1 / speed) if speed < 1 else "%.3gx Faster" % speed)), ha="right", fontsize=9, color="0.45")
    bases = {}
    for lab in [""] + sorted({s[2] for s in task["segments"]}):               # one static frame per caption
        cap.set_text(lab); fig.canvas.draw(); bases[lab] = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    H = bases[""].shape[0]; bv, bs, bp, bz, bc = Box(axv, H), Box(axs, H), Box(axp, H), Box(axz, H), Box(axc, H)
    out = f"{_sw.task_output(ROOT)}/share/task_{a.task}{a.suffix}.mp4"; os.makedirs(os.path.dirname(out), exist_ok=True)
    tmp = out.replace(".mp4", ".silent.mp4") if a.audio else out
    w = imageio.get_writer(tmp, fps=a.fps, codec="libx264", quality=8, macro_block_size=None)
    for f in idx[:: a.stride]:
        st = int(z["steps"][f]); nodes = np.load(f"{run}/strings_{st}.npy"); V = np.asarray(kf[min(st, len(kf) - 1)], float)
        lab = next((s[2] for s in task["segments"] if s[0] <= t[f] <= s[1]), "")
        im = Image.fromarray(bases[lab].copy()); d = ImageDraw.Draw(im)
        # camera: looking along -x at the string plane
        hy, hz = bv.px(*hull(V[:, [1, 2]]).T); d.polygon(list(zip(hy, hz)), fill=FINGER, outline=FEDGE)
        for s in smeta:
            n = nodes[s["first"]: s["first"] + s["n"]]; m = (n[:, 2] > bv.yl[0]) & (n[:, 2] < bv.yl[1]); px, py = bv.px(n[m, 1], n[m, 2])
            d.line(list(zip(px, py)), fill=STR, width=max(int(round(2 * s["radius"] * bv.scale())), 1))
        # cross-section at the contact height, centred on the pad
        band = V[np.abs(V[:, 2] - zc) < 0.004]; cy = float(band[np.argsort(band[:, 0])[:5], 1].mean())      # under the pad's lowest point
        hy, hx = bs.px(*(hull(band[:, [1, 0]]) - [cy, 0]).T); im2 = Image.new("RGB", im.size); im2.paste(im); d2 = ImageDraw.Draw(im2)
        d2.polygon(list(zip(hy, hx)), fill=FINGER, outline=FEDGE)
        for s in smeta:
            n = nodes[s["first"]: s["first"] + s["n"]]; p = n[np.argmin(np.abs(n[:, 2] - zc))]; r = s["radius"] * bs.scale()
            qx, qy = bs.px(p[1] - cy, p[0]); d2.ellipse([qx - r, qy - r, qx + r, qy + r], fill=STR)
            rx, ry = bs.px(s["p0"][1] - cy, 0.0); d2.line([rx - 5, ry, rx + 5, ry], fill=(150, 150, 150), width=1)      # the string's rest position
        box = (int(bs.x0) + 1, int(bs.y0) + 1, int(bs.x1), int(bs.y1)); im.paste(im2.crop(box), box)
        img = np.asarray(im).copy()
        paste(img, bp, crop(colour(deform[f], valid), valid)); paste(img, bz, colour(deform[f][r0: r0 + 2 * half, c0: c0 + 2 * half]))
        cxp = int(round(bc.x0 + (bc.x1 - bc.x0) * (t[f] - ta) / max(tb - ta, 1e-9))); img[int(bc.y0): int(bc.y1), max(cxp - 1, 0): cxp + 1] = 30
        w.append_data(img)
    w.close()
    if a.audio:
        am = _sw.load_json(f"{run}/strings_meta.json")["audio"]; raw = np.fromfile(f"{run}/audio.f32", np.float32).reshape(-1, len(smeta), am["channels"])
        sig = raw[:, :, 0].sum(1); sig = sig[int(ta * am["rate"]): int(tb * am["rate"])]; sig = sig - np.convolve(sig, np.ones(2400) / 2400, mode="same")   # drop the slow load
        sig = (sig / max(np.abs(sig).max(), 1e-9) * 0.8 * 32767).astype(np.int16); wav = out.replace(".mp4", ".wav")
        import wave
        with wave.open(wav, "wb") as wf: wf.setnchannels(1); wf.setsampwidth(2); wf.setframerate(am["rate"]); wf.writeframes(sig.tobytes())
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", tmp, "-i", wav, "-c:v", "copy", "-c:a", "aac", "-shortest", out], check=True); os.remove(tmp); os.remove(wav)
    print(out)


if __name__ == "__main__":
    main()
