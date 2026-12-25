#!/usr/bin/env python
"""Compose a scene's clip in the layout of the ACTS page, with the robot view added: robot | top; wrist L | wrist R | tactile L |
tactile R; the forces on the two sensor windows. Needs out/<name>/tactile.npz (read_run.py) and the four views (render.py).
    make_clip.py pusht  ->  out/pusht/pusht.mp4, out/pusht/pusht_sheet.png"""
import json, os, subprocess, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import gel
import imageio.v2 as iio
from PIL import Image, ImageDraw, ImageFont
PY = sys.executable; FPS = 25; COL = {"L": (240, 150, 60), "R": (90, 170, 250)}
TITLE = {"pusht": "PushT", "rope": "Rope", "board": "Motherboard"}


def font(n):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",):
        if os.path.exists(p): return ImageFont.truetype(p, n)
    return ImageFont.load_default()


def main(name, views=True):
    O = f"{HERE}/out/{name}"; sc = json.load(open(f"{HERE}/configs/gs_{name}.json"))["_scene"]; D = np.load(f"{O}/tactile.npz"); t = D["t"]; step = max(1, int(round(1 / FPS / (t[1] - t[0])))); ks = list(range(0, len(t), step))
    if views:
        for v, size in (("robot", (720, 404)), ("top", (540, 404)), ("wrist_L", (312, 312)), ("wrist_R", (312, 312))):
            subprocess.run([PY, f"{HERE}/render.py", name, "--view", v, "--out", f"{O}/{v}.mp4", "--size", str(size[0]), str(size[1]), "--fps", str(FPS)], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rd = {v: iio.get_reader(f"{O}/{v}.mp4") for v in ("robot", "top", "wrist_L", "wrist_R")}; W, H = 1280, 404 + 26 + 312 + 26 + 152; f12, f11 = font(13), font(11)
    fn = {s: D[f"force_{s}"][:, 2] for s in sc["sides"]}; fs = {s: np.linalg.norm(D[f"force_{s}"][:, :2], axis=1) for s in sc["sides"]}; fmax = max(1.0, max(f.max() for f in fn.values()) * 1.15)
    px0, px1, py0, py1 = 60, W - 20, H - 128, H - 22
    def plot():
        im = Image.new("RGB", (W, H), (14, 15, 17)); d = ImageDraw.Draw(im)
        for label, x, y in (("robot view", 10, 4), ("top view", 740, 4), ("wrist camera, left", 10, 435), ("wrist camera, right", 330, 435), ("tactile image, left", 650, 435), ("tactile image, right", 970, 435)): d.text((x, y), label, fill=(200, 200, 200), font=f12)
        d.text((px0, py0 - 18), "force on the sensor window (N), from the solved gel:  solid = normal, thin = shear", fill=(200, 200, 200), font=f12)
        d.text((px1 - 150, py0 - 18), "left", fill=COL["L"], font=f12); d.text((px1 - 100, py0 - 18), "right", fill=COL["R"], font=f12)
        d.rectangle([px0, py0, px1, py1], outline=(70, 70, 75))
        for v in np.arange(0, fmax, 1.0 if fmax < 8 else 2.0):
            y = py1 - (py1 - py0) * v / fmax; d.line([px0, y, px1, y], fill=(40, 40, 44)); d.text((px0 - 26, y - 6), "%g" % v, fill=(160, 160, 160), font=f11)
        for s in sc["sides"]:
            X = px0 + (px1 - px0) * t / t[-1]
            d.line(list(zip(X, py1 - (py1 - py0) * np.clip(fn[s], 0, None) / fmax)), fill=COL[s], width=2); d.line(list(zip(X, py1 - (py1 - py0) * fs[s] / fmax)), fill=tuple(int(c * 0.6) for c in COL[s]), width=1)
        for v in np.arange(0, t[-1] + 1e-6, 1.0): d.text((px0 + (px1 - px0) * v / t[-1] - 3, py1 + 4), "%g" % v, fill=(160, 160, 160), font=f11)
        d.text((px1 - 6, py1 + 4), "s", fill=(160, 160, 160), font=f11); return im
    base = plot(); w = iio.get_writer(f"{O}/{name}.mp4", fps=FPS, codec="libx264", quality=8, macro_block_size=1, pixelformat="yuv420p"); sheet = []
    for i, k in enumerate(ks):
        im = base.copy(); d = ImageDraw.Draw(im)
        try: fr = {v: Image.fromarray(r.get_data(i)) for v, r in rd.items()}
        except IndexError: break
        im.paste(fr["robot"], (4, 22)); im.paste(fr["top"], (736, 22)); im.paste(fr["wrist_L"], (4, 453)); im.paste(fr["wrist_R"], (324, 453))
        for s, x in (("L", 644), ("R", 964)):
            if s in sc["sides"]: im.paste(Image.fromarray(gel.gelsight_image(D[f"height_{s}"][k], pad_size, px=312, side=s, seed=k)), (x, 453)); d.text((x + 6, 453 + 292), "%.2f N" % max(fn[s][k], 0), fill=(255, 255, 255), font=f12)
        x = px0 + (px1 - px0) * t[k] / t[-1]; d.line([x, py0, x, py1], fill=(255, 255, 255)); d.text((W - 190, 4), "%s   t = %.2f s" % (TITLE.get(name, name), t[k]), fill=(230, 230, 230), font=f12)
        w.append_data(np.asarray(im))
        if i in SHEET.get(name, []): sheet.append(im.copy())
    w.close()
    if sheet: sheet[len(sheet) // 2].save(f"{O}/{name}_sheet.png")
    print("wrote", f"{O}/{name}.mp4", len(ks), "frames")


pad_size = (0.018, 0.018); SHEET = {"pusht": [75], "rope": [90], "board": [40]}
if __name__ == "__main__":
    args = [x for x in sys.argv[1:] if not x.startswith("--")]
    for nm in args: main(nm, views="--no-views" not in sys.argv)
