#!/usr/bin/env python
"""Render a coupling run (PLY particle frames + hand_*.npz spheres) to mp4."""

import argparse
import glob
import os
import re

import imageio.v2 as iio
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def read_ply(path):
    with open(path, "rb") as f:
        header = b""
        while not header.endswith(b"end_header\n"):
            header += f.readline()
        n = int(re.search(rb"element vertex (\d+)", header).group(1))
        return np.fromfile(f, dtype=np.float32, count=n * 3).reshape(n, 3)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--out", default=None)
    ap.add_argument("--stride", type=int, default=2)
    ap.add_argument("--elev", type=float, default=22)
    ap.add_argument("--azim", type=float, default=-65)
    args = ap.parse_args()

    plys = sorted(glob.glob(os.path.join(args.run_dir, "sim_*.ply")))
    out = args.out or os.path.join(args.run_dir, "coupling.mp4")
    first = read_ply(plys[0])
    c0 = first.mean(0)
    lim = 0.13

    writer = iio.get_writer(out, fps=15, codec="libx264", quality=8,
                            macro_block_size=1)
    for k, ply in enumerate(plys[::args.stride]):
        # frame number from the file name (runs saved with --save-every > 1
        # would otherwise mis-pair particles and hands)
        i = int(re.search(r"sim_(\d+)\.ply$", os.path.basename(ply)).group(1))
        pts = read_ply(ply)
        hand = os.path.join(args.run_dir, f"hand_{i:06d}.npz")
        h = np.load(hand) if os.path.exists(hand) else None
        fig = plt.figure(figsize=(7, 6), dpi=110)
        ax = fig.add_subplot(111, projection="3d")
        if h is not None and "jp" in h.files and len(h["jp"]) == len(pts):
            # snow: colour by plastic volume ratio (dark = compacted/hardened)
            ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], s=4.0, c=h["jp"],
                       cmap="Blues_r", vmin=0.4, vmax=1.0, linewidths=0)
        else:
            ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], s=4.0, c=pts[:, 2],
                       cmap="YlOrBr", vmin=0.09, vmax=0.26, linewidths=0)
        if h is not None:
            cs, rs = h["centers"], h["radii"]
            ax.scatter(cs[:, 0], cs[:, 1], cs[:, 2],
                       s=(rs * 1400) ** 2, c="#3563B8", alpha=0.55,
                       edgecolors="#1C3A70", linewidths=0.5)
        # table plane wireframe
        xx, yy = np.meshgrid(np.linspace(c0[0] - lim, c0[0] + lim, 2),
                             np.linspace(c0[1] - lim, c0[1] + lim, 2))
        ax.plot_surface(xx, yy, np.full_like(xx, 0.10), alpha=0.15, color="gray")
        ax.set_xlim(c0[0] - lim, c0[0] + lim)
        ax.set_ylim(c0[1] - lim, c0[1] + lim)
        ax.set_zlim(0.09, 0.09 + 2 * lim)
        ax.set_box_aspect((1, 1, 1))
        ax.view_init(elev=args.elev, azim=args.azim)
        ax.set_axis_off()
        ax.set_title(f"frame {i}", fontsize=9)
        fig.tight_layout(pad=0)
        fig.canvas.draw()
        img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3]
        writer.append_data(img)
        plt.close(fig)
    writer.close()
    print("wrote", out, f"({len(plys[::args.stride])} frames)")


if __name__ == "__main__":
    main()
