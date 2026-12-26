#!/usr/bin/env python
"""Water surfaces of a run_pipette.py run, in place of the saved ones, for the
Lab renderer (Rendering/harness/replay/blender_replay.py).

    python tasks/daily_life/cell_culture/pour/mesh_pipette.py $SW_OUT/cell_culture/pour/run --root $SW_OUT/cell_culture/pour/root
    blender -b --factory-startup -P Rendering/harness/replay/blender_replay.py -- \\
        cell_culture --root $SW_OUT/cell_culture/pour/root --frames 678,726,780,846 --device GPU \\
        --width 1920 --samples 96 --output $SW_OUT/cell_culture/pour/lab_frames

`--root` becomes a folder holding `cell_culture/replay/`: every file
of tasks/daily_life/cell_culture/replay linked as it is, except the water surface
(`animation/o0024/`, "Saved MPM water surface"), which is rebuilt here from the
run's particles. The display keeps the original 900-frame sequence, its timing
and every body's motion: each water file the sequence names is the surface at
that file's source frame. Only the files whose source frame the run saved are
written (the pour run: display frames 678 to 846), so render those frames.

The surface recipe is the original production one
(Rendering/source/maui/pipette_cleanup_20261115/fluid_surface.py `_surface`):
the particles' volumes splatted cloud-in-cell onto a 1 mm grid, a Gaussian of
0.7 voxels, marching cubes at the level whose enclosed volume matches the
particles' (within 1.5 %). Unlike the saved files, whose faces wind inward
(Cycles then refracts as if the water were the outside), the faces and the
vertex normals here face out of the water.
"""
import argparse
import json
import math
import os
from multiprocessing import Pool
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter
from skimage.measure import marching_cubes

REPLAY = Path(os.environ.get("SW_CELL_CULTURE_REPLAY", Path(__file__).resolve().parents[1] / "replay"))      # tasks/daily_life/cell_culture/replay
WATER_KEY = "Saved MPM water surface::0"
WATER_DIR = "animation/o0024"


def surface(x, vol, pitch=0.001, sigma=0.7, iso=None, fix=None, max_cells=40000000):
    """The original `_surface` (pitch 1 mm, sigma 0.7 voxels): (vertices, faces, normals, mesh volume,
    splatted volume, level, pitch, volume error). `iso` given: that level, no volume search (a level
    that changes smoothly over a sequence instead of one fitted per frame); `fix(field, lo, pitch)`
    then edits the blurred field before the surface is taken (e.g. carrying it to a wall). A grid of
    `max_cells` or more is coarsened (the pitch returned); a sequence that must keep one pitch (and so
    one blur) raises it."""
    total = float(vol.astype(np.float64).sum())
    # empty cells around the particles: 4 in the original; a wider Gaussian needs about 3 sigma,
    # or the blurred field is cut at the grid edge and the surface opens there
    pad = max(4, int(math.ceil(3 * sigma)) + 1)
    lo = np.floor(x.min(0) / pitch) * pitch - pad * pitch
    hi = np.ceil(x.max(0) / pitch) * pitch + pad * pitch
    dims = np.rint((hi - lo) / pitch).astype(int) + 1
    if int(np.prod(dims)) >= max_cells:
        pitch = math.ceil(pitch * (int(np.prod(dims)) / (0.9 * max_cells)) ** (1 / 3) / .00025) * .00025
        lo = np.floor(x.min(0) / pitch) * pitch - pad * pitch
        hi = np.ceil(x.max(0) / pitch) * pitch + pad * pitch
        dims = np.rint((hi - lo) / pitch).astype(int) + 1
    grid = np.zeros(tuple(dims), np.float32)
    c = (x.astype(np.float64) - lo) / pitch
    base = np.floor(c).astype(np.int32)
    f = c - base
    for dx in (0, 1):
        for dy in (0, 1):
            for dz in (0, 1):
                q = base + [dx, dy, dz]
                w = vol * (f[:, 0] if dx else 1 - f[:, 0]) * (f[:, 1] if dy else 1 - f[:, 1]) * \
                    (f[:, 2] if dz else 1 - f[:, 2]) / pitch ** 3
                np.add.at(grid, (q[:, 0], q[:, 1], q[:, 2]), w.astype(np.float32))
    field = gaussian_filter(grid, sigma, mode="constant")
    density_volume = float(field.astype(np.float64).sum() * pitch ** 3)
    if iso is not None:
        if fix is not None:
            field = fix(field, lo, pitch)
        v, fa, nrm, _ = marching_cubes(field, level=float(iso), spacing=(pitch,) * 3, allow_degenerate=False)
        tri = v.astype(np.float64)[fa]
        mv = abs(float(np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() / 6))
        return v + lo, fa, nrm, mv, density_volume, float(iso), pitch, abs(mv - total) / total
    positive = field[field > max(float(field.max()) * 1e-8, np.finfo(np.float32).tiny)]
    occupied = max(1, min(len(positive) - 1, int(total / pitch ** 3)))
    iso = float(np.partition(positive, len(positive) - occupied)[len(positive) - occupied])
    low, high, best = float(field.max()) * 1e-8, float(field.max()) * .999, None
    for _ in range(6):
        v, fa, nrm, _ = marching_cubes(field, level=max(low, min(high, iso)), spacing=(pitch,) * 3,
                                       allow_degenerate=False)
        tri = v.astype(np.float64)[fa]
        mv = abs(float(np.einsum("ij,ij->i", tri[:, 0], np.cross(tri[:, 1], tri[:, 2])).sum() / 6))
        err = abs(mv - total) / total
        if best is None or err < best[0]:
            best = (err, v, fa, nrm, mv, iso)
        if err < .015:
            break
        if mv > total:
            low = max(low, iso)
        else:
            high = min(high, iso)
        iso = (low + high) / 2
    err, v, fa, nrm, mv, iso = best
    return v + lo, fa, nrm, mv, density_volume, iso, pitch, err


def work(job):
    run, out, name, src, vp, pitch, sigma, max_cells = job
    x = np.load(Path(run) / "particles" / f"{src:04d}.npy")
    vol = np.full(len(x), vp, dtype=np.float32)
    v, f, n, mv, dv, iso, pitch, err = surface(x, vol, pitch, sigma, max_cells=max_cells)
    # marching cubes on a density (high inside) winds the faces inward while
    # its normals (the data's descending gradient) already point out; turn
    # the faces out to match, so Cycles enters the water where the rays do
    # (the saved surfaces wind inward, with inward normals)
    f = f[:, ::-1]
    dst = Path(out) / name
    np.savez(dst, v=v.astype(np.float32), f=f.astype(np.int32), n=n.astype(np.float32),
             uv=np.zeros((0, 2), np.float32))
    rep = dict(file=name, source_frame=src, particles=len(x), particle_volume_ml=len(x) * vp * 1e6,
               mesh_volume_ml=mv * 1e6, relative_error=err, vertices=len(v), faces=len(f), pitch_m=pitch)
    dst.with_suffix(".json").write_text(json.dumps(rep))
    return rep


def link_tree(src, dst, skip):
    dst.mkdir(parents=True, exist_ok=True)
    for p in src.iterdir():
        if p.name in skip:
            continue
        q = dst / p.name
        if not q.exists() and not q.is_symlink():
            q.symlink_to(p.resolve())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="run_pipette.py output folder")
    ap.add_argument("--root", required=True, help="tasks-like folder to build for the renderer")
    ap.add_argument("--frames", default="all", help="display frames to mesh (comma list) or all")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--pitch", type=float, default=0.001, help="surface grid (m); the original is 1 mm")
    ap.add_argument("--sigma", type=float, default=0.7, help="Gaussian width in grid cells; the original is 0.7")
    ap.add_argument("--max-cells", type=float, default=40e6,
                    help="the surface grid's cell limit; past it a frame's pitch coarsens (and its blur widens), so "
                         "a sequence that keeps one look sets it above its largest grid (the pour at 0.5 mm: 140e6)")
    a = ap.parse_args()

    run = Path(a.run)
    info = json.loads((run / "run.json").read_text())
    vp = info["spacing"] ** 3
    dst = Path(a.root) / "cell_culture" / "replay"
    link_tree(REPLAY, dst, skip={"animation"})
    link_tree(REPLAY / "animation", dst / "animation", skip={"o0024"})
    (dst / WATER_DIR).mkdir(parents=True, exist_ok=True)
    (Path(a.root) / "cell_culture" / "asset.json").write_text(json.dumps(
        dict(id="cell_culture", water="run_pipette.py MPM (String_World/solvers/MPM and MPM/extensions), meshed by mesh_pipette.py",
             run=str(run.resolve()), replay="replay/manifest.json"), indent=1))

    frames = json.loads((REPLAY / "frames.json").read_text())
    by_file = {}
    for i, fr in enumerate(frames):
        row = fr["objects"].get(WATER_KEY)
        if row is None:
            continue
        name = Path(row["file"]).name
        if by_file.setdefault(name, fr["source_frame"]) != fr["source_frame"]:
            raise RuntimeError(f"{name} names two source frames")
    pick = None if a.frames == "all" else {Path(frames[int(i)]["objects"][WATER_KEY]["file"]).name
                                           for i in a.frames.split(",")}
    jobs = [(str(run), str(dst / WATER_DIR), name, src, vp, a.pitch, a.sigma, int(a.max_cells))
            for name, src in sorted(by_file.items())
            if (pick is None or name in pick) and (run / "particles" / f"{src:04d}.npy").exists()]
    print(f"[mesh] {len(jobs)} surfaces ({len(by_file)} named by the sequence)", flush=True)
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    with Pool(a.jobs) as pool:
        reps = []
        for k, r in enumerate(pool.imap_unordered(work, jobs)):
            reps.append(r)
            if k % 50 == 0:
                print(f"[mesh] {k + 1}/{len(jobs)} {r['file']} src {r['source_frame']}: {r['particles']} particles, "
                      f"mesh {r['mesh_volume_ml']:.2f} mL / {r['particle_volume_ml']:.2f} mL", flush=True)
    errs = np.array([r["relative_error"] for r in reps]) if reps else np.zeros(1)
    print(f"[mesh] done: {len(reps)} surfaces, volume error max {100 * errs.max():.2f} %, mean {100 * errs.mean():.2f} %")


if __name__ == "__main__":
    main()
