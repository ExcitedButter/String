"""Compare raw W2 water particles with both of the archived display selections."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from Rendering.harness.film.particles import volume_fraction
from tasks.daily_life.water_pour.measure import COUNT, PARTICLE_ML, TICKS, require

BOX = np.array([[-.105, .165, -.004], [.090, .260, .240]])
CELL = .0004
SIGMA = 2.3


def select(x):
    # The optional mask uses double precision bounds. The display box is single precision.
    lo, hi = BOX.astype("<f4")
    box = np.all((x > lo + 12*CELL) & (x < hi - 12*CELL), axis=1)
    _, v = volume_fraction(x, BOX, CELL, PARTICLE_ML * 1e-6, SIGMA)
    return box, box & (v >= .16), box & (v >= .32)


def compare(path, requested):
    with np.load(path, allow_pickle=False) as src:
        ids = src["point_ids"]
        require(np.array_equal(ids, np.arange(COUNT)), "Need all particles from the production trajectory")
        require(np.array_equal(src["quarter_ticks"], TICKS), "Unrecognized clock")
        frames, layer, index = src["shot_frame"], src["layer"], src["sample"]
        field = np.flatnonzero(layer == 1)
        require(np.array_equal(frames[field], np.arange(210, 335))
                and np.array_equal(index[field], np.arange(139, 264)), "Wrong field start or cut")
        positions, speeds = src["positions_m"], src["speed_m_s"]
    require(positions.shape == (len(TICKS), COUNT, 3) and speeds.shape == (len(TICKS), COUNT)
            and np.isfinite(positions).all() and np.isfinite(speeds).all()
            and np.all(speeds >= 0), "Incomplete water states")
    rows, masks = [], []
    for frame in requested:
        i = int(index[field[frame-210]])
        box, fringe, interior = select(positions[i])
        require(np.all(interior <= fringe) and np.all(fringe <= box), "Visibility masks do not nest")
        require(np.any(interior), "No water in the display volume")
        masks.append(np.packbits([box, fringe, interior], axis=1))
        rows.append([frame, i, TICKS[i], int(box.sum()), int(fringe.sum()), int(interior.sum()),
                     int(np.sum((speeds[i] >= 1.5) & fringe))])
        if len(rows) % 20 == 0:
            print(f"{len(rows)}/{len(requested)} water states measured", flush=True)
    masks = np.stack(masks)
    return dict(solver_steps=0, frames=len(rows), particles=COUNT, volume_cell_m=CELL,
                smoothing_sigma_cells=SIGMA, levels=[.16, .32],
                mask_sha256=hashlib.sha256(masks.tobytes()).hexdigest(),
                columns=["frame", "state", "quarter_tick", "in_box", "with_fringe", "at_surface_level",
                         "speed_at_or_above_1_5_m_s_with_fringe"], observations=rows), masks


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("trajectory", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--frames", type=int, nargs="+", help="Select W2 field frames in [210, 334]")
    args = p.parse_args()
    requested = sorted(set(args.frames)) if args.frames else list(range(210, 335))
    if min(requested) < 210 or max(requested) > 334:
        p.error("The field layer covers frames 210 to 334")
    if args.out.resolve().is_relative_to(HERE.parents[2]) or args.out.exists():
        p.error("Choose a fresh directory outside the repository")
    report, bits = compare(args.trajectory, requested)
    args.out.mkdir(parents=True, exist_ok=False)
    np.savez(args.out / "selection.npz", shot_frame=requested, masks=bits)
    (args.out / "selection.json").write_text(json.dumps(report, allow_nan=False, indent=2) + "\n")
    print(report["mask_sha256"])


if __name__ == "__main__":
    main()
