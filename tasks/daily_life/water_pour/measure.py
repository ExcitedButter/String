"""Compare liquid transport to the film's 386 original observations in the table frame."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from tasks.daily_life.cell_culture.pour.sampling import sample_steps

TICKS = [*range(2090 * 4, 2130 * 4, 4), *range(2130 * 4, 2216 * 4 + 2)]
DT = 1 / 48000
COUNT = 160344
# One particle has the volume of one 0.625 mm cube.
PARTICLE_ML = .625 ** 3 / 1000


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


class Beaker:
    """Count every particle, including any specks omitted in the display."""
    def __init__(self, scene_path, meta_path):
        source = json.loads((HERE / "shot.json").read_text())["scene_sha256"]
        for path in (scene_path, meta_path):
            with path.open("rb") as f:
                require(hashlib.file_digest(f, "sha256").hexdigest() == source[path.name],
                        f"Incompatible source for the water shot at {path}")
        meta = json.loads(meta_path.read_text())
        part_index = {p["id"]: i for i, p in enumerate(meta["parts"])}
        bottom, *walls = meta["beaker_native_parts"]
        first = TICKS[0] // 4
        with np.load(scene_path, allow_pickle=False) as scene:
            self.shift = scene["table_to_world"][:3, 3]
            self.times = scene["time_s"].astype(float)
            self.body = scene["body_poses"][:, meta["bodies"].index("beaker")]
            poses = scene["poses"]
            self.bottom = poses[:, part_index[bottom["id"]], :3, 3]
            self.thickness = bottom["size"][1]
            limits = []
            for part in walls:
                if part["name"].startswith("beaker_wall"):
                    transform = poses[first, part_index[part["id"]]]
                    world = scene[f"verts_{part['mesh']}"] @ transform[:3, :3].T + transform[:3, 3]
                    local = (world - self.body[first, :3, 3]) @ self.body[first, :3, :3]
                    limits.append((np.hypot(local[:, 0], local[:, 1]).min(), local[:, 2].max()))
            self.radius, self.rim = np.min(limits, axis=0)
        self.seen = np.zeros(COUNT, dtype=bool)
        self.through = np.zeros(COUNT, dtype=bool)

    def clock(self):
        steps = np.rint(self.times / DT).astype(np.int64)
        return [dict(frame=k, quarter=q, step=step, time_s=step * DT)
                for step, (k, q) in sample_steps(steps, TICKS[40], TICKS[-1]).items()]

    def observe(self, tick, points, *, world=False):
        require(points.shape == (COUNT, 3) and np.isfinite(points).all(), f"Invalid water state {tick}")
        xyz = points.astype(float)
        if world:
            xyz -= self.shift
        k = round(tick / 4)
        center, rot = self.body[k, :3, 3], self.body[k, :3, :3]
        z0 = float(((self.bottom[k] - center) @ rot)[2] + self.thickness)
        local = (xyz - center) @ rot
        inside = ((np.hypot(local[:, 0], local[:, 1]) < self.radius) & (local[:, 2] > z0)
                  & (local[:, 2] < self.rim))
        self.through |= self.seen & ~inside & (local[:, 2] < self.rim - .002)
        self.seen |= inside
        return [tick, int(inside.sum()), *np.rint(xyz.mean(axis=0) * 1e6).astype(int).tolist()]


def observations():
    rows = json.loads((HERE / "observations.json").read_text())["samples"]
    require([r[0] for r in rows] == TICKS and np.shape(rows) == (386, 5), "Wrong water reference clock")
    require(np.isfinite(rows).all() and all(0 <= row[1] <= COUNT for row in rows), "Invalid reference counts")
    return rows


def compare(rig, run, native_only=False):
    clock = rig.clock()
    if not native_only:
        require(json.loads((run / "samples.json").read_text()) == clock,
                "Quarter-frame samples do not match the solver clock")
    reference, measured = [], []
    for row in observations():
        frame, q = divmod(row[0], 4)
        if q and native_only:
            continue
        path = run / (f"subframes/{frame:04d}_{q}.npy" if q else f"particles/{frame:04d}.npy")
        measured.append(rig.observe(row[0], np.load(path, allow_pickle=False)))
        reference.append(row)
    diff = np.array(measured, dtype=float) - reference
    center = np.linalg.norm(diff[:, 2:], axis=1) / 1000
    shift = np.abs(diff[:, 1])
    original = np.array(reference)[:, 1]
    actual = np.array(measured)[:, 1]
    require(actual.max() > 0, "No particles reached the beaker")
    peak = int(np.argmax(shift))
    return dict(states=len(reference), full_clock=not native_only, particles=COUNT,
                samples=len(reference) * COUNT, entered_beaker=int(rig.seen.sum()),
                left_below_rim=int(rig.through.sum()), reference_left_below_rim=0,
                references_match=bool(np.array_equal(measured, reference)),
                centroid_rms_mm=float(np.sqrt(np.mean(center**2))), centroid_peak_mm=float(center.max()),
                beaker_mean_absolute_ml=float(shift.mean() * PARTICLE_ML),
                beaker_peak_absolute_ml=float(shift.max() * PARTICLE_ML), peak_difference_tick=reference[peak][0],
                final_count=int(actual[-1]), final_reference_count=int(original[-1]),
                observation_columns=["quarter_tick", "in_beaker", "x_um", "y_um", "z_um"], measured=measured)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path, help="Directory containing the original scene.json and scene.npz")
    p.add_argument("output", type=Path)
    p.add_argument("--run", type=Path, help="Numerical run containing particles/ and subframes/")
    p.add_argument("--native-only", action="store_true", help="Check only the 127 native-clock observations")
    args = p.parse_args()
    if args.output.resolve().is_relative_to(HERE.parents[2]) or args.output.suffix != ".json":
        p.error("Choose a fresh external JSON report")
    rig = Beaker(args.source / "scene.npz", args.source / "scene.json")
    values = dict(source_match=True, states=len(observations()), subframes=len(rig.clock()), particles=COUNT)
    if args.run:
        values = compare(rig, args.run, args.native_only)
    with args.output.open("x") as f:
        json.dump(values, f, allow_nan=False, indent=2)
        f.write("\n")
    print({k: v for k, v in values.items() if k != "measured"})


if __name__ == "__main__":
    main()
