"""Compare the saved pour with the two moving MPM walls without filtering any particles."""
from pathlib import Path
import json

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation, RotationSpline

from String_World.harness.measurements.cup import Cup
from tasks.daily_life.cell_culture.pour.sampling import integration_step

CONFIG = json.loads((Path(__file__).resolve().parent / "out/run/run.json").read_text())
# Summing 62.5 us in the native recorder accumulates up to 1.86 ns.
CLOCK_ATOL_S = 1e-8


def instants(times, ticks):
    dt = CONFIG["dt"]
    steps = np.rint(times / dt).astype(np.int64)
    if (not np.isfinite(times).all() or not np.all(np.diff(steps) > 0)
            or not np.allclose(times, steps * dt, atol=CLOCK_ATOL_S, rtol=0)):
        raise ValueError("The native clock is inconsistent with the integration step")
    return np.asarray([integration_step(steps, tick) for tick in ticks]) * dt


def frames(source, times, body, at, observer, particles=CONFIG["n_particles"]):
    """Return MPM container geometry and local frames on an arbitrary integration clock."""
    names = json.loads((source / "scene.json").read_text())["bodies"]
    cups, centres, rotations = {}, {}, {}
    for name, model in (("large_tube", "tube"), ("beaker", "beaker")):
        dims = CONFIG[model]
        cups[name] = observer(particles, dims["r"], dims["H"], CONFIG["wall"][model])
        poses = body[:, names.index(name)]
        # PoseTrack interpolates the offset origins, not the original body centres.
        origin = poses[:, :3, 3] + poses[:, :3, 2] * dims["floor"]
        centres[name] = CubicSpline(times, origin)(at)
        rotations[name] = RotationSpline(times, Rotation.from_matrix(poses[:, :3, :3]))(at).as_matrix()
    return cups, centres, rotations


def compare(source, ticks, points_at, *, recorded=False, run=None, observer=Cup, particles=CONFIG["n_particles"]):
    with np.load(source / "scene.npz", allow_pickle=False) as scene:
        times = scene["time_s"].astype(float)
        body = scene["body_poses"].astype(float)
        shift = scene["table_to_world"][:3, 3].astype(float) if recorded else np.zeros(3)
    at = instants(times, ticks)
    cups, centres, rotations = frames(source, times, body, at, observer, particles)
    if run is not None:
        native = np.flatnonzero(np.asarray(ticks) % 4 == 0)
        with np.load(run / "shells.npz", allow_pickle=False) as saved:
            if (not np.array_equal(saved["frames"], np.asarray(ticks)[native] // 4)
                    or not np.allclose(saved["times"], at[native], rtol=0, atol=CLOCK_ATOL_S)):
                raise ValueError("Missing or unmatched native shell states")
            for name, cup in cups.items():
                j = list(saved["names"]).index(name)
                poses = saved["poses"][:, j]
                if (saved["kinds"][j] != "cup" or saved["thickness"][j] != cup.thickness
                        or not np.array_equal(saved["dims"][j, :2], [cup.radius, cup.height])
                        or not np.allclose(poses[:, :3], centres[name][native], atol=1e-7, rtol=0)
                        or not np.allclose(poses[:, 3:].reshape(-1, 3, 3), rotations[name][native], atol=1e-7, rtol=0)):
                    raise ValueError(f"Native shell geometry or pose mismatch for {name}")
    for i, tick in enumerate(ticks):
        xyz = points_at(i, tick).astype(float) - shift
        if xyz.shape != (particles, 3):
            raise ValueError(f"Missing particles at tick {tick}")
        for name, cup in cups.items():
            cup.observe(tick, (xyz - centres[name][i]) @ rotations[name][i])
    return dict(quarter_ticks=[int(ticks[0]), int(ticks[-1])], states=len(ticks),
                particle_samples=len(ticks) * particles,
                containers={name: cup.report() for name, cup in cups.items()})


def inspect_run(source, run, first, last, *, observer=Cup, particles=CONFIG["n_particles"]):
    ticks = [4 * k for k in range(first, last + 1)]
    if (run / "samples.json").exists():
        samples = json.loads((run / "samples.json").read_text())
        extra = [4 * row["frame"] + row["quarter"] for row in samples]
        with np.load(source / "scene.npz", allow_pickle=False) as scene:
            at = instants(scene["time_s"], extra)
        if (not extra or not all(1 <= row["quarter"] <= 3 for row in samples)
                or not np.allclose(at, [row["time_s"] for row in samples], rtol=0, atol=1e-9)
                or not np.array_equal(np.rint(at / CONFIG["dt"]), [row["step"] for row in samples])):
            raise ValueError("Incorrect capture times")
        ticks = sorted(ticks + extra)

    def load(_, tick):
        k, q = divmod(tick, 4)
        file = f"subframes/{k:04d}_{q}.npy" if q else f"particles/{k:04d}.npy"
        return np.load(run / file, allow_pickle=False)

    return compare(source, ticks, load, run=run, observer=observer, particles=particles)
