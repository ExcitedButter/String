"""Compare solver states to the linear chord approximation for one quarter of a source frame."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]))
from String_World.harness.measurements.cup_path import CupPath
from tasks.daily_life.cell_culture.pour.containment import CONFIG, frames, instants
from tasks.runtime import external
from tasks.daily_life.water_pour.measure import Beaker, COUNT


def endpoint(run, tick):
    k, q = divmod(tick, 4)
    name = f"subframes/{k:04d}_{q}.npy" if q else f"particles/{k:04d}.npy"
    return np.load(run/name, allow_pickle=False)


def export_window(path, meta, states, first, last):
    """Compress the original bits over time without quantising positions."""
    # Differences are taken modulo 2**32 on the bit patterns, never on
    # floating-point positions. Store each coordinate's byte planes in
    # time order so DEFLATE can compress the nearly stationary particles.
    if states.dtype != np.dtype("<f4") or states.ndim != 3 or states.shape[2] != 3:
        raise ValueError("Expected float32 particle positions")
    raw = np.ascontiguousarray(states).view("<u4")
    delta = np.empty_like(raw)
    delta[0] = raw[0]
    np.subtract(raw[1:], raw[:-1], out=delta[1:])
    # NPZ preserves a Fortran stride order. Make the time axis physically
    # contiguous as well as last before the compressor sees the bytes.
    planes = delta.view("u1").reshape(len(raw), -1, 4).transpose(2, 1, 0).copy()
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as stream:
        np.savez_compressed(stream, run_json=json.dumps(meta), first=first, last=last,
                            planes=planes, states_sha256=hashlib.sha256(raw).hexdigest())


def read_window(path, tick, shape):
    """Load a native capture or a lossless portable copy with both independent endpoints."""
    if path.is_dir():
        meta = json.loads((path/"run.json").read_text())
        states = np.load(path/"wall.npy", allow_pickle=False, mmap_mode="r")
        return meta, states, endpoint(path, tick), endpoint(path, tick + 1)
    with np.load(path, allow_pickle=False) as saved:
        planes = saved["planes"]
        if planes.dtype != np.uint8 or planes.shape != (4, shape[1] * 3, shape[0]):
            raise ValueError("Invalid particle capture size")
        bits = np.ascontiguousarray(planes.transpose(2, 1, 0)).view("<u4").reshape(shape)
        np.add.accumulate(bits, axis=0, dtype="<u4", out=bits)
        if hashlib.sha256(bits).hexdigest() != saved["states_sha256"].item():
            raise ValueError("Changed particle capture")
        return (json.loads(saved["run_json"].item()), bits.view("<f4"),
                saved["first"], saved["last"])


def trace(cup, states, origin, rotation, tick, start):
    """Compare both estimates for the same particle IDs in the same cup frame."""
    n = states.shape[1]
    maximum = np.full(n, -np.inf)
    step = np.zeros(n, dtype=int)
    live = np.zeros(n, dtype=int)
    endpoints = []
    r, h, t = cup.radius, cup.height, cup.thickness
    for i, (points, p, rot) in enumerate(zip(states, origin, rotation, strict=True)):
        local = (points-p) @ rot
        if not np.isfinite(local).all():
            raise ValueError(f"Invalid positions at solver step {start+i}")
        z = local[:, 2]
        rho = np.hypot(local[:, 0], local[:, 1])
        depth = np.minimum.reduce([r+t-rho, z+t, h-z, np.maximum(rho-r, -z)])
        changed = depth > maximum
        maximum[changed] = depth[changed]
        step[changed] = start+i
        live += depth > 0
        if i in (0, len(states)-1):
            cup.observe(tick+len(endpoints), local)
            endpoints.append(depth)
    info = cup.report()
    ends = np.maximum(*endpoints)
    hidden = (maximum > 0) & (ends <= 0)
    peak = int(maximum.argmax())
    info["solver_samples"] = dict(
        states=len(states), particles_in_material=int((maximum > 0).sum()),
        samples_in_material=int(live.sum()), between_only=int(hidden.sum()),
        predicted_and_measured=int((cup.hidden & hidden).sum()),
        predicted_only=int((cup.hidden & ~hidden).sum()),
        measured_only=int((~cup.hidden & hidden).sum()),
        peak_mm=max(0., float(maximum[peak]*1000)),
        peak_particle=peak if maximum[peak] > 0 else None,
        peak_step=int(step[peak]) if maximum[peak] > 0 else None,
        by_depth_mm={mm: int((maximum > float(mm)/1000).sum()) for mm in cup.chords})
    return info


def inspect(source, run, tick, export=None):
    Beaker(source/"scene.npz", source/"scene.json")
    with np.load(source/"scene.npz", allow_pickle=False) as scene:
        times = scene["time_s"].astype(float)
        body = scene["body_poses"].astype(float)
    dt = CONFIG["dt"]
    start, end = np.rint(instants(times, [tick, tick+1])/dt).astype(int).tolist()
    window = dict(first_tick=tick, first_step=start, last_step=end)
    shape = (end-start+1, COUNT, 3)
    meta, states, first, last = read_window(run, tick, shape)
    if meta["wall_window"] != window or any(meta[k] != CONFIG[k] for k in ("dt", "n_particles", "tube", "beaker", "wall")):
        raise ValueError("Window, clock, particle count or container geometry mismatch")
    if (states.shape != shape or states.dtype != np.dtype("<f4")
            or not np.array_equal(states[0], first) or not np.array_equal(states[-1], last)):
        raise ValueError("Incomplete solver window or changed endpoint")
    at = np.arange(start, end+1)*dt
    cups, centres, rotations = frames(source, times, body, at, CupPath)
    diagnostics = {name: trace(cup, states, centres[name], rotations[name], tick, start)
                   for name, cup in cups.items()}
    if export is not None:
        export_window(export, meta, states, first, last)
    return dict(**window, dt_s=dt, duration_s=(end-start)*dt, particles=COUNT,
                solver_steps_in_window=end-start, containers=diagnostics)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, required=True, help="Native run or exported window.npz")
    parser.add_argument("--export-window", type=external, help="Save this complete capture in one NPZ file")
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--tick", type=int, required=True)
    parser.add_argument("--out", type=external, required=True)
    args = parser.parse_args()
    if args.out.exists():
        parser.error("Choose a new report")
    if args.export_window and (args.export_window.exists() or args.export_window == args.out):
        parser.error("Choose a new, separate file for the capture")
    result = inspect(args.source, args.run, args.tick, args.export_window)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    for name, info in result["containers"].items():
        print(name, info["solver_samples"])
