"""Check sphere modes, plate bending, impact impulse and room response numerically."""
import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from String_World.sensors.audio import physaudio as pa
from String_World.sensors.audio.binaural import ear_filter


def sphere(material, radius):
    # Lowest free torsional mode of an elastic sphere, omega * R / c_s = 2.501.
    p, t = pa.sphere_mesh(radius)
    start = time.perf_counter()
    limit = 1.e9 if material == "steel" else 20000.
    modes = pa.fem_modes(p, t, material, fmax=limit, tag="val_sphere_" + material)
    elapsed = time.perf_counter() - start
    mat = pa.MATERIALS[material]
    speed = np.sqrt(mat["E"]/(2 * (1 + mat["nu"])) / mat["rho"])
    exact = 2.501 * speed / (2 * np.pi * radius)
    f = modes["f"]
    if (not len(f) or not all(np.isfinite(modes[k]).all() for k in ("f", "d", "rad", "phi"))
            or not (f > 0).all() or not (modes["d"] >= 0).all()):
        raise ValueError(f"Invalid {material} modes")
    return dict(radius_m=radius, first_six_hz=f[:6].tolist(), analytic_hz=float(exact),
                relative_error=float(f[0]/exact-1), mode_count=len(f), below_20khz=int((f < 20000).sum()),
                first_decay_per_s=modes["d"][:3].tolist(), solve_or_cache_s=elapsed,
                radiation=(modes["rad"][:8] / max(modes["rad"].max(), 1e-30)).tolist())


def check_room(fs, plate):
    import pyroomacoustics as pra

    room = pa.Room(fs)
    start = time.perf_counter()
    h = room.rir([.5, 2., .5])
    elapsed = time.perf_counter()-start
    energy = np.cumsum(h[0, ::-1]**2)[::-1]
    if not np.isfinite(h).all() or energy[0] <= 0:
        raise ValueError("Empty or invalid room impulse response")
    decay = 10*np.log10(energy/energy[0]+1.e-12)
    if not np.any(decay < -25):
        raise ValueError("Response is too short for the decay measurement")
    i5, i25 = np.argmax(decay < -5), np.argmax(decay < -25)
    # A fractional delay spreads a direct arrival over multiple samples.
    box = pra.ShoeBox((6., 5., 3.), fs=fs, materials=pra.Material(.3), max_order=0)
    source = np.array([4., 2., 1.5])
    mic = np.array([2., 3., 1.2])
    box.add_source(source)
    box.add_microphone(mic)
    box.compute_rir()
    direct = np.asarray(box.rir[0][0])
    expected = 1/np.linalg.norm(source-mic)
    signal = pa.impact(.2, .0015, .002, fs, fs, [lambda w: plate.H(w, (.4, .4))])
    levels = []
    for dist in (1., 2.):
        p = dist * np.array([np.sin(1.), np.cos(1.), 0.])
        v = p - [0., 0., 1.4]
        r = np.linalg.norm(v)
        ears = np.array([[-1., 0., 0.], [1., 0., 0.]])
        dry = np.stack([ear_filter(np.pad(signal, (0, fs//2)), v/r, r, e, fs)[0] for e in ears])
        reflected = room.reverb(signal, p, dry.shape[1], on_floor=True)
        levels.append(dict(horizontal_m=dist, direct_to_reverberant_db=float(
            10 * np.log10(np.sum(dry**2) / np.sum(reflected**2)))))
    return dict(seed=room.seed, target_rt60_s=room.rt60, t20_estimated_rt60_s=float(3*(i25-i5)/fs),
                first_reflection_ms=float(1e3*np.argmax(np.abs(h[0]) > 0)/fs), absorption=float(room.e_abs),
                response_s=elapsed, direct_path_peak=float(np.max(np.abs(direct))),
                direct_path_norm=float(np.linalg.norm(direct)), inverse_distance=float(expected), levels=levels)


def evaluate():
    fs = 48000
    spheres = {k: sphere(k, r) for k, r in (("steel", .02), ("rubber", .025))}
    plate = pa.Plate("hardwood_floor")
    wood = pa.MATERIALS["wood"]
    stiffness = wood["E"] * .02**3 / (12*(1-wood["nu"]**2))
    exact = np.pi/2 * np.sqrt(stiffness/(750*.02)) * (1/1.2**2 + 1/.9**2)
    mass = 7850*4/3*np.pi*.01**3
    pulse = pa.impact(.2, .0015, .01, fs, fs, [lambda w: np.ones(len(w))])
    measured = float(pulse.sum()/fs)
    fundamental = float(plate.w[0]/(2*np.pi))
    if abs(measured - .2) > 1e-5 or not np.isclose(fundamental, exact, atol=1.e-9, rtol=0):
        raise ValueError("Plate or impulse differs from the analytical result")
    return dict(spheres=spheres, floor=dict(first_hz=fundamental, analytic_hz=float(exact),
                radiating_modes=len(plate.w)), room=check_room(fs, plate), sample_rate_hz=fs,
                hertz_steel_on_steel_us=1e6 * pa.hertz_tau(mass, .01, "steel", "steel", 1.),
                hertz_rubber_on_wood_ms=1e3 * pa.hertz_tau(.07, .025, "rubber", "wood", 3.),
                impulse_Ns=measured, peak_time_ms=float(1e3*np.argmax(pulse)/fs))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, help="Optional fresh JSON outside the checkout")
    args = p.parse_args()
    if args.out and (args.out.resolve().is_relative_to(ROOT) or args.out.suffix != ".json" or args.out.exists()):
        p.error("Use a fresh external JSON path")
    if Path(pa.CACHE).resolve().is_relative_to(ROOT):
        p.error("Set SW_OUT outside the checkout for the eigenmode cache")
    data = json.dumps(evaluate(), indent=2, allow_nan=False)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("x") as stream:
            stream.write(data + "\n")
    print(data)


if __name__ == "__main__":
    main()
