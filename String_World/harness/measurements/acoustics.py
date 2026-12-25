"""Measure a one-second floor impact and two-ear propagation without writing sound."""
import argparse
import hashlib
from importlib.metadata import version
import json
import os
from pathlib import Path
import platform
from time import perf_counter

import numpy as np

from String_World.sensors.audio import binaural, physaudio as pa


def statistics(milliseconds):
    values = np.asarray(milliseconds)
    if not len(values) or not np.isfinite(values).all() or np.min(values) <= 0:
        raise ValueError("Invalid timings")
    return dict(median_ms=float(np.median(values)), max_ms=float(values.max()), samples_ms=milliseconds)


def measured(fn, values):
    start = perf_counter()
    out = fn()
    values.append(1000 * (perf_counter() - start))
    if not np.isfinite(out).all() or not np.any(out):
        raise ValueError("Missing or nonfinite audio response")
    return out


def trial(repeat):
    fs = 48000
    plate = pa.Plate("hardwood_floor")
    point = np.array([.5, 1., 0.])
    head = np.array([0., 0., 1.4])
    distance = float(np.linalg.norm(point - head))
    direction = (point - head) / distance
    ears = np.array([[-1., 0., 0.], [1., 0., 0.]])
    pulse = pa.impact(.2, .0015, .010, fs, fs, [lambda w: np.ones_like(w)])
    impulse = pulse.sum()/fs
    if abs(impulse-.2) > 1.e-5 or abs(plate.w[0]/(2*np.pi)-69.2) > .1:
        raise ValueError("Incorrect test pulse or floor mode")
    # Each repetition uses an empty in-memory room cache at the same source.
    # Warm up FFT, BLAS and the ray tracer once, before measuring any stage.
    times = {key: [] for key in ("source", "direct", "new_room_response", "cached_convolution")}
    levels = []
    first_peak = []
    for iteration in range(repeat+1):
        room = pa.Room(fs)
        t = times if iteration else {k: [] for k in times}
        source = measured(lambda: pa.impact(.2, .0015, .010, fs, fs, [lambda w: plate.H(w, (.4, .4))]),
                          t["source"])
        direct = measured(lambda: np.stack([binaural.ear_filter(source, direction, distance, e, fs)[0]
                                            for e in ears]), t["direct"])
        response = measured(lambda: room.rir(point), t["new_room_response"])
        if room.rir(point) is not response:
            raise ValueError("Expected an existing response for the fixed source")
        reflected = measured(lambda: room.reverb(source, point, fs, on_floor=True), t["cached_convolution"])
        if direct.shape != (2, fs) or reflected.shape != (2, fs):
            raise ValueError("The measured signals must be one second in stereo")
        peaks = np.argmax(np.abs(direct), axis=1)
        if peaks[0] <= peaks[1]:
            raise ValueError("Right-side impact must reach the right ear first")
        if iteration:
            levels.append(float(10*np.log10(np.sum(direct**2) / np.sum(reflected**2))))
            first_peak.append(int(peaks[0] - peaks[1]))
    fixed = np.sum([times[k] for k in ("source", "direct", "cached_convolution")], axis=0)
    new = fixed + np.array(times["new_room_response"])
    return dict(samples=fs, sample_rate_hz=fs, repeats=repeat, warmups=1, seed=room.seed,
                stage_times={k: statistics(v) for k, v in times.items()},
                fixed_response=statistics(fixed.tolist()), new_response=statistics(new.tolist()),
                fixed_response_rtf=float(1000/np.median(fixed)), new_response_rtf=float(1000/np.median(new)),
                fixed_over_one_second=int((fixed > 1000).sum()), new_over_one_second=int((new > 1000).sum()),
                direct_peak_lead_samples=first_peak, direct_to_reverberant_db=levels,
                input_impulse_Ns=float(impulse), floor_first_mode_hz=float(plate.w[0]/(2*np.pi)),
                radiating_plate_modes=len(plate.w))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--repeat", type=int, default=9)
    args = p.parse_args()
    if (args.repeat < 1 or args.out.exists() or args.out.suffix != ".json"
            or args.out.resolve().is_relative_to(Path(__file__).resolve().parents[3])):
        p.error("Use at least one repetition and a fresh external JSON file")
    result = trial(args.repeat)
    result.update(python=platform.python_version(), dependencies={
        k: version(k) for k in ("numpy", "scipy", "pyroomacoustics")},
        threads={k: os.environ.get(k) for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS")},
        sources={p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                 for p in map(Path, (pa.__file__, binaural.__file__, __file__))})
    args.out.parent.mkdir(exist_ok=True, parents=True)
    with args.out.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print({k: v for k, v in result.items() if k.endswith(("rtf", "one_second"))})


if __name__ == "__main__":
    main()
