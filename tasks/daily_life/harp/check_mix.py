"""Measure the published harp cue against the feature's existing stereo mix."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import wave

import numpy as np
from scipy.signal import correlate

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT))
from tasks.check_feature import CUTS, EDITIONS, harp_clock
from tasks.daily_life.harp.check_insert import rises

FIRST, LENGTH, _ = CUTS["harp"]
SAMPLES = 1600  # 48 kHz at 30 fps
SIZE = SAMPLES * LENGTH


def attacks(track):
    with np.load(track, allow_pickle=False) as data:
        starts, labels = data["string_first"], data["string_names"].tolist()
        points = data["position_m"]
    if (points.shape != (1128, 7401, 3) or len(labels) != 47 or starts.shape != (47,)
            or not np.isfinite(points).all()):
        raise ValueError("Need the full 50 Hz harp trajectory")
    distance = np.linalg.norm(points - points[0].astype(float), axis=2)
    peaks = np.maximum.reduceat(distance, starts, axis=1) * 1000
    return [(frame, labels[j]) for frame, j, _ in rises(peaks, 2.5, 1.5)]


def reference(wav, pulls):
    """Evaluate the 48 kHz source at the edit's note boundaries, without time-stretching notes."""
    key = json.loads((HERE / "observations.json").read_text())["audio_sha256"]
    if hashlib.sha256(wav.read_bytes()).hexdigest() != key:
        raise ValueError("Use the original mono harp recording")
    with wave.open(str(wav), "rb") as audio:
        if (audio.getframerate(), audio.getnchannels(), audio.getsampwidth()) != (48000, 1, 2):
            raise ValueError("Expected 48 kHz mono PCM")
        samples = np.frombuffer(audio.readframes(audio.getnframes()), dtype="<i2")
    signal = np.zeros(SIZE)
    norm = np.zeros(SIZE)
    events = []
    previous = 1
    for first, stop, base in [(0, 83, 379.), (83, 196, 312.33), (196, 344, 312.33), (344, LENGTH, 312.33)]:
        frames = np.arange(first, stop+1)
        time = base + (harp_clock(frames) - round(float(harp_clock(first)))) * 50/30
        cuts = []
        for state, note in pulls:
            if time[0] <= state < time[-1]:
                frame = float(np.interp(state, time, frames))
                attack = round(frame * SAMPLES)
                cuts.append((attack, state * 960))
                events.append(dict(note=note, state=state, feature_frame=frame+FIRST, cue_sample=attack))
        if not cuts or cuts[0][0] > SAMPLES*1.25:
            cuts.insert(0, (first*SAMPLES, round(base*960)))
        left = first*SAMPLES
        for j, (start, index) in enumerate(cuts):
            right = (start+cuts[j+1][0])//2 if j+1 < len(cuts) else stop*SAMPLES
            width = min(1680, max(300, (right-left)//6))
            t = np.arange(max(0, left-previous), min(SIZE, right+width))
            attack = np.clip((t-left+previous)/(2*previous), 0, 1) if left else 1.
            release = np.clip((right+width-t)/(2*width), 0, 1) if right < SIZE else 1.
            weight = np.sin(attack*np.pi/2) * np.sin(release*np.pi/2)
            source = index + t - start
            if (source < 0).any() or (source >= len(samples)).any():
                raise ValueError("Cue extends beyond its recording")
            signal[t] += samples[source]*weight
            norm[t] += weight**2
            previous, left = width, right
    if not .45 < norm.min() <= norm.max() < 1.5 or len(events) != 55:
        raise ValueError("Unexpected transitions or number of plucks")
    signal /= np.sqrt(norm)
    t = np.arange(SIZE)
    fade = np.sin(np.clip(t/17088, 0, 1)*np.pi/2)**2 * np.sin(np.clip((SIZE-t)/21200, 0, 1)*np.pi/2)**2
    return .54 * signal / abs(signal).max() * fade, events


def mixture(film):
    with film.open("rb") as f:
        key = hashlib.file_digest(f, "sha256").hexdigest()
    if key not in EDITIONS:
        raise ValueError("Unknown feature edition")
    start = FIRST*SAMPLES
    cmd = ["ffmpeg", "-v", "error", "-nostdin", "-threads", "1", "-i", str(film.resolve()),
           "-map", "0:a:0", "-af", f"atrim=start_sample={start}:end_sample={start+SIZE}",
           "-ac", "2", "-ar", "48000", "-f", "f64le", "pipe:1"]
    stereo = np.frombuffer(subprocess.check_output(cmd), dtype="<f8")
    if stereo.size != SIZE*2 or not np.isfinite(stereo).all():
        raise ValueError("Incomplete feature audio")
    return key, stereo.reshape(-1, 2)


def similarity(reference, observed):
    """Report alignment and least-squares gain. The residual also contains the score."""
    x, y = reference - reference.mean(), observed - observed.mean()
    scale = np.linalg.norm(x)*np.linalg.norm(y)
    if not np.isfinite(scale) or scale == 0 or x.shape != y.shape or x.ndim != 1:
        raise ValueError("Expected two finite, nonconstant traces of the same length")
    middle = len(x)-1
    radius = min(48000, middle)
    score = correlate(y, x, method="fft")[middle-radius:middle+radius+1] / scale
    offset = int(np.argmax(score))-radius
    gain = float(y @ x / (x @ x))
    return dict(aligned=float(score[radius]), peak=float(score[offset+radius]),
                peak_lag_samples=offset, fit_gain=gain,
                residual_rms=float(np.sqrt(np.mean((y-gain*x)**2))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", type=Path, help="Full harp trajectory.npz")
    parser.add_argument("--records-root", type=Path, required=True)
    parser.add_argument("--feature", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.out.resolve().is_relative_to(ROOT) or args.out.exists():
        parser.error("Choose a new JSON file outside the checkout")
    pulls = attacks(args.trajectory)
    cue, events = reference(args.records_root / "仿真记录/harp_play.wav", pulls)
    key, stereo = mixture(args.feature)
    report = dict(edition=EDITIONS[key][0], sha256=key, first_frame=FIRST, frames=LENGTH,
                  sample_rate=48000, sample_count=SIZE, recorded_pulls=len(pulls), events=events,
                  channels={name: similarity(cue, y) for name, y in
                            zip(("left", "right", "mid"), (*stereo.T, stereo.mean(axis=1)), strict=True)})
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x") as out:
        json.dump(report, out, allow_nan=False, indent=2)
        out.write("\n")
    print(len(events), "events", report["channels"]["mid"])


if __name__ == "__main__":
    main()
