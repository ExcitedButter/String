"""Compare timed binaural cues, box energy and isolated harp notes on CPU."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import wave

import numpy as np

TASKS = Path(__file__).resolve().parent
sys.path.insert(0, str(TASKS.parent))
from String_World.harness.measurements.arrival import arrival
from String_World.harness.measurements.pitch import band_peak_hz

DIRECTIONS = {"selfdrop": 9, "tabledrop": 9, "clutter": 6, "basketball": 7}
CASES = (*DIRECTIONS, "shakebox", "harp")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_sound(path, channels):
    with wave.open(str(path), "rb") as src:
        require(src.getframerate() == 48000 and src.getnchannels() == channels
                and src.getsampwidth() == 2 and src.getcomptype() == "NONE",
                f"{path.name}: expected 48 kHz, 16-bit PCM, {channels} channel(s)")
        frames = src.getnframes()
        y = np.frombuffer(src.readframes(frames), "<i2")
        require(frames > 0 and y.size == frames*channels and np.any(y),
                f"{path.name}: missing, silent or truncated samples")
    return y.reshape(frames, channels)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def sample_errors(original, actual):
    """Keep clock differences visible. Do not align, normalize or trim waveforms."""
    result = dict(reference_frames=len(original), frames=len(actual))
    if original.shape != actual.shape:
        return result
    delta = actual.astype(float) - original
    result.update(different_samples=int(np.count_nonzero(delta)),
                  peak_error_lsb=int(np.max(abs(delta))),
                  rms_error_lsb=float(np.sqrt(np.mean(delta**2))))
    return result


def lateral(delay_ms):
    if abs(delay_ms) < .15:
        return "middle"
    return "right" if delay_ms > 0 else "left"


def locate(task, clip, samples):
    # Use frozen event times only. Check the directions and delays separately.
    if task == "basketball":
        times = clip["bounce_times_s"]
        expected = [clip["itd_ms_right_ear_leads"]]
    elif task == "clutter":
        events = sorted(clip["accidents"], key=lambda item: item["first_impact_s"])
        times = [e["first_impact_s"] for e in events]
        expected = [e["itd_ms_right_ear_leads"] for e in events]
    else:
        times = [e["t"] for e in clip["impacts"]]
        expected = [e["itd_ms_right_ear_leads"] for e in clip["impacts"]]
    require(times and all(b > a for a, b in zip(times, times[1:])), "Invalid impact times")
    measured = [arrival(samples, 48000, t) for t in times]
    delays = np.array([m["delay_ms"] for m in measured])
    if task == "basketball":
        # The basketball record reports one mean delay per listener.
        delays = np.array([delays.mean()])
        bearing = math.sin(math.radians(clip["azimuth_deg"]))
        side = "middle" if abs(bearing) < 1e-6 else ("left" if bearing < 0 else "right")
        answer = lateral(delays[0]) == side
    elif task == "clutter":
        # These three fixed sources occupy distinct lateral sectors.
        order = ["far" if lateral(d) == "middle" else lateral(d) for d in delays]
        answer = order == clip["order"] and order[-1] == clip["answer_latest"]
    else:
        condition = clip["condition"]
        answer = lateral(delays[-1]) == ("middle" if condition in {"back", "under"} else condition)
    error = float(np.abs(delays - expected).max())
    worst = max(m["residual"] for m in measured)
    return {"events": measured, "comparisons": len(expected), "max_error_ms": error,
            "max_residual": worst, "lateral_match": answer,
            "passed": answer and error <= .05 and worst <= .05}


def plucks(directory, read):
    data = TASKS.parent / "String_World/solvers/FEM/asset/harp/harp_strings.json"
    items = json.loads(data.read_text())["strings"]
    require(len(items) == 47, "Expected 47 harp strings")
    for item in items:
        name, nominal = item["name"], item["f0"]
        path = directory / f"av_pluck_{name}.wav"
        y = read(path, 1)[:, 0]
        # Approximate half a semitone either side. The local maximum is
        # a property of the recorded sound after the soundboard response.
        peak = band_peak_hz(y, 48000, nominal, nominal*(2**(1/24)-1), fft_size=1 << 21)
        yield {"note": name, "nominal_hz": nominal, "peak_hz": peak,
               "offset_cents": 1200*math.log2(peak/nominal)}


def audit(task, run=None, physical=False):
    if physical and task == "harp":
        raise ValueError("The harp does not use the optional impact and room model")
    folder = Path("basketball/audio" if task == "basketball" else task) / ("out_phys" if physical else "out")
    reference = TASKS / ("Olympics" if task == "basketball" else "daily_life") / folder
    folder = (run / folder) if run is not None else reference
    hashes = {}

    def read(path, channels):
        require(path.name not in hashes, "Repeated sound")
        source = reference / path.name
        value = digest(path)
        hashes[path.name] = {"sha256": value}
        samples = read_sound(path, channels)
        if run is not None:
            if path.samefile(source):
                raise ValueError("Compare independently generated sound with the archive")
            hashes[path.name]["identical"] = value == digest(source)
            hashes[path.name].update(sample_errors(read_sound(source, channels), samples))
        return samples

    result = {"files": hashes}
    if task in DIRECTIONS:
        labels = "bb_labels.json" if task == "basketball" else "labels.json"
        frozen = json.loads((reference / labels).read_text())
        clips = frozen["clips"]
        require(len(clips) == DIRECTIONS[task], f"Incomplete {task} labels")
        if run is not None:
            fresh = json.loads((folder / labels).read_text())
            result["labels_identical"] = digest(reference / labels) == digest(folder / labels)
            result["event_records_equal"] = frozen["clips"] == fresh["clips"]
        rows = {}
        for clip in clips:
            name = clip["file"]
            require(Path(name).name == name and name.endswith(".wav"), "Invalid recording name")
            rows[name] = locate(task, clip, read(folder / name, 2))
        result.update(clips=rows, passed=all(row["passed"] for row in rows.values()))
    elif task == "shakebox":
        energy, impulses = {}, {}
        same_events = True
        for kind in ("fixed", "loose"):
            name = f"shake_{kind}_sound.json"
            data = json.loads((folder / name).read_text())
            require(data["mode"] == kind and data["n_events"] == len(data["events"]),
                    f"{name}: mode or event count disagrees")
            require(math.isfinite(data["gain"]) and data["gain"] > 0
                    and math.isfinite(data["noise_db"]), f"{name}: invalid gain or noise floor")
            impulses[kind] = {k: data[k] for k in ("n_events", "gain", "noise_db", "impulse_sum_Ns")}
            if run is not None:
                same_events &= data["events"] == json.loads((reference / name).read_text())["events"]
            y = read(folder / f"shake_{kind}.wav", 2)
            energy[kind] = float(np.mean((y.astype(float)/32768)**2))
        ratio = 10*math.log10(energy["loose"]/energy["fixed"])
        calibrated = all(impulses["loose"][k] == impulses["fixed"][k] for k in ("gain", "noise_db"))
        separated = impulses["loose"]["n_events"] > 0 and impulses["fixed"]["n_events"] == 0
        result.update(loose_over_fixed_db=ratio, matched_gain_and_noise=calibrated,
                      impact_counts_separate=separated, impacts=impulses,
                      passed=calibrated and separated and ratio > 0)
        if run is not None:
            result["event_records_equal"] = same_events
    elif task == "harp":
        notes = list(plucks(folder, read))
        offsets = [abs(r["offset_cents"]) for r in notes]
        result.update(plucks=notes, median_abs_cents=float(np.median(offsets)),
                      max_abs_cents=max(offsets), within_10_cents=sum(v <= 10 for v in offsets),
                      passed=all(v <= 10 for v in offsets))
    else:
        raise ValueError(task)
    if run is not None:
        result["identical"] = sum(r["identical"] for r in hashes.values())
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=CASES)
    parser.add_argument("--physical", action="store_true", help="Check the five optional out_phys sets")
    parser.add_argument("--run", type=Path, help="Fresh task run root containing <task>/out or out_phys")
    parser.add_argument("--out", type=Path, help="New JSON report outside the checkout")
    parser.add_argument("--strict", action="store_true", help="Fail on any signal check")
    parser.add_argument("--require-identical", action="store_true", help="Require byte-identical WAVs")
    parser.add_argument("--require-events", action="store_true", help="Require the original clips or box events")
    args = parser.parse_args()
    if args.run is not None and not args.task:
        parser.error("--run requires one --task")
    if args.require_identical and not args.run:
        parser.error("--require-identical needs a fresh --run")
    if args.require_events and (not args.run or args.task == "harp"):
        parser.error("--require-events needs a fresh impact task run")
    if args.physical and args.task == "harp":
        parser.error("--physical is for the impact and room scenes")
    if args.out and args.out.resolve().is_relative_to(TASKS.parent):
        parser.error("Keep new reports outside the repository")
    ok = True
    report = {"source": "run" if args.run else "archive",
              "folder": "out_phys" if args.physical else "out", "tasks": {}}
    names = [name for name in CASES if not args.physical or name != "harp"]
    for name in [args.task] if args.task else names:
        row = audit(name, args.run, args.physical)
        report["tasks"][name] = row
        n = len(row["files"])
        same = row.get("identical")
        if "clips" in row:
            clips = list(row["clips"].values())
            detail = (f"{sum(len(c['events']) for c in clips)} impacts, "
                      f"max delay error {max(c['max_error_ms'] for c in clips):.5f} ms")
        elif name == "harp":
            detail = f"{row['within_10_cents']}/{n} within 10 cents, max {row['max_abs_cents']:.2f}"
        else:
            detail = f"loose/fixed {row['loose_over_fixed_db']:.2f} dB"
        print(name, "PASS" if row["passed"] else "REVIEW", detail,
              f"({same}/{n} identical)" if args.run else "")
        ok &= (not args.strict or row["passed"]) and (not args.require_identical or same == n)
        if args.require_events:
            print("  Event records", "MATCH" if row["event_records_equal"] else "DIFFER")
            ok &= row["event_records_equal"]
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("x") as dst:
            json.dump(report, dst, indent=2, allow_nan=False)
            dst.write("\n")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
