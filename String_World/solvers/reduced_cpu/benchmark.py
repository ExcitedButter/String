#!/usr/bin/env python3
"""Time the live integrators, optionally pacing them against a wall clock."""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import platform
import statistics
import subprocess
import time

if __package__:
    from .realtime import GEOMETRIES, MECHANICS, MODES, World, outside, preset, source_id
else:
    from realtime import GEOMETRIES, MECHANICS, MODES, World, outside, preset, source_id


def quantile(times, fraction):
    return sorted(times)[math.ceil(fraction*len(times))-1]


def time_run(config, modes, seconds, paced=False):
    hz = config["hz"]
    ticks = max(1, round(seconds*hz))
    budget = 1. / hz
    latencies, responses = [], []
    # Prime code and data caches in a separate world. Start each measured
    # run before the first collision so all transients count.
    with World(config, modes) as warmup:
        for _ in range(min(hz, 15)):
            warmup.step()
    with World(config, modes) as world:
        start = time.perf_counter()
        for i in range(ticks):
            release = start+i*budget
            if paced:
                delay = release-time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
            t0 = time.perf_counter()
            final = world.step()
            t1 = time.perf_counter()
            latencies.append(t1-t0)
            responses.append(t1-release if paced else t1-t0)
        wall = time.perf_counter()-start
        if abs(final["time_s"]-ticks*budget) > 1e-8:
            raise RuntimeError("Broken simulation clock")
        if "audio" in modes and final["audio_samples"] != ticks * (world.sample_rate // hz):
            raise RuntimeError("Dropped audio samples")
        if min(final.get("min_volume_ratio", 1), final.get("solid_min_volume_ratio", 1)) <= 0:
            raise RuntimeError("Inverted element. Increase soft iterations or frequency")
        if max(final.get("pin_error_m", 0), final.get("solid_pin_error_m", 0)) > 1e-10:
            raise RuntimeError("Pin moved away from its constraint")
        if (max(final.get("peak_strain", 0), final.get("solid_peak_strain", 0)) > .25
                or final.get("peak_compression", 0) > .35):
            raise RuntimeError("Large strain or compression in this test case. Retune")
    rtf = final["time_s"]/wall
    compute_rtf = final["time_s"]/sum(latencies)
    misses = sum(t > budget for t in responses)
    p99 = quantile(responses, .99)
    return dict(
        frames=ticks, simulated_s=final["time_s"], wall_s=wall,
        rtf=rtf, compute_rtf=compute_rtf, budget_ms=budget*1000,
        compute_p99_ms=quantile(latencies, .99)*1000,
        p50_ms=statistics.median(responses)*1000, p95_ms=quantile(responses, .95)*1000,
        p99_ms=p99*1000, max_ms=max(responses)*1000, misses=misses,
        sustained=(compute_rtf if paced else rtf) >= 1 and p99 <= budget,
        headroom=(compute_rtf if paced else rtf) >= 1.25 and p99 <= .8*budget and misses==0,
        state=final)


def describe_host():
    cpu = platform.processor()
    info = Path("/proc/cpuinfo")
    if info.is_file():
        cpu = next((s.partition(":")[-1].strip() for s in info.read_text().splitlines()
                    if s.startswith("model name")), cpu)
    return dict(cpu=cpu, machine=platform.machine(), os=platform.system(),
                compiler=subprocess.check_output([os.environ.get("CXX", "c++"), "--version"],
                                                 text=True).splitlines()[0],
                python=platform.python_version(), source_sha256=source_id(),
                threads=1, gpu=False, render=False)


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--preset", default="balanced", help="fast, balanced, fine or a JSON path")
    p.add_argument("--mode", choices=("all", "four", "matrix", *MODES), default="all",
                   help="matrix measures each mode, the four original modes and the full six-mode scene")
    p.add_argument("--geometry", choices=GEOMETRIES, help="override the soft geometry")
    p.add_argument("--seconds", default=10., type=float, help="simulated duration per run")
    p.add_argument("--repeat", default=3, type=int)
    p.add_argument("--pace", action="store_true", help="measure completion from scheduled release")
    p.add_argument("--tune", action="store_true",
                   help="test all stock presets and require 20%% spare time with no missed deadline")
    p.add_argument("--out", type=outside, help="write the complete JSON report outside the checkout")
    p.add_argument("--strict", action="store_true", help="fail on any overrun")
    args = p.parse_args(argv)
    if not (0 < args.seconds <= 3600 and 1 <= args.repeat <= 100):
        p.error("Choose a positive duration up to one hour and 1 to 100 repetitions")
    if args.tune and (args.preset != "balanced" or args.mode != "all" or args.seconds < 2):
        p.error("Use --tune with all modes, stock presets and at least 2 seconds")
    opts = ("fine", "balanced", "fast") if args.tune else (args.preset,)
    modes = (*MODES, "four", "all") if args.mode == "matrix" else (args.mode,)
    result = dict(host=describe_host(), paced=args.pace, measurements=[])
    failed = False
    print("preset      modes     median RTF   compute RTF   worst p99 ms    max ms    over budget")
    for opt in opts:
        cfg = preset(opt)
        if args.geometry:
            cfg["soft"]["geometry"] = args.geometry
        for label in modes:
            enabled = {"all": MODES, "four": MECHANICS, "audio": ("rigid", "audio")}.get(label, (label,))
            runs = [time_run(cfg, enabled, args.seconds, args.pace) for _ in range(args.repeat)]
            rtf = statistics.median(row["rtf"] for row in runs)
            speed = statistics.median(row["compute_rtf"] for row in runs)
            worst = max(row["p99_ms"] for row in runs)
            peak = max(row["max_ms"] for row in runs)
            misses = sum(row["misses"] for row in runs)
            frames = sum(row["frames"] for row in runs)
            margin = frames >= 120 and all(row["headroom"] for row in runs)
            print(f"{Path(opt).stem:11} {label:8} {rtf:11.2f} {speed:13.2f} {worst:14.3f} "
                  f"{peak:9.3f} {misses:7}/{frames}", flush=True)
            record = dict(preset=Path(opt).stem, modes=enabled, config=cfg, runs=runs,
                          median_rtf=rtf, worst_p99_ms=worst, misses=misses,
                          has_headroom=margin)
            result["measurements"].append(record)
            if args.strict and (misses or not all(row["sustained"] for row in runs)):
                failed = True
    if args.tune:
        selected = next((m for m in result["measurements"] if m["has_headroom"]), None)
        result["selected"] = selected["config"] if selected else None
        print("Suggested profile", selected["preset"] if selected else "none passed the margin")
        failed |= selected is None
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
