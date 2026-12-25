"""Verify an unmodified FEM scene, its complete time history and saved geometry."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics
import re

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
FEM = ROOT / "String_World/solvers/FEM"


def inputs(config):
    data = json.loads(config.read_text())
    sim = data["simulation"]
    files = sorted(set(re.findall(r'"([^" ]+\.(?:npy|obj|json))"', json.dumps(data))))
    shapes = {}
    for relative in files:
        asset = (FEM / "asset" / relative).resolve()
        if not asset.is_relative_to(FEM / "asset") or not asset.is_file() or asset.stat().st_size == 0:
            raise ValueError(f"Missing or invalid FEM asset {relative}")
        if asset.suffix == ".npy":
            a = np.load(asset, mmap_mode="r", allow_pickle=False)
            if not a.size or not np.isfinite(a).all():
                raise ValueError(f"Bad keyframe data in {relative}")
            shapes[relative] = list(a.shape)
    strings = data.get("strings", {}).get("file")
    return dict(config=config.name, sha256=hashlib.sha256(config.read_bytes()).hexdigest(),
                steps=sim["frames"], dt_s=sim["dt"], save_every=sim["save_every"],
                penetration_check_enabled=data.get("logging", {}).get("debug_check_penetration", False),
                bodies=len(data.get("bodies", [])), assets=len(files), keyframes=shapes,
                strings=len(json.loads((FEM / "asset" / strings).read_text())["strings"]) if strings else 0)


def measure(run, spec):
    latencies, peak, caps, hits = [], 0., 0, 0
    prescribed_hits = 0
    inversion_limited_steps = 0
    with (run / "stats.csv").open(newline="") as rows:
        for i, record in enumerate(csv.DictReader(rows)):
            if int(record["frame"]) != i or not all(math.isfinite(float(x)) for x in record.values()):
                raise ValueError(f"Missing or invalid step {i}")
            cost = float(record["time_ms"])
            if cost <= 0:
                raise ValueError(f"Invalid duration of step {i}")
            latencies.append(cost)
            peak = max(peak, float(record["max_penetration"]))
            caps += int(record["hit_cap"])
            prescribed_hits += int(record["prescribed_hits"])
            inversion_limited_steps += int(int(record["inversion_limited"]) > 0)
            hits += int(float(record["strings_contact"] if spec["strings"] else record["kept"]) > 0)
    if len(latencies) != spec["steps"] or not hits:
        raise ValueError("Incomplete run or no contact")
    shapes = {}
    for prefix in (["x", "strings"] if spec["strings"] else ["x"]):
        expected = set(range(0, spec["steps"] + 1, spec["save_every"]))
        paths = {int(p.stem.split("_")[-1]): p for p in run.glob(prefix + "_*.npy")}
        if set(paths) != expected:
            raise ValueError(f"Missing or unexpected {prefix} frames")
        for index, file in paths.items():
            points = np.load(file, mmap_mode="r", allow_pickle=False)
            if (not points.size or not np.isfinite(points).all()
                    or shapes.setdefault(prefix, points.shape) != points.shape):
                raise ValueError(f"Invalid {prefix} array at step {index}")
    duration = len(latencies) * spec["dt_s"]
    elapsed = sum(latencies) / 1000
    return dict(steps=len(latencies), contact_steps=hits, capped_steps=caps,
                prescribed_hits=prescribed_hits, inversion_limited_steps=inversion_limited_steps,
                shapes=shapes, snapshots=len(expected), simulated_s=duration,
                step_time_s=elapsed, mean_ms=statistics.mean(latencies),
                p99_ms=sorted(latencies)[math.ceil(.99 * len(latencies)) - 1],
                max_ms=max(latencies), over_step_budget=sum(ms > spec["dt_s"] * 1000 for ms in latencies),
                penetration_check_enabled=spec["penetration_check_enabled"],
                peak_logged_penetration_m=peak if spec["penetration_check_enabled"] else None,
                rtf=duration / elapsed)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("--run", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.out.resolve().is_relative_to(ROOT):
        parser.error("Use an external output")
    spec = inputs(args.config)
    result = measure(args.run, spec) if args.run else spec
    args.out.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
