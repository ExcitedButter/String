"""Summarize FEM step costs and solver flags from a completed task, including checkpoint branches."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import statistics

ROOT = Path(__file__).resolve().parents[3]


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def summary(latencies, duration):
    if not latencies or not (duration > 0 and math.isfinite(duration)):
        raise ValueError("No timed integration steps")
    cost = math.fsum(latencies) / 1e3
    return dict(steps=len(latencies), simulated_s=duration, measured_step_s=cost, rtf=duration/cost,
                mean_ms=statistics.mean(latencies), median_ms=statistics.median(latencies),
                p99_ms=sorted(latencies)[math.ceil(.99*len(latencies))-1], max_ms=max(latencies))


def sequence(folder, base):
    """Accumulate each segment once. A restart is charged only for steps performed here."""
    segments = sorted(folder.glob("stats_seg*.csv"), key=lambda p: int(p.stem[9:]))
    if segments:
        if (folder / "stats.csv").exists():
            raise ValueError(f"Unfinished segment in {folder}")
        files = [(p, folder.parent / ("seg_" + p.stem[9:] + ".json")) for p in segments]
        if {cfg for _, cfg in files} != set(folder.parent.glob("seg_[0-9]*.json")):
            raise ValueError(f"Segment configurations and timers disagree in {folder}")
    else:
        files = [(folder / "stats.csv", folder / "resolved_config.json")]
    latency, sources = [], []
    start = end = dt = penetration = None
    peak, memory = 0., 0.
    counters = dict(hit_cap=0, prescribed_hits=0, inversion_limited=0, stall_adaptations=0)
    for table, cfg in files:
        for p in (table, cfg):
            if not p.is_file() or not p.resolve().is_relative_to(base):
                raise ValueError(f"Expected a local log or configuration {p}")
        meta = json.loads(cfg.read_text())
        sim = meta["simulation"]
        offset = int((sim.get("restart") or {}).get("step", 0))
        enabled = bool(meta.get("logging", {}).get("debug_check_penetration", False))
        if start is None:
            start = end = offset
            dt = float(sim["dt"])
            penetration = enabled
        if (dt != sim["dt"] or enabled != penetration or offset != end or offset < 0
                or sim["frames"] <= offset or dt <= 0 or not math.isfinite(dt)):
            raise ValueError(f"Inconsistent segment start, duration or clock at {cfg}")
        with table.open(newline="") as src:
            reader = csv.DictReader(src)
            for row in reader:
                if (int(row["frame"]) != end or not all(math.isfinite(float(v)) for v in row.values())
                        or float(row["time_ms"]) <= 0):
                    raise ValueError(f"Missing or invalid step {end} in {table}")
                end += 1
                latency.append(float(row["time_ms"]))
                memory = max(memory, float(row["gpu_mem_mb"]))
                peak = max(peak, float(row["max_penetration"]))
                for name in counters:
                    counters[name] += int(float(row[name]) > 0)
        if end != sim["frames"]:
            raise ValueError(f"Step count differs from {cfg}")
        sources.append(dict(file=table.name, sha256=digest(table), config_sha256=digest(cfg)))
    data = dict(path=str(folder.relative_to(base)), first_step=start, end_exclusive=end, dt_s=dt,
                step_counts=counters, logged_gpu_mem_mb=memory, checked_penetration=penetration,
                peak_logged_penetration_m=peak if penetration else None,
                over_step_budget=sum(x > 1000*dt for x in latency), sources=sources)
    data.update(summary(latency, len(latency)*dt))
    return data, latency


def report(base):
    base = base.resolve()
    receipt = json.loads((base / "receipt.json").read_text())
    if (receipt["status"] != "completed" or receipt["preparation"] or receipt["profile"] != "fem"
            or any(step["returncode"] != 0 for step in receipt["steps"])):
        raise ValueError("Expected a completed FEM simulation")
    folders = {p.parent for p in base.rglob("stats.csv")} | {p.parent for p in base.rglob("stats_seg*.csv")}
    if not folders:
        raise ValueError("No recorded FEM timing rows")
    data, latency = [], []
    for folder in sorted(folders):
        item, times = sequence(folder, base)
        data.append(item)
        latency.extend(times)
    totals = summary(latency, math.fsum(d["simulated_s"] for d in data))
    totals["over_step_budget"] = sum(d["over_step_budget"] for d in data)
    totals["step_counts"] = {k: sum(d["step_counts"][k] for d in data) for k in data[0]["step_counts"]}
    return dict(task=receipt["task"], variant=receipt["variant"], build=receipt["build"],
                elapsed_task_s=receipt["elapsed_seconds"], receipt_sha256=digest(base / "receipt.json"),
                combined=totals, sequences=data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trial", type=Path, help="External task directory containing receipt.json")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.out.resolve().is_relative_to(ROOT) or args.out.exists() or args.out.suffix != ".json":
        parser.error("Use a new JSON file outside the repository")
    result = report(args.trial)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x") as stream:
        json.dump(result, stream, allow_nan=False, indent=2)
        stream.write("\n")
    print(result["combined"])


if __name__ == "__main__":
    main()
