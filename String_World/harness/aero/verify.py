"""Check coupled time integration independently of the throw and glide tests."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

ROOT = Path(__file__).resolve().parents[3]
PHASES = ("shell_ms", "air_ms", "robin_ms", "commit_ms")
BALANCE = ("dv", "mom_err_bound", "leak_sum_m3", "poisson_resid_max")


def convergence(config):
    """Return a monitor when the coupled residual test is enabled."""
    cfg = config.get("coupling", {})
    if "eps_a" not in cfg or "eps_r" not in cfg:
        return None
    a, r = float(cfg["eps_a"]), float(cfg["eps_r"])
    if not (math.isfinite(a) and math.isfinite(r) and min(a, r) >= 0):
        raise ValueError("Nonfinite or negative coupling tolerance")
    if a + r == 0:
        return None
    return dict(eps_a_m_s=a, eps_r=r, primal_exceeded=0, dual_exceeded=0,
                either_exceeded=0, cap_disagreements=0, momentum_bound_exceeded=0,
                peak_momentum_fraction=None, peak_primal_ratio=None, peak_dual_ratio=None,
                max_poisson_residual=0., peak_pocket_imbalance_m3=0.)


def observe(monitor, step):
    """Recompute the stop decision independently of the capped flag."""
    if any(step[k] < 0 for k in ("r_p", "r_d", "mom_err", *BALANCE)):
        raise ValueError("Residual and impulse norms must be nonnegative")
    limit = monitor["eps_a_m_s"] + monitor["eps_r"] * step["dv"]
    primal, dual = step["r_p"] > limit, step["r_d"] > limit
    failed = primal or dual
    monitor["primal_exceeded"] += int(primal)
    monitor["dual_exceeded"] += int(dual)
    monitor["either_exceeded"] += int(failed)
    monitor["cap_disagreements"] += int(failed != bool(step["capped"]))
    monitor["momentum_bound_exceeded"] += int(step["mom_err"] > step["mom_err_bound"])
    for field, numerator, bound in [("peak_momentum_fraction", "mom_err", step["mom_err_bound"]),
                                    ("peak_primal_ratio", "r_p", limit), ("peak_dual_ratio", "r_d", limit)]:
        if bound > 0:
            monitor[field] = max(monitor[field] or 0., step[numerator] / bound)
    for field, name in [("max_poisson_residual", "poisson_resid_max"),
                        ("peak_pocket_imbalance_m3", "leak_sum_m3")]:
        monitor[field] = max(monitor[field], step[name])
    return limit, failed


def read(path, columns, optional=()):
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        if not set(columns) <= set(reader.fieldnames or []):
            raise ValueError(f"Missing fields in {path}")
        columns = [*columns, *(k for k in optional if k in reader.fieldnames)]
        for row in reader:
            values = {name: float(row[name]) for name in columns}
            if not all(math.isfinite(x) for x in values.values()):
                raise ValueError(f"Nonfinite {path.name} row {reader.line_num}")
            yield values


def clock_stats(latencies, duration, missed):
    elapsed = math.fsum(latencies) / 1000
    return dict(steps=len(latencies), simulated_s=duration, step_time_s=elapsed,
                mean_ms=statistics.mean(latencies), median_ms=statistics.median(latencies),
                p99_ms=sorted(latencies)[math.ceil(.99 * len(latencies)) - 1],
                over_step_budget=missed, max_ms=max(latencies), rtf=duration/elapsed)


def check_shell(folder):
    """Check the fixed-step, no-air control using its own solid solver statistics."""
    cfg = json.loads((folder / "resolved_config.json").read_text())
    sim = cfg["simulation"]
    frames, dt = sim["frames"], sim["dt"]
    if (type(frames) is not int or frames < 1 or not math.isfinite(dt) or dt <= 0
            or not sim["save_bgeo"] or sim["save_every"] != 1):
        raise ValueError("Expected a fixed-step control with every surface saved")
    counts = dict.fromkeys(("hit_cap", "prescribed_hits", "stall_adaptations", "outer_continued"), 0)
    rows = read(folder / "stats.csv", ["frame", "time_ms", "energy", "max_penetration", *counts])
    latencies = []
    peak = 0.
    for i, row in enumerate(rows):
        if row["frame"] != i or row["time_ms"] <= 0:
            raise ValueError(f"Missing or invalid shell step {i}")
        latencies.append(row["time_ms"])
        peak = max(peak, row["max_penetration"])
        for name in counts:
            if row[name] < 0 or not row[name].is_integer():
                raise ValueError(f"Invalid {name} at step {i}")
            counts[name] += int(row[name] > 0)
    if len(latencies) != frames:
        raise ValueError("Incomplete shell clock")
    for i in range(frames + 1):
        path = folder / f"surface_{i}.bgeo"
        if not path.is_file() or not path.stat().st_size:
            raise ValueError(f"Missing shell surface {i}")
    checked = cfg.get("logging", {}).get("debug_check_penetration", False)
    return dict(frames=frames, dt_s=dt, output_counts={"surface_{}.bgeo": frames + 1},
                checked_penetration=checked, peak_logged_penetration_m=peak if checked else None,
                step_counts=counts, **clock_stats(latencies, frames*dt, sum(x > dt*1000 for x in latencies)))


def check(folder):
    cfg = json.loads((folder / "resolved_config.json").read_text())
    sim = cfg["simulation"]
    frames, dt = sim["frames"], sim["dt"]
    if frames < 1 or dt <= 0 or not math.isfinite(dt):
        raise ValueError("Invalid simulation duration")
    monitor = convergence(cfg)
    required = "step t h sweeps capped flagged r_p r_d mom_err total_ms".split()
    rows = read(folder / "ledger.csv", required + list(BALANCE if monitor else ()), PHASES)
    sheet = read(folder / "sheet.csv", "step t h x_c y_c z_c vx_c vy_c vz_c speed_max finite".split())
    start = next(sheet, None)
    if not start or (start["step"], start["t"], start["finite"]) != (-1, 0, 1):
        raise ValueError("Missing finite initial sheet")
    end, latencies, capped, flagged = 0., [], 0, 0
    peaks = dict.fromkeys(["r_p", "r_d", "mom_err"], 0.)
    phases, events = {}, []
    missed = 0
    for i, (step, state) in enumerate(zip(rows, sheet, strict=True)):
        if (step["step"] != i or state["step"] != i or state["finite"] != 1
                or step["h"] <= 0 or step["sweeps"] < 1 or step["total_ms"] <= 0
                or not math.isclose(step["t"], end, abs_tol=1e-8)
                or not math.isclose(step["h"], state["h"], abs_tol=1e-10)
                or not math.isclose(step["t"] + step["h"], state["t"], abs_tol=1e-8)):
            raise ValueError(f"Discontinuous sheet or coupling step {i}")
        end = state["t"]
        latencies.append(step["total_ms"])
        missed += int(step["total_ms"] > step["h"] * 1e3)
        capped += int(step["capped"] != 0)
        flagged += int(step["flagged"] != 0)
        limit, exceeded = observe(monitor, step) if monitor else (None, False)
        if step["capped"] or step["flagged"] or exceeded or (monitor and step["mom_err"] > step["mom_err_bound"]):
            event = {k: step[k] for k in ("step", "t", "sweeps", "capped", "flagged", *peaks)}
            if monitor:
                event.update(limit_m_s=limit, mom_err_bound=step["mom_err_bound"])
            events.append(event)
        for key in PHASES:
            if key in step:
                if step[key] < 0:
                    raise ValueError(f"Negative {key} at step {i}")
                phases.setdefault(key, []).append(step[key])
        for field in peaks:
            peaks[field] = max(peaks[field], abs(step[field]))
    if not latencies or not math.isclose(end, dt * frames, abs_tol=1e-7):
        raise ValueError(f"Simulation ended at {end}s, expected {dt * frames}s")
    schedule = [("fluid{:04}.airdump", cfg["air"]["scene"]["dump_stride"])]
    if sim["save_bgeo"]:
        schedule.append(("surface_{}.bgeo", sim["save_every"]))
    counts = {}
    for pattern, stride in schedule:
        if stride <= 0:
            continue
        names = [folder / pattern.format(i) for i in range(0, frames + 1, stride)]
        if not all(p.is_file() and p.stat().st_size > 0 for p in names):
            raise ValueError(f"Incomplete output sequence {pattern}")
        counts[pattern] = len(names)
    timing = {}
    for key, samples in phases.items():
        timing[key] = dict(median=statistics.median(samples), max=max(samples),
                           p99=sorted(samples)[math.ceil(.99 * len(samples)) - 1])
    return dict(frames=frames, output_counts=counts,
                phase_timings=timing, convergence_events=events, stop_test=monitor,
                capped=capped, flagged=flagged, max_abs=peaks, **clock_stats(latencies, end, missed))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("report", type=Path)
    parser.add_argument("--strict", action="store_true", help="Reject unchecked, flagged or unconverged steps")
    args = parser.parse_args()
    if args.report.resolve().is_relative_to(ROOT):
        parser.error("Use an external report")
    result = check(args.run)
    args.report.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    if args.strict and (not result["stop_test"] or result["convergence_events"]):
        raise SystemExit("Strict coupling check did not pass. Inspect the saved report.")
