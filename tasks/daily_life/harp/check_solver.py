"""Apply the frozen A4 velocity-first solver to the 47 existing strings. No parameter search."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
from time import perf_counter

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT), str(ROOT / "String_Agent")]
for name in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS", "BLIS_NUM_THREADS"):
    os.environ[name] = "1"
import numpy as np

from String_World.harness.self_evolution import benchmark, writer
from String_World.harness.self_evolution.trial import control

REFERENCE_HASH = "b65d4063686f649861be02626c8714454eaa59864d35928c95173ef1c032c204"
STEPS = 4032


def frozen_solver(path=None):
    """Only execute the repository template after matching the recorded source digest."""
    source = writer.source("velocity_first", STEPS).encode()
    if hashlib.sha256(source).hexdigest() != REFERENCE_HASH:
        raise ValueError("The built-in candidate differs from A4 round six")
    if path is not None and path.read_bytes() != source:
        raise ValueError("The supplied A4 result has different source")
    module = {}
    exec(compile(source, "<frozen A4 solver>", "exec"), module)
    return module["solve"]


def stability(p):
    """Largest Jury ratio for velocity-first Euler, with modal damping evaluated explicitly."""
    dt = p["interval_s"] / STEPS
    d = (2*math.cos(math.pi/(2*(p["nodes"]-1))) / p["dx_m"])**2
    k = d*(p["tension_N"]+p["EI_Nm2"]*d) / p["mu_kg_per_m"]
    c = 2*(p["sigma0"]+p["sigma1"]*d)
    return (dt*dt*k+2*dt*c)/4


def evaluate(note, solve):
    p = benchmark.problem(note)
    exact = benchmark.reference(p)
    ratio = stability(p)
    runs = []
    for case in (p, control(p)):
        start = perf_counter()
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                result = solve(case.copy())
        except FloatingPointError:
            result = None
        runs.append((result, perf_counter()-start))
    duration = p["interval_s"]*p["samples"]
    record = dict(note=note, nodes=p["nodes"], motion_seconds=duration,
                  solve_seconds=[t for _, t in runs], stability_ratio=ratio,
                  stable=ratio < 1, finite=False, passed=False)
    if any(x is None or not np.isfinite(x).all() for x, _ in runs):
        return record
    traces = np.stack([x for x, _ in runs])
    score = benchmark.metrics(traces, exact)
    record.update(finite=True, **score)
    record["passed"] = ratio < 1 and max(score["rms_um"], score["control_rms_um"]) < 1.
    return record


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--solver", type=Path, help="Also compare the recorded solver.py byte for byte")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--strict", action="store_true", help="Fail if even one string misses the target")
    args = ap.parse_args()
    if args.out.exists() or args.out.is_symlink() or args.out.resolve().is_relative_to(ROOT):
        ap.error("Choose a fresh report path outside the checkout")
    solve = frozen_solver(args.solver)
    notes = [row["name"] for row in json.loads(benchmark.LAYOUT.read_text())["strings"]]
    if len(set(notes)) != 47 or len(notes) != 47 or "A4" not in notes:
        raise ValueError("Incomplete harp layout")
    rows = []
    for note in notes:
        row = evaluate(note, solve)
        rows.append(row)
        print(note, row["passed"], row.get("rms_um"), row.get("control_rms_um"), flush=True)
    good = sum(row["passed"] for row in rows)
    report = dict(candidate_sha256=REFERENCE_HASH, substeps_per_interval=STEPS, threshold_um=1.,
                  total=len(rows), passed=good, stable=sum(r["stable"] for r in rows),
                  finite=sum(r["finite"] for r in rows), cases=rows)
    args.out.parent.mkdir(exist_ok=True, parents=True)
    with args.out.open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
        f.write("\n")
    return int(args.strict and good < len(rows))


if __name__ == "__main__":
    raise SystemExit(main())
