"""Ledger comparers of the S7 byte checks (phase 2 Task 10's air-ledger comparer, Task 5's probe-tolerance comparer; Task 10's review M4).

Both read a ledger CSV (the '#' header lines skipped) and compare two runs cell by cell on the CSV's text, so at the ledger's own
digits (%.10g for the air ledger, %.17g for the coupled one): a claim about the bits is the tests' and the crosscheck's, not this tool's.

    uv run --frozen --project tool/plane python tool/aero_ledger_compare.py air RUN REF [--expect COL,...]
        RUN and REF are run directories holding air_ledger.csv. Every column but the clocks (*_ms) and growth_calls is compared;
        --expect names columns that differ by design (they are reported, not failed). Exit 0 when the rows' counts are equal and
        no other column differs.
    uv run --frozen --project tool/plane python tool/aero_ledger_compare.py mom RUN REF [--tol 1e-4] [--rel COL,...]
        RUN and REF are run directories holding ledger.csv (the coupled ledger). Every column but the clocks (*_ms), the API
        counters (api_*), growth_calls and graphs must be equal, except the --rel columns (default m_a_trace,mom_err_bound), each
        of which must lie within tol relative per row (|a - b| <= tol max(|a|, |b|); equal zeros equal). Exit 0 when all hold.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

NOT_PHYSICS = ("api_", "growth_calls", "graphs")


def read_rows(path):
    with open(path, newline="", encoding="utf-8") as f:
        lines = [ln for ln in f if not ln.startswith("#")]
    return list(csv.DictReader(lines))


def _num(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return math.nan


def air_diff(run_csv, ref_csv, expect=()):
    """(rows run, rows ref, {column: [row indices differing]}, columns compared): the air ledgers' non-clock columns, cell text equal"""
    a, b = read_rows(ref_csv), read_rows(run_csv)
    cols = [c for c in (a[0].keys() if a else []) if not c.endswith("_ms") and c != "growth_calls"]
    bad = {}
    for i, (x, y) in enumerate(zip(a, b)):
        for c in cols:
            if x.get(c) != y.get(c):
                bad.setdefault(c, []).append(i)
    return len(b), len(a), bad, cols


def mom_diff(run_csv, ref_csv, rel=("m_a_trace", "mom_err_bound"), tol=1e-4):
    """(rows run, rows ref, {column: [rows differing]} for the exact columns, {column: (largest relative difference, row)} for the rel
    columns, [rel columns over tol]): the coupled ledgers' non-clock columns"""
    a, b = read_rows(ref_csv), read_rows(run_csv)
    cols = [c for c in (a[0].keys() if a else []) if not c.endswith("_ms") and not c.startswith(NOT_PHYSICS)]
    exact = {}
    worst = {c: (0.0, -1) for c in rel if c in cols}
    for i, (x, y) in enumerate(zip(a, b)):
        for c in cols:
            if c in worst:
                u, v = _num(x.get(c)), _num(y.get(c))
                if u == v or (math.isnan(u) and math.isnan(v)):
                    continue
                d = abs(u - v) / max(abs(u), abs(v)) if not (math.isnan(u) or math.isnan(v)) else math.inf
                if d > worst[c][0]:
                    worst[c] = (d, i)
            elif x.get(c) != y.get(c):
                exact.setdefault(c, []).append(i)
    over = [c for c, (d, _) in worst.items() if d > tol]
    return len(b), len(a), exact, worst, over


def run_air(run, ref, expect):
    n_run, n_ref, bad, cols = air_diff(Path(run) / "air_ledger.csv", Path(ref) / "air_ledger.csv", expect)
    print(f"air_ledger.csv: {n_run} rows against {n_ref} (the reference {ref}); {len(cols)} columns compared (not *_ms, growth_calls)")
    fails = []
    for c, idx in sorted(bad.items()):
        tag = "expected" if c in expect else "UNEXPECTED"
        print(f"    {c}: {len(idx)} rows differ ({tag}), the first at row {idx[0]}")
        if c not in expect:
            fails.append(c)
    ok = n_run == n_ref > 0 and not fails
    print("AIR LEDGER VERDICT:", "EQUAL" + (f" but {', '.join(sorted(bad))} (expected)" if bad else "") if ok else "DIFFERENT")
    return 0 if ok else 1


def run_mom(run, ref, rel, tol):
    n_run, n_ref, exact, worst, over = mom_diff(Path(run) / "ledger.csv", Path(ref) / "ledger.csv", rel, tol)
    print(f"ledger.csv: {n_run} rows against {n_ref} (the reference {ref})")
    for c, idx in sorted(exact.items()):
        print(f"    {c}: {len(idx)} rows differ, the first at row {idx[0]}")
    for c, (d, i) in worst.items():
        print(f"    {c}: the largest relative difference {d:.3e}" + (f" (row {i})" if i >= 0 else "") + f" against {tol:g}")
    ok = n_run == n_ref > 0 and not exact and not over and len(worst) == len(rel)
    print("V4 MOM VERDICT:", "OK" if ok else "NOT OK")
    return 0 if ok else 1


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    pa = sub.add_parser("air")
    pa.add_argument("run"), pa.add_argument("ref")
    pa.add_argument("--expect", default="")
    pm = sub.add_parser("mom")
    pm.add_argument("run"), pm.add_argument("ref")
    pm.add_argument("--tol", type=float, default=1e-4)
    pm.add_argument("--rel", default="m_a_trace,mom_err_bound")
    args = p.parse_args(argv)
    if args.cmd == "air":
        return run_air(args.run, args.ref, tuple(c for c in args.expect.split(",") if c))
    return run_mom(args.run, args.ref, tuple(c for c in args.rel.split(",") if c), args.tol)


if __name__ == "__main__":
    sys.exit(main())
