"""Summary of an air ledger (src/air/air_ledger.h: air_run's ledger.csv, one row per step of a box scene with sheets or solids).

usage: python tool/air_ledger.py LEDGER.csv [--plot OUT.png] [--columns NAME ...]
Prints the ledger's header lines (floor_z, fine_level, dx_band, particles_per_cell, particle_life, flowmap_stride, rho), the
steps and the simulated time, and per column its min, mean, max and last value; the probe's columns (probe_iters, m_a_trace,
m_a_heave, probe_ms) over the steps that ran the probe (probe 1) only. With --plot it draws the chosen columns (by
default h, poisson_iters, commit_iters, n_particles, max_speed, J_norm, mom_tan and the phase timers) against t into OUT.png,
one panel per column, when matplotlib is installed (else it says so and plots nothing). Exit code 1 with a one-line error on
stderr for a missing file, a ledger without rows, or a row whose length or values do not match the column names.
"""
import argparse
import csv
import math
import sys
from pathlib import Path

DEFAULT_PLOT = ["h", "poisson_iters", "commit_iters", "n_particles", "max_speed", "J_norm", "mom_tan", "reseeding_ms",
                "particle_advection_ms", "adaptive_ms", "p2g_ms", "nfm_ms", "walls_ms", "components_ms", "robin_ms", "probe_ms",
                "commit_ms"]
PROBE_COLUMNS = ["probe_iters", "m_a_trace", "m_a_heave", "probe_ms"]   # summarised over the steps with probe 1


def fail(msg):
    sys.exit(f"air_ledger: {msg}")  # message on stderr, exit code 1


def read_ledger(path):
    """-> (header: {key: value string}, columns: [name], rows: {name: [float]})"""
    path = Path(path)
    if not path.is_file():
        fail(f"no such file: {path}")
    header, names, rows = {}, None, None
    with open(path, newline="") as f:
        for n, line in enumerate(csv.reader(f), start=1):
            if not line:
                continue
            if line[0].startswith("#"):
                parts = ",".join(line)[1:].split()
                if len(parts) == 2:
                    header[parts[0]] = parts[1]
                continue
            if names is None:
                names = [c.strip() for c in line]
                rows = {c: [] for c in names}
                continue
            if len(line) != len(names):
                fail(f"{path}: line {n} has {len(line)} values for {len(names)} columns")
            for name, value in zip(names, line):
                try:
                    rows[name].append(float(value))
                except ValueError:
                    fail(f"{path}: line {n}: {name} = {value!r} is not a number")
    if not names or not rows[names[0]]:
        fail(f"{path}: no rows")
    return header, names, rows


def summary(header, names, rows):
    for key, value in header.items():
        print(f"# {key} {value}")
    steps = len(rows[names[0]])
    t, h = rows.get("t"), rows.get("h")
    span = f", t from {t[0]:.6g} to {t[-1] + h[-1]:.6g} s" if t and h else ""
    probed = [i for i, p in enumerate(rows["probe"]) if p == 1] if "probe" in rows else None
    print(f"{steps} steps{span}" + (f", {len(probed)} with the probe" if probed is not None else ""))
    print(f"{'column':>27} {'min':>12} {'mean':>12} {'max':>12} {'last':>12}")
    for name in names:
        over = probed if (name in PROBE_COLUMNS and probed is not None) else range(steps)
        xs = [rows[name][i] for i in over if not math.isnan(rows[name][i])]
        if not xs:
            print(f"{name:>27} {'-':>12}")
            continue
        note = "   (the probed steps)" if over is probed else ""
        print(f"{name:>27} {min(xs):12.5g} {sum(xs) / len(xs):12.5g} {max(xs):12.5g} {rows[name][over[-1]]:12.5g}{note}")


def plot(rows, columns, out):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib is not installed: no plot")
        return
    columns = [c for c in columns if c in rows]
    if not columns:
        fail("none of the columns to plot is in the ledger")
    t = rows["t"]
    fig, axes = plt.subplots(len(columns), 1, figsize=(8, 1.8 * len(columns)), sharex=True)
    for ax, name in zip(axes if len(columns) > 1 else [axes], columns):
        ax.plot(t, rows[name], lw=1)
        ax.set_ylabel(name, rotation=0, ha="right", va="center", fontsize=8)
        ax.grid(alpha=0.3)
    (axes[-1] if len(columns) > 1 else axes).set_xlabel("t (s)")
    fig.tight_layout()
    fig.savefig(out, dpi=100)
    print(f"plot: {out}")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("ledger")
    p.add_argument("--plot", default=None)
    p.add_argument("--columns", nargs="+", default=None)
    args = p.parse_args()
    header, names, rows = read_ledger(args.ledger)
    summary(header, names, rows)
    if args.plot:
        plot(rows, args.columns or DEFAULT_PLOT, args.plot)


if __name__ == "__main__":
    main()
