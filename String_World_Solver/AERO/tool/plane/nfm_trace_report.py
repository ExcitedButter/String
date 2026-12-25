"""S7 phase 2 Task 10b: where the NFM pass's silent-zero samples lie, from a trace build's run (nfm_trace_hist.csv, nfm_trace_steps.csv,
nfm_trace_records.bin under --trace) and the run's air_ledger.csv (nfm_samples, adapt_passes).

    uv run --frozen --project tool/plane python tool/plane/nfm_trace_report.py --trace DIR --ledger RUN/air_ledger.csv --box LX LY LZ --dx DX
"""
import argparse
import csv
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

CLASSES = ["outside", "boundary", "below_coarse", "level_edge", "other"]
RECORD = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("cls", "i1"), ("stage", "i1"), ("face_level", "i1"), ("leaf_level", "i1")])


def read_hist(path):
    """{(class, stage, face_level): count} over the run, and {step: count}"""
    total, by_step = defaultdict(int), defaultdict(int)
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            n = int(r["count"])
            total[(int(r["class"]), int(r["stage"]), int(r["face_level"]))] += n
            by_step[int(r["step"])] += n
    return total, by_step


def check_steps(path):
    """the steps whose traced count differs from A15's counter (an empty list: the trace saw every unresolved sample)"""
    with open(path, newline="", encoding="utf-8") as f:
        return [int(r["step"]) for r in csv.DictReader(f) if int(r["traced"]) != int(r["unresolved_counter"])]


def read_ledger(path):
    """the air ledger's rows (the '#' comment lines of its head skipped)"""
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(line for line in f if not line.startswith("#")))


def read_records(path):
    """the records of the traced steps, concatenated"""
    out, data = [], Path(path).read_bytes()
    i = 0
    while i + 8 <= len(data):
        step, n = np.frombuffer(data, "<i4", 2, i)
        i += 8
        out.append(np.frombuffer(data, RECORD, int(n), i))
        i += int(n) * RECORD.itemsize
    return np.concatenate(out) if out else np.zeros(0, RECORD)


def face_distance(rec, box, dx):
    """each record's distance to the nearest face of the box [0, L]^3, in cells of dx (negative outside)"""
    p = np.stack([rec["x"], rec["y"], rec["z"]], axis=1).astype(float)
    d = np.minimum(p, np.asarray(box, float) - p).min(axis=1)
    return d / dx


FACES = ["x-", "x+", "y-", "y+", "z-", "z+"]


def nearest_face(rec, box):
    """the index (FACES) of the box face nearest to each record"""
    p = np.stack([rec["x"], rec["y"], rec["z"]], axis=1).astype(float)
    d = np.concatenate([p, np.asarray(box, float) - p], axis=1)   # x-, y-, z-, x+, y+, z+
    return np.array([0, 2, 4, 1, 3, 5])[d.argmin(axis=1)]


def report(trace, ledger, box, dx):
    lines = []
    total, by_step = read_hist(Path(trace) / "nfm_trace_hist.csv")
    bad = check_steps(Path(trace) / "nfm_trace_steps.csv")
    rows = read_ledger(ledger)
    samples = sum(int(r["nfm_samples"]) for r in rows)
    unresolved = sum(total.values())
    lines.append(f"unresolved samples traced: {unresolved} of {samples} samples ({100.0 * unresolved / max(samples, 1):.3f} %); "
                 f"steps whose trace differs from the counter: {len(bad)}" + (" — TRACE INCOMPLETE" if bad else ""))
    lines.append("| class | share of the unresolved | share of all samples | by RK4 stage (1-4) | by face level |")
    lines.append("| --- | ---: | ---: | --- | --- |")
    for c, name in enumerate(CLASSES):
        n = sum(v for k, v in total.items() if k[0] == c)
        stages = [sum(v for k, v in total.items() if k[0] == c and k[1] == s) for s in range(4)]
        levels = {l: sum(v for k, v in total.items() if k[0] == c and k[2] == l) for l in range(8)}
        lines.append(f"| {name} | {100.0 * n / max(unresolved, 1):.2f} % | {100.0 * n / max(samples, 1):.3f} % | {stages} | "
                     + ", ".join(f"L{l}: {v}" for l, v in levels.items() if v) + " |")
    adapting = [int(r["step"]) for r in rows if int(r["adapt_passes"]) > 0]
    if adapting and len(adapting) < len(rows):
        share = lambda steps: sum(by_step.get(s, 0) for s in steps) / max(sum(int(r["nfm_samples"]) for r in rows if int(r["step"]) in steps), 1)
        quiet = [int(r["step"]) for r in rows if int(r["adapt_passes"]) == 0]
        lines.append(f"unresolved share on steps with an adaptation {100 * share(set(adapting)):.3f} %, without {100 * share(set(quiet)):.3f} %")
    rec_path = Path(trace) / "nfm_trace_records.bin"
    if rec_path.exists():
        rec = read_records(rec_path)
        d = face_distance(rec, box, dx)
        bins = [-np.inf, 0, 1, 2, 4, 8, np.inf]
        hist = np.histogram(d, bins=bins)[0]
        lines.append(f"records {len(rec)}; distance to the box's faces in cells of {dx} m: outside {hist[0]}, 0-1 {hist[1]}, 1-2 {hist[2]}, "
                     f"2-4 {hist[3]}, 4-8 {hist[4]}, > 8 {hist[5]}")
        nf = np.bincount(nearest_face(rec, box), minlength=6)
        lines.append("records by the box's nearest face: " + ", ".join(f"{n} {c}" for n, c in zip(FACES, nf)))
        lines.append("records by class and leaf level of the sample's cell: " + "; ".join(
            f"{CLASSES[c]}: " + ", ".join(f"L{l} {int(((rec['cls'] == c) & (rec['leaf_level'] == l)).sum())}"
                                          for l in sorted(set(rec["leaf_level"][rec["cls"] == c].tolist())))
            for c in range(len(CLASSES)) if (rec["cls"] == c).any()))
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--trace", required=True)
    ap.add_argument("--ledger", required=True)
    ap.add_argument("--box", nargs=3, type=float, required=True)
    ap.add_argument("--dx", type=float, required=True)
    a = ap.parse_args(argv)
    print(report(a.trace, a.ledger, a.box, a.dx))
    return 0


if __name__ == "__main__":
    sys.exit(main())
