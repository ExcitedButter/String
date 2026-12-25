"""Compare two directories of air dumps (AIRDUMP1 or AIRDUMP2) frame by frame (the S1 oracle test).

usage: python tool/air_compare.py DIR_A DIR_B [--frames 10 50 100] [--levels 6]
For each frame: common leaf tiles, symmetric difference of the tile sets, fraction of common cells whose type byte differs
(raw bytes: an AIRDUMP2's wall bits count), and per channel the two files share (by tag, in DIR_A's order: u, v, w, vor, dye
for two AIRDUMP1 files, the same five, xc and pc for two AIRDUMP2 files) the relative L2 difference and the max absolute difference
over common INTERIOR cells (type & 2); n/a when no common cell is INTERIOR in both dumps. A missing directory or dump file, a
dump the reader refuses, two dumps of one frame with different h0 or max_level, or no channel shared ends the run with a
one-line error on stderr and exit code 1.
"""
import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from air_dump import read_dump  # noqa: E402

INTERIOR = 0b010


def fail(msg):
    sys.exit(f"air_compare: {msg}")  # message on stderr, exit code 1


def load(path):
    if not path.is_file():
        fail(f"no such file: {path}")
    try:
        return read_dump(path)
    except ValueError as e:
        fail(str(e))


def shared_channels(a, b):
    """The channels of a that b has too, in a's order."""
    return [c for c in a["channels"] if c in b["channels"]]


def compare_frame(a, b, levels):
    keys_a = {k for k in a["tiles"] if levels is None or k[0] in levels}
    keys_b = {k for k in b["tiles"] if levels is None or k[0] in levels}
    common = sorted(keys_a & keys_b)
    sym = len(keys_a ^ keys_b)
    if not common:
        return {"common": 0, "symdiff": sym}
    ta = np.stack([a["tiles"][k]["type"] for k in common])
    tb = np.stack([b["tiles"][k]["type"] for k in common])
    da = np.stack([a["tiles"][k]["data"] for k in common])  # [tiles, channels of a, 512]
    db = np.stack([b["tiles"][k]["data"] for k in common])
    mask = ((ta & INTERIOR) != 0) & ((tb & INTERIOR) != 0)
    out = {"common": len(common), "symdiff": sym, "type_mismatch": float(np.mean(ta != tb))}
    for name in shared_channels(a, b):
        if not mask.any():
            out[name] = None  # no common interior cell: nothing to compare
            continue
        xa = da[:, a["channels"].index(name), :][mask]
        xb = db[:, b["channels"].index(name), :][mask]
        diff = xa - xb
        denom = np.linalg.norm(xa) + 1e-30
        out[name] = (float(np.linalg.norm(diff) / denom), float(np.max(np.abs(diff))))
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("dir_a"); p.add_argument("dir_b")
    p.add_argument("--frames", type=int, nargs="+", default=[10, 50, 100])
    p.add_argument("--levels", type=int, nargs="*", default=None)
    args = p.parse_args()
    levels = set(args.levels) if args.levels else None
    for d in (args.dir_a, args.dir_b):
        if not Path(d).is_dir():
            fail(f"no such directory: {d}")
    header = None
    for fr in args.frames:
        a = load(Path(args.dir_a) / f"fluid{fr:04d}.airdump")
        b = load(Path(args.dir_b) / f"fluid{fr:04d}.airdump")
        if a["h0"] != b["h0"] or a["max_level"] != b["max_level"]:
            fail(f"frame {fr}: the dumps disagree on h0 ({a['h0']}, {b['h0']}) or max_level "
                 f"({a['max_level']}, {b['max_level']})")
        channels = shared_channels(a, b)
        if not channels:
            fail(f"frame {fr}: the dumps share no channel ({a['channels']}, {b['channels']})")
        if channels != header:   # the table's header, again when the shared channels change
            header = channels
            print(f"{'frame':>5} {'common':>7} {'symdiff':>7} {'type%':>6} " + " ".join(f"{n:>9}(relL2,max)" for n in channels))
        r = compare_frame(a, b, levels)
        if r["common"] == 0:
            print(f"{fr:>5} {0:>7} {r['symdiff']:>7}  (no common tiles)"); continue
        cells = " ".join(f"{'n/a':>18}" if r[n] is None else f"{r[n][0]:9.2e}/{r[n][1]:8.2e}" for n in channels)
        print(f"{fr:>5} {r['common']:>7} {r['symdiff']:>7} {100*r['type_mismatch']:6.2f} {cells}")


if __name__ == "__main__":
    main()
