#!/usr/bin/env python3
"""Measure real-time performance with the original task solvers.

Usage
    python3 -B String_World/solvers/realtime/benchmark.py --list
    python3 -B String_World/solvers/realtime/benchmark.py TASK [--per-cell N] [--out DIR]

Omit --per-cell for the reference scene. Only water and snow support lower
sampling densities. Each run preserves the native grid and integration clock.

    --plan       Show the full commands without starting a run
    --setup      Install the task's managed dependencies
    --check      Inspect prerequisites
    --prepare    Check inputs only, without a solver timing
    --out DIR    Use a new output directory outside the checkout

Read status and timing in receipt.json. RTF >= 1 meets the average rate.
See tasks/run.py --help for build and asset options. The previous CPU
example is available separately at String_World/solvers/reduced_cpu/.
"""
import os
from pathlib import Path
import sys


def main():
    launcher = Path(__file__).resolve().parents[3] / "tasks/run.py"
    args = sys.argv[1:] or ["--list"]
    if "-h" in args or "--help" in args:
        print(__doc__, flush=True)
        args = ["--list"]
    os.execv(sys.executable, [sys.executable, "-B", str(launcher), "--realtime", *args])


if __name__ == "__main__":
    main()
