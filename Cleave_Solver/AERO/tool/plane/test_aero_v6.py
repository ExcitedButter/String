"""Tests of tool/aero_v6.py's log reader (S7 Task 13's review I-1): the shell's debug-sweep line in both forms, S3/S4's
'frame N: K pairs violate the minimum separation' and S7's 'frame N (step N): K pairs ...' (R8: the line names the step),
and the runner's frame lines beside them. No GPU, no aero_run.

    uv run --project tool/plane python -m pytest tool/plane/test_aero_v6.py
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

TOOL = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if TOOL not in sys.path:
    sys.path.insert(0, TOOL)
import aero_v6 as v6  # noqa: E402


def test_read_log_takes_both_violation_line_forms(tmp_path):
    log = tmp_path / "aero_run.log"
    log.write_text("[2026-10-22 18:00:00.000] [error] frame 12: 4 pairs violate the minimum separation\n"
                   "[2026-10-22 18:00:01.000] [info] frame    1  t 0.0050  steps 51  sweeps mean 1.20 max 3  capped 0  "
                   "flagged 0  redo 0  walls 12  250.5 ms\n"
                   "[2026-10-22 18:00:02.000] [error] frame 40 (step 40): 3 pairs violate the minimum separation\n",
                   encoding="utf-8")
    viol, frames = v6.read_log(Path(log))
    assert viol == [(12, 4), (40, 3)]
    assert frames == [(1, 51, 250.5)]
    assert v6.read_log(Path(tmp_path / "none.log")) == ([], [])
