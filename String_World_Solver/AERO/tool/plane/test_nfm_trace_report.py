"""S7 phase 2 Task 10b: nfm_trace_report.py on a synthetic trace (two steps, 10 + 5 unresolved samples in two classes, three records)."""
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import nfm_trace_report as nr  # noqa: E402


def make(tmp_path, counters=(10, 5)):
    (tmp_path / "nfm_trace_hist.csv").write_text(
        "step,class,stage,face_level,count\n1,1,0,5,10\n2,4,3,5,5\n", encoding="utf-8")
    (tmp_path / "nfm_trace_steps.csv").write_text(
        f"step,unresolved_counter,traced,records,overflow\n1,{counters[0]},10,10,0\n2,{counters[1]},5,5,0\n", encoding="utf-8")
    dx = 0.5
    recs = np.zeros(3, nr.RECORD)
    recs["x"] = [-0.5 * dx, 1.5 * dx, 9.0 * dx]
    recs["y"] = 50.0
    recs["z"] = 50.0
    recs["cls"] = [1, 1, 3]
    recs["leaf_level"] = [1, 2, 2]
    with open(tmp_path / "nfm_trace_records.bin", "wb") as f:
        f.write(struct.pack("<ii", 1, 3))
        f.write(recs.tobytes())
    ledger = tmp_path / "air_ledger.csv"
    ledger.write_text("# air ledger\nstep,nfm_samples,adapt_passes\n1,500,1\n2,500,0\n", encoding="utf-8")
    return ledger, dx


def test_report(tmp_path):
    ledger, dx = make(tmp_path)
    out = nr.report(tmp_path, ledger, (10.0, 100.0, 100.0), dx)
    assert "15 of 1000" in out
    assert "66.67 %" in out and "33.33 %" in out
    assert "steps whose trace differs from the counter: 0" in out
    assert "TRACE INCOMPLETE" not in out
    assert "outside 1, 0-1 0, 1-2 1, 2-4 0, 4-8 0, > 8 1" in out
    assert "x- 3, x+ 0, y- 0, y+ 0, z- 0, z+ 0" in out
    assert "boundary: L1 1, L2 1; level_edge: L2 1" in out


def test_incomplete(tmp_path):
    ledger, dx = make(tmp_path, counters=(11, 5))
    out = nr.report(tmp_path, ledger, (10.0, 100.0, 100.0), dx)
    assert "TRACE INCOMPLETE" in out
