"""Run a trusted solver module in a finite worker. The judge runs in the parent."""
import json
import os
from pathlib import Path
import runpy


def control(problem):
    p = problem.copy()
    p["amplitude_m"] *= 0.5
    p["pluck_node"] = 1 + ((p["pluck_node"] - 1 + p["nodes"] // 3) % (p["nodes"] - 2))
    return p


def main():
    for key in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS", "BLIS_NUM_THREADS"):
        os.environ[key] = "1"
    import numpy as np

    out = Path(os.environ["H4D_RUN_DIR"])
    p = json.loads(Path("problem.json").read_text())
    solver = runpy.run_path("solver.py")["solve"]
    traces = []
    for case in (p, control(p)):
        q = np.asarray(solver(case.copy()))
        if q.shape != (p["samples"] + 1, p["nodes"]) or q.dtype.kind != "f":
            raise ValueError("Return a floating-point array with the initial frame and both endpoints")
        if not np.isfinite(q).all():
            raise ValueError("Nonfinite string displacement")
        traces.append(q.astype(np.float64, copy=True))
    np.save(out / "traces.npy", np.stack(traces), allow_pickle=False)


if __name__ == "__main__":
    main()
