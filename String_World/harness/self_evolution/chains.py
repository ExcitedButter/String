"""Isolated numerical worker for the four recorded film configurations."""
import json
import math
import os
from pathlib import Path
import runpy


def initial(intervals):
    """Rows probe the fundamental, fastest mode and a fixed multimode perturbation."""
    import numpy as np

    n = intervals
    j = np.arange(n+1)
    rng = np.random.default_rng(10+(n-16)//4)
    x = np.array([np.sin(math.pi*j/n), np.sin(math.pi*(n-1)*j/n), rng.standard_normal(n+1)])
    v = np.zeros_like(x)
    v[2] = rng.standard_normal(n+1)
    x[:, (0, -1)] = v[:, (0, -1)] = 0.
    return x, v


def sample(module, case, spec):
    import numpy as np

    count = module["substeps"](case.copy())
    if type(count) is not int or not 1 <= count <= 4096:
        raise ValueError("Return an integer between 1 and 4096 for substeps(case)")
    n = case["intervals"]
    tau = case["count"] / (2*count)
    x, v = initial(n)
    trace = np.empty((count+1, 2, 3, n+1), dtype=np.float64)
    trace[0] = x, v
    for i in range(count):
        nx, nv = module["step"](x.copy(), v.copy(), tau)
        if any(np.shape(a) != x.shape or np.asarray(a).dtype.kind != "f" for a in (nx, nv)):
            raise ValueError("step must return two floating arrays of the input shape")
        trace[i+1] = nx, nv
        x, v = trace[i+1]
        # One update suffices to demonstrate drift or rejection by the step bound.
        # Avoid amplifying an unstable mode before a repair can be proposed.
        if i == 0 and (2*tau*math.cos(math.pi/(2*n)) >= 2 or
                       np.abs(x[:, (0, -1)]).max() > 1e-9):
            return count, trace[:2], None
    body = np.empty((spec["audio_frames"]+1, 2), dtype=np.float64)
    body[0] = 0., 1.
    w = 2*math.pi*case["modeHz"]
    for i in range(spec["audio_frames"]):
        q, u = body[i]
        body[i+1] = module["body"](float(q), float(u), 1/spec["rate"], w, case["damping"])
    return count, trace, body


def main():
    for key in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS", "BLIS_NUM_THREADS"):
        os.environ[key] = "1"
    import numpy as np

    spec = json.loads(Path("problem.json").read_text())
    module = runpy.run_path("solver.py")
    arrays = {}
    for i, case in enumerate(spec["cases"]):
        count, trace, body = sample(module, case, spec)
        arrays[f"count{i}"] = np.array([count], dtype=np.int32)
        arrays[f"chain{i}"] = trace
        if body is not None:
            arrays[f"body{i}"] = body
    np.savez(Path(os.environ["H4D_RUN_DIR"]) / "chains.npz", **arrays)


if __name__ == "__main__":
    main()
