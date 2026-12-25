"""The measured string benchmark, its finite experiment contract and independent judge."""
from importlib.util import module_from_spec, spec_from_file_location
import os
from pathlib import Path
import sys

from harness.io import digest, file_record, read_json, verify_record
from .trial import control


HERE = Path(__file__).resolve().parent
WORLD = Path(os.environ.get("SW_SOLVER", HERE.parents[1])).resolve()
LAYOUT = WORLD / "solvers/FEM/asset/harp/harp_layout.json"
REFERENCE = WORLD / "sensors/audio/string_modes.py"
PHASE = "solver_regression"


def external(path):
    work = Path(path).expanduser().resolve()
    inside = [HERE.parent, WORLD]
    if (HERE.parents[2] / "String_Agent").is_dir():
        inside.append(HERE.parents[2])
    if any(work.is_relative_to(parent) for parent in inside):
        raise ValueError("Choose a fresh work directory outside the checkout")
    return work


def problem(note, node=None):
    if not LAYOUT.is_file() or not REFERENCE.is_file():
        raise ValueError("Set SW_SOLVER to the String_World directory in a full String checkout")
    rows = read_json(LAYOUT)["strings"]
    model = next((s for s in rows if s["name"] == note), None)
    if model is None:
        raise ValueError("Choose a note from the harp layout: " + ", ".join(s["name"] for s in rows))
    n = model["n_nodes"]
    node = round((n - 1) * model["pluck_frac"]) if node is None else node
    if type(node) is not int or not 1 <= node < n - 1:
        raise ValueError(f"Choose an interior pluck node between 1 and {n - 2}")
    return dict(note=note, nodes=n, pluck_node=node, amplitude_m=0.001,
                dx_m=model["length_cm"] * 0.01 / (n - 1), interval_s=0.002, samples=10,
                **{k: model[k] for k in ("tension_N", "mu_kg_per_m", "EI_Nm2", "sigma0", "sigma1")})


def run_spec(folder):
    """Bind one local solver, one frozen physical problem and a fixed worker."""
    folder = external(folder)
    p = read_json(folder / "problem.json")
    settings = folder.parent / "experiment.json"
    if digest(problem(p["note"], p["pluck_node"])) != digest(p) or read_json(settings)["problem"] != p:
        raise ValueError("The benchmark cannot change physical inputs")
    if any((folder / name).is_symlink() for name in ("solver.py", "problem.json")):
        raise ValueError("An experiment requires local, regular candidate files")
    inputs = [(folder / "solver.py", "solver"), (folder / "problem.json", "problem"),
              (HERE / "trial.py", "worker"), (Path(__file__).resolve(), "judge"),
              (REFERENCE, "reference"), (LAYOUT, "harp_layout"), (settings, "experiment")]
    return dict(
        phase=PHASE, task_revision=1, cwd=str(folder),
        question="How accurately does this integrator follow the same released discrete string?",
        argv=[sys.executable, "-B", str(HERE / "trial.py")],
        identity={"problem": digest(p), "experiment": file_record(settings)["sha256"],
                  "solver": file_record(folder / "solver.py")["sha256"]},
        files=[dict(path=str(path), role=role) for path, role in inputs],
        wall_timeout_s=60,
        expected_outputs=[dict(path="traces.npy", format="npy", role="displacement")],
    )


def authorize_regression(spec):
    if digest(spec) != digest(run_spec(spec["cwd"])):
        raise ValueError("This phase only runs the bound numerical string worker")
    return {"phase": PHASE, "identity": spec["identity"]}


def reference(p):
    import numpy as np

    spec = spec_from_file_location("_string_modes", REFERENCE)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    times = np.arange(p["samples"] + 1) * p["interval_s"]
    return np.stack([module.displacement(case, times) for case in (p, control(p))])


def metrics(traces, exact):
    """Evaluate the 10 post-release samples. The second pluck is a separate control."""
    import numpy as np

    if traces.shape != exact.shape or not np.isfinite(traces).all():
        raise ValueError("Invalid trace shape or nonfinite motion")
    if np.max(np.abs(traces[:, :, [0, -1]])) > 1e-12:
        raise ValueError("A fixed endpoint moved")
    if np.max(np.abs(traces[:, 0] - exact[:, 0])) > 1e-12:
        raise ValueError("Wrong initial displacement")
    q = traces[:, 1:, 1:-1]
    ref = exact[:, 1:, 1:-1]
    with np.errstate(over="raise", invalid="raise"):
        delta = 1e6 * (q - ref)
        rms = np.sqrt(np.mean(delta ** 2, axis=(1, 2)))
        ratio = np.sqrt(np.mean(q[0] ** 2) / np.mean(ref[0] ** 2))
    return dict(rms_um=float(rms[0]), control_rms_um=float(rms[1]),
                max_um=float(np.max(np.abs(delta[0]))), amplitude_ratio=float(ratio),
                pairs=int(q[0].size))


def assess(folder, receipt, exact, settings, best):
    import numpy as np

    result = dict(error=None, improved=False, passed=False)
    if receipt["status"] != "completed":
        stderr = (folder / "run/stderr.log").read_text(errors="replace").strip().splitlines()
        result["error"] = receipt["status"] + ": " + (
            stderr[-1][:500] if stderr else str(receipt["errors"])[:500]
        )
        return result
    try:
        traces = np.load(folder / "run/traces.npy", allow_pickle=False)
        result.update(metrics(traces, exact))
        result["score_um"] = result["rms_um"]
        if settings["require_control"]:
            result["score_um"] = max(result["score_um"], result["control_rms_um"])
        result["improved"] = best is None or result["score_um"] < best["score_um"]
        result["passed"] = result["score_um"] < settings["target_um"]
    except (ValueError, FloatingPointError) as exc:
        result["error"] = str(exc)
    return result


def verify_run(folder, receipt):
    spec = read_json(folder / "run/spec.json")
    if (spec != run_spec(folder) or receipt["identity"] != spec["identity"]
            or receipt["physics_gate"] != authorize_regression(spec)):
        raise ValueError("Changed experiment identity")
    expected = [(r["path"], r["role"]) for r in spec["files"]]
    if [(r["path"], r["role"]) for r in receipt["files"]] != expected:
        raise ValueError("Missing or changed input binding")
    if receipt["status"] == "completed":
        expected_output = folder / "run/traces.npy"
        if receipt["returncode"] != 0 or [r["path"] for r in receipt["outputs"]] != [str(expected_output)]:
            raise ValueError("Incomplete run receipt")
    for record in receipt["files"] + receipt["outputs"]:
        verify_record(record)
