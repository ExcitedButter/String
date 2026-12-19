"""Emit a standalone nodal integrator and explain each proposed change."""
import json
from pathlib import Path
import subprocess
import textwrap


BASE = '''"""Transverse displacement of a pinned stiff string in SI units."""
import numpy as np

SUBSTEPS = {steps}


def solve(problem):
    n = problem["nodes"]
    j = problem["pluck_node"]
    x = np.arange(1, n - 1)
    q = problem["amplitude_m"] * np.minimum(x / j, (n - 1 - x) / (n - 1 - j))
    v = np.zeros_like(q)
    eye = np.eye(n - 2)
    lap = (2 * eye - np.eye(n - 2, k=1) - np.eye(n - 2, k=-1)) / problem["dx_m"] ** 2
    K = (problem["tension_N"] * lap + problem["EI_Nm2"] * (lap @ lap)) / problem["mu_kg_per_m"]
    C = 2 * (problem["sigma0"] * eye + problem["sigma1"] * lap)
    dt = problem["interval_s"] / SUBSTEPS
    history = np.zeros((problem["samples"] + 1, n))
    history[0, 1:-1] = q
{setup}    for frame in range(1, len(history)):
        for _ in range(SUBSTEPS):
{update}            q += dt * v
        history[frame, 1:-1] = q
    return history
'''


def source(method, steps):
    if method == "backward_euler":
        setup = "    inverse = np.linalg.solve(eye + dt * C + dt ** 2 * K, eye)\n"
        update = "            v = inverse @ (v - dt * (K @ q))\n"
    elif method == "velocity_first":
        setup = ""
        update = "            v -= dt * (K @ q + C @ v)\n"
    else:
        raise ValueError("Unknown integrator")
    return BASE.format(steps=steps, setup=setup, update=update)


def propose(history):
    """Change one term per experiment. Only advance from improving trials."""
    builtins = [r for r in history if r["author"] == "local"]
    if not builtins:
        return "backward_euler", 1, "Start with one implicit step per observation."
    recent = builtins[-1]
    if recent["error"] or not recent["improved"]:
        raise ValueError("The last local edit did not improve the result. Try a new --candidate.")
    steps = recent["substeps"]
    error = recent["score_um"]
    if steps == 1:
        # First fine step from the film. At 48 kHz each 2 ms interval has
        # 96 audio samples. Four times this refinement gives 21 steps/sample.
        return "backward_euler", 504, (
            f"RMS {error:.6g} µm. Resolve faster modes by refining the clock. Keep backward Euler."
        )
    if recent["method"] == "backward_euler" and recent["amplitude_ratio"] < 1.0:
        return "velocity_first", steps, (
            f"The computed RMS amplitude is {recent['amplitude_ratio']:.1%} of the reference. "
            "Test a velocity-first step at exactly the same rate to reduce numerical damping."
        )
    if steps >= 32256:
        raise ValueError("Reached the local refinement limit. Inspect the error and supply a new method.")
    return recent["method"], steps * 2, (
        f"RMS {error:.6g} µm is still above target. Halve the integration step and retain the update."
    )


def brief(settings, history, best_code):
    """Input for a person, a coding agent or an optional local writer."""
    if settings["problem"].get("kind") == "film-chains":
        from .film import brief as chain_brief
        return chain_brief(settings, history, best_code)
    last = history[-1] if history else {}
    feedback = {k: last.get(k) for k in ("rms_um", "control_rms_um", "max_um", "amplitude_ratio", "error", "improved")}
    return textwrap.dedent("""\
        Write one Python module using NumPy. Return plain source, without Markdown.
        Implement solve(problem) returning a float64 displacement array in metres.
        Shape is (problem["samples"] + 1, problem["nodes"]). Include t=0 and both
        zero endpoints. Release a triangular pluck from rest. Its peak is
        amplitude_m at pluck_node. Sample every interval_s seconds.

        Use the positive second difference D = tridiag(-1, 2, -1) / dx_m**2 on interior nodes.
        q'' = -((tension_N * D + EI_Nm2 * D @ D) / mu_kg_per_m) q
              - 2 * (sigma0 * I + sigma1 * D) q'
        Write a time integrator. Change one method choice or the step size.
        Preserve the material, spatial grid, initial condition and observation times.
        Do not access the reference, files or network. Do not embed sampled outputs.
        The target is RMS displacement error below target_um in micrometres
        over all interior nodes and all observations after release.
        When require_control is true, a second pluck must pass the same test.
        Leave the previous trial unchanged.
        """) + "\nProblem\n" + json.dumps(settings, indent=2) + "\n\nLast measurement\n" + (
        json.dumps(feedback, indent=2)
    ) + "\n\nBest previous solver\n" + (best_code or "(none)") + "\n"


def generate(args, settings, history, best_code):
    if args.candidate or args.writer:
        if args.candidate:
            code = Path(args.candidate).read_text(encoding="utf-8")
            author = "candidate"
        else:
            try:
                result = subprocess.run(
                    [str(args.writer.resolve(strict=True))], text=True, capture_output=True,
                    input=brief(settings, history, best_code), timeout=180, check=False,
                )
            except subprocess.TimeoutExpired as exc:
                raise ValueError("Writer did not finish in 180 seconds") from exc
            if result.returncode:
                raise ValueError("Writer failed: " + result.stderr[-600:])
            code = result.stdout
            author = "writer"
        if not 0 < len(code.encode("utf-8")) <= 65536 or not code.strip():
            raise ValueError("Supply a nonempty solver module of at most 64 KiB")
        return code, dict(author=author, method="custom", substeps=None,
                          reason=args.reason or "Test one externally authored change on the same grid.")
    if settings["problem"].get("kind") == "film-chains":
        from .film import propose as chain_proposal
        return chain_proposal(history)
    method, count, reason = propose(history)
    return source(method, count), dict(author="local", method=method, substeps=count, reason=reason)
