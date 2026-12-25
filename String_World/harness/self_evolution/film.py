"""Rebuild and independently score the film's string and acoustic demonstration."""
import json
import math
from pathlib import Path
import sys

from harness.io import digest, file_record, read_json, verify_record
from . import benchmark, chains

HERE = Path(__file__).resolve().parent
ORDER = ("ends", "step", "operator", "body", "none")
FEEDBACK = {
    "ends": "The supports move. Hold both end positions and velocities fixed.",
    "step": "The fastest mode exceeds the stability limit. Resolve the 2 ms interval with smaller steps.",
    "operator": "The update fails the discrete chain equation or its modified energy check.",
    "body": "The soundboard mode fails the trapezoidal update or its dissipation check.",
    "none": "All four chains and damped modes pass.",
}


def problem():
    return dict(kind="film-chains", rate=48000, audio_frames=24000, window=256, cases=[
        dict(intervals=16+4*i, count=k, H=.002, modeHz=220*(i+1), damping=.01+.003*i)
        for i, k in enumerate((1250, 1600, 2000, 2500))
    ])


def run_spec(folder):
    folder = benchmark.external(folder)
    settings = folder.parent / "experiment.json"
    p = problem()
    if digest(read_json(settings)) != digest(dict(problem=p)) or digest(read_json(folder / "problem.json")) != digest(p):
        raise ValueError("The four chains and acceptance criteria are fixed")
    files = [(folder / "solver.py", "solver"), (folder / "problem.json", "problem"),
             (HERE / "chains.py", "worker"), (Path(__file__).resolve(), "judge"),
             (settings, "experiment")]
    if any(path.is_symlink() or not path.is_file() for path, _ in files):
        raise ValueError("All regression inputs must be regular files")
    return dict(
        phase=benchmark.PHASE, task_revision=1, cwd=str(folder),
        question="Can the proposed update hold the endpoints and resolve all four discrete chains?",
        argv=[sys.executable, "-B", str(HERE / "chains.py")],
        identity=dict(exercise=p["kind"], problem=digest(p), experiment=file_record(settings)["sha256"],
                      solver=file_record(folder / "solver.py")["sha256"]),
        files=[dict(path=str(path), role=role) for path, role in files],
        wall_timeout_s=90,
        expected_outputs=[dict(path="chains.npz", format="npz", role="chain and modal states")],
    )


def authorize_regression(spec):
    if digest(spec) != digest(run_spec(spec["cwd"])):
        raise ValueError("Only the fixed chain worker can run this regression")
    return {"phase": benchmark.PHASE, "identity": spec["identity"]}


def verify_run(folder, receipt):
    spec = read_json(folder / "run/spec.json")
    gate = authorize_regression(spec)
    if spec != run_spec(folder) or receipt["identity"] != spec["identity"] or receipt["physics_gate"] != gate:
        raise ValueError("Changed film experiment identity")
    if [(f["path"], f["role"]) for f in receipt["files"]] != [(f["path"], f["role"]) for f in spec["files"]]:
        raise ValueError("Changed film input binding")
    if receipt["status"] == "completed":
        if receipt["returncode"] != 0 or [r["path"] for r in receipt["outputs"]] != [str(folder / "run/chains.npz")]:
            raise ValueError("Incomplete film output binding")
    for record in receipt["files"] + receipt["outputs"]:
        verify_record(record)


def reference(p):
    import numpy as np

    if digest(p) != digest(problem()):
        raise ValueError("Unexpected film problem")
    result = []
    for case in p["cases"]:
        n = case["intervals"]-1
        k = 2*np.eye(n) - np.eye(n, k=1) - np.eye(n, k=-1)
        result.append(math.sqrt(float(np.linalg.eigvalsh(k)[-1])))
    return result


def measure(data, index, spec, frequency):
    """Use all interior degrees of freedom, independently of the candidate."""
    import numpy as np

    case = spec["cases"][index]
    n = case["intervals"]
    count = int(data[f"count{index}"].item())
    states = data[f"chain{index}"]
    if (not 1 <= count <= 4096 or states.shape[1:] != (2, 3, n+1)
            or len(states) not in (2, count+1) or not np.isfinite(states).all()
            or not np.array_equal(states[0], np.stack(chains.initial(n)))):
        raise ValueError("Invalid chain trace or initial condition")
    tau = case["count"]/(2*count)
    edge = np.abs(states[:, :, :, [0, -1]])
    check = dict(substeps=count, ends=float(edge[:, 0, 0].max()),
                 boundary=float(edge.max()), step=tau*frequency)
    if check["boundary"] > 1e-9:
        return "ends", check
    if check["step"] >= 2:
        return "step", check
    if len(states) != count+1:
        raise ValueError("Incomplete stable trace")

    x, v = states[:, 0, :, 1:-1], states[:, 1, :, 1:-1]
    # Apply the pinned tridiagonal stiffness independently of the solver's stencil.
    kx = 2*x.copy()
    kx[..., 1:] -= x[..., :-1]
    kx[..., :-1] -= x[..., 1:]
    velocity = np.diff(v, axis=0) + tau*kx[:-1]
    position = np.diff(x, axis=0) - tau*v[1:]
    check["operator_residual"] = float(max(np.abs(velocity).max(), np.abs(position).max()))
    invariant = np.sum(v*v + (x-tau*v)*kx, axis=-1)
    check["defect"] = float(np.abs(invariant/invariant[0]-1).max())
    if not (check["defect"] < 1e-9 and check["operator_residual"] < 1e-10):
        return "operator", check

    body = data[f"body{index}"]
    if (body.shape != (spec["audio_frames"]+1, 2) or not np.isfinite(body).all()
            or not np.array_equal(body[0], [0., 1.])):
        raise ValueError("Invalid body mode or unit impulse")
    q, u = body.T
    w = 2*math.pi*case["modeHz"]
    d, a = 2*case["damping"]*w, .5/spec["rate"]
    sum_u, sum_q = u[:-1]+u[1:], q[:-1]+q[1:]
    error = max(np.abs(np.diff(q)-a*sum_u).max(),
                np.abs(np.diff(u)+a*(w*w*sum_q+d*sum_u)).max())
    energy = u*u + w*w*q*q
    loss = np.abs(np.diff(energy)+a*d*sum_u**2)
    stop = spec["window"]
    check.update(modeEnergyRatio=float(energy[stop]), lossError=float(loss[:stop].max()),
                 body_residual=float(error), worst_loss=float(loss.max()))
    if not (error < 1e-10 and check["worst_loss"] < 1e-10 and 0 < check["modeEnergyRatio"] < 1):
        return "body", check
    return "none", check


def assess(folder, receipt, exact, settings, best):
    import numpy as np

    result = dict(error=None, improved=False, passed=False)
    if receipt["status"] != "completed":
        lines = (folder / "run/stderr.log").read_text(errors="replace").strip().splitlines()
        result["error"] = receipt["status"] + " " + (lines[-1][:500] if lines else str(receipt["errors"])[:500])
        return result
    try:
        with np.load(folder / "run/chains.npz", allow_pickle=False) as z, np.errstate(all="raise"):
            checks = [measure(z, i, settings["problem"], freq) for i, freq in enumerate(exact)]
        fail = min((k for k, _ in checks), key=ORDER.index)
        rank = ORDER.index("none") - ORDER.index(fail)
        result.update(check=[dict(case=i, failure=k, **v) for i, (k, v) in enumerate(checks)],
                      fail=fail, feedback=FEEDBACK[fail], rank=rank, passed=fail=="none",
                      improved=best is None or rank < best["rank"])
    except (KeyError, ValueError, FloatingPointError, OverflowError) as exc:
        result["error"] = str(exc)
    return result


BASE = '''"""Dimensionless chain velocities use v = dx/dt divided by omega0."""
import numpy as np


def substeps(case):
    return {clock}


def step(x, v, tau):
    delta = np.diff(x, axis=-1)
    v[:, 1:-1] += tau * np.diff(delta, axis=-1)
{supports}
    return x + tau * v, v


def body(q, u, dt, omega, zeta):
    # Trapezoidal step for one damped mode following a unit impulse.
    a, d = dt / 2, 2 * zeta * omega
    b = q + a * u
    c = (1 - a * d) * u - a * omega**2 * q
    un = (c - a * omega**2 * b) / (1 + a * d + a**2 * omega**2)
    return b + a * un, un
'''


def propose(history):
    previous = next((r for r in reversed(history) if not r["error"]), None)
    failure = previous["fail"] if previous else None
    pinned = failure is not None
    fine = pinned and failure != "ends"
    supports = ("    x[:, (0, -1)] = 0.\n    v[:, (0, -1)] = 0." if pinned else
                "    v[:, 0] += tau * delta[:, 0]\n    v[:, -1] -= tau * delta[:, -1]")
    reason = {
        None: "Try velocity-first Euler on a 2 ms clock with unconstrained ends.",
        "ends": "Fix the positions and velocities at the two supports. Keep the original step size.",
        "step": "Keep both supports fixed and split each 2 ms interval according to the chain stiffness.",
        "operator": "Use the full interior stencil and advance velocity before displacement.",
        "body": "Apply the trapezoidal rule to the damped body mode at 48 kHz.",
    }[failure]
    code = BASE.format(clock='case["count"]' if fine else "1", supports=supports)
    return code, dict(author="local", method="velocity_first", reason=reason,
                      substeps="per chain" if fine else 1)


def brief(settings, history, best_code):
    last = history[-1] if history else {}
    return (
        "Write one Python module using NumPy. Return source without Markdown.\n"
        "substeps(case) returns an integer 1 through 4096 for the 2 ms interval. "
        "The chain scale is omega0 = case['count'] / (2 * case['H']).\n"
        "step(x,v,tau) returns two float64 arrays of shape (3, intervals+1). "
        "Rows are three initial conditions. tau = h*omega0. Use pinned endpoints, "
        "v_next = v - tau*K*x and x_next = x + tau*v_next, with tridiagonal "
        "K = (-1,2,-1). v is in scaled units. Require h*omega_max < 2.\n"
        "body(q,u,dt,omega,zeta) returns two floats after one trapezoidal step "
        "of q'' + 2*zeta*omega*q' + omega**2*q=0, u=q'.\n"
        "Fixed inputs\n" + json.dumps(settings, indent=2) +
        "\nPrevious result\n" + json.dumps(last, indent=2) +
        "\nBest source so far\n" + best_code
    )
