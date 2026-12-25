"""A closed admission contract for designed, floating-base simulations.

Only this module's executor can be admitted. This phase supplies numerical
evidence for a short task. It cannot adopt a transfer, freeze an object or
make a manipulation candidate eligible for a research workspace.
"""

import os
import shutil
import sys
from pathlib import Path

from harness.io import digest, file_record, read_json, verify_record
from .program import load_task

HERE = Path(__file__).resolve().parent
HARNESS = HERE.parents[1]
PHASE = "humanoid_short"


def dependencies():
    from String_World import paths as world
    solver = Path(world.SOLVER).resolve()
    node = shutil.which("node")
    if not node or not os.environ.get("MJ_WASM"):
        raise ValueError("Set MJ_WASM to the MuJoCo JS package directory and put Node.js on PATH")
    wasm = Path(os.environ["MJ_WASM"]).resolve()
    return dict(
        node=str(Path(node).resolve(strict=True)),
        session=str((solver / "solvers/mujoco/session.mjs").resolve(strict=True)),
        js=str((wasm / "mujoco.js").resolve(strict=True)),
        wasm=str((wasm / "mujoco.wasm").resolve(strict=True)),
    )


def job(path, cached=None):
    path = Path(path).resolve(strict=True)
    task, bound = load_task(path, verify=cached is None)
    runtime = dependencies()
    inputs = [(path, "manifest")]
    inputs.extend((p, "harness") for p in sorted(HERE.glob("*.py")))
    inputs.append((HERE / "session.mjs", "driver"))
    inputs.extend(
        (HARNESS / "harness" / n, "harness") for n in ("io.py", "physics_gate.py", "runner.py", "__main__.py")
    )
    inputs.extend((Path(v), k) for k, v in runtime.items())
    if cached is None:
        records = [file_record(p, role) for p, role in inputs]
    else:
        records = cached[: len(inputs)]
        if [(r["path"], r["role"]) for r in records] != [(str(p), role) for p, role in inputs] or records[
            0
        ] != file_record(path, "manifest"):
            raise ValueError("Humanoid inputs changed during execution")
    records = records + bound
    identity = dict(
        manifest=str(path),
        task_id=task["task_id"],
        controller=task["controller"],
        scope="authored_rigid_position_control",
        runtime=runtime,
        digest=digest(records),
    )
    outputs = [
        dict(
            path="result.json",
            format="json",
            required_keys=["task_id", "controller", "numerics", "motion"],
            required_values={"numerically_verified": True, "task_id": task["task_id"]},
        ),
        dict(path="model.json", format="json", required_keys=["groups", "joints", "axes", "stride"]),
        dict(path="backend.json", format="json", required_keys=["ticks", "joints", "version"]),
        dict(path="trajectory.npz", format="npz"),
        dict(path="support.npz", format="npz"),
        dict(path="contacts.json", format="json", required_keys=["fields", "records"]),
        dict(path="scene.xml", format="file"),
        dict(path="targets.bin", format="file"),
        dict(path="states.bin", format="file"),
    ]
    return dict(
        phase=PHASE,
        question="What motion results from the named drives on a free humanoid?",
        task_revision=task["revision"],
        identity=identity,
        files=records,
        argv=[sys.executable, "-Bu", "-m", "harness.humanoid.execute", str(path)],
        cwd=str(HARNESS),
        expected_outputs=outputs,
        wall_timeout_s=3600,
    )


def authorize_short(spec, verify_files=True):
    path = spec["identity"]["manifest"]
    expected = job(path, cached=None if verify_files else spec["files"])
    if digest(expected) != digest(spec):
        raise ValueError("Use the canonical humanoid short-task request")
    return dict(phase=PHASE, task_revision=spec["task_revision"], **spec["identity"])


def verify_run(path):
    from harness.runner import inspect_run

    root = Path(path)
    receipt = inspect_run(root)
    if receipt["status"] != "completed":
        raise ValueError("Incomplete or changed run: " + receipt["status"])
    spec = read_json(root / "spec.json")
    if (
        spec.get("phase") != PHASE
        or spec["identity"] != receipt["identity"]
        or spec["files"] != receipt["files"]
        or authorize_short(spec) != receipt["physics_gate"]
        or spec["argv"] != receipt["argv"]
        or spec["cwd"] != receipt["cwd"]
    ):
        raise ValueError("Run receipt does not match the bound task or executor")
    if [r["path"] for r in receipt["outputs"]] != [
        str((root / o["path"]).resolve()) for o in spec["expected_outputs"]
    ]:
        raise ValueError("Incomplete evidence manifest")
    for r in receipt["files"]:
        verify_record(r)
    result = read_json(root / "result.json")
    if not result["numerically_verified"] or result["task_id"] != receipt["identity"]["task_id"]:
        raise ValueError("Numeric verification failed")
    return result
