"""Editable, external short tasks. Each preparation owns a new, immutable set of inputs."""

from contextlib import contextmanager
from pathlib import Path
import shlex
import shutil
import tempfile

from harness.resources import CONFIG
from harness.io import atomic_json, read_json
from ..actions import compile_keys, sample
from ..model import _rig, inspect_scene
from ..program import load_task

ROOT = Path(__file__).resolve().parents[3]
DRAFT = "h4d.humanoid.draft.v1"
HOLD = "hold_home_targets"
RIG_NAME = "unitree_g1_w02.json"


def default_rig():
    return CONFIG / RIG_NAME


def fresh(path):
    """Reject even a dangling symlink and never open an existing task as new work."""
    path = Path(path)
    if path.exists() or path.is_symlink():
        raise FileExistsError(f"Use a new directory, found {path}")
    path = path.resolve()
    protected = ROOT.parent if (ROOT.parent / "tasks").is_dir() else ROOT
    if path.is_relative_to(protected):
        raise ValueError("Keep drafts and simulation output outside the reusable checkout")
    return path


@contextmanager
def staging(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    # Sibling directories preserve all relative source paths in the bound manifest.
    with tempfile.TemporaryDirectory(prefix=".draft-", dir=path.parent) as temp:
        yield Path(temp)
        fresh(path)
        Path(temp).rename(path)


def hold(task_id):
    return {"task_id": task_id, "template": HOLD}


def recipe(path, task_id, keys):
    model, info = inspect_scene(path / "rig.json", path / "scene.xml")
    if keys == hold(task_id):
        step = info["dt_physics_s"]
        dt = step * max(1, round(0.002 / step))
        q = model.key_ctrl[0].tolist()
        keys = dict(
            task_id=task_id, joints=info["joints"], dt_s=dt, time_s=[0, 100 * dt], angles_rad=[q, q]
        )
    if not isinstance(keys, dict) or keys.get("task_id") != task_id:
        raise ValueError("Use the same task_id in the draft and the joint keys")
    sample(keys, info["joints"], model.key_ctrl[0], info["control_range_rad"], info["dt_physics_s"])
    return keys


def create(destination, task_id, *, rig=None, scene=None, keys=None):
    """Create a task without scanning any current or previous experiment directory."""
    dst = fresh(destination)
    if not isinstance(task_id, str) or not task_id.strip():
        raise ValueError("A nonempty task_id is required")
    if keys is not None and scene is None:
        raise ValueError("Provide --scene to check the joint recipe")
    with staging(dst) as path:
        shutil.copyfile(default_rig() if rig is None else rig, path / "rig.json")
        robot = read_json(path / "rig.json")
        _rig(robot)
        program = hold(task_id)
        if scene is not None:
            shutil.copyfile(scene, path / "scene.xml")
            program = recipe(path, task_id, program if keys is None else read_json(keys))
        atomic_json(path / "keys.json", program)
        atomic_json(
            path / "task.json",
            dict(
                format=DRAFT,
                task_id=task_id,
                objective="",
                acceptance=[],
                pipeline={"profile": "humanoid_short"},
                model=robot["model"],
            ),
        )
        atomic_json(path / "inputs.json", dict(rig="rig.json", scene="scene.xml", keys="keys.json"))
        atomic_json(
            path / "runtime.json",
            dict(
                python_executable=None,
                backend="MuJoCo",
                node=None,
                solver_session=None,
                wasm_package=None,
                model_weights=[],
            ),
        )
        command = ROOT / "harness.sh"
        start = "bash " + shlex.quote(str(command)) if command.is_file() else "h4d"
        launcher = path / "harness.sh"
        launcher.write_text("#!/usr/bin/env bash\nset -euo pipefail\nexec " + start + ' "$@"\n')
        launcher.chmod(0o755)
        (path / "TASK.md").write_text(TASK)
    return dict(
        status="READY_TO_PREPARE" if scene is not None else "NEEDS_SCENE",
        profile="humanoid_short",
        task_id=task_id,
        directory=str(dst),
        model=robot["model"],
        axes=sum(map(len, robot["groups"].values())),
        next="From the draft, run bash harness.sh humanoid prepare . rev01"
        if scene is not None
        else "Supply scene.xml with a single home key. See TASK.md",
    )


def prepare(draft, destination):
    """Freeze copies before compiling so changing tomorrow's draft preserves today's trial."""
    dst = fresh(destination)
    draft = Path(draft).resolve(strict=True)
    task = read_json(draft / "task.json")
    if (
        not isinstance(task, dict)
        or task.get("format") != DRAFT
        or task.get("pipeline") != {"profile": "humanoid_short"}
    ):
        raise ValueError("Expected a humanoid_short draft")
    paths = read_json(draft / "inputs.json")
    if paths != {"rig": "rig.json", "keys": "keys.json", "scene": "scene.xml"}:
        raise ValueError("Expected the local rig.json, keys.json and scene.xml inputs")
    with staging(dst) as path:
        inputs = path / "inputs"
        inputs.mkdir()
        for name in paths.values():
            shutil.copyfile(draft / name, inputs / name)
        if read_json(inputs / "rig.json")["model"] != task["model"]:
            raise ValueError("Check the model named in the rig and draft")
        keys = recipe(inputs, task["task_id"], read_json(inputs / "keys.json"))
        atomic_json(inputs / "keys.json", keys)
        result = compile_keys(
            inputs / "rig.json", inputs / "scene.xml", inputs / "keys.json", path / "program"
        )
    manifest = dst / "program/task.json"
    load_task(manifest)
    return dict(result, manifest=str(manifest), snapshot=str(dst / "inputs"))


TASK = """# Floating-base short task

Write the objective and acceptance criteria in task.json. Edit this draft before preparing a revision. inputs.json names the local inputs and runtime.json records the environment. Set H4D_PYTHON, MJ_WASM, SW_SOLVER and Node.js as described in the humanoid guide. Run these commands from the draft.

1. Review the base, feet, probes and joint groups in rig.json. Supply a self-contained scene.xml with one home key, directly driven hinges and torque-limited position actuators. Leave the base and manipulated object free.
2. In keys.json specify task_id, joints, dt_s, time_s and angles_rad. Each row uses the joint column order. Start at zero and place keys on the control grid. The terminal key is excluded from commands. Other joints keep their home targets.
3. The initial hold_home_targets template holds commands for 100 ticks. It tests the model and may lose balance. Inspect the expanded template in rev01/inputs/keys.json.
4. Evaluate task success separately from numerical replay. Hardware performance requires independent evidence.

    bash harness.sh humanoid prepare . rev01
    bash harness.sh humanoid inspect rev01/program/task.json
    bash harness.sh humanoid run rev01/program/task.json trial01
    bash harness.sh humanoid verify trial01
    bash harness.sh humanoid trace trial01 "$JOINT" 0

Choose JOINT from the driven joint names in rig.json. Keep the original inputs, code and records. Use rev02 and trial02 for a modified draft. Run the prepared program, never a draft task.json.
"""
