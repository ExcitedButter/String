"""Create task-owned configuration, never copy previous experiment outputs."""
from pathlib import Path
import shlex

from .io import atomic_json, read_json
from .transfer_gate import PROFILES
from .resources import CONFIG, ROOT


def create_task(destination, object_id, profile):
    if profile == "humanoid_short":
        from harness.humanoid.authoring import create
        return create(destination, object_id)
    target = Path(destination).resolve()
    if target == ROOT or ROOT in target.parents:
        raise ValueError("Create task workspaces outside the reusable harness directory")
    if profile not in PROFILES or not object_id.strip():
        raise ValueError("Declare a supported profile and object_id")
    if target.exists():
        raise ValueError("Task directory already exists; refusing to mix histories")
    policy = {"profile": profile}
    if profile != "reconstruction":
        policy["fit_datasets"] = []
    if profile in {"reconstruction", "human_object_transfer"}:
        policy.update(target={"dataset": None, "window_s": None}, boundary_tolerance_s=0)
    shared = read_json(CONFIG / "dual_hand_yam_box.json")
    policy["capture_setup_id"] = shared["capture_setup_id"]
    if profile == "human_object_transfer":
        policy["hand_count"] = shared["hand_count"]
        policy.update({key: shared[key] for key in ("physics_workflow", "require_mano_physics")})
    if profile in {"robot_manipulation", "human_object_transfer"}:
        policy["robot_setup_kind"] = shared["robot_setup_kind"]
    task = {"object_id": object_id, "objective": "", "mode": {
        "reconstruction": "reconstruction_4d", "physical_identification": "physics_fit",
        "robot_manipulation": "manipulation", "human_object_transfer": "interaction_transfer"}[profile],
        "deliverable_claims": [], "pipeline": policy,
        "constraints": {"raw_data": "read_only", "prior_task_outputs": "excluded"}}
    target.mkdir(parents=True, exist_ok=False)
    atomic_json(target / "task.json", task)
    atomic_json(target / "inputs.json", {"capture_setup_id": shared["capture_setup_id"],
                                         "datasets": [], "calibrations": [], "public_assets": []})
    atomic_json(target / "runtime.json", {"python_executable": None, "backend": "mujoco", "device": None,
                                         "model_weights": [], "asset_paths": []})
    (target / ".agents").symlink_to(ROOT / ".agents", target_is_directory=True)
    (target / ".codex").mkdir()
    (target / ".codex/agents").symlink_to(ROOT / ".codex/agents", target_is_directory=True)
    (target / "docs").symlink_to(ROOT / "harness/docs", target_is_directory=True)
    command = ROOT / "harness.sh"
    start = "bash " + shlex.quote(str(command)) if command.is_file() else "h4d"
    (target / "harness.sh").write_text(
        "#!/usr/bin/env bash\nset -euo pipefail\nexec " + start + ' "$@"\n')
    (target / "AGENTS.md").write_text(
        "# Current task\n\nRead " + str(ROOT / "AGENTS.md") +
        " followed by TASK.md, task.json, inputs.json and runtime.json.\n"
        "Keep work here. Leave the shared harness intact. Use evidence from this task only.\n"
        "The lead agent plans experiments and recovery. Context and history queries are optional.\n"
        "Use the shared contracts for formal experiments, freezing and acceptance. Incomplete "
        "configuration cannot establish a fit or a passing result.\n")
    (target / "TASK.md").write_text("""# New task

Record the requested object and objective in task.json.

1. Register raw inputs, calibration and public assets in inputs.json. The default cameras are cam1, cam2 and head, each with RGB and stereo IR. Check stream profiles, synchronization and extrinsics. Recalibrate changed or unverified mounts. Use depth only with reliable provenance and alignment.
2. Review the footage. Select target intervals, fit events and holdouts. Complete pipeline and deliverable_claims.
3. Record your environment in runtime.json and set H4D_PYTHON explicitly. The runtime file is descriptive.
4. When formal experiments or acceptance require it, run bash harness.sh init research task.json. Use the existing interfaces to change actual goals, constraints and scientific bindings. Ordinary method choices need no steering record.
5. Follow docs/PIPELINE.md. Store runs, reconstruction, parameters, logs and videos here.

The default path starts with joint geometric 4D reconstruction and initial physics estimates. Explore motion and parameters with YAM and Sharpa, then verify a fixed model over the full interval. A separate fit clip or complete MANO simulation is optional.

Summarize the intended result, necessary folds or topology, and final shape here. Separate the user's requirements, observed evidence and uncertain interpretations. Leave hand roles, grips, paths and timing free unless the result requires them.

The workspace separates paths and context. A strict blind evaluation needs separate mounts or a container.
""")
    return {"status": "NEEDS_TASK_INPUTS", "directory": str(target), "profile": profile,
            "next": "Fill task.json/inputs.json/runtime.json, then init research task.json",
            "filesystem_sandbox": False}
