"""Contracts for physics-enabled MANO action optimization and full-task validation.

These checks bind honest adapters' evidence. They do not implement a MANO hand,
an optimizer, or infer actual simulator settings from arbitrary worker code.
"""
import math
import os
from pathlib import Path
from .io import atomic_json, digest, file_record, read_json, verify_record

EXECUTION = {
    "hand_model": "MANO", "physics_enabled": True, "execution_mode": "native_contact",
    "hand_actuation": "finite_force", "hand_state_overwrite": False,
    "object_state_overwrite": False, "object_attachments": False,
    "object_tracking_forces": False, "robot_model_absent": True,
}
ADJUSTABLE = {"wrist_targets", "finger_targets", "timing", "control_gains"}
FINAL_CHECKS = {"finite_stable_dynamics", "native_hand_object_contact", "free_object_dynamics",
                "actuation_limits_respected", "state_continuity", "interaction_relations_preserved",
                "task_completed", "release_and_final_state", "reference_deviation_acceptable"}


def _record(value, verify_files=True):
    if not isinstance(value, dict) or not {"path", "sha256", "bytes"} <= value.keys() or value["bytes"] <= 0:
        raise ValueError("MANO evidence requires a nonempty hashed file record")
    if verify_files:
        verify_record(value)
    return value


def _finite(x):
    return type(x) in (int, float) and math.isfinite(x)


def _execution(value):
    for key, expected in EXECUTION.items():
        if type(value.get(key)) is not type(expected) or value[key] != expected:
            raise ValueError("MANO physical execution requires %s=%r" % (key, expected))


def authorize_mano(spec, state, target_record, verify_files=True):
    _execution(spec)
    frozen = state.get("frozen_physics")
    if not frozen:
        raise ValueError("MANO optimization requires frozen object physics")
    bindings = {"task_revision": state["revision"], "physics_version": frozen["version"],
                "discretization_digest": frozen["discretization_digest"],
                "target_4d_sha256": target_record["sha256"]}
    plan_record = _record(spec.get("mano_plan"), verify_files)
    plan = read_json(plan_record["path"])
    if plan.get("schema_version") != 1 or any(plan.get(k) != v for k, v in bindings.items()):
        raise ValueError("MANO plan must bind the current joint 4D and frozen object")
    target_window = state["task"]["pipeline"]["target"]["window_s"]
    if plan.get("source_window_s") != target_window:
        raise ValueError("MANO plan must target the full requested interaction")
    controls = plan.get("adjustable_controls")
    if not isinstance(controls, list) or not controls or not set(controls) <= ADJUSTABLE:
        raise ValueError("MANO optimization may adjust wrist/finger targets, timing and control gains only")
    metrics = plan.get("metrics")
    if not isinstance(metrics, dict):
        raise ValueError("Register MANO acceptance metrics as an object before trials")
    for rule in metrics.values():
        if (not isinstance(rule, dict) or not _finite(rule.get("maximum")) or rule["maximum"] < 0 or
                not rule.get("unit") or not rule.get("rationale")):
            raise ValueError("MANO metrics need a finite maximum, unit and evidence-based rationale")
    if not plan.get("task_success_definition"):
        raise ValueError("Define the full interaction success conditions before MANO trials")
    task_checks = plan.get("task_checks")
    if (not isinstance(task_checks, list) or not task_checks or
            any(not isinstance(k, str) or not k.strip() for k in task_checks) or
            len(set(task_checks)) != len(task_checks)):
        raise ValueError("Declare explicit task checks such as stable_grasp, lift and target_action")
    files = [plan_record]
    for name in ("reference_trajectory", "interaction_constraints", "hand_model", "actuation_limits"):
        files.append(_record(plan.get(name), verify_files))
    target_evidence = read_json(target_record["path"])["evidence"]
    evidence_ids = {(r["path"], r["sha256"]) for r in target_evidence}
    if any((plan[k]["path"], plan[k]["sha256"]) not in evidence_ids
           for k in ("reference_trajectory", "interaction_constraints")):
        raise ValueError("MANO references must be artifacts of the accepted joint 4D")
    limits = read_json(plan["actuation_limits"]["path"])
    actuators = limits.get("actuators", [])
    if not actuators or not isinstance(actuators, list):
        raise ValueError("Declare finite force limits for all hand and wrist actuators")
    names = set()
    for actuator in actuators:
        name, bounds = actuator.get("name"), actuator.get("force_range")
        if (not isinstance(name, str) or not name or name in names or
                not isinstance(bounds, list) or len(bounds) != 2 or
                not all(_finite(x) for x in bounds) or bounds[0] >= bounds[1]):
            raise ValueError("Each hand/wrist actuator needs a unique name and finite force_range")
        names.add(name)
    return {"plan": plan_record, "definition": plan, "bindings": bindings,
            "execution": EXECUTION, "actuation_limits_digest": digest(limits),
            "target_window_s": target_window, "files": files}


def record_mano_usage(actual_execution, actual_actuation_limits, when):
    """Worker reports settings read back from the compiled model, before/after stepping."""
    if when not in {"initial", "final"}:
        raise ValueError("MANO usage must be initial or final")
    lock = read_json(os.environ["H4D_MANO_LOCK"])
    _execution(actual_execution)
    limits_digest = digest(actual_actuation_limits)
    if limits_digest != lock["actuation_limits_digest"]:
        raise ValueError("Effective hand/wrist actuation limits differ from the MANO plan")
    path = Path(os.environ["H4D_RUN_DIR"]) / "mano_usage.json"
    usage = read_json(path) if path.exists() else {"plan_sha256": lock["plan"]["sha256"]}
    usage[when] = {"execution": EXECUTION, "actuation_limits_digest": limits_digest}
    atomic_json(path, usage)


def _usage(record, lock, verify_files=True):
    _record(record, verify_files)
    value = read_json(record["path"])
    expected = {"execution": EXECUTION, "actuation_limits_digest": lock["actuation_limits_digest"]}
    if value != {"plan_sha256": lock["plan"]["sha256"], "initial": expected, "final": expected}:
        raise ValueError("Missing or inconsistent effective MANO execution/actuation declaration")


def validate_result(record, lock, require_pass=False, verify_files=True):
    """Validate one attempt. Failed/partial trials remain usable diagnostic evidence."""
    _record(record, verify_files)
    result = read_json(record["path"])
    if (result.get("schema_version") != 1 or result.get("plan_sha256") != lock["plan"]["sha256"] or
            any(result.get(k) != v for k, v in lock["bindings"].items())):
        raise ValueError("MANO result must bind its plan, joint 4D and frozen object")
    if result.get("status") not in {"PASS", "FAIL", "INCOMPLETE"} or not result.get("assessment"):
        raise ValueError("MANO result requires an assessed scientific status")
    if result.get("attempt_kind") not in {"optimization", "validation"}:
        raise ValueError("Distinguish a MANO optimization trial from final validation")
    files = [record]
    root = Path(record["path"]).resolve().parent
    for name in ("controls", "rollout", "optimization_log", "execution_usage", "time_mapping"):
        item = _record(result.get(name), verify_files)
        if root not in Path(item["path"]).resolve().parents:
            raise ValueError("MANO selected outputs must belong to this attempt directory")
        files.append(item)
    _usage(result["execution_usage"], lock, verify_files)
    history = read_json(result["optimization_log"]["path"])
    trials = history.get("trials", [])
    if not trials or trials[0].get("kind") != "baseline":
        raise ValueError("MANO optimization history must include a reference-informed execution baseline")
    ids = set()
    selected = None
    for trial in trials:
        if (not isinstance(trial.get("id"), str) or not trial["id"] or trial["id"] in ids or
                not trial.get("observed_outcome") or not trial.get("change") or
                any(trial.get(k) != v for k, v in lock["bindings"].items())):
            raise ValueError("MANO trial history needs unique IDs, changes, outcomes and consistent bindings")
        ids.add(trial["id"])
        for name in ("controls", "rollout"):
            files.append(_record(trial.get(name), verify_files))
        if trial["id"] == history.get("selected_trial"):
            selected = trial
    if selected is None or any(selected[k]["sha256"] != result[k]["sha256"] for k in ("controls", "rollout")):
        raise ValueError("Selected MANO controls/rollout must match optimization history")
    values = result.get("metrics", {})
    if not isinstance(values, dict) or any(not _finite(v) or v < 0 for v in values.values()):
        raise ValueError("MANO metrics must be finite nonnegative measurements")
    if require_pass or result["status"] == "PASS":
        if result["status"] != "PASS" or result["attempt_kind"] != "validation":
            raise ValueError("Only full-task MANO validation PASS can be accepted")
        window = result.get("source_window_s")
        target = lock["target_window_s"]
        if (not isinstance(window, list) or len(window) != 2 or not all(_finite(t) for t in window) or
                window[0] > target[0] or window[1] < target[1] or window[0] >= window[1]):
            raise ValueError("MANO validation must cover the full target interval")
        if any(result.get("checks", {}).get(k) is not True
               for k in FINAL_CHECKS | set(lock["definition"]["task_checks"])):
            raise ValueError("MANO validation lacks full interaction/finite actuation acceptance")
        for name, rule in lock["definition"]["metrics"].items():
            if name not in values or values[name] > rule["maximum"]:
                raise ValueError("MANO acceptance metric failed: " + name)
    return files


def accepted_result(record, lock, verify_files=True):
    return validate_result(record, lock, require_pass=True, verify_files=verify_files)


def verify_outputs(root, gate):
    lock = gate.get("transfer_prerequisites", {}).get("mano")
    if lock is None:
        return []
    root = Path(root).resolve()
    _usage(file_record(root / "mano_usage.json"), lock)
    record = file_record(root / "mano_result.json", "mano_physical_attempt")
    files = validate_result(record, lock)
    if Path(read_json(record["path"])["execution_usage"]["path"]).resolve() != root / "mano_usage.json":
        raise ValueError("MANO result must bind this worker's effective execution declaration")
    return files
