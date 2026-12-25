"""Synthetic contract fixtures only; no real MANO or object result."""
from pathlib import Path
from harness.io import atomic_json, file_record, read_json
from harness.mano import EXECUTION, FINAL_CHECKS, authorize_mano


def make_plan(root, state, target):
    root = Path(root)
    evidence = read_json(target["path"])["evidence"]
    limits = root / "hand_limits.json"
    atomic_json(limits, {"actuators": [{"name": "wrist_x", "force_range": [-5, 5]},
                                      {"name": "finger", "force_range": [-1, 1]}]})
    frozen = state["frozen_physics"]
    plan = {"schema_version": 1, "task_revision": state["revision"],
            "physics_version": frozen["version"], "discretization_digest": frozen["discretization_digest"],
            "target_4d_sha256": target["sha256"], "source_window_s": state["task"]["pipeline"]["target"]["window_s"],
            "adjustable_controls": ["wrist_targets", "finger_targets", "timing", "control_gains"],
            "task_success_definition": "Synthetic contract fixture; not a physical success claim",
            "task_checks": ["stable_grasp", "lift", "target_action"],
            "metrics": {"reference_deviation": {"maximum": 0.01, "unit": "m", "rationale": "Synthetic threshold"}},
            "reference_trajectory": evidence[0], "interaction_constraints": evidence[1],
            "hand_model": evidence[2], "actuation_limits": file_record(limits)}
    path = root / "mano_plan.json"
    atomic_json(path, plan)
    record = file_record(path)
    return authorize_mano({**EXECUTION, "mano_plan": record}, state, target)


def write_result(root, lock, status="PASS", attempt_kind="validation", write_usage=True):
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    artifacts = {}
    for name, value in (("controls", {"fixture": True, "finger_target": 0.3}),
                        ("rollout", {"fixture": True, "event": "synthetic final task"}),
                        ("baseline_controls", {"fixture": True, "finger_target": 0.1}),
                        ("baseline_rollout", {"fixture": True, "event": "synthetic slip"}),
                        ("time_mapping", {"fixture": True, "source_window_s": lock["target_window_s"]})):
        path = root / (name + ".json")
        atomic_json(path, value)
        artifacts[name] = file_record(path)
    if write_usage:
        entry = {"execution": EXECUTION, "actuation_limits_digest": lock["actuation_limits_digest"]}
        atomic_json(root / "mano_usage.json", {"plan_sha256": lock["plan"]["sha256"], "initial": entry, "final": entry})
    history = {"selected_trial": "corrected", "trials": [
        {**lock["bindings"], "id": "baseline", "kind": "baseline", "change": "Initial reconstruction reference",
         "observed_outcome": "Synthetic slip", "controls": artifacts["baseline_controls"], "rollout": artifacts["baseline_rollout"]},
        {**lock["bindings"], "id": "corrected", "kind": "correction", "change": "Synthetic finger target adjustment",
         "observed_outcome": "Synthetic task condition met", "controls": artifacts["controls"], "rollout": artifacts["rollout"]}]}
    atomic_json(root / "optimization_log.json", history)
    result = {**lock["bindings"], "schema_version": 1, "plan_sha256": lock["plan"]["sha256"],
              "status": status, "attempt_kind": attempt_kind, "assessment": "Synthetic test, not physical evidence",
              "source_window_s": lock["target_window_s"], "controls": artifacts["controls"], "rollout": artifacts["rollout"],
              "time_mapping": artifacts["time_mapping"], "execution_usage": file_record(root / "mano_usage.json"),
              "optimization_log": file_record(root / "optimization_log.json"),
              "metrics": {"reference_deviation": 0.005},
              "checks": dict.fromkeys(FINAL_CHECKS | set(lock["definition"]["task_checks"]), True)}
    atomic_json(root / "mano_result.json", result)
    return file_record(root / "mano_result.json")
