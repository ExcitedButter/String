"""Task-configured evidence dependencies, independent of object/robot names.

Receipts attest assessed evidence; they are not automatic scientific proof.
No missing-policy fallback: draft tasks cannot authorize research runs.
"""
import math
from pathlib import Path
from .io import digest, file_record, read_json, verify_record

PROFILES = {
    "reconstruction": {"observation"},
    "physical_identification": {"observation", "physics_fit", "physics_validation"},
    "robot_manipulation": {"observation", "physics_fit", "physics_validation", "manipulation", "interaction_transfer"},
    "human_object_transfer": {"observation", "physics_fit", "physics_validation", "mano_replay", "manipulation", "interaction_transfer"},
}
# Offline prescribed-motion evidence is available after object freezing, but is
# not a finite-drive MANO/robot execution receipt or an accepted candidate mode.
for _profile, _phases in PROFILES.items():
    if _profile != "reconstruction":
        _phases.add("offline_evaluation")
CHECKS = {
    "calibration": {"camera_intrinsics", "camera_extrinsics", "time_alignment", "metric_scale", "shared_frame", "reprojection_review", "capture_configuration_review", "ir_geometry_review", "rgb_ir_alignment_review"},
    "target_4d": {"time_coverage", "multiview_geometry", "multiview_joint_optimization", "hand_model_selection_review", "temporal_continuity", "topology_review", "occlusion_uncertainty_accounted", "hand_geometry", "hand_object_alignment", "multiview_replay_review", "joint_hand_object_optimization", "depth_pointcloud_validity", "hand_identity", "contact_material_regions", "grasp_release_events", "interaction_topology_review", "transfer_critical_ambiguities_resolved"},
    "mano_replay": {"full_target_interval", "finite_stable_dynamics", "native_hand_object_contact", "free_object_dynamics", "event_order", "release_and_final_state", "multiview_comparison", "acceptable_residuals", "state_continuity"},
    "robot_setup": {"kinematic_tree", "base_transforms", "end_effector_mounts", "frame_calibration", "collision_geometry"},
}
TARGET_RECEIPTS = {"target_4d", "mano_replay"}
OBSERVATION_RECEIPTS = ("calibration", "target_4d")
HUMAN_4D_CHECKS = {"hand_model_selection_review", "hand_geometry", "hand_object_alignment",
                   "joint_hand_object_optimization", "hand_identity"}
FIT_OBSERVATION_CHECKS = {"geometry", "timing", "boundary_motion", "uncertainty",
                          "material_correspondence_review", "event_roles"}


def joint_robot(policy):
    """Explicit opt-in; missing fields retain the legacy task contract."""
    return isinstance(policy, dict) and policy.get("physics_workflow", "fit_then_freeze") == "joint_robot"


def identification_datasets(policy):
    """Task footage may supply identification evidence without a separate video."""
    return policy.get("fit_datasets") or ([policy["target"]["dataset"]] if joint_robot(policy) else [])


def valid_window(window):
    return (isinstance(window, list) and len(window) == 2 and
            all(type(t) in (int, float) and math.isfinite(t) for t in window) and 0 <= window[0] < window[1])


def validate_pipeline(policy):
    if not isinstance(policy, dict) or policy.get("profile") not in PROFILES:
        raise ValueError("Declare task.pipeline.profile; a draft cannot authorize research runs")
    profile = policy["profile"]
    if policy.get("physics_workflow", "fit_then_freeze") not in {"fit_then_freeze", "joint_robot"}:
        raise ValueError("Unknown physics_workflow")
    if type(policy.get("require_mano_physics", True)) is not bool:
        raise ValueError("require_mano_physics must be boolean")
    if joint_robot(policy) and (profile not in {"robot_manipulation", "human_object_transfer"} or
                               (profile == "human_object_transfer" and policy.get("require_mano_physics", True))):
        raise ValueError("joint_robot requires a robot profile without mandatory MANO physics")
    if profile != "reconstruction":
        datasets = policy.get("fit_datasets")
        if (not isinstance(datasets, list) or (not datasets and not joint_robot(policy)) or
                any(not isinstance(x, str) or not x.strip() for x in datasets) or len(set(datasets)) != len(datasets)):
            raise ValueError("Declare distinct fitting/validation source dataset IDs")
    if profile in {"reconstruction", "human_object_transfer"} or joint_robot(policy):
        target = policy.get("target", {})
        if not isinstance(target, dict) or not target.get("dataset") or not valid_window(target.get("window_s")):
            raise ValueError("Declare the target dataset and actual requested time window")
        tol = policy.get("boundary_tolerance_s", 0)
        if (type(tol) not in (int, float) or not math.isfinite(tol) or tol < 0 or
                tol >= (target["window_s"][1] - target["window_s"][0]) / 2):
            raise ValueError("Invalid time-boundary tolerance")
    if profile == "human_object_transfer" and (type(policy.get("hand_count")) is not int or policy["hand_count"] not in (1, 2)):
        raise ValueError("Declare one or two observed human hands")
    if profile in {"robot_manipulation", "human_object_transfer"}:
        if not isinstance(policy.get("robot_setup_kind"), str) or not policy["robot_setup_kind"].strip():
            raise ValueError("Declare the requested robot setup; no default robot is assumed")
    return policy


def required_receipts(policy, phase):
    validate_pipeline(policy)
    if phase not in PROFILES[policy["profile"]]:
        raise ValueError("Phase is outside this task profile: " + phase)
    if phase == "observation":
        return []
    if phase in {"physics_fit", "physics_validation", "offline_evaluation"}:
        return list(OBSERVATION_RECEIPTS)
    if policy["profile"] == "robot_manipulation":
        return list(OBSERVATION_RECEIPTS) + ["robot_setup"]
    observations = list(OBSERVATION_RECEIPTS)
    if phase == "mano_replay":
        return observations
    return observations + (["mano_replay"] if policy.get("require_mano_physics", True) else []) + ["robot_setup"]


def observation_binding(gate):
    return {"pipeline_digest": gate["pipeline_digest"], "receipts": {
        name: gate["receipts"][name]["sha256"] for name in OBSERVATION_RECEIPTS}}


def _fit_observations(receipt, policy, calibration_hash, verify_files):
    windows = receipt.get("fit_observations")
    if not isinstance(windows, list) or not windows:
        raise ValueError("Joint 4D must include reviewed fit observations")
    datasets, files = set(), []
    for item in windows:
        if (not isinstance(item, dict) or item.get("dataset") not in policy["fit_datasets"] or
                item.get("status") != "PASS" or not valid_window(item.get("window_s")) or
                not item.get("assessment") or not item.get("evidence") or
                item.get("calibration_sha256") != calibration_hash or
                any(item.get("checks", {}).get(k) is not True for k in FIT_OBSERVATION_CHECKS)):
            raise ValueError("Invalid or unreviewed fit observations in joint 4D")
        datasets.add(item["dataset"])
        for record in item["evidence"]:
            if verify_files:
                verify_record(record)
            files.append(record)
    if datasets != set(policy["fit_datasets"]):
        raise ValueError("Joint 4D is missing fit dataset observations")
    return files


def authorize_transfer(spec, workspace, state, verify_files=True):
    policy = validate_pipeline(state["task"].get("pipeline"))
    phase = spec["phase"]
    required = required_receipts(policy, phase)
    if phase == "offline_evaluation" and spec.get("actor_kind") == "robot":
        required.append("robot_setup")
    policy_digest = digest(policy)
    prefix = "STAGE_PREREQUISITES: "
    if phase in {"physics_fit", "physics_validation"}:
        sources = spec.get("source_datasets", [])
        if (not isinstance(sources, list) or not sources or not set(sources) <= set(identification_datasets(policy))):
            raise ValueError(prefix + "Fit/validation must declare allowed source datasets")
        if phase == "physics_validation" and spec.get("validation_scope") != "object_fit":
            raise ValueError(prefix + "Declare object_fit validation; human/robot work has separate phases")
    records, receipts, evidence = {}, {}, []
    frozen = state.get("frozen_physics") or {}
    for name in required:
        path = Path(workspace.root) / "prerequisites" / (name + ".json")
        if not path.is_file():
            raise ValueError(prefix + "Missing accepted " + name)
        record = file_record(path, name)
        receipt = read_json(path)
        if (receipt.get("status") != "PASS" or receipt.get("kind") != name or
                receipt.get("pipeline_digest") != policy_digest or receipt.get("task_revision") != state["revision"]):
            raise ValueError(prefix + "Stale or unaccepted " + name)
        if not receipt.get("assessment") or not receipt.get("evidence"):
            raise ValueError(prefix + "Evidence-backed assessment required for " + name)
        checks = CHECKS[name]
        if name == "target_4d" and policy["profile"] != "human_object_transfer":
            checks = checks - HUMAN_4D_CHECKS
        if any(receipt.get("checks", {}).get(key) is not True for key in checks):
            raise ValueError(prefix + "Incomplete checks for " + name)
        if name == "calibration":
            needed = set(policy.get("fit_datasets", []))
            if policy.get("target"):
                needed.add(policy["target"]["dataset"])
            if not set(needed) <= set(receipt.get("datasets", [])):
                raise ValueError(prefix + "Calibration does not cover the requested datasets")
        if name in TARGET_RECEIPTS and policy.get("target"):
            window, target = receipt.get("window_s"), policy["target"]
            tol = policy.get("boundary_tolerance_s", 0)
            if (receipt.get("dataset") != target["dataset"] or not valid_window(window) or
                    window[0] > target["window_s"][0] + tol or window[1] < target["window_s"][1] - tol):
                raise ValueError(prefix + "Wrong dataset or incomplete window for " + name)
        if name == "target_4d":
            if receipt.get("calibration_sha256") != records["calibration"]["sha256"]:
                raise ValueError(prefix + "4D must bind accepted calibration")
            if policy["profile"] == "human_object_transfer" and (
                    receipt.get("hand_model") != "MANO" or receipt.get("hand_count") != policy["hand_count"]):
                raise ValueError(prefix + "4D must contain the requested human hand geometry")
            if policy.get("fit_datasets"):
                evidence.extend(_fit_observations(receipt, policy, records["calibration"]["sha256"], verify_files))
            if policy.get("target"):
                from .temporal import validate_temporal_review
                evidence.extend(validate_temporal_review(receipt, verify_files))
        if name == "mano_replay":
            if receipt.get("target_4d_sha256") != records["target_4d"]["sha256"]:
                raise ValueError(prefix + name + " must bind accepted 4D")
        if name == "mano_replay":
            if (receipt.get("physics_version") != frozen.get("version") or
                    receipt.get("discretization_digest") != frozen.get("discretization_digest")):
                raise ValueError(prefix + "Require native human replay of the current frozen object")
            from .mano import authorize_mano, accepted_result
            mano = authorize_mano(receipt, state, records["target_4d"], verify_files)
            evidence.extend(mano["files"])
            evidence.extend(accepted_result(receipt.get("mano_result"), mano, verify_files=verify_files))
        if name == "robot_setup":
            if receipt.get("setup_kind") != policy["robot_setup_kind"]:
                raise ValueError(prefix + "Robot setup does not match this task")
            setup_digest = receipt.get("robot_setup_digest", "")
            if (len(setup_digest) != 64 or any(c not in "0123456789abcdef" for c in setup_digest) or
                    spec.get("robot_setup_digest") != setup_digest):
                raise ValueError(prefix + "Bind the exact accepted robot setup digest")
        for item in receipt["evidence"]:
            if verify_files:
                verify_record(item)
        records[name], receipts[name] = record, receipt
        evidence.extend([record] + receipt["evidence"])
    if required and spec.get("prerequisites") != {k: v["sha256"] for k, v in records.items()}:
        raise ValueError(prefix + "Bind all prerequisite hashes for this phase")
    gate = {"pipeline_digest": policy_digest, "receipts": records, "files": evidence}
    if required and frozen and frozen.get("observation_prerequisites") != observation_binding(gate):
        raise ValueError(prefix + "Frozen physics must bind this accepted joint 4D version; revalidate/refreeze explicitly")
    if phase == "mano_replay":
        from .mano import authorize_mano
        gate["mano"] = authorize_mano(spec, state, records["target_4d"], verify_files)
        gate["files"].extend(gate["mano"]["files"])
    return gate
