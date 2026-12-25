"""Observation-bound exploratory physics and one final frozen object model.

This is an engineering gate, not a claim of unique material identification.
Like the research ledger, it assumes honest adapters, not hostile Python code.
"""
import copy
import os
from pathlib import Path

from .io import atomic_json, digest, file_record, now, read_json, verify_record

PHASES = {"humanoid_short", "solver_regression", "infrastructure", "observation", "physics_fit", "physics_validation", "offline_evaluation",
          "mano_replay", "manipulation", "interaction_transfer"}
FROZEN_PHASES = {"physics_validation", "offline_evaluation", "mano_replay", "manipulation", "interaction_transfer"}
HARD_CHECKS = {"finite_stable_dynamics", "valid_geometry", "valid_boundary"}


def bound_physics(gate):
    """One immutable definition per rollout, frozen or explicitly exploratory."""
    return gate.get("frozen_physics") or gate.get("physics_candidate")


def candidate_physics(state, candidate_id, verify_files=True, read_definition=read_json):
    """Resolve an existing Candidate, not a second physics-version registry."""
    candidate = state["candidates"].get(candidate_id)
    if not candidate or candidate["mode"] != "physics_fit" or candidate["task_revision"] != state["revision"]:
        raise ValueError("Require a current physics-fit candidate for exploratory physics")
    if digest(candidate["artifacts"]) != candidate["artifact_digest"]:
        raise ValueError("Physics candidate artifact identity changed")
    definition = candidate.get("physics_model", {})
    params, disc = definition.get("parameters"), definition.get("discretization")
    sources = definition.get("model_files", [])
    if not params or not disc or not sources:
        raise ValueError("physics_model needs parameters, discretization and model_files records")
    # Read only the selected small definition. All dependencies remain byte-bound.
    values = read_definition(params["path"])
    if not isinstance(values, dict) or not values:
        raise ValueError("Parameters must be a nonempty object-level JSON definition")
    if verify_files:
        _, mesh_definition, checked_asset = read_discretization(disc["path"])
    else:
        mesh_definition = read_definition(disc["path"])
    mesh_path = str(Path(mesh_definition["mesh_path"]).resolve())
    mesh = next((r for r in candidate["artifacts"] if r["path"] == mesh_path), None)
    if mesh is None or (verify_files and any(mesh[k] != checked_asset[k] for k in ("sha256", "bytes"))):
        raise ValueError("Selected mesh is not bound by the physics candidate")
    records = [params, disc, mesh] + sources
    if any(r not in candidate["artifacts"] for r in records):
        raise ValueError("All physics_model dependencies must belong to candidate artifacts")
    if verify_files:
        for record in candidate["artifacts"]:
            verify_record(record)
    from .transfer_gate import OBSERVATION_RECEIPTS
    observations = candidate.get("prerequisites", {})
    if set(observations) != set(OBSERVATION_RECEIPTS):
        raise ValueError("Physics candidate must bind calibration and joint 4D")
    return {"version": "candidate:" + candidate_id, "status": "EXPLORATORY_NOT_FIT_ACCEPTED",
            "task_revision": state["revision"], "candidate_id": candidate_id,
            "parameters": params, "parameters_digest": digest(values), "discretization": disc,
            "discretization_digest": digest(mesh_definition), "mesh": mesh,
            "files": candidate["artifacts"], "observation_receipts": observations}


def read_discretization(path):
    record = file_record(path, "frozen_discretization")
    value = read_json(record["path"])
    for key in ("representation", "collision_representation"):
        if not isinstance(value.get(key), str) or not value[key].strip():
            raise ValueError("Discretization needs " + key)
    for key in ("node_count", "element_count"):
        if type(value.get(key)) is not int or value[key] <= 0:
            raise ValueError("Discretization needs a positive integer " + key)
    if not isinstance(value.get("numerics"), dict) or not value["numerics"]:
        raise ValueError("Freeze effective solver, integrator, timestep and related numerical settings")
    # One selected rest mesh, not a collection of candidate resolutions.
    if not isinstance(value.get("mesh_path"), str):
        raise ValueError("Select exactly one rest mesh asset")
    mesh = file_record(value["mesh_path"], "frozen_rest_mesh")
    if mesh["bytes"] == 0:
        raise ValueError("Selected rest mesh is empty")
    return record, value, mesh


def register_policy(state, spec):
    if state.get("physics_policy") or state.get("frozen_physics"):
        raise ValueError("Fit policy already registered; explicitly reopen fitting to revise it")
    if spec.get("task_revision") != state["revision"]:
        raise ValueError("Stale fit policy")
    metrics = spec.get("metrics", {})
    if not metrics or not spec.get("rationale"):
        raise ValueError("Declare fit metrics, acceptable thresholds, and their evidence-based rationale")
    for name, rule in metrics.items():
        if (not name or not rule.get("unit") or not rule.get("rationale") or
                type(rule.get("maximum")) not in (int, float) or rule["maximum"] < 0):
            raise ValueError("Each metric needs a nonnegative maximum, unit and rationale")
    policy = copy.deepcopy(spec)
    policy["registered_at"] = now()
    policy["sha256"] = digest(policy)
    state["physics_policy"] = policy
    return policy


def freeze(state, spec, observation_gate=None):
    if state.get("frozen_physics"):
        raise ValueError("One frozen physics version only; explicitly reopen fitting first")
    if spec.get("task_revision") != state["revision"]:
        raise ValueError("Stale physics freeze")
    policy = state.get("physics_policy")
    if not policy:
        raise ValueError("Register acceptable-fit criteria before evaluating the fit")
    version = spec.get("version")
    if not isinstance(version, str) or not version.strip():
        raise ValueError("Declare an immutable physics version")
    if any(x.get("version") == version for x in state.get("physics_history", [])):
        raise ValueError("Physics version was already used")
    candidate = state["candidates"][spec["candidate_id"]]
    if candidate["mode"] != "physics_fit" or candidate["task_revision"] != state["revision"]:
        raise ValueError("Freeze requires a current physics-fit candidate")
    from .transfer_gate import observation_binding
    if observation_gate is None:
        raise ValueError("Freeze requires accepted joint 4D; use Workspace.freeze_physics")
    observations = observation_binding(observation_gate)
    if candidate.get("prerequisites") != observations["receipts"]:
        raise ValueError("Fit candidate must bind the accepted joint 4D")
    for record in observation_gate["files"]:
        verify_record(record)
    for record in candidate["artifacts"]:
        verify_record(record)
    params = file_record(spec["parameters_path"], "frozen_parameters")
    values = read_json(params["path"])
    if not isinstance(values, dict) or not values:
        raise ValueError("Parameters must be a nonempty object-level JSON definition")
    discretization, mesh_definition, mesh = read_discretization(spec["discretization_path"])
    evidence_record = file_record(spec["evidence_path"], "fit_acceptance")
    evidence = read_json(evidence_record["path"])
    if evidence.get("prerequisites") != observations["receipts"]:
        raise ValueError("Fit evidence must bind the same joint 4D as its candidate")
    if (evidence.get("policy_sha256") != policy["sha256"] or
            evidence.get("parameters_sha256") != params["sha256"] or
            evidence.get("discretization_sha256") != discretization["sha256"] or
            evidence.get("mesh_sha256") != mesh["sha256"] or
            evidence.get("candidate_id") != candidate["id"]):
        raise ValueError("Fit evidence must bind the policy, candidate, parameters and selected discretization/mesh")
    if not evidence.get("coverage") or "limitations" not in evidence:
        raise ValueError("Document the actual evaluated events and remaining limitations")
    if any(evidence.get("checks", {}).get(k) is not True for k in HARD_CHECKS):
        raise ValueError("Invalid dynamics, geometry or boundary cannot be accepted as a usable fit")
    for name, rule in policy["metrics"].items():
        value = evidence.get("metrics", {}).get(name)
        if type(value) not in (int, float) or value < 0 or value > rule["maximum"]:
            raise ValueError("Fit is not acceptable: " + name)
    sources = [file_record(x["path"], x.get("role", "model_dependency"))
               for x in spec.get("model_files", [])]
    if not sources:
        raise ValueError("Bind model builder/assets as well as numerical parameter values")
    records = [params, discretization, mesh, evidence_record] + sources
    bound = {r["sha256"] for r in candidate["artifacts"]}
    if any(r["sha256"] not in bound for r in records):
        raise ValueError("Freeze files must all belong to the evaluated candidate")
    result = {"version": version, "status": "FIT_ACCEPTABLE", "at": now(),
              "task_revision": state["revision"], "object_id": state["task"]["object_id"],
              "candidate_id": candidate["id"], "policy_sha256": policy["sha256"],
              "parameters": params, "parameters_digest": digest(values),
              "observation_prerequisites": observations, "files": records + observation_gate["files"],
              "discretization": discretization, "discretization_digest": digest(mesh_definition),
              "mesh": mesh, "node_count": mesh_definition["node_count"],
              "element_count": mesh_definition["element_count"],
              "limitations": evidence["limitations"], "coverage": evidence["coverage"]}
    state["frozen_physics"] = result
    state["final_candidate"] = None
    return result


def reopen(state, reason):
    if not isinstance(reason, str) or not reason.strip():
        raise ValueError("Explain why the object fit must be reopened")
    old = state.pop("frozen_physics", None)
    if old:
        state.setdefault("physics_history", []).append(dict(old, invalidated_at=now(), reason=reason))
    policy = state.pop("physics_policy", None)
    if policy:
        state.setdefault("physics_policy_history", []).append(policy)
    state["revision"] += 1
    state["final_candidate"] = None
    state.setdefault("physics_reopenings", []).append(
        {"at": now(), "reason": reason, "task_revision": state["revision"]})
    return {"status": "FITTING", "task_revision": state["revision"], "reason": reason}


def authorize(spec, verify_files=True):
    phase = spec.get("phase")
    if phase not in PHASES:
        raise ValueError("Declare experiment phase; unclassified experiments cannot start")
    if phase == "humanoid_short":
        from harness.humanoid.job import authorize_short
        return authorize_short(spec, verify_files)
    if phase == "solver_regression":
        if isinstance(spec.get("identity"), dict) and spec["identity"].get("exercise") == "film-chains":
            from String_World.harness.self_evolution.film import authorize_regression
        else:
            from String_World.harness.self_evolution.benchmark import authorize_regression
        return authorize_regression(spec)
    if phase == "infrastructure":
        return {"phase": phase}
    from .workspace import Workspace
    workspace = Workspace(spec["workspace"])
    state = workspace.read()
    if spec["task_revision"] != state["revision"]:
        raise ValueError("Experiment task revision is stale")
    gate = {"phase": phase, "workspace": str(workspace.root), "task_revision": state["revision"]}
    frozen = state.get("frozen_physics")
    if phase == "offline_evaluation":
        if (spec.get("claim_scope") != "prescribed_motion_softbody" or
                spec.get("execution_mode") != "offline_prescribed_motion" or
                spec.get("actor_kind") not in {"mano", "robot"}):
            raise ValueError("Offline evaluation must declare prescribed-motion evidence and actor kind")
    if phase == "physics_fit":
        if frozen:
            raise ValueError("Object physics is frozen; reopen fitting before parameter exploration")
        if not state.get("physics_policy"):
            raise ValueError("Register acceptable-fit criteria before fitting experiments")
    exploring = spec.get("physics_candidate_id") is not None
    if exploring:
        from .transfer_gate import joint_robot
        if (not joint_robot(state["task"].get("pipeline", {})) or
                phase not in {"manipulation", "interaction_transfer", "offline_evaluation"}):
            raise ValueError("Exploratory physics requires the explicit joint_robot workflow")
        if frozen:
            raise ValueError("Object physics is frozen; explicitly reopen before exploring another candidate")
        definition = candidate_physics(state, spec["physics_candidate_id"], verify_files)
        if (spec.get("physics_version") != definition["version"] or
                spec.get("discretization_digest") != definition["discretization_digest"]):
            raise ValueError("Bind the selected physics candidate version and discretization")
        gate["physics_candidate"] = definition
    elif phase in FROZEN_PHASES:
        if not frozen or frozen["task_revision"] != state["revision"]:
            raise ValueError("FIT_ACCEPTABLE and one current frozen model are required before interaction")
        if spec.get("physics_version") != frozen["version"]:
            raise ValueError("Experiment must reference the unique active physics version")
        if (not frozen.get("discretization_digest") or
                spec.get("discretization_digest") != frozen["discretization_digest"]):
            raise ValueError("Experiment must use the frozen discretization; changing mesh is not allowed")
        if verify_files:
            for record in frozen["files"]:
                verify_record(record)
        gate["frozen_physics"] = frozen
    from .transfer_gate import authorize_transfer
    prerequisites = authorize_transfer(spec, workspace, state, verify_files)
    if prerequisites is not None:
        gate["transfer_prerequisites"] = prerequisites
    if exploring:
        from .transfer_gate import observation_binding
        if definition["observation_receipts"] != observation_binding(prerequisites)["receipts"]:
            raise ValueError("Physics candidate belongs to different observation evidence")
    return gate


def check_current(spec, gate):
    if authorize(spec, verify_files=False) != gate:
        raise ValueError("Task or frozen physics changed during this experiment")


def load_frozen_parameters():
    """Load the bound rollout definition (legacy name; it may be exploratory)."""
    frozen = read_json(os.environ["H4D_PHYSICS_LOCK"])
    for record in frozen["files"]:
        verify_record(record)
    return read_json(frozen["parameters"]["path"])


def load_frozen_discretization():
    """Load the bound rollout mesh/recipe; check lock.status before fit claims."""
    frozen = read_json(os.environ["H4D_PHYSICS_LOCK"])
    for record in frozen["files"]:
        verify_record(record)
    return read_json(frozen["discretization"]["path"])


def record_physics_usage(actual_parameters, when, actual_discretization=None):
    """Adapter reports the full effective definition before stepping and at end.

    Include effective overrides; copying the input while changing the model
    violates the adapter contract. Arbitrary simulator state is not introspected.
    """
    if when not in {"initial", "final"}:
        raise ValueError("Physics usage must be initial or final")
    frozen = read_json(os.environ["H4D_PHYSICS_LOCK"])
    parameters_digest = digest(actual_parameters)
    if parameters_digest != frozen["parameters_digest"]:
        raise ValueError("Effective object parameters differ from frozen physics")
    discretization_digest = digest(actual_discretization) if actual_discretization is not None else None
    if actual_discretization is None or discretization_digest != frozen["discretization_digest"]:
        raise ValueError("Effective discretization differs from frozen mesh/numerics")
    path = Path(os.environ["H4D_RUN_DIR"]) / "physics_usage.json"
    usage = read_json(path) if path.exists() else {"version": frozen["version"]}
    usage[when] = {"parameters": parameters_digest, "discretization": discretization_digest}
    atomic_json(path, usage)


def verify_usage(root, gate):
    frozen = bound_physics(gate)
    if not frozen:
        return None
    record = file_record(Path(root) / "physics_usage.json", "physics_usage")
    usage = read_json(record["path"])
    expected = {"parameters": frozen["parameters_digest"], "discretization": frozen["discretization_digest"]}
    if usage != {"version": frozen["version"], "initial": expected, "final": expected}:
        raise ValueError("Missing or inconsistent initial/final effective physics and mesh declaration")
    return record
