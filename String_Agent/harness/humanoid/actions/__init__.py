"""Compile small named motion programs and explain individual position actions.

Both interfaces are optional. The normal short-task supervisor owns simulation,
and the task family owns the outcome score. No playback state is an action.
"""

from pathlib import Path
import hashlib
import numpy as np

from harness.io import read_json
from ..program import from_keyframes, write_targets, bind_task, load_task
from ..job import verify_run
from ..model import inspect_scene, inspect_task


def _require(condition, reason):
    if not condition:
        raise ValueError(reason)


def sample(recipe, names, initial, limits, physics_s):
    """Interpolate named actuators on the control grid, holding other home targets."""
    fields = {"task_id", "joints", "time_s", "angles_rad", "dt_s"}
    _require(
        isinstance(recipe, dict) and set(recipe) == fields, "Expected only " + ", ".join(sorted(fields))
    )
    _require(isinstance(recipe["task_id"], str) and recipe["task_id"].strip(), "Give this task an id")
    chosen = recipe["joints"]
    _require(
        isinstance(chosen, list) and bool(chosen) and all(j in names for j in chosen),
        "Unknown driven joint",
    )
    ids = [names.index(j) for j in chosen]
    step = recipe["dt_s"]
    _require(type(step) in (float, int) and 0 < step < np.inf, "Invalid control step")
    stride = step / physics_s
    _require(
        np.isfinite(stride) and round(stride) >= 1 and abs(stride - round(stride)) <= 1.0e-10,
        "Incompatible physics clock",
    )
    # Check even the terminal key, which is outside the half-open command interval.
    key = np.asarray(recipe["angles_rad"])
    _require(
        key.dtype.kind in "fiu" and key.ndim == 2 and key.shape[1] == len(ids), "Expected real joint keys"
    )
    low, high = np.asarray(limits)[ids].T
    _require(np.all((low <= key) & (key <= high)), "Key outside the actuator range")
    u = from_keyframes(chosen, recipe["time_s"], key, step)
    out = np.broadcast_to(np.asarray(initial, dtype=float), (len(u), len(names))).copy()
    out[:, ids] = u
    return out


def compile_keys(rig, scene, recipe, folder):
    """Return a bound manifest and complete action summary in a fresh directory."""
    root = Path(folder).resolve()
    _require(
        not root.is_relative_to(Path(__file__).resolve().parents[3]), "Use a directory outside the harness"
    )
    _require(not root.exists(), "Use a new output directory")
    keys = read_json(recipe)
    m, settings = inspect_scene(rig, scene)
    names = settings["joints"]
    u = sample(keys, names, m.key_ctrl[0], settings["control_range_rad"], settings["dt_physics_s"])
    root.mkdir(parents=True)
    action = write_targets(root / "actions.npz", names, u, keys["dt_s"])
    path = bind_task(
        root / "task.json",
        task_id=keys["task_id"],
        rig=rig,
        scene=scene,
        controller="named quintic joint keys with zero endpoint rates",
        targets=action,
        sources=[recipe, Path(__file__)],
    )
    _, records = load_task(path)
    _, metadata, sent = inspect_task(records)
    _require(np.array_equal(u, sent), "Unexpected change to the named commands")
    return dict(
        manifest=str(path),
        task_id=keys["task_id"],
        sampled=keys["joints"],
        held=[name for name in names if name not in keys["joints"]],
        samples=len(u),
        axes=len(names),
        dt_s=keys["dt_s"],
        stride=metadata["stride"],
    )


def _servo(command, angle, velocity, kp, kd, lo, hi):
    error = float(command - angle)
    proportional = kp * error
    damping = -kd * velocity
    request = proportional + damping
    limited = float(np.clip(request, lo, hi))
    return dict(
        target_rad=float(command),
        angle_rad=float(angle),
        velocity_rad_s=float(velocity),
        position_error_rad=error,
        proportional_Nm=float(proportional),
        damping_Nm=float(damping),
        unclipped_Nm=float(request),
        torque_Nm=limited,
        saturated=bool(request != limited),
    )


def _observation(records, trial, tick, axis, model, issued):
    # Restrict to sibling sources explicitly bound to the controller action output.
    loc = next(Path(r["path"]).parent for r in records if r["role"] == "targets")
    sources = {Path(r["path"]) for r in records if r["role"] == "source"}
    names = ("plan.bin", "issued.bin", "design.json", "capture.json", "observations.json")
    if not all(loc / n in sources for n in names):
        return None
    capture = read_json(loc / "capture.json")
    design = read_json(loc / "design.json")
    plan = (loc / "plan.bin").read_bytes()
    _require(hashlib.sha256(plan).hexdigest() == design["plan"], "Unexpected plan")
    _require(
        (loc / "issued.bin").read_bytes() == (trial / "targets.bin").read_bytes(), "Unexpected commands"
    )
    _require(
        capture["state_sha256"] == hashlib.sha256((trial / "states.bin").read_bytes()).hexdigest(),
        "Feedback session mismatch",
    )
    baseline = np.frombuffer(plan, dtype="<f8").reshape(model["samples"], model["axes"])[tick, axis]
    result = dict(reference_rad=float(baseline), delta_rad=float(issued - baseline), decision=None)
    dt = model["dt_control_s"]
    for window, row in zip(design["windows"], capture["times"], strict=True):
        if axis in window["channels"] and window["at"] <= tick < window["end"]:
            final = window["frames"][-1]
            request = window["request"]
            start = window["at"]
            _require(
                final <= request < start
                and (final, request, start) == (row["last_sample"], row["request"], row["at"]),
                "Invalid observation timing",
            )
            result["decision"] = dict(
                sensor=window.get("sensor", design["sensor"]),
                group=window["group"],
                frames=len(window["frames"]),
                latest_s=final * dt,
                request_s=request * dt,
                start_s=start * dt,
                stop_s=window["end"] * dt,
                age_at_start_s=(start - final) * dt,
                age_at_command_s=(tick - final) * dt,
                simulation_lead_ms=(start - request) * dt * 1000,
                host_roundtrip_ms=row["wall_ms"],
            )
            break
    return result


def explain(trial, joint, tick):
    """Distinguish the previous hold, new PD response and next native integration steps."""
    root = Path(trial).resolve()
    checked = verify_run(root)
    manifest = read_json(root / "spec.json")["identity"]["manifest"]
    _, records = load_task(manifest)
    m, info, targets = inspect_task(records)
    _require(info == read_json(root / "model.json"), "Model does not match the original receipt")
    dt = info["dt_control_s"]
    _require(type(tick) is int and 0 <= tick < len(targets), "Choose an issued control tick")
    _require(joint in info["joints"], "Select a named actuator joint")
    col = info["joints"].index(joint)
    stride = info["stride"]
    ctrl = float(targets[tick, col])
    prev = float(targets[tick - 1, col] if tick else m.key_ctrl[0, col])
    qaddr = m.jnt_qposadr[m.actuator_trnid[col, 0]]
    vaddr = m.jnt_dofadr[m.actuator_trnid[col, 0]]
    kp = info["kp"][col]
    kd = info["kd"][col]
    lo, hi = info["torque_range_Nm"][col]
    with np.load(root / "trajectory.npz", allow_pickle=False) as z:
        _require(
            z["joints"].tolist() == info["joints"] and np.array_equal(targets, z["targets_rad"]),
            "Issued sequence differs",
        )
        q = float(z["qpos"][tick, qaddr])
        v = float(z["qvel"][tick, vaddr])
        before = _servo(prev, q, v, kp, kd, lo, hi)
        before["recorded_Nm"] = float(z["boundary_torque_Nm"][tick, col])
        _require(
            abs(before["torque_Nm"] - before["recorded_Nm"]) < 1.0e-6,
            "Old command does not explain boundary torque",
        )
        fresh = _servo(ctrl, q, v, kp, kd, lo, hi)
        end_angle = float(z["qpos"][tick + 1, qaddr])
    rows = []
    with np.load(root / "support.npz", allow_pickle=False) as z:
        _require(z["joints"].tolist() == info["joints"], "Native support order changed")
        local = slice(tick * stride, (tick + 1) * stride)
        stamps = z["time_s"][local]
        samples = [z[k][local, col] for k in ("angle_rad", "velocity_rad_s", "applied_Nm")]
        _require(len(stamps) == stride, "Missing native substep")
        for i, (t, angle, velocity, torque) in enumerate(zip(stamps, *samples, strict=True)):
            _require(
                abs(t - (tick * stride + i) * info["dt_physics_s"]) < 1.0e-9, "Unexpected native time"
            )
            r = _servo(ctrl, float(angle), float(velocity), kp, kd, lo, hi)
            _require(abs(r["torque_Nm"] - torque) < 1.0e-6, "Native torque mismatch")
            rows.append(dict(time_s=float(t), recorded_Nm=float(torque), **r))
    observation = _observation(records, root, tick, col, info, ctrl)
    data = dict(
        task_id=checked["task_id"],
        controller=checked["controller"],
        joint=joint,
        axis=col,
        group=next(g for g, names in info["groups"].items() if joint in names),
        tick=tick,
        time_s=tick * dt,
        hold_s=dt,
        integration_step_s=info["dt_physics_s"],
        gains=dict(kp_Nm_rad=kp, kd_Nm_s_rad=kd, range_Nm=[lo, hi]),
        wasm_before_update=before,
        wasm_recomputed_after_update=fresh,
        native_steps=rows,
        wasm_next_angle_rad=end_angle,
        object_feedback=observation,
    )
    if observation and (observation.get("decision") or {}).get("sensor") == "body":
        data["body_feedback"] = data.pop("object_feedback")
    return data
