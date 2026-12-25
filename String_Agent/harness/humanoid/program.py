"""Units and provenance at the boundary between a controller and the runner."""

import os
from pathlib import Path

import numpy as np

from harness.io import atomic_json, file_record, read_json, verify_record

TASK = "h4d.humanoid.short.v1"
RIG = "h4d.humanoid.rig.v1"
MODE = "offline_position_targets"


def _names(items):
    if isinstance(items, (str, bytes)):
        raise ValueError("Pass the ordered list of joint names")
    names = list(items)
    if not names or not all(isinstance(s, str) and s.strip() == s and s for s in names):
        raise ValueError("Joint names must be nonempty strings")
    if len(names) != len(set(names)):
        raise ValueError("Repeated joint name")
    return names


def _dt(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not 0 < value < np.inf:
        raise ValueError("dt_s must be a positive finite number")
    return value


def _array(values):
    raw = np.asarray(values)
    if raw.dtype.kind not in "fiu" or not np.isfinite(raw).all():
        raise ValueError("Expected finite real numbers")
    return raw.astype("<f8")


def from_keyframes(joints, time_s, angles_rad, dt_s):
    """Sample a C2 rest-to-rest polynomial at control boundaries, excluding the end."""
    names = _names(joints)
    t, q = _array(time_s), _array(angles_rad)
    if t.ndim != 1 or len(t) < 2 or t[0] != 0 or np.any(np.diff(t) <= 0):
        raise ValueError("Key times must start at zero and increase strictly")
    if q.shape != (len(t), len(names)):
        raise ValueError("Expected a complete joint vector at each key")
    k = t / _dt(dt_s)
    if not np.allclose(k, np.rint(k), rtol=0.0, atol=1.0e-8):
        raise ValueError("Place every key on the control grid")
    k = np.rint(k).astype(np.int64)
    if np.any(np.diff(k) < 1):
        raise ValueError("Each segment needs at least one control interval")
    i = np.arange(k[-1])
    j = np.searchsorted(k, i, side="right") - 1
    u = ((i - k[j]) / (k[j + 1] - k[j]))[:, None]
    return q[j] + u**3 * (10.0 + u * (-15.0 + 6.0 * u)) * (q[j + 1] - q[j])


def write_targets(path, joints, targets_rad, dt_s):
    """Save named position actions only. State, object paths and forces are not actions."""
    names = _names(joints)
    q = _array(targets_rad)
    if q.ndim != 2 or q.shape[1] != len(names) or not len(q):
        raise ValueError("targets_rad must have shape (positive samples, joints)")
    dt = float(_dt(dt_s))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as output:
        np.savez_compressed(output, joints=np.asarray(names), targets_rad=q, dt_s=dt)
    return path


def read_targets(path, ordered_joints):
    with np.load(path, allow_pickle=False) as z:
        if sorted(z.files) != ["dt_s", "joints", "targets_rad"]:
            raise ValueError("Only named targets_rad and dt_s are allowed")
        if z["joints"].ndim != 1 or z["dt_s"].shape != ():
            raise ValueError("Expected a vector of names and scalar dt_s")
        names = _names(z["joints"].tolist())
        dt = _dt(z["dt_s"].item())
        targets = _array(z["targets_rad"])
    if (
        set(names) != set(ordered_joints)
        or targets.ndim != 2
        or targets.shape[1] != len(names)
        or not len(targets)
    ):
        raise ValueError("The action must cover each driven joint exactly once")
    return np.ascontiguousarray(targets[:, [names.index(s) for s in ordered_joints]]), dt


def bind_task(path, *, task_id, rig, scene, targets, controller, sources, revision=1):
    """Bind the authored model and offline controller inputs relative to an external task."""
    path = Path(path).resolve()
    if path.exists():
        raise FileExistsError(path)

    def relative(p, role):
        record = file_record(p, role)
        record["path"] = os.path.relpath(record["path"], path.parent)
        return record

    task = dict(
        format=TASK,
        task_id=task_id,
        revision=revision,
        origin="authored_rigid",
        controller=dict(name=controller, mode=MODE),
        inputs=[relative(rig, "rig"), relative(scene, "scene"), relative(targets, "targets")]
        + [relative(p, "source") for p in sources],
    )
    check_task(task, path, verify=False)
    atomic_json(path, task)
    return path


def check_task(task, path, verify=True):
    if (
        set(task) != {"format", "task_id", "revision", "origin", "controller", "inputs"}
        or task["format"] != TASK
        or task["origin"] != "authored_rigid"
        or type(task["revision"]) is not int
        or task["revision"] < 1
    ):
        raise ValueError("Expected an authored rigid short-task manifest")
    c = task["controller"]
    if (
        not isinstance(c, dict)
        or set(c) != {"name", "mode"}
        or c["mode"] != MODE
        or not all(isinstance(s, str) and s.strip() for s in [task["task_id"], c["name"]])
    ):
        raise ValueError("A named offline position controller and a task identifier are required")
    roles = [r["role"] for r in task["inputs"]]
    if sorted(set(roles)) != ["rig", "scene", "source", "targets"] or any(
        roles.count(r) != 1 for r in ("rig", "scene", "targets")
    ):
        raise ValueError("Bind one rig, one scene, one action and the controller source files")
    records = []
    for r in task["inputs"]:
        if set(r) != {"role", "path", "bytes", "sha256"} or Path(r["path"]).is_absolute():
            raise ValueError("Use relative paths and complete file identities")
        rec = dict(r, path=str((Path(path).resolve().parent / r["path"]).resolve(strict=True)))
        if verify:
            verify_record(rec)
        records.append(rec)
    if len(set(r["path"] for r in records)) != len(records):
        raise ValueError("Task files must be distinct")
    return records


def load_task(path, verify=True):
    spec = read_json(path)
    return spec, check_task(spec, path, verify)
