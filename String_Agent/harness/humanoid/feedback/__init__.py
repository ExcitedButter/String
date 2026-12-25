"""Synthesize a short-task program with causal feedback on a free object's pose.

This is a command generator, not a new path for accepting simulation results. Each program
must still pass the standard humanoid run and independent native integration. The trace
validator checks that the resulting state and every observation match the design session.
"""

from __future__ import annotations

import hashlib
import json
import subprocess
from pathlib import Path

import numpy as np

from harness.io import atomic_json, read_json
from ..job import dependencies, verify_run
from ..model import inspect_task
from ..program import write_targets

DRIVER = Path(__file__).resolve().with_name("sensor.mjs")


def _digest(raw):
    return hashlib.sha256(raw).hexdigest()


def _windows(windows, info):
    """Reserve named channel groups, with a strictly positive compute lead per decision."""
    schedule = []
    previous = 0
    for w in windows:
        if set(w) != {"at", "end", "frames", "request", "group"}:
            raise ValueError("A window requires at, end, frames, request and group")
        a, b, f, r = (w[k] for k in ("at", "end", "frames", "request"))
        if (
            not isinstance(f, list)
            or not f
            or any(type(t) is not int for t in [*f, a, b, r])
            or not (0 <= f[0] and f == sorted(set(f)) and f[-1] <= r < a < b <= info["samples"])
            or r < previous
        ):
            raise ValueError("Reserve disjoint future actions and use only earlier measurements")
        if w["group"] not in info["groups"]:
            raise ValueError("Use a drive group declared in the rig")
        indices = [info["joints"].index(j) for j in info["groups"][w["group"]]]
        schedule.append(dict(w, channels=indices))
        previous = b
    if not schedule:
        raise ValueError("At least one feedback request is required")
    return schedule


def _commands(policy, row, observation, info):
    xyz_q = np.asarray(observation, dtype=float)
    if xyz_q.shape != (len(row["frames"]), 7) or not np.isfinite(xyz_q).all():
        raise ValueError("Invalid observed object pose")
    if not np.allclose(np.linalg.norm(xyz_q[:, 3:], axis=1), 1.0, rtol=0, atol=1e-6):
        raise ValueError("Expected unit wxyz quaternions")
    xyz_q.flags.writeable = False
    values = np.asarray(policy(row["at"], xyz_q), dtype=float)
    channels = row["channels"]
    bounds = np.asarray(info["control_range_rad"])[channels]
    if (
        values.shape != (row["end"] - row["at"], len(channels))
        or not np.isfinite(values).all()
        or np.any(values < bounds[:, 0])
        or np.any(values > bounds[:, 1])
    ):
        raise ValueError("Policy output exceeds the declared drive limits or dimensions")
    return values


def generate(folder, *, rig, scene, plan, sensor, windows, policy):
    """Generate targets from a streamed simulation, without giving the policy access to session state."""
    import mujoco as mj

    model, info, nominal = inspect_task(
        [dict(role=k, path=p) for k, p in (("rig", rig), ("scene", scene), ("targets", plan))]
    )
    joint = model.joint(sensor).id
    if (
        model.jnt_type[joint] != mj.mjtJoint.mjJNT_FREE
        or sensor == info["root_joint"]
        or model.body_parentid[model.jnt_bodyid[joint]] != 0
    ):
        raise ValueError("Select a free object outside the humanoid")
    root = Path(folder).resolve()
    rows = _windows(windows, info)
    runtime = dependencies()
    raw = nominal.astype("<f8").tobytes()
    root.mkdir(parents=True, exist_ok=False)
    (root / "plan.bin").write_bytes(raw)
    contract = dict(
        scene=str(Path(scene).resolve()),
        sensor=sensor,
        sensor_offset=int(model.jnt_qposadr[joint]),
        runtime=runtime,
        plan=_digest(raw),
        model=info,
        windows=rows,
    )
    atomic_json(root / "design.json", contract)
    observations = []
    issued = nominal.copy()
    with subprocess.Popen(
        [runtime["node"], str(DRIVER)],
        cwd=root,
        text=True,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        bufsize=1,
    ) as proc:
        try:
            for row in rows:
                msg = proc.stdout.readline()
                if not msg:
                    raise RuntimeError("Session closed before the next object measurement")
                msg = json.loads(msg)
                if set(msg) != {"at", "pose"} or msg["at"] != row["at"]:
                    raise ValueError("Unexpected sample or request")
                observations.append(msg)
                v = _commands(policy, row, msg["pose"], info)
                issued[row["at"] : row["end"], row["channels"]] = v
                proc.stdin.write(json.dumps(dict(at=msg["at"], targets=v.tolist()), allow_nan=False) + "\n")
                proc.stdin.flush()
            proc.stdin.close()
            if proc.wait(timeout=600):
                raise RuntimeError("String World feedback session failed")
        except BaseException:
            if proc.poll() is None:
                proc.terminate()
            raise
    atomic_json(root / "observations.json", observations)
    captured = read_json(root / "capture.json")
    actual = (root / "issued.bin").read_bytes()
    if (
        actual != issued.astype("<f8").tobytes()
        or captured["target_sha256"] != _digest(actual)
        or captured["ticks"] != len(nominal)
        or captured["external_forces"]
    ):
        raise ValueError("Design and issued commands disagree")
    output = write_targets(root / "actions.npz", info["joints"], issued, info["dt_control_s"])
    sources = [
        root / n for n in ("observations.json", "capture.json", "design.json", "plan.bin", "issued.bin")
    ]
    return output, [Path(__file__).resolve(), DRIVER, *sources]


def validate(folder, trial, policy):
    """Audit policy decisions against only the permitted past samples of the verified trial."""
    folder, trial = Path(folder), Path(trial)
    result = verify_run(trial)
    record = read_json(folder / "capture.json")
    spec = read_json(folder / "design.json")
    state = (trial / "states.bin").read_bytes()
    actual = (trial / "targets.bin").read_bytes()
    plan = (folder / "plan.bin").read_bytes()
    info = spec["model"]
    rows = _windows([{k: v for k, v in row.items() if k != "channels"} for row in spec["windows"]], info)
    if rows != spec["windows"]:
        raise ValueError("Changed schedule or indices")
    required = {
        str((folder / k).resolve())
        for k in (
            "observations.json",
            "capture.json",
            "design.json",
            "plan.bin",
            "issued.bin",
            "actions.npz",
        )
    }
    bound = {r["path"] for r in read_json(trial / "spec.json")["files"]}
    if (
        not required.issubset(bound)
        or _digest(state) != record["state_sha256"]
        or _digest(actual) != record["target_sha256"]
        or actual != (folder / "issued.bin").read_bytes()
        or _digest(plan) != spec["plan"]
        or record["external_forces"]
        or record["steps"] != result["numerics"]["steps"]
    ):
        raise ValueError("The verified episode differs from the bound design session")
    width = 1 + info["nq"] + info["nv"] + info["axes"]
    poses = np.frombuffer(state, "<f8").reshape(-1, width)
    a = 1 + spec["sensor_offset"]
    expected = np.frombuffer(plan, "<f8").reshape(info["samples"], -1).copy()
    observed = read_json(folder / "observations.json")
    delays = []
    for row, obs, timing in zip(rows, observed, record["times"], strict=True):
        points = poses[row["frames"], a : a + 7]
        if (
            obs["at"] != row["at"]
            or not np.array_equal(obs["pose"], points)
            or timing["at"] != row["at"]
            or timing["request"] != row["request"]
            or timing["last_sample"] != row["frames"][-1]
        ):
            raise ValueError("A measurement did not come from the declared past time")
        update = _commands(policy, row, points, info)
        expected[row["at"] : row["end"], row["channels"]] = update
        delays.append((row["at"] - row["frames"][-1]) * info["dt_control_s"])
    if expected.astype("<f8").tobytes() != actual:
        raise ValueError("The policy could not reproduce the exact causal decision sequence")
    diff = expected - np.frombuffer(plan, "<f8").reshape(expected.shape)
    changed = np.flatnonzero(np.any(diff != 0, axis=0))
    return dict(
        task_id=result["task_id"],
        decisions=len(rows),
        min_age_s=float(min(delays)),
        changed_axes=[info["joints"][j] for j in changed],
        max_change_rad=float(np.max(abs(diff))),
        state_sha256=record["state_sha256"],
        target_sha256=record["target_sha256"],
        state_match=True,
        issued_match=True,
        observation_match=True,
        causal_policy_match=True,
    )
