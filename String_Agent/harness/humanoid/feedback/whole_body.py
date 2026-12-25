"""Scheduled object and body observations for floating-base short tasks.

Each request can update one or more named groups for a future disjoint
interval. Only the nominated free object or the pelvis and those groups'
own joint coordinates and velocities are observed. The task must explicitly
opt into this broader convention in its manifest and action generator.
"""

from pathlib import Path
import json
import subprocess
import numpy as np
from . import _digest
from harness.io import read_json, atomic_json
from ..job import dependencies, verify_run
from ..model import inspect_task
from ..program import write_targets

DRIVER = Path(__file__).resolve().with_suffix(".mjs")
BODY = "body"
SOURCES = ("observations.json", "capture.json", "design.json", "plan.bin", "issued.bin")


def windows(schedule, info, object_name, root_offset, object_offset, joint_offsets):
    """Resolve group names into actuator and sensor columns with an explicit clock."""
    if not schedule or not object_name or object_name in (BODY, info["root_joint"]):
        raise ValueError("Expected a schedule and an independent object")
    prev_end = 0
    prev_request = -1
    result = []
    for s in schedule:
        if set(s) != {"request", "at", "end", "frames", "sensor", "groups"}:
            raise ValueError("Wrong observation window fields")
        r, a, b, f, source, groups = [s[k] for k in ("request", "at", "end", "frames", "sensor", "groups")]
        if (
            not isinstance(f, list)
            or not f
            or any(type(k) is not int for k in (r, a, b, *f))
            or sorted(set(f)) != f
            or f[0] < 0
            or not (f[-1] <= r < a < b <= info["samples"])
            or r <= prev_request
            or a < prev_end
        ):
            raise ValueError("Only earlier samples may affect disjoint future commands")
        if (
            not isinstance(groups, list)
            or not groups
            or not all(isinstance(g, str) and g in info["groups"] for g in groups)
            or len(set(groups)) != len(groups)
        ):
            raise ValueError("Expected distinct registered drive groups")
        cols = [info["joints"].index(j) for g in groups for j in info["groups"][g]]
        if len(set(cols)) != len(cols) or not cols:
            raise ValueError("Overlapping or empty groups")
        # State rows have time, qpos, qvel, then boundary torques. Torques
        # and channels outside the requested body groups are never returned.
        q0 = 1
        v0 = 1 + info["nq"]
        if source == BODY:
            q, v = root_offset
            samples = [q0 + q + i for i in range(7)] + [q0 + joint_offsets[j][0] for j in cols]
            samples += [v0 + v + i for i in range(6)] + [v0 + joint_offsets[j][1] for j in cols]
        elif source == object_name:
            samples = [q0 + object_offset + i for i in range(7)]
        else:
            raise ValueError("Unknown sensor")
        if len(set(samples)) != len(samples) or min(samples) < 1 or max(samples) >= v0 + info["nv"]:
            raise ValueError("Out-of-bounds measurement")
        result.append(dict(s, channels=cols, columns=samples, group="+".join(groups)))
        prev_request, prev_end = r, b
    return result


def resolve(model, info, object_name, schedule):
    import mujoco as mj

    obj = model.joint(object_name).id
    base = model.joint(info["root_joint"]).id
    if (
        obj == base
        or model.jnt_type[obj] != mj.mjtJoint.mjJNT_FREE
        or model.body_parentid[model.jnt_bodyid[obj]] != 0
    ):
        raise ValueError("Select a free object outside the robot")

    def address(i):
        return int(model.jnt_qposadr[i]), int(model.jnt_dofadr[i])

    offsets = [address(model.joint(j).id) for j in info["joints"]]
    return windows(schedule, info, object_name, address(base), address(obj)[0], offsets)


def decision(policy, row, values, info):
    y = np.array(values, dtype=float, copy=True)
    if y.shape != (len(row["frames"]), len(row["columns"])) or not np.isfinite(y).all():
        raise ValueError("Invalid sensor packet")
    if not np.allclose(np.linalg.norm(y[:, 3:7], axis=1), 1.0, rtol=0.0, atol=1e-6):
        raise ValueError("Expected a unit wxyz quaternion")
    y.flags.writeable = False
    indices = row["channels"]
    u = np.asarray(policy(row["at"], y), dtype=float)
    lo, hi = np.asarray(info["control_range_rad"])[indices].T
    if (
        u.shape != (row["end"] - row["at"], len(indices))
        or not np.isfinite(u).all()
        or (u < lo).any()
        or (u > hi).any()
    ):
        raise ValueError("Controller exceeded group dimensions or joint limits")
    return u


def generate(folder, *, rig, scene, plan, object_name, policy):
    root = Path(folder).resolve()
    scene = Path(scene).resolve(strict=True)
    m, info, nominal = inspect_task(
        [dict(role=k, path=p) for k, p in (("rig", rig), ("scene", scene), ("targets", plan))]
    )
    rows = resolve(m, info, object_name, policy.windows)
    runtime = dependencies()
    encoded = nominal.astype("<f8").tobytes()
    root.mkdir(parents=True, exist_ok=False)
    (root / "plan.bin").write_bytes(encoded)
    contract = dict(
        kind="whole_body",
        plan=_digest(encoded),
        runtime=runtime,
        model=info,
        scene=str(scene),
        sensor=object_name,
        windows=rows,
    )
    atomic_json(root / "design.json", contract)
    issued = nominal.copy()
    records = []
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
                line = proc.stdout.readline()
                if not line:
                    raise RuntimeError("Feedback session ended early")
                msg = json.loads(line)
                if set(msg) != {"at", "values"} or msg["at"] != row["at"]:
                    raise ValueError("Unexpected sensor time")
                records.append(msg)
                u = decision(policy, row, msg["values"], info)
                issued[row["at"] : row["end"], row["channels"]] = u
                proc.stdin.write(
                    json.dumps(dict(at=row["at"], targets=u.tolist()), allow_nan=False) + "\n"
                )
                proc.stdin.flush()
            proc.stdin.close()
            if proc.wait(timeout=600):
                raise RuntimeError("Feedback session failed")
        except BaseException:
            if proc.poll() is None:
                proc.terminate()
            raise
    atomic_json(root / "observations.json", records)
    capture = read_json(root / "capture.json")
    actual = (root / "issued.bin").read_bytes()
    if (
        actual != issued.astype("<f8").tobytes()
        or capture["target_sha256"] != _digest(actual)
        or capture["ticks"] != len(issued)
        or capture["external_forces"]
        or len(capture["times"]) != len(rows)
    ):
        raise ValueError("Issued commands do not match the streamed policy outputs")
    targets = write_targets(root / "actions.npz", info["joints"], issued, info["dt_control_s"])
    return targets, [
        Path(__file__).resolve(),
        Path(__file__).resolve().with_name("__init__.py"),
        DRIVER,
        *(root / k for k in SOURCES),
    ]


def validate(folder, trial, policy, object_name):
    import mujoco as mj

    root, trial = Path(folder).resolve(), Path(trial).resolve()
    run = verify_run(trial)
    spec = read_json(root / "design.json")
    rec = read_json(root / "capture.json")
    info = read_json(trial / "model.json")
    m = mj.MjModel.from_xml_path(str(trial / "scene.xml"))
    rows = resolve(m, info, object_name, policy.windows)
    if (
        spec.get("kind") != "whole_body"
        or spec["sensor"] != object_name
        or rows != spec["windows"]
        or spec["model"] != info
        or Path(spec["scene"]).read_bytes() != (trial / "scene.xml").read_bytes()
    ):
        raise ValueError("Changed rig, scene, measurement or actuator schedule")
    required = {str((root / k).resolve()) for k in (*SOURCES, "actions.npz")}
    bound = {r["path"] for r in read_json(trial / "spec.json")["files"]}
    state = (trial / "states.bin").read_bytes()
    actual = (trial / "targets.bin").read_bytes()
    raw = (root / "plan.bin").read_bytes()
    if (
        not required.issubset(bound)
        or _digest(state) != rec["state_sha256"]
        or _digest(actual) != rec["target_sha256"]
        or actual != (root / "issued.bin").read_bytes()
        or _digest(raw) != spec["plan"]
        or rec["external_forces"]
        or rec["steps"] != run["numerics"]["steps"]
        or rec["ticks"] != info["samples"]
    ):
        raise ValueError("Unbound or changed capture")
    width = 1 + info["nq"] + info["nv"] + info["axes"]
    x = np.frombuffer(state, "<f8").reshape(info["samples"] + 1, width)
    nominal = np.frombuffer(raw, "<f8").reshape(info["samples"], info["axes"])
    replay = nominal.copy()
    packets = read_json(root / "observations.json")
    delays = []
    counts = {}
    for s, packet, t in zip(rows, packets, rec["times"], strict=True):
        values = x[np.ix_(s["frames"], s["columns"])]
        if (
            s["at"] != packet["at"]
            or not np.array_equal(values, packet["values"])
            or s["at"] != t["at"]
            or s["request"] != t["request"]
            or s["frames"][-1] != t["last_sample"]
            or s["sensor"] != t["sensor"]
        ):
            raise ValueError("Observation did not come from the specified sensor and time")
        u = decision(policy, s, values, info)
        replay[s["at"] : s["end"], s["channels"]] = u
        delays.append((s["at"] - s["frames"][-1]) * info["dt_control_s"])
        counts[s["sensor"]] = counts.get(s["sensor"], 0) + 1
    if replay.astype("<f8").tobytes() != actual:
        raise ValueError("Observer could not reproduce the exact commands")
    delta = abs(replay - nominal)
    changed = np.flatnonzero(np.any(delta != 0, axis=0))
    return dict(
        task_id=run["task_id"],
        decisions=len(rows),
        sensor_counts=counts,
        min_age_s=float(min(delays)),
        changed_axes=[info["joints"][i] for i in changed],
        changed_ticks=int(np.any(delta != 0, axis=1).sum()),
        max_change_rad=float(np.max(delta)),
        state_sha256=rec["state_sha256"],
        target_sha256=rec["target_sha256"],
        state_match=True,
        issued_match=True,
        observation_match=True,
        causal_policy_match=True,
    )
