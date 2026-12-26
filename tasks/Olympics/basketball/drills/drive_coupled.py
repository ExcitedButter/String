"""O01.drive-coupled. Delayed ball feedback also adjusts the gait and free arm.

Reuse the O01.drive-control task's stance and shot stages, physical checks
and observation transport. Change the first nine actuation groups only.
"""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path

if __name__ == "__main__":
    for name in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ[name] = "1"

import numpy as np
import dribble_body as body
import drive_control as ctrl
from harness.humanoid import bind_task
from harness.humanoid.program import load_task, write_targets
from harness.humanoid.feedback import whole_body as whole
from harness.humanoid.job import verify_run
from harness.humanoid.model import inspect_scene
from harness.io import read_json, atomic_json
from soft_shot import require, digest
from score_drive import score_motion

ID = "O01.drive-coupled"
NAME = "drive-coupled"
HERE = Path(__file__).resolve().parent
CALIBRATION = HERE / "dribble_body.json"
CONFIG = HERE / "drive_coupled.json"
base = ctrl.base


class Controller(ctrl.Controller):
    """All v9 feedback stages stay active. The actor gets only nominal data."""

    def __init__(self, nominal):
        super().__init__(nominal, "drive-control")
        p = self.coach.pred
        pred = body.Coordinated(
            p.m,
            p.u,
            read_json(base.RESPONSE),
            nominal / "scene.xml",
            read_json(CALIBRATION),
            read_json(CONFIG),
        )
        # Keep the reference shared with the stance stage. No action has run.
        require(p.tick == p.index == 0 and np.array_equal(self.plan, pred.u), "Changed reference")
        pred.u = p.u
        self.coach.pred = pred
        for row in self.windows[:9]:
            row["groups"] = list(body.GROUPS)


def descriptor(actor, scene, target):
    info = ctrl.descriptor(actor, scene, target)
    info.update(
        task=ID,
        variant=NAME,
        dribble_groups=body.GROUPS,
        dribble_axes=29,
        dribble_windows=9,
        calibration_sha256=sha256(CALIBRATION.read_bytes()).hexdigest(),
        weights_sha256=sha256(CONFIG.read_bytes()).hexdigest(),
    )
    return info


def check_channels(joints, groups):
    actual = [joints.index(j) for k in body.GROUPS for j in groups[k]]
    require(actual == body.COLUMNS.tolist(), "Dribble channels mismatch")


def scene_text(nominal, delta):
    return ctrl.drive_net.net_scene(base.place_ball((nominal / "scene.xml").read_text(), delta))


def generate(model, dest, seed=42, source=None):
    dest = Path(dest).resolve()
    require(
        not dest.is_relative_to(base.drive.soft_shot.ROOT) and not dest.exists(),
        "Use a new external folder",
    )
    delta = base.displacement(seed)
    dest.mkdir(parents=True, exist_ok=False)
    if source is None:
        nominal = dest / "nominal"
        base.drive.build(model, nominal)
    else:
        nominal = Path(source).resolve(strict=True)
    task, raw = load_task(nominal / "task.json")
    require(task["task_id"] == "O01.drive", "Expected an O01.drive reference")
    actor = Controller(nominal)
    _, info = inspect_scene(base.RIG, nominal / "scene.xml")
    check_channels(info["joints"], info["groups"])
    plan = write_targets(dest / "plan.npz", info["joints"], actor.plan, 0.002)
    scene = dest / "scene.xml"
    scene.write_text(scene_text(nominal, delta))
    condition = dest / "condition.json"
    atomic_json(
        condition,
        dict(
            seed=seed,
            offset_mm=delta.tolist(),
            variant=NAME,
            nominal="nominal" if source is None else str(nominal),
        ),
    )
    commands, files = whole.generate(
        dest / "synth", rig=base.RIG, scene=scene, plan=plan, object_name="ball", policy=actor
    )
    decisions = dest / "decisions.json"
    atomic_json(decisions, actor.report)
    meta = dest / "generation.json"
    details = descriptor(actor, scene, sha256((dest / "synth/issued.bin").read_bytes()).hexdigest())
    atomic_json(meta, details)
    sources = [Path(r["path"]) for r in raw if r["role"] != "rig"]
    modules = (
        ctrl,
        body,
        base,
        base.drive_predictor,
        base.pose_control,
        ctrl.drive_net,
        ctrl.drive_coach,
        ctrl.lift_control,
        ctrl.body_control,
        ctrl.contact_choice,
        ctrl.shot_flight,
    )
    sources.extend(
        [
            nominal / "task.json",
            nominal / "actions.npz",
            nominal / "scene.xml",
            ctrl.PARAMETERS,
            ctrl.GAINS,
            base.RESPONSE,
            CALIBRATION,
            CONFIG,
            condition,
            decisions,
            meta,
            plan,
            Path(__file__),
            *[Path(m.__file__) for m in modules],
            *files,
        ]
    )
    bound = bind_task(
        dest / "task.json",
        task_id=ID,
        rig=base.RIG,
        scene=scene,
        targets=commands,
        controller="Delayed 29-axis dribble, lift and shot prediction, contact planning and stance LQR",
        sources=list(dict.fromkeys(p.resolve() for p in sources)),
    )
    load_task(bound)
    print("Generated", bound, details, flush=True)
    return bound


def reload_policy(d):
    c = read_json(d / "condition.json")
    require(c["variant"] == NAME, "Wrong task variant")
    return Controller(d / c["nominal"])


def mask(windows):
    allowed = np.zeros((4450, 71), dtype=bool)
    require(len(windows) == 72, "Expected 72 decisions")
    for i, w in enumerate(windows):
        if i < 9:
            require(w["groups"] == body.GROUPS and w["sensor"] == "ball", "Wrong dribble schedule")
            cols = body.COLUMNS
        elif i < 11:
            require(w["groups"] == ["right_arm"] and w["sensor"] == "ball", "Wrong shot schedule")
            cols = np.arange(43, 50)
        else:
            require(w["groups"] == body.GROUPS[:3] and w["sensor"] == "body", "Wrong stance schedule")
            cols = np.arange(15)
        allowed[w["at"] : w["end"], cols] = True
    return allowed


def check_program(root, u):
    d = root.parent
    info = read_json(d / "generation.json")
    c = read_json(d / "condition.json")
    nominal = d / c["nominal"]
    actor = reload_policy(d)
    task, _ = load_task(nominal / "task.json")
    setup = verify_run(nominal / "setup/trial")
    require(
        task["task_id"] == "O01.drive"
        and setup["task_id"] == "O01.drive.setup"
        and setup["numerics"]["steps"] == 5280,
        "Wrong moving reference",
    )
    delta = base.displacement(c["seed"])
    require(
        np.array_equal(delta, c["offset_mm"])
        and (root / "scene.xml").read_text() == scene_text(nominal, delta)
        and info == descriptor(actor, root / "scene.xml", digest(u)),
        "Wrong reference, scene or command manifest",
    )
    rec = read_json(d / "policy-receipt.json")
    require(
        (d / "synth/plan.bin").read_bytes() == actor.plan.astype("<f8").tobytes()
        and u.shape == (4450, 71)
        and rec["task_id"] == ID
        and rec["sensor_counts"] == ctrl.SENSORS
        and rec["decisions"] == 72
        and all(
            rec[k] for k in ("issued_match", "state_match", "observation_match", "causal_policy_match")
        )
        and digest(u) == rec["target_sha256"]
        and (root / "targets.bin").read_bytes()
        == u.astype("<f8").tobytes()
        == (d / "synth/issued.bin").read_bytes()
        and sha256((root / "states.bin").read_bytes()).hexdigest() == rec["state_sha256"],
        "Command or state mismatch",
    )
    allowed = mask(actor.windows)
    require(np.array_equal(u[~allowed], actor.plan[~allowed]), "Modified an unassigned target")
    return info


def audit_policy(d):
    actor = reload_policy(d)
    rec = whole.validate(d / "synth", d / "trial", actor, "ball")
    require(
        rec["task_id"] == ID
        and rec["sensor_counts"] == ctrl.SENSORS
        and abs(rec["min_age_s"] - 0.010) < 1e-10,
        "Wrong decision clock",
    )

    def trace(rows):
        return [{k: v for k, v in r.items() if k != "elapsed_s"} for r in rows]

    require(trace(actor.report) == trace(read_json(d / "decisions.json")), "Unmatched forecast history")
    return rec


def grade(trial):
    rec = audit_policy(trial.parent)
    atomic_json(trial.parent / "policy-receipt.json", rec)
    return score_motion(trial, ID, check_program)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="op", required=True)
    gen = sub.add_parser("generate")
    gen.add_argument("model", type=Path)
    gen.add_argument("out", type=Path)
    gen.add_argument("--seed", type=int, default=42)
    check = sub.add_parser("score")
    check.add_argument("trial", type=Path)
    args = parser.parse_args()
    if args.op == "generate":
        generate(args.model, args.out, args.seed)
    else:
        outcome = grade(args.trial.resolve(strict=True))
        print(json.dumps(outcome, allow_nan=False, indent=2, default=lambda x: x.item()))
        raise SystemExit(0 if outcome["passed"] else 1)
