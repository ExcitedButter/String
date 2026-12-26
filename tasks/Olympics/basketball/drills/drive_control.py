"""O01.drive-control. A coordinated, delayed upper and lower body controller.

Generate, bind and audit the full controller or an ablation with identical
sensing, reference commands, contact material and initial displacement.
"""

import argparse
import json
import os
from pathlib import Path
from hashlib import sha256

if __name__ == "__main__":
    for key in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ[key] = "1"

import drive_response as base
import drive_net
import drive_coach
import lift_control
import contact_choice
import body_control
import shot_flight
import numpy as np
from harness.humanoid import bind_task
from harness.humanoid.program import load_task, write_targets
from harness.humanoid.feedback import whole_body as whole
from harness.humanoid.job import verify_run
from harness.humanoid.model import inspect_scene
from harness.io import read_json, atomic_json
from soft_shot import require, digest
from score_drive import score_motion

ID = "O01.drive-control"
HERE = Path(__file__).resolve().parent
PARAMETERS = HERE / "drive_control.json"
GAINS = HERE / "stance_gains.json"
LABELS = {
    "drive-control": "Delayed dribble, lift and shot prediction, contact planning and leg and waist LQR",
    "drive-control-arm": "Dribble, lift and shot prediction with the same fixed leg and waist plan",
    "drive-control-fixed": "Fixed reference for the whole-body experiment",
}
SENSORS = {"ball": 11, "body": 61}


def active(variant, sensor):
    if variant not in LABELS or sensor not in SENSORS:
        raise ValueError("Unknown controller or sensor")
    return variant == "drive-control" or (sensor == "ball" and variant == "drive-control-arm")


class Controller:
    """The controller never receives the displaced scene, seed or trial path."""

    def __init__(self, nominal, variant):
        require(variant in LABELS, "Unsupported variant")
        recipe = read_json(PARAMETERS)
        tables = {k: np.asarray(v, dtype=float) for k, v in read_json(GAINS).items()}
        pred = base.policy(nominal, False)
        shapes = dict(reference=(61, 43), gains=(60, 15, 57), limits=(15, 2), recovery=(940, 15))
        require(
            {k: a.shape for k, a in tables.items()} == shapes
            and all(np.isfinite(a).all() for a in tables.values()),
            "Invalid control matrices",
        )
        require(np.array_equal(tables["limits"], pred.m.actuator_ctrlrange[:15]), "Changed limb ranges")
        self.coach = drive_coach.Coach(pred, nominal / "scene.xml", recipe, tables)
        self.plan = self.coach.plan
        self.variant = variant
        self.windows = self.coach.windows
        self.report = []

    def __call__(self, at, observation):
        j = len(self.report)
        if j >= len(self.windows) or at != self.windows[j]["at"]:
            raise ValueError("Unscheduled command request")
        w = self.windows[j]
        sensor = w["sensor"]
        if active(self.variant, sensor):
            result = self.coach(at, observation)
            rec = self.coach.report[-1]
        else:
            # There are no future active requests after the first disabled
            # one. The identical transport and planning still take place.
            section = slice(43, 50) if sensor == "ball" else slice(0, 15)
            result = self.plan[at : w["end"], section].copy()
            rec = dict(at=at, window=j + 1, peak_correction_rad=0.0)
        self.report.append(dict(rec, sensor=sensor, feedback=active(self.variant, sensor)))
        return result


def descriptor(actor, scene, target):
    return dict(
        task=ID,
        variant=actor.variant,
        net_solimp=drive_net.RAMP,
        original_net_solimp=drive_net.ORIGINAL,
        net_capsules=36,
        axes=71,
        command_samples=4450,
        dt_s=0.002,
        integration_dt_s=0.00025,
        stride=8,
        learned_policy=None,
        low_level_feedback="limited joint position and velocity PD",
        policy_feedback_ticks=[w["at"] for w in actor.windows if active(actor.variant, w["sensor"])],
        sensor_counts=SENSORS,
        sample_age_s=0.010,
        calculation_lead_s=0.006,
        real_time=False,
        delivered_f64le_sha256=target,
        planned_f64le_sha256=digest(actor.plan),
        scene_sha256=sha256(scene.read_bytes()).hexdigest(),
        fixed_extension_s=0.0,
    )


def generate(model, dest, seed=7, variant="drive-control", source=None):
    """Build a new nominal setup, or reuse a verified setup in a matched study."""
    dest = Path(dest).resolve()
    require(
        not dest.is_relative_to(base.drive.soft_shot.ROOT) and not dest.exists(),
        "Use a new external folder",
    )
    require(variant in LABELS, "Unknown controller")
    delta = base.displacement(seed)
    dest.mkdir(parents=True, exist_ok=False)
    if source is None:
        nominal = dest / "nominal"
        base.drive.build(model, nominal)
    else:
        nominal = Path(source).resolve(strict=True)
    task, raw = load_task(nominal / "task.json")
    require(task["task_id"] == "O01.drive", "Expected a nominal moving drive")
    scene = dest / "scene.xml"
    scene.write_text(drive_net.net_scene(base.place_ball((nominal / "scene.xml").read_text(), delta)))
    actor = Controller(nominal, variant)
    _, info = inspect_scene(base.RIG, nominal / "scene.xml")
    plan = write_targets(dest / "plan.npz", info["joints"], actor.plan, 0.002)
    condition = dest / "condition.json"
    atomic_json(
        condition,
        dict(
            seed=seed,
            offset_mm=delta.tolist(),
            variant=variant,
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
        base,
        base.drive_predictor,
        base.pose_control,
        drive_net,
        drive_coach,
        lift_control,
        body_control,
        contact_choice,
        shot_flight,
    )
    sources.extend(
        [
            nominal / "task.json",
            nominal / "actions.npz",
            nominal / "scene.xml",
            PARAMETERS,
            GAINS,
            condition,
            decisions,
            meta,
            plan,
            base.RESPONSE,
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
        controller=LABELS[variant],
        sources=list(dict.fromkeys(p.resolve() for p in sources)),
    )
    load_task(bound)
    print("Generated", bound, details, flush=True)
    return bound


def reload_policy(d):
    c = read_json(d / "condition.json")
    return Controller(d / c["nominal"], c["variant"])


def check_program(root, u):
    d = root.parent
    info = read_json(d / "generation.json")
    c = read_json(d / "condition.json")
    nominal = d / c["nominal"]
    actor = reload_policy(d)
    task, _ = load_task(nominal / "task.json")
    require(task["task_id"] == "O01.drive", "Wrong nominal reference")
    setup = verify_run(nominal / "setup/trial")
    require(
        setup["task_id"] == "O01.drive.setup" and setup["numerics"]["steps"] == 5280,
        "Missing moving setup",
    )
    delta = base.displacement(c["seed"])
    require(np.array_equal(delta, c["offset_mm"]), "Changed perturbation")
    expected = drive_net.net_scene(base.place_ball((nominal / "scene.xml").read_text(), delta))
    require(
        (root / "scene.xml").read_text() == expected
        and info == descriptor(actor, root / "scene.xml", digest(u)),
        "Unexpected scene or command manifest",
    )
    rec = read_json(d / "policy-receipt.json")
    require(
        (d / "synth/plan.bin").read_bytes() == actor.plan.astype("<f8").tobytes()
        and u.shape == (4450, 71)
        and rec["sensor_counts"] == SENSORS
        and rec["decisions"] == sum(SENSORS.values())
        and all(
            rec[k] for k in ("issued_match", "state_match", "observation_match", "causal_policy_match")
        )
        and digest(u) == rec["target_sha256"]
        and (root / "targets.bin").read_bytes()
        == u.astype("<f8").tobytes()
        == (d / "synth/issued.bin").read_bytes()
        and sha256((root / "states.bin").read_bytes()).hexdigest() == rec["state_sha256"],
        "Command or policy mismatch",
    )
    allowed = np.zeros_like(u, dtype=bool)
    for w in actor.windows:
        if active(c["variant"], w["sensor"]):
            section = slice(43, 50) if w["sensor"] == "ball" else slice(0, 15)
            allowed[w["at"] : w["end"], section] = True
    require(np.array_equal(actor.plan[~allowed], u[~allowed]), "Modified an unassigned target")
    return info


def audit_policy(d):
    actor = reload_policy(d)
    rec = whole.validate(d / "synth", d / "trial", actor, "ball")
    require(
        rec["task_id"] == ID
        and rec["sensor_counts"] == SENSORS
        and abs(rec["min_age_s"] - 0.010) < 1.0e-10,
        "Wrong controller clock",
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
    gen.add_argument("--seed", type=int, default=7)
    gen.add_argument("--variant", choices=LABELS, default="drive-control")
    check = sub.add_parser("score")
    check.add_argument("trial", type=Path)
    args = parser.parse_args()
    if args.op == "generate":
        generate(args.model, args.out, args.seed, args.variant)
    else:
        outcome = grade(args.trial.resolve(strict=True))
        print(json.dumps(outcome, allow_nan=False, indent=2, default=lambda x: x.item()))
        raise SystemExit(0 if outcome["passed"] else 1)
