"""Create O01.shot from the static O01-B model and the registered fitted controller.

Run this entry point with a fresh external output folder. No other run folder or
pre-recorded states are required. Use check.py separately for a matched comparison.
"""

import argparse
from hashlib import sha256
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
AGENT = ROOT / "String_Agent"
O01 = HERE.parent / "drills"


def require(ok, why):
    if not ok:
        raise ValueError(why)


def observe_input(event, args):
    if event != "open" or not isinstance(args[0], (str, bytes, os.PathLike)):
        return
    f = Path(os.fsdecode(args[0]))
    if f.name in {
        "targets.bin",
        "applied.bin",
        "trajectory.npz",
        "world.bin",
        "states.bin",
        "joint_4k.npz",
        "actions.npz",
        "ball_4k.npz",
        "policy.json",
        "design.npz",
    }:
        raise ValueError("A precomputed run cannot be a controller input")


def build(model_path, out, delivery):
    for key in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ[key] = "1"
    import numpy as np
    import scipy
    import mujoco as mj

    sys.path[:0] = [str(AGENT), str(O01), str(HERE)]
    from harness.humanoid import planning, bind_task, write_targets
    from harness.humanoid.model import inspect_task
    from harness.humanoid.program import load_task
    from harness.io import read_json, atomic_json
    from basket import scene_with_home
    from set_shot import synthesize, TICK, PLAN_DT
    from corrections import digest

    model_path = model_path.resolve(strict=True)
    out = out.resolve()
    require(not out.is_relative_to(ROOT) and not out.exists(), "Use a new folder outside String World")
    recipe = HERE / "shot.json"
    spec = read_json(HERE / "model_inputs.json")
    xml = model_path.read_bytes()
    require(sha256(xml).hexdigest() == spec["model_sha256"], "Expected the baseline O01-B model")
    require(
        sha256(recipe.read_bytes()).hexdigest() == spec["shot_sha256"], "Unexpected fitted controller"
    )
    model = mj.MjModel.from_xml_string(xml.decode("utf-8"))
    rig = AGENT / "harness/config/unitree_g1_w02.json"
    names = [model.joint(i).name for i in model.actuator_trnid[:, 0]]
    require((model.nq, model.nv, model.nu, model.nkey) == (85, 83, 71, 0), "Unexpected model topology")
    require(names == sum(read_json(rig)["groups"].values(), []), "Unexpected drive order")
    stages = []
    samples = []

    def observe(label, u, details):
        require(u.shape == (1680, 71) and np.isfinite(u).all(), "Bad controller output")
        change = u - samples[-1] if samples else np.zeros_like(u)
        edit = change != 0
        stages.append(
            dict(
                stage=label,
                samples_changed=int(edit.sum()),
                axes_changed=int(edit.any(0).sum()),
                ticks_changed=int(edit.any(1).sum()),
                peak_delta_rad=float(np.max(abs(change))),
                sha256=digest(u),
                **details,
            )
        )
        samples.append(u.copy())

    # Exercise only the design code before opening any result file.
    def generate():
        writing = False

        def check(event, args):
            if not writing:
                observe_input(event, args)

        sys.addaudithook(check)
        try:
            return synthesize(model, read_json(recipe), observe)
        finally:
            writing = True

    q0, intent, reference = generate()
    require(len(samples) == 46 and len(reference) == 169, "Unexpected design resolution")
    # The queued variant mirrors the three scheduled receivers in the O01 timing
    # study. A two-tick lead absorbs 0–2 tick jitter here. Keep the actual packet
    # calculation and verify timing before converting the transmitted float32.
    transport = None
    if delivery == "scheduled":
        k = np.arange(len(intent), dtype=np.int32)
        jitter = np.random.default_rng(41063).integers(3, size=(len(k) + 2, 3), dtype=np.int32)
        arrives = k[:, None] + jitter[:-2] - 2
        arrives[0] = 0
        require(np.all(arrives <= k[:, None]), "A packet arrived after its timestamp")
        sent = intent.astype("<f4").astype("<f8")
        transport = dict(
            mode="scheduled",
            jitter=2,
            lead=2,
            random_key=41063,
            loss=0.0,
            copies=1,
            dtype="f32",
            lag=[0, 0, 0],
            tail=0.0,
            extra=0,
        )
    else:
        sent = intent.copy()
    observe("delivered / " + delivery, sent, {})
    full = scene_with_home(xml, q0, sent[0])
    out.mkdir(parents=True)
    scene = out / "scene.xml"
    scene.write_text(full, encoding="utf-8")
    targets = write_targets(out / "actions.npz", names, sent, TICK)
    design = out / "design.npz"
    np.savez_compressed(
        design,
        joints=np.asarray(names),
        intent_rad=intent,
        reference=reference,
        t_command_s=np.arange(len(intent)) * TICK,
        t_design_s=np.arange(len(reference)) * PLAN_DT,
        base_rad=samples[0],
        profile_rad=samples[1],
        before_edits_rad=samples[37],
        after_edits_rad=samples[38],
    )
    timeline = out / "generation.json"
    metadata = dict(
        task="O01",
        motion="shot",
        axes=model.nu,
        controller="set_shot.synthesize",
        plan="stance and hand IK, free-base preview, inverse dynamics, fitted release, bounded joint PD",
        duration_s=len(sent) * TICK,
        dt_s=TICK,
        reference_dt_s=PLAN_DT,
        integration_dt_s=model.opt.timestep,
        stride=round(TICK / model.opt.timestep),
        command_samples=len(sent),
        reference_samples=len(reference),
        reference_is_simulation_state=False,
        input_kind="controller parameters including sparse motor edits",
        release_corrections=len(stages) - 3,
        replay_input=False,
        learned_policy=None,
        low_level_feedback="joint angle and velocity",
        policy_feedback_ticks=[],
        transport=transport,
        versions=dict(numpy=np.__version__, scipy=scipy.__version__, mujoco=mj.__version__),
        intended_f64le_sha256=digest(intent),
        delivered_f64le_sha256=digest(sent),
        max_delivery_change_rad=float(np.max(abs(intent - sent))),
        stages=stages,
    )
    atomic_json(timeline, metadata)
    sources = [
        HERE / n
        for n in [
            "build.py",
            "set_shot.py",
            "corrections.py",
            "linkage.py",
            "basket.py",
            "model_inputs.json",
        ]
    ]
    sources += [model_path, recipe, O01 / "kinematics.py", Path(planning.__file__), timeline, design]
    request = bind_task(
        out / "task.json",
        task_id="O01.shot",
        rig=rig,
        scene=scene,
        targets=targets,
        controller="G1 static shot / h4d inverse dynamics and fitted release / " + delivery,
        sources=sources,
    )
    _, bound = load_task(request)
    _, record, used = inspect_task(bound)
    require(record["joints"] == names and np.array_equal(used, sent), "Incorrect action binding")
    print("Compiled", request)
    for i in (0, 1, 38, 45, 46):
        print(stages[i]["stage"], stages[i]["samples_changed"], stages[i]["sha256"])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("model", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--delivery", choices=["direct", "scheduled"], default="scheduled")
    args = p.parse_args()
    build(args.model, args.out, args.delivery)


if __name__ == "__main__":
    main()
