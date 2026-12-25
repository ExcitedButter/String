"""Compile a G1/W02 shot from the O01 controller parameters into named h4d actions.

Only controller parameters, code and model assets are read here. The separate
verifier can compare the simulation with a historical run after execution.
"""
from __future__ import annotations

import argparse
from dataclasses import asdict
from hashlib import sha256
import os
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]


def require(ok, message):
    if not ok:
        raise ValueError(message)


def rawhash(value):
    return sha256(np.ascontiguousarray(value, dtype="<f8").tobytes()).hexdigest()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--planner", type=Path, required=True, help="O01_command_timing/src")
    p.add_argument("--parameters", type=Path, required=True, help="frozen shot controller settings JSON")
    p.add_argument("--agent", type=Path, default=ROOT / "String_Agent")
    p.add_argument("--delivery", choices=("direct", "scheduled"), default="scheduled")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    agent = args.agent.resolve(strict=True)
    planner = args.planner.resolve(strict=True)
    parameters = args.parameters.resolve(strict=True)
    out = args.out.resolve()
    require(not out.is_relative_to(ROOT), "Write research data outside the checkout")
    require(not out.exists(), "New output directory expected")
    sys.path[:0] = [str(agent), str(planner)]
    from harness.humanoid import write_targets, bind_task
    from harness.humanoid.program import load_task
    from harness.humanoid.model import inspect_task
    from harness.io import atomic_json, read_json

    # Log actual project dependencies, including imported submodules and assets.
    reads = set()
    examining = True

    def observe(event, arguments):
        if not examining or event != "open" or not isinstance(arguments[0], (str, bytes, os.PathLike)):
            return
        f = Path(os.fsdecode(arguments[0]))
        if f.name in {"targets.bin", "applied.bin", "trajectory.npz", "world.bin", "joint_4k.npz",
                      "ball_4k.npz", "states.bin", "policy.json"}:
            raise ValueError("Saved commands or trajectories are not planner inputs")
        if f.suffix in {".py", ".urdf", ".json", ".xml", ".csv", ".npy", ".npz", ".obj", ".stl"}:
            f = f.resolve()
            if f.is_relative_to(planner) and f.is_file():
                reads.add(f)

    sys.addaudithook(observe)
    import mujoco
    import scipy
    import scene
    import human
    from control import STRIDE, PLAN_DT
    from rollout import scene_with_home
    from delivery import Dispatcher, Link

    require(scene.ROOT == planner, "Unexpected controller checkout")
    spec = read_json(parameters)
    require(spec.get("seed", 0) == 0, "This adapter binds the nominal initial state")
    cfg = spec["settings"]
    require(not cfg.get("optical") and cfg.get("controller") != "legacy_stroke",
            "Select an offline human.policy shot")
    model = scene.make_model(cfg.get("design_revision", "B"))
    names = [model.actuator(i).name for i in range(model.nu)]
    q0, intended, design = human.policy(model, cfg)
    if cfg.get("equilibrium"):
        from targets import apply
        apply(intended, cfg["equilibrium"])
    dt = float(scene.DT * STRIDE)
    link = None
    if args.delivery == "scheduled":
        link = Link(mode="scheduled", jitter=2, random_key=41063)
        dispatch = Dispatcher(intended, None, link)
        sent = dispatch.applied.copy()
        require(not dispatch.schedule, "Unexpected high-level feedback")
    else:
        sent = intended.copy()
    xml = scene_with_home(q0, sent[0], None, "B", True, hand_kg=cfg.get("mass_study_kg"))
    examining = False
    require(len(names) == 71 and intended.shape == sent.shape and np.isfinite(sent).all(),
            "Unexpected drive vector")
    # Include local imports even when the Python runtime reads cached bytecode.
    for mod in tuple(sys.modules.values()):
        name = getattr(mod, "__file__", None)
        if name and str(name).endswith(".py"):
            py = Path(name).resolve()
            if py.is_relative_to(planner) and py.is_file():
                reads.add(py)
    require({planner / s for s in ("human.py", "scene.py", "motion.py", "control.py",
                                     "physics.json")} <= reads, "Incomplete input trace")
    out.mkdir(parents=True)
    scene_path = out / "scene.xml"
    scene_path.write_text(xml, encoding="utf-8")
    controls = write_targets(out / "actions.npz", names, sent, dt)
    np.savez_compressed(out / "design.npz", joints=np.asarray(names), intent_rad=intended,
                        reference=design, t_command_s=np.arange(len(sent))*dt,
                        t_design_s=np.arange(len(design))*PLAN_DT)
    origin = dict(task="O01", motion="shot", controller="human.policy",
                  plan="offline pose design, balance preview, inverse dynamics, fitted release schedule",
                  executable_policy="bounded per-joint position servo",
                  reference_dt_s=PLAN_DT, dt_s=dt, integration_dt_s=scene.DT, stride=STRIDE,
                  reference_samples=len(design), command_samples=len(sent), axes=len(names),
                  duration_s=dt*len(sent), joint_units="radians", contact="String World Robotics",
                  input_kind="controller parameters", replay_input=False,
                  reference_is_simulation_state=False, learned_policy=None,
                  policy_feedback_ticks=[], low_level_feedback="joint angle and velocity",
                  release_corrections=len(cfg.get("drive", [])),
                  transport=asdict(link) if link else None,
                  intended_f64le_sha256=rawhash(intended), delivered_f64le_sha256=rawhash(sent),
                  max_delivery_change_rad=float(np.max(abs(sent-intended))),
                  planner_files=sorted(str(path.relative_to(planner)) for path in reads),
                  versions=dict(numpy=np.__version__, scipy=scipy.__version__, mujoco=mujoco.__version__))
    generation = out / "generation.json"
    atomic_json(generation, origin)
    manifest = bind_task(out / "task.json", task_id="O01.shot",
                         rig=agent / "harness/config/unitree_g1_w02.json", scene=scene_path, targets=controls,
                         controller="O01 human.policy · inverse dynamics and bounded joint PD · "+args.delivery,
                         sources=[Path(__file__), parameters, generation, out / "design.npz", *sorted(reads)])
    _, records = load_task(manifest)
    _, metadata, actual = inspect_task(records)
    require(metadata["joints"] == names and np.array_equal(actual, sent), "Action mismatch after binding")
    print("Generated", sent.shape, "dt", dt, "solver", scene.DT, "files", len(reads))
    print("Intended", origin["intended_f64le_sha256"])
    print("Delivered", origin["delivered_f64le_sha256"])
    print(manifest)


if __name__ == "__main__":
    main()
