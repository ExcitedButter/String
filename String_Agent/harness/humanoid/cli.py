"""Short-task CLI, lazy-loaded without changing any transfer defaults."""

from pathlib import Path

from harness.transfer_gate import PROFILES
from .job import job, verify_run
from .program import bind_task, load_task


PROFILE = "humanoid_short"


def new_options(parser, standalone):
    parser.add_argument("directory", type=Path, help="New external task workspace")
    if standalone:
        parser.add_argument("--task-id", required=True)
        parser.set_defaults(profile=PROFILE)
    else:
        parser.add_argument("--object-id", required=True)
        parser.add_argument(
            "--profile", default="human_object_transfer", choices=sorted([*PROFILES, PROFILE])
        )
    group = parser.add_argument_group("humanoid_short inputs")
    group.add_argument(
        "--rig", type=Path, help="Named joint groups (default Unitree G1 EDU + two W02 hands)"
    )
    group.add_argument("--scene", type=Path, help="Standalone MJCF with one home key")
    group.add_argument(
        "--keys", type=Path, help="Explicit motion recipe for this scene (default hold home targets)"
    )


def parser(s):
    humanoid = s.add_parser("humanoid", help="Floating-base short tasks with named position drives")
    commands = humanoid.add_subparsers(dest="action", required=True)
    new_options(commands.add_parser("new", help="Create an editable draft in a fresh directory"), True)
    stage = commands.add_parser("prepare", help="Snapshot a draft and bind its named commands")
    stage.add_argument("draft", type=Path)
    stage.add_argument("work", type=Path)
    compile_keys = commands.add_parser("compile", help="Bind explicit files in place; retain all source files")
    for field in ("rig", "scene", "keys", "work"):
        compile_keys.add_argument(field, type=Path)
    trace = commands.add_parser(
        "trace", help="Verify a trial and explain one position target and all its PD steps"
    )
    trace.add_argument("trial", type=Path)
    trace.add_argument("joint", help="Driven joint name")
    trace.add_argument("tick", type=int, help="Zero-based control tick")
    bind = commands.add_parser("bind", help="Bind model, named actions and offline controller provenance")
    bind.add_argument("manifest")
    for key in ("task-id", "controller", "rig", "scene", "targets"):
        bind.add_argument("--" + key, required=True)
    bind.add_argument("--source", action="append", required=True)
    bind.add_argument("--revision", type=int, default=1)
    commands.add_parser("inspect", help="Check the complete rig, model and action grid").add_argument(
        "manifest"
    )
    run = commands.add_parser("run", help="Run inside the shared finite experiment supervisor")
    run.add_argument("manifest")
    run.add_argument("run_directory")
    commands.add_parser("verify", help="Verify input/output identities and receipt").add_argument(
        "run_directory"
    )


def author(args):
    from . import authoring

    if args.action == "new":
        return authoring.create(
            args.directory, args.task_id, rig=args.rig, scene=args.scene, keys=args.keys
        )
    if args.action == "prepare":
        return authoring.prepare(args.draft, args.work)
    if args.action == "compile":
        return authoring.compile_keys(args.rig, args.scene, args.keys, authoring.fresh(args.work))
    from .actions import explain

    return explain(args.trial, args.joint, args.tick)


def dispatch(args):
    if args.action in {"new", "prepare", "compile", "trace"}:
        return author(args), 0
    if args.action == "bind":
        path = bind_task(
            args.manifest,
            task_id=args.task_id,
            rig=args.rig,
            scene=args.scene,
            targets=args.targets,
            controller=args.controller,
            sources=args.source,
            revision=args.revision,
        )
        return dict(manifest=str(path), task_id=args.task_id), 0
    if args.action == "inspect":
        from .model import inspect_task

        task, files = load_task(args.manifest)
        _, info, _ = inspect_task(files)
        return dict(task_id=task["task_id"], controller=task["controller"], **info), 0
    if args.action == "run":
        from harness.runner import run_experiment

        spec = job(args.manifest)
        receipt = run_experiment(spec, args.run_directory)
        if receipt["status"] != "completed":
            return dict(
                status=receipt["status"],
                errors=receipt["errors"],
                log=str(Path(args.run_directory) / "stderr.log"),
            ), 1
    return verify_run(args.run_directory), 0
