"""Short-task CLI, lazy-loaded without changing any transfer defaults."""

from pathlib import Path

from .job import job, verify_run
from .program import bind_task, load_task


def parser(s):
    humanoid = s.add_parser("humanoid", help="Floating-base short tasks with named position drives")
    commands = humanoid.add_subparsers(dest="action", required=True)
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


def dispatch(args):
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
        from ..runner import run_experiment

        spec = job(args.manifest)
        receipt = run_experiment(spec, args.run_directory)
        if receipt["status"] != "completed":
            return dict(
                status=receipt["status"],
                errors=receipt["errors"],
                log=str(Path(args.run_directory) / "stderr.log"),
            ), 1
    return verify_run(args.run_directory), 0
