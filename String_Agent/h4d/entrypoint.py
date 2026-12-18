"""Public CLI for authoring. The finite-run CLI stays a pinned input of recorded trials."""

import argparse
import json
import sys
from pathlib import Path
from xml.etree.ElementTree import ParseError

from . import __main__ as execution
from .io import atomic_json
from .transfer_gate import PROFILES

PROFILE = "humanoid_short"


def new_options(parser, standalone):
    parser.add_argument("directory", type=Path, help="New external task workspace")
    if standalone:
        parser.add_argument("--task-id", required=True)
        parser.set_defaults(profile=PROFILE)
    else:
        parser.add_argument("--object-id", dest="task_id", required=True)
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


def authoring_parser():
    p = argparse.ArgumentParser(
        prog="h4d humanoid",
        description="Design a floating-base position-control short task.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""Execution commands:
  bind      Bind externally generated targets and controller sources
  inspect   Check the scene, rig and action grid
  run       Execute under the shared finite experiment supervisor
  verify    Check a recorded trial and its inputs

Use h4d humanoid COMMAND --help for arguments.""",
    )
    sub = p.add_subparsers(dest="action", required=True)
    new_options(sub.add_parser("new", help="Create an editable draft in a fresh directory"), True)
    stage = sub.add_parser("prepare", help="Snapshot a draft and bind its named commands")
    stage.add_argument("draft", type=Path)
    stage.add_argument("work", type=Path)
    compile_keys = sub.add_parser("compile", help="Bind explicit files in place; retain all source files")
    for field in ("rig", "scene", "keys", "work"):
        compile_keys.add_argument(field, type=Path)
    trace = sub.add_parser(
        "trace", help="Verify a trial and explain one position target and all its PD steps"
    )
    trace.add_argument("trial", type=Path)
    trace.add_argument("joint", help="Driven joint name")
    trace.add_argument("tick", type=int, help="Zero-based control tick")
    return p


def dispatch(args):
    from .humanoid import authoring

    if args.action == "new":
        return authoring.create(
            args.directory, args.task_id, rig=args.rig, scene=args.scene, keys=args.keys
        )
    if args.action == "prepare":
        return authoring.prepare(args.draft, args.work)
    if args.action == "compile":
        return authoring.compile_keys(args.rig, args.scene, args.keys, authoring.fresh(args.work))
    from .humanoid.actions import explain

    return explain(args.trial, args.joint, args.tick)


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    # Keep the exact argv, including the global --out, for all execution and research commands.
    prefix = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    prefix.add_argument("--out", type=Path)
    prefix.add_argument("command", nargs=argparse.REMAINDER)
    top, unknown = prefix.parse_known_args(argv)
    command = top.command
    if unknown or not command:
        return execution.main(argv)
    if command[0] == "new":
        parser = argparse.ArgumentParser(prog="h4d new")
        new_options(parser, False)
        parser.set_defaults(action="new")
    elif command[0] == "humanoid" and (
        len(command) == 1 or command[1] in ("new", "prepare", "compile", "trace", "-h", "--help")
    ):
        parser = authoring_parser()
    else:
        return execution.main(argv)
    args = parser.parse_args(command[1:])
    if args.action == "new" and args.profile != PROFILE:
        return execution.main(argv)
    try:
        if top.out is not None and args.action in ("new", "prepare", "compile"):
            dst = args.directory if args.action == "new" else args.work
            if top.out.resolve().is_relative_to(dst.resolve()):
                raise ValueError("Use a receipt outside the new directory")
        if top.out is not None and (top.out.exists() or top.out.is_symlink()):
            raise FileExistsError("Use a new receipt path")
        result = dispatch(args)
        if top.out is not None:
            if top.out.exists() or top.out.is_symlink():
                raise FileExistsError("The receipt path collides with a task file")
            atomic_json(top.out, result)
        else:
            print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
        return 0
    except (
        ValueError,
        KeyError,
        TypeError,
        OSError,
        RuntimeError,
        ImportError,
        OverflowError,
        ParseError,
    ) as exc:
        print(
            json.dumps(
                {"status": "error", "error_type": type(exc).__name__, "message": str(exc)},
                ensure_ascii=False,
            ),
            file=sys.stderr,
        )
        return 2


if __name__ == "__main__":
    sys.exit(main())
