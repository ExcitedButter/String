"""One parser shared by the installed command, shell launcher and Python module."""
import argparse
import json
from pathlib import Path
import sys
from xml.etree.ElementTree import ParseError
from .io import atomic_json, read_json
from .workspace import Workspace
from .resources import CONFIG


def parser():
    p = argparse.ArgumentParser(prog="h4d", description="Goal-agent research ledger, finite experiments and mechanics queries")
    p.add_argument("--out", help="Write result atomically; otherwise print finite JSON")
    s = p.add_subparsers(dest="command", required=True)
    from harness.humanoid.cli import new_options, parser as humanoid_parser
    new_options(s.add_parser("new", help="Create a task workspace"), standalone=False)
    for name in ("init", "steer", "candidate", "report", "event", "fit-policy", "freeze-physics"):
        sub = s.add_parser(name)
        sub.add_argument("workspace")
        sub.add_argument("spec")
    sub = s.add_parser("state")
    sub.add_argument("workspace")
    sub = s.add_parser("context", help="Bounded read-only evidence for a decision; not an acceptance gate")
    sub.add_argument("workspace")
    sub.add_argument("--purpose", choices=["resume", "diagnose", "plan", "verify"], default="resume")
    sub.add_argument("--candidate")
    sub.add_argument("--terms", nargs="*", default=[])
    sub.add_argument("--limit", type=int, default=5)
    sub.add_argument("--max-bytes", type=int, default=16384)
    sub.add_argument("--verify-bytes", type=int, default=64 * 1024 * 1024)
    sub.add_argument("--spec", help="Proposed experiment JSON for plan comparison")
    sub = s.add_parser("reopen-physics")
    sub.add_argument("workspace")
    sub.add_argument("--reason", required=True)
    sub = s.add_parser("adopt")
    sub.add_argument("workspace")
    sub.add_argument("candidate_id")
    sub.add_argument("--level", choices=["working", "accepted", "final"], required=True)
    sub.add_argument("--reports", nargs="*", default=[])
    sub = s.add_parser("data-role")
    sub.add_argument("workspace")
    sub.add_argument("event_id")
    sub.add_argument("role", choices=["train", "development", "heldout"])
    sub.add_argument("--reason", required=True)
    sub = s.add_parser("run")
    sub.add_argument("spec")
    sub.add_argument("run_directory")
    sub = s.add_parser("inspect-run")
    sub.add_argument("run_directory")
    sub = s.add_parser("event-input")
    sub.add_argument("observation")
    sub.add_argument("directory")
    sub = s.add_parser("event-log")
    sub.add_argument("directory")
    sub.add_argument("proposal")
    sub.add_argument("--workspace")
    sub.add_argument("--task-revision", type=int)
    sub = s.add_parser("schema-input")
    sub.add_argument("directory")
    sub.add_argument("events", nargs="+")
    sub.add_argument("--facts")
    sub.add_argument("--prior")
    sub = s.add_parser("schema-save")
    sub.add_argument("directory")
    sub.add_argument("response")
    sub.add_argument("asset")
    sub = s.add_parser("experience-report")
    sub.add_argument("directory")
    sub = s.add_parser("query")
    sub.add_argument("name")
    sub.add_argument("input")
    sub = s.add_parser("cases")
    sub.add_argument("terms", nargs="*")
    humanoid_parser(s)
    from .sim2real import add_parser
    add_parser(s)
    s.add_parser("capabilities")
    return p


def receipt_path(args):
    """Protect new drafts, bound tasks and trials from receiving their own CLI output."""
    if not args.out:
        return None
    path = Path(args.out)
    if args.command == "new":
        destination = args.directory
    elif args.command in {"sim2real", "sim2real-read", "sim2real-check", "sim2real-photo", "sim2real-calibrate",
                           "sim2real-inventory"}:
        destination = args.directory
    elif args.command == "humanoid":
        destination = getattr(args, "directory", getattr(args, "work", None))
    else:
        return None
    if destination is not None and path.resolve().is_relative_to(destination.resolve()):
        raise ValueError("Use a receipt outside the new directory")
    if path.exists() or path.is_symlink():
        raise FileExistsError("Use a new receipt path")
    return path


def main(argv=None):
    # Forward the former command without loading the solver for robot operations.
    argv = list(sys.argv[1:] if argv is None else argv)
    pos = 2 if argv[:1] == ["--out"] else int(bool(argv and argv[0].startswith("--out=")))
    if argv[pos:pos + 1] == ["evolve-solver"]:
        from String_World.harness.__main__ import main as solver_main
        return solver_main(argv)
    args = parser().parse_args(argv)
    code = 0
    try:
        receipt = receipt_path(args)
        if args.command == "new":
            from harness.humanoid.cli import PROFILE
            if args.profile == PROFILE:
                from harness.humanoid.authoring import create
                result = create(args.directory, args.object_id, rig=args.rig, scene=args.scene, keys=args.keys)
            else:
                if args.rig or args.scene or args.keys:
                    raise ValueError("Rig, scene and keys require --profile humanoid_short")
                from .scaffold import create_task
                result = create_task(args.directory, args.object_id, args.profile)
        elif args.command in {"init", "steer", "candidate", "report", "event", "state", "adopt", "data-role",
                            "fit-policy", "freeze-physics", "reopen-physics"}:
            workspace = Workspace(args.workspace)
            if args.command == "state":
                result = workspace.read()
            elif args.command == "reopen-physics":
                result = workspace.reopen_physics(args.reason)
            elif args.command == "adopt":
                result = workspace.adopt(args.candidate_id, args.level, args.reports)
            elif args.command == "data-role":
                result = workspace.assign_data_role(args.event_id, args.role, args.reason)
            else:
                method = {"init": "init", "steer": "steer", "candidate": "register_candidate",
                          "report": "register_report", "event": "register_event",
                          "fit-policy": "fit_policy", "freeze-physics": "freeze_physics"}[args.command]
                result = getattr(workspace, method)(read_json(args.spec))
        elif args.command == "context":
            from .context import decision_context
            result = decision_context(args.workspace, args.purpose, args.candidate, args.terms,
                                      args.limit, args.max_bytes, args.verify_bytes,
                                      args.spec)
        elif args.command == "humanoid":
            from harness.humanoid.cli import dispatch
            result, code = dispatch(args)
        elif args.command == "sim2real-inventory":
            from .sim2real.w2_inventory import submit_inventory
            result, code = submit_inventory(args)
        elif args.command == "sim2real-calibrate":
            from .sim2real.calibration import submit_review
            result, code = submit_review(args)
        elif args.command == "sim2real-photo":
            from .sim2real.photo import submit_photo
            result, code = submit_photo(args)
        elif args.command == "sim2real-check":
            from .sim2real.probe import submit_probe
            result, code = submit_probe(args)
        elif args.command == "sim2real-read":
            from .sim2real.direct import submit_capture
            result, code = submit_capture(args)
        elif args.command == "sim2real":
            from .sim2real import submit
            result, code = submit(args)
        elif args.command == "run":
            from .runner import run_experiment
            result = run_experiment(read_json(args.spec), args.run_directory)
            code = 0 if result["status"] == "completed" else 1
        elif args.command == "inspect-run":
            from .runner import inspect_run
            result = inspect_run(args.run_directory)
        elif args.command == "event-input":
            from .event_commands import prepare_input
            result = prepare_input(args.observation, args.directory)
        elif args.command == "event-log":
            from .event_commands import log_proposal
            result = log_proposal(args.directory, args.proposal, args.workspace, args.task_revision)
        elif args.command == "schema-input":
            from .schema_commands import prepare_schema_input
            result = prepare_schema_input(args.events, args.directory, args.facts, args.prior)
        elif args.command == "schema-save":
            from .schema_commands import save_schema_response
            result = save_schema_response(args.directory, args.response, args.asset)
        elif args.command == "experience-report":
            from Rendering.harness.experience.report import write_experience_report
            result = write_experience_report(args.directory)
        elif args.command == "query":
            from .queries import query
            result = query(args.name, read_json(args.input))
            code = 3 if result["status"] == "unavailable" else 1 if result["status"] == "FAIL" else 0
        elif args.command == "capabilities":
            result = read_json(CONFIG / "capabilities.json")
        elif args.command == "cases":
            cases = read_json(CONFIG / "cases.json")["cases"]
            terms = [s.lower() for s in args.terms]
            if terms:
                result = []
                for case in cases:
                    searchable = json.dumps(case, ensure_ascii=False).lower()
                    if all(term in searchable for term in terms):
                        result.append(case)
            else:
                result = list(cases)
        else:
            raise ValueError("Unsupported command")
        if args.out:
            if receipt is not None and (receipt.exists() or receipt.is_symlink()):
                raise FileExistsError("The receipt path collides with a task file")
            atomic_json(args.out, result)
        else:
            print(json.dumps(result, ensure_ascii=False, indent=None if args.command == "context" else 2,
                             allow_nan=False))
    except (ValueError, KeyError, TypeError, OSError, RuntimeError, ImportError, OverflowError, ParseError) as exc:
        print(json.dumps({"status": "error", "error_type": type(exc).__name__, "message": str(exc)},
                         ensure_ascii=False), file=sys.stderr)
        return 2
    return code


if __name__ == "__main__":
    sys.exit(main())
