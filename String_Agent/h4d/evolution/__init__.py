"""Evolve inspectable string solvers against a fixed analytical reference."""
import difflib
import math
from pathlib import Path
import sys

from ..io import atomic_json, file_record, lock, read_json
from . import benchmark, writer


def parser(commands):
    p = commands.add_parser("evolve-solver", help="Write, run and compare numerical string solvers")
    p.add_argument("work", type=Path, help="External experiment directory")
    p.add_argument("--note", help="Harp string from the FEM layout (default A4)")
    p.add_argument("--pluck-node", type=int, help="Interior node, default from the instrument geometry")
    p.add_argument("--target-um", type=float, help="Strict RMS tolerance in micrometres (default 1)")
    p.add_argument("--require-control", action="store_true", help="Require both plucks to pass the threshold")
    p.add_argument("--max-rounds", type=int, default=8, help="Total trial budget, including earlier trials")
    p.add_argument("--step", action="store_true", help="Pause after one trial and write NEXT.md")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--resume", action="store_true", help="Check prior trials and continue")
    mode.add_argument("--verify", action="store_true", help="Recompute scores from the recorded traces")
    inputs = p.add_mutually_exclusive_group()
    inputs.add_argument("--candidate", type=Path, help="Evaluate one trusted Python solver instead of a local edit")
    inputs.add_argument("--writer", type=Path, help="Trusted executable reading a brief and emitting Python source")
    p.add_argument("--reason", help="What the supplied change is intended to test")


def best_of(history):
    return min((r for r in history if not r["error"]), key=lambda r: r["score_um"], default=None)


def source_at(work, row):
    return (work / row["folder"] / "solver.py").read_text() if row else ""


def read_history(work, settings, exact):
    history = []
    for folder in sorted(work.glob("round-*")):
        if folder.name != f"round-{len(history) + 1:02d}" or folder.is_symlink():
            raise ValueError("Missing or unexpected trial directory")
        if read_json(folder / "problem.json") != settings["problem"]:
            raise ValueError("A trial changed the benchmark")
        receipt = read_json(folder / "run/run.json")
        benchmark.verify_run(folder, receipt)
        measured = benchmark.assess(folder, receipt, exact, settings, best_of(history))
        row = read_json(folder / "score.json")
        for key, value in measured.items():
            match = (math.isclose(row[key], value, abs_tol=1e-10, rel_tol=1e-11)
                     if type(value) is float else row[key] == value)
            if not match:
                raise ValueError(f"{folder.name} score changed for {key}")
        if row["folder"] != folder.name or row["source_sha256"] != receipt["identity"]["solver"]:
            raise ValueError("Changed candidate identity")
        history.append(row)
    return history


def experiment(args, work):
    if not 1 <= args.max_rounds <= 32:
        raise ValueError("Choose a budget between 1 and 32 trials")
    if args.verify and (args.step or args.candidate or args.writer):
        raise ValueError("Verification does not execute solvers")
    if args.reason and not (args.candidate or args.writer):
        raise ValueError("--reason accompanies a candidate or writer")
    if args.resume or args.verify:
        if args.require_control or any(x is not None for x in (args.target_um, args.note, args.pluck_node)):
            raise ValueError("Resume with the original inputs and threshold")
        return read_json(work / "experiment.json")
    target = 1.0 if args.target_um is None else args.target_um
    if not math.isfinite(target) or target <= 0:
        raise ValueError("Choose a finite, positive RMS threshold")
    settings = dict(problem=benchmark.problem(args.note or "A4", args.pluck_node),
                    target_um=target, require_control=args.require_control)
    work.mkdir(exist_ok=False, parents=True)
    atomic_json(work / "experiment.json", settings)
    return settings


def trial(work, args, settings, history, exact):
    from ..runner import run_experiment

    best = best_of(history)
    previous = source_at(work, best)
    code, proposal = writer.generate(args, settings, history, previous)
    folder = work / f"round-{len(history) + 1:02d}"
    folder.mkdir()
    atomic_json(folder / "problem.json", settings["problem"])
    (folder / "solver.py").write_text(code)
    change = difflib.unified_diff(previous.splitlines(True), code.splitlines(True),
                                  fromfile=best["folder"] if best else "empty", tofile=folder.name)
    (folder / "change.diff").write_text("".join(change))
    receipt = run_experiment(benchmark.run_spec(folder), folder / "run", poll_s=0.03)
    result = benchmark.assess(folder, receipt, exact, settings, best)
    row = dict(folder=folder.name, source_sha256=receipt["identity"]["solver"], **proposal, **result)
    atomic_json(folder / "score.json", row)
    history.append(row)
    value = row["error"] or f'{row["rms_um"]:.6f} µm RMS, control {row["control_rms_um"]:.6f} µm'
    print(f'{folder.name}  {row["method"]}  {row["substeps"] or ""}  {value}', file=sys.stderr)


def summary(work, settings, history):
    best = best_of(history)
    passed = bool(best and best["passed"])
    return dict(
        status="passed" if passed else "not_met",
        note=settings["problem"]["note"], target_um=settings["target_um"], require_control=settings["require_control"],
        trials=len(history), best=best, report=str(work / "report.html"),
        solver=str(work / "solver.py") if passed else None,
    )


def run(args):
    from .report import publish

    work = benchmark.external(args.work)
    settings = experiment(args, work)
    exact = benchmark.reference(settings["problem"])
    with lock(work / ".evolve.lock"):
        history = read_history(work, settings, exact)
        if args.verify:
            if not history:
                raise ValueError("No trials to verify")
            result = summary(work, settings, history)
            if read_json(work / "summary.json") != result:
                raise ValueError("Summary changed")
            if result["solver"]:
                if file_record(work / "solver.py")["sha256"] != result["best"]["source_sha256"]:
                    raise ValueError("Promoted solver changed")
            elif (work / "solver.py").exists():
                raise ValueError("Unexpected promoted solver")
            return dict(result, verified=True), 0
        limit = min(args.max_rounds, len(history) + 1) if args.step or args.candidate else args.max_rounds
        if len(history) >= limit:
            raise ValueError("Increase --max-rounds to extend the trial budget")
        if best_of(history) and best_of(history)["passed"]:
            raise ValueError("Target already met. Start a fresh directory to change the experiment")
        while len(history) < limit:
            trial(work, args, settings, history, exact)
            result = summary(work, settings, history)
            best_code = source_at(work, result["best"])
            publish(work, settings, history, exact, result)
            atomic_json(work / "summary.json", result)
            if result["solver"]:
                with (work / "solver.py").open("x") as stream:
                    stream.write(best_code)
                (work / "NEXT.md").write_text("Target met. Review the control pluck and scope before reuse.\n")
                return result, 0
            (work / "NEXT.md").write_text(writer.brief(settings, history, best_code))
            if history[-1]["error"] and not args.writer:
                return result, 1
        if args.step or args.candidate:
            return dict(result, status="paused"), 0
        return result, 1
