"""Build a local readout for a verified solver experiment."""
import argparse
from pathlib import Path
import sys


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("work", type=Path)
    args = p.parse_args()
    root = Path(__file__).resolve().parents[3]
    sys.path[:0] = [str(root / "String_Agent"), str(root)]
    from harness.io import read_json
    from String_World.harness import self_evolution as experiment
    from String_World.harness.__main__ import parser

    work = args.work.expanduser().resolve(strict=True)
    report = work / "report.html"
    if work.is_relative_to(root) or report.is_symlink() or report.exists():
        p.error("Choose an external experiment with no existing report")
    options = parser().parse_args(["evolve-solver", str(work), "--verify"])
    result, code = experiment.run(options)
    if code or not result.get("verified"):
        raise ValueError("Experiment verification failed")
    settings = read_json(work / "experiment.json")
    judge = experiment.objective(settings)
    exact = judge.reference(settings["problem"])
    history = experiment.read_history(work, settings, exact)
    if judge is experiment.benchmark:
        from Rendering.harness.self_evolution.report import publish
    else:
        from Rendering.harness.self_evolution.film_report import publish
    publish(work, settings, history, exact, result)
    print(report)


if __name__ == "__main__":
    main()
