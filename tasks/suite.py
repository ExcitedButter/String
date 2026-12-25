"""Run existing task recipes in a fresh directory and audit the results."""
import argparse
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tasks import audit, run


def recipes(args, base):
    """Keep installation sequential so only one process writes to each environment or build."""
    installed = set()
    required = {"cpu": "inputs", "all": "all", "archive": "archive",
                "trajectories": "full-trajectories" if args.records_root else "trajectories"}[args.scope]
    pairs = [(task, v) for task in sorted(run.VARIANTS) for v in run.VARIANTS[task]]
    if args.scope in {"archive", "trajectories"}:
        pairs = [(k, v) for k, v in pairs if v == "trajectory" or v == "film" and args.scope == "archive"]
    setup, jobs = [], []
    for key, variant in pairs:
        engine = run.runtime(base, key, variant)
        prepare = args.scope == "cpu" and engine.profile in {"mpm", "aero", "fem"}
        flags = [key, "--variant", variant]
        reuse = args.reuse_device and (key in run.SEGMENTED or (key, variant) in run.BATCH)
        if prepare:
            flags.append("--prepare")
        if reuse:
            flags.append("--reuse-device")
        if variant == "tactile":
            flags.append("--exact")
        target = (engine.profile, None if prepare else engine.build,
                  engine.extra if engine.profile == "robot" else None, reuse)
        if args.setup and target not in installed:
            setup.append([*flags, "--setup"])
            installed.add(target)
        if args.film_root and variant == "film":
            flags += ["--film-root", str(args.film_root)]
        if args.records_root and (variant in {"trajectory", "film"} or (
                (key, variant) in run.FEM_SCENES and not prepare)):
            flags += ["--records-root", str(args.records_root)]
        replay = (key in run.RECORDINGS and variant in {"recording", "pour"}
                  or (key, variant) == ("water_pour", "robot")
                  or key in {"bread", "shuffle", "water_pour"} and variant == "trajectory")
        if args.replay_root and replay:
            flags += ["--replay-root", str(args.replay_root)]
        jobs.append([*flags, "--out", str(args.out / key / variant)])
    checks = [required]
    if args.records_root and args.scope in {"cpu", "all"}:
        checks.append("archive")
    return setup, jobs, checks


def parse(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scope", choices=("trajectories", "archive", "cpu", "all"))
    parser.add_argument("--out", required=True, type=Path, help="Fresh output directory outside the checkout")
    parser.add_argument("--setup", action="store_true", help="Install each required runtime before execution")
    parser.add_argument("--plan", action="store_true", help="Print commands without executing or downloading")
    parser.add_argument("--reuse-device", action="store_true", help="Use the persistent FEM worker where supported")
    parser.add_argument("--records-root", type=Path, help="Existing unpacked original records")
    parser.add_argument("--film-root", type=Path, help="Existing published W2 clips")
    parser.add_argument("--replay-root", type=Path, help="External public scene cache")
    args = parser.parse_args(argv)
    if args.scope == "archive" and not args.records_root:
        parser.error("archive requires --records-root")
    if args.scope == "trajectories" and args.film_root:
        parser.error("trajectories does not use video files")
    if args.reuse_device and args.scope != "all":
        parser.error("--reuse-device requires all")
    for flag in ("out", "records_root", "film_root", "replay_root"):
        path = getattr(args, flag)
        if path:
            setattr(args, flag, path.expanduser().absolute())
    if args.out.is_symlink() or args.out.exists():
        parser.error("Choose a fresh output path")
    args.out = run.external(args.out)
    return args


def main(argv=None):
    args = parse(argv)
    base = run.external(os.environ.get("SW_OUT") or ROOT.parent / "String_World_runs")
    setup, jobs, checks = recipes(args, base)
    prefix = [sys.executable, "-B", "tasks/run.py"]
    verify = [str(args.out), "--out", str(args.out / "audit.json"), "--strict-source"]
    for check in checks:
        verify.extend(["--require", check])
    if args.plan:
        for flags in setup + jobs:
            print(shlex.join(prefix + flags))
        print(shlex.join([sys.executable, "-B", "tasks/audit.py", *verify]))
        return 0

    args.out.mkdir(mode=0o700, parents=True)
    env = os.environ.copy()
    if args.scope != "all":
        env["CUDA_VISIBLE_DEVICES"] = ""
    failures = []
    for stage, commands in (("setup", setup), ("run", jobs)):
        for i, flags in enumerate(commands, 1):
            label = f"{stage}-{flags[0]}-{flags[2]}"
            log = args.out / (label + ".log")
            print(f"{stage} {i}/{len(commands)}  {flags[0]}  {flags[2]}", flush=True)
            with log.open("x") as stream:
                status = subprocess.run(prefix + flags, cwd=ROOT, env=env,
                                        stdout=stream, stderr=subprocess.STDOUT).returncode
            if status:
                print(f"Failed with exit {status}. See {log}", file=sys.stderr)
                failures.append(dict(step=label, returncode=status, log=log.name))
                if stage == "setup":
                    return 1
    if failures:
        (args.out / "failures.json").write_text(json.dumps(failures, indent=2) + "\n")
    if not any(args.out.glob("*/*/receipt.json")):
        return 1
    return int(bool(audit.main(verify) or failures))


if __name__ == "__main__":
    sys.exit(main())
