"""Run solver experiments from the checkout or the installed command."""
import argparse
import json
from pathlib import Path
import sys

from harness.io import atomic_json
from . import self_evolution


def parser():
    root = argparse.ArgumentParser(prog="string-world", description=__doc__)
    root.add_argument("--out", type=Path, help="Write the JSON receipt to a new external file")
    commands = root.add_subparsers(dest="command", required=True)
    self_evolution.parser(commands)
    return root


def main(argv=None):
    args = parser().parse_args(argv)
    try:
        if args.out is not None:
            if args.out.resolve().is_relative_to(args.work.resolve()):
                raise ValueError("Use a receipt outside the experiment")
            if args.out.exists() or args.out.is_symlink():
                raise FileExistsError("Use a new receipt path")
        result, code = self_evolution.run(args)
        if args.out is None:
            print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
        else:
            if args.out.exists() or args.out.is_symlink():
                raise FileExistsError("Receipt collides with an existing file")
            atomic_json(args.out, result)
        return code
    except (ValueError, KeyError, TypeError, OSError, RuntimeError, ImportError, OverflowError) as exc:
        print(json.dumps({"status": "error", "error_type": type(exc).__name__, "message": str(exc)},
                         ensure_ascii=False), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
