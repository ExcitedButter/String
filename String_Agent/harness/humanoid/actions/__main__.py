"""Named keyframes and joint-level diagnostics for String World's floating-base harness."""

import argparse
import json
from pathlib import Path
from . import compile_keys, explain


def main():
    p = argparse.ArgumentParser(description=__doc__)
    s = p.add_subparsers(dest="action", required=True)
    c = s.add_parser("compile", help="Expand named keys from JSON and bind a fresh short task")
    for k in ("rig", "scene", "keys", "work"):
        c.add_argument(k, type=Path)
    t = s.add_parser("trace", help="Explain a target and all the PD steps within its hold interval")
    t.add_argument("trial", type=Path)
    t.add_argument("joint", help="Actuator joint name")
    t.add_argument("tick", type=int, help="Zero-based control tick")
    a = p.parse_args()
    if a.action == "compile":
        answer = compile_keys(a.rig, a.scene, a.keys, a.work)
    else:
        answer = explain(a.trial, a.joint, a.tick)
    print(json.dumps(answer, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
