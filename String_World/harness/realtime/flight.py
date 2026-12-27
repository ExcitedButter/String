"""Run the original AERO throw and glide checks on the measured dart mesh."""
import argparse
import functools
import json
from pathlib import Path
import sys

from String_World import paths


def check(folder):
    solver = Path(paths.SOLVER) / "solvers/AERO"
    sys.path.insert(0, str(solver / "tool/plane"))
    try:
        import check_creases
        import check_glide
        import check_throw
    finally:
        sys.path.pop(0)

    run = folder / "run"
    cfg = json.loads((run / "resolved_config.json").read_text())
    obj = Path(cfg["bodies"][0]["file"])
    report = folder / "throw.json"
    # check_throw normally opens the stock plane even for a remeshed run.
    # Supply the paired OBJ/JSON here. Its BGEO topology, motion, clearance
    # and release tests still run against the original rig and tolerances.
    original = check_throw.load_plane
    try:
        if obj.name == "air23.obj":
            meta = obj.with_suffix(".json")
            if json.loads(meta.read_text())["obj"] != obj.name:
                raise ValueError("The generated plane metadata does not match the mesh")
            check_throw.load_plane = functools.partial(check_creases.load_plane, str(meta))
        throw = check_throw.main([str(run), "--log", str(folder / "physics.log"),
                                  "--meta", str(solver / "asset/aero/hand_meta_rig_h100.json"),
                                  "--json", str(report)])
    finally:
        check_throw.load_plane = original
    glide = check_glide.main([str(run), "--from-t", "1.05", "--json", str(folder / "glide.json")])
    return {"throw": throw, "glide": glide}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="Case directory containing physics.log and run/")
    args = parser.parse_args()
    folder = args.folder.resolve()
    if folder.is_relative_to(Path(paths.ROOT)):
        parser.error("Use an external output directory")
    codes = check(folder)
    print(json.dumps(codes))
    raise SystemExit(max(codes.values()))
