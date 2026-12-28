"""Run the original AERO throw and glide checks on the measured dart mesh."""
import argparse
import functools
import json
import math
from pathlib import Path
import sys

from String_World import paths
from String_World.harness.aero import verify


def centers(run):
    """Sample mass centers at the original 200 Hz boundaries without interpolation."""
    cfg = json.loads((run / "resolved_config.json").read_text())
    sim = cfg["simulation"]
    body, = cfg["bodies"]
    if (sim["frames"] != 480 or sim["dt"] != .005
            or body["dirichlet"][0]["release_time"] != 1.05):
        raise ValueError("Expected the 480-frame throwing rig")
    samples = []
    end = 0.
    keys = ["step", "t", "h", "x_c", "y_c", "z_c", "finite"]
    for i, row in enumerate(verify.read(run / "sheet.csv", keys)):
        t, h = row["t"], row["h"]
        if (row["step"] != i - 1 or row["finite"] != 1 or (h <= 0 if i else h != 0)
                or not math.isclose(t, end + h, abs_tol=1e-9)):
            raise ValueError(f"Inconsistent sheet clock at row {i}")
        end = t
        if math.isclose(t, len(samples) * .005, abs_tol=1e-9):
            samples.append(tuple(row[k] for k in ("x_c", "y_c", "z_c")))
    if len(samples) != 481 or not math.isclose(end, 2.4, abs_tol=1e-9):
        raise ValueError("Missing a mass center on the 200 Hz clock")
    return samples


def comparison(run, reference):
    current, other = centers(run), centers(reference)
    distances = [math.dist(a, b) for a, b in zip(current, other, strict=True)]
    if distances[0] > 1e-7:
        raise ValueError("Different initial mass centers")
    return dict(samples=len(distances), release_m=distances[210], final_m=distances[-1],
                mean_m=math.fsum(distances) / len(distances), max_m=max(distances))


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
    parser.add_argument("--reference", type=Path, help="Compare mass centers with another run directory")
    args = parser.parse_args()
    folder = args.folder.resolve()
    if folder.is_relative_to(Path(paths.ROOT)):
        parser.error("Use an external output directory")
    codes = check(folder)
    if args.reference:
        print(json.dumps(comparison(folder / "run", args.reference), indent=2, allow_nan=False))
    print(json.dumps(codes))
    raise SystemExit(max(codes.values()))
