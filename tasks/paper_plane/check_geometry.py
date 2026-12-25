"""Compare the regenerated A4 rest shape and carried strip to the retained S8 geometry."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
AERO = ROOT / "String_World/solvers/AERO"
ASSET = AERO / "asset/aero"
sys.path.insert(0, str(AERO / "tool/plane"))
import gen_paper_plane as generate
import gen_teaser_scene as scene
import relax_plane as relaxation


def check(folder):
    folder.mkdir(parents=True, exist_ok=False)
    obj, config = folder / "plane_a4.obj", folder / "plane_a4.json"
    if generate.main(["--out-obj", str(obj), "--out-json", str(config)]):
        raise ValueError("A4 geometry generation failed")
    plane = json.loads((ASSET / "plane_a4.json").read_text())
    meta = plane["relaxation"]
    retained = ASSET / "plane_a4.obj"
    if relaxation.sha256_lf(retained) != meta["output_obj_sha256"]:
        raise ValueError("The retained relaxed mesh differs from the S8 record")
    _, xyz0, faces0 = relaxation.read_obj_text(obj)
    _, xyz, faces = relaxation.read_obj_text(retained)
    if faces != faces0 or xyz0.shape != xyz.shape or not np.isfinite(xyz0).all():
        raise ValueError("Mesh order, topology or values changed")
    triangles = np.array([[int(v) - 1 for v in line.split()[1:4]] for line in faces])
    xi = 2 * scene.plane_contact_offset(plane)
    opened, _, _, _ = relaxation.open_pairs(xyz0, triangles, xi, xi + scene.CONTACT["d_hat"])
    _, _, bend, disp = relaxation.check_relaxed(xyz0, opened, triangles, plane)
    delta = float(np.abs(opened - xyz).max())
    # This is the hand-free crossing control used by the two legacy exact tests.
    key = ASSET / "plane_held_cross_h100_kf.npy"
    trail = np.load(key, allow_pickle=False)
    new, _ = scene.cross_strip_keys(plane, scene.gtm.THROWS["cross_h100"].hold_p, 20.)
    if new.shape != trail.shape:
        raise ValueError("The duration or topology of the held strip changed")
    error = float(np.abs(new - trail).max())
    if not (delta <= 1e-12 and error <= 1e-12 and disp[plane["held_strip"]["vertices"]].max() == 0):
        raise ValueError(f"Mesh or strip outside the 1e-12 m tolerance ({delta}, {error})")
    return dict(vertices=len(xyz), triangles=len(faces), keys=len(new),
                regenerated_input_sha256=relaxation.sha256_lf(obj), recorded_input_sha256=meta["input_obj_sha256"],
                input_bytes_equal=relaxation.sha256_lf(obj) == meta["input_obj_sha256"],
                retained_relaxed_sha256=meta["output_obj_sha256"], max_panel_bend_deg=float(max(bend.values())),
                regenerated_max_component_error_m=delta, held_strip_max_component_error_m=error,
                held_strip_arrays_equal=bool(np.array_equal(new, trail)), tolerance_m=1e-12)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--exact", action="store_true", help="Also require identical raw OBJ and control array")
    args = parser.parse_args()
    if args.output.resolve().is_relative_to(ROOT):
        parser.error("Use an external output folder")
    result = check(args.output)
    (args.output / "comparison.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    if args.exact and not (result["input_bytes_equal"] and result["held_strip_arrays_equal"]):
        parser.error("Raw generator data differs. See comparison.json")
