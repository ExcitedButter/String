"""Validate pinned MPM inputs and the complete saved sequence, without rendering."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
MPM = ROOT / "String_World/solvers/MPM"
PROGRAMS = {"snow": "run_snowball.py", "tear": "run_tear.py", "pour": "run_mpm.py"}


def sampling(spec, per_cell):
    """Only the hold scene exposes a sampling control independent of its grid."""
    if per_cell is None:
        return spec
    flags = list(spec["args"])
    if spec["scene"] != "snow" or flags.count("--per-cell") != 1:
        raise ValueError("This scene has no independent particle sampling control")
    i = flags.index("--per-cell") + 1
    if type(per_cell) is not int or not 1 <= per_cell <= int(flags[i]):
        raise ValueError("Choose a positive sampling density up to the reference density")
    flags[i] = str(per_cell)
    return {**spec, "args": flags}


def array(a, label):
    if not a.size or not np.isfinite(a).all():
        raise ValueError(f"Nonfinite or empty {label}")
    return a


def check_inputs(spec):
    kind = spec["scene"]
    program = MPM / PROGRAMS[kind]
    report = dict(scene=kind, program=program.name, sha256=hashlib.sha256(program.read_bytes()).hexdigest())
    if "motion" in spec:
        path = (MPM / spec["motion"]).resolve()
        if not path.is_relative_to(MPM) or spec["motion"] not in spec["args"]:
            raise ValueError("The motion must be a solver asset used in the command")
        report["motion_sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
        with np.load(path, allow_pickle=False) as motion:
            if kind == "snow":
                q = array(motion["joint_q"], "joint angles")
                if q.shape != (1977, 56) or motion["fps"] != 30 or len(motion["phase"]) != len(q):
                    raise ValueError("Expected the complete two-hand hold trajectory")
                report.update(frames=len(q), fps=30)
            elif kind == "tear":
                for k in ("left_q", "right_q", "thumb", "fingers", "dur"):
                    array(motion[k], k)
                if motion["left_q"].shape != (4, 6) or motion["right_q"].shape != (4, 6):
                    raise ValueError("Incomplete arm trajectory")
                report["keyframes"] = 4
    if kind == "pour":
        report.update(steps=86400, grid=144, simulated_s=3.6, frames=109)
    return report


def read_ply(path):
    with path.open("rb") as handle:
        header = [handle.readline(128).strip() for _ in range(7)]
        if (header[:2] != [b"ply", b"format binary_little_endian 1.0"]
                or not header[2].startswith(b"element vertex ")
                or header[3:] != [b"property float x", b"property float y", b"property float z", b"end_header"]):
            raise ValueError(f"Unexpected particle file {path}")
        count = int(header[2].split()[-1])
        if count < 1 or path.stat().st_size != handle.tell() + count * 12:
            raise ValueError(f"Truncated particle array {path}")
        return array(np.fromfile(handle, dtype="<f4").reshape(count, 3), path)


def check_result(folder, kind):
    result = {}
    if kind == "pour":
        with np.load(folder / "shells.npz", allow_pickle=False) as shell:
            poses = array(shell["poses"], "colliders")
            n = int(shell["n_pool"]) + int(shell["n_tube"])
            if (poses.shape != (109, 2, 13) or n != 342997
                    or not np.allclose(poses[:, :, 0], np.arange(109)[:, None] / 30., atol=1e-6)):
                raise ValueError("Unexpected reference water clock or particle count")
            count = len(poses)
    else:
        with np.load(folder / "log.npz", allow_pickle=False) as log:
            count = len(array(log["centroid"], "centroid"))
            n = None
            if int(log["contact_frame"]) < 0:
                raise ValueError("No hand contact")
            if kind == "snow":
                if count != 1977 or array(log["low"], "heights").min() < 0 or array(log["gap"], "gap").min() <= 0:
                    raise ValueError("Truncated trajectory or hand collision")
                # The robot rig records both clearance arrays in centimetres.
                # hand_gap is sampled once in three frames and held in between.
                result["min_hand_gap_m"] = float(log["gap"].min()) * .01
                result["min_height_above_table_m"] = float(log["low"].min()) * .01
                result["hand_gap_stride_frames"] = 3
                result["nominal_motion_s"] = count / 30
            else:
                if log["n_major"][-1] != 2 or log["clear"].min() < 0 or log["sep"].min() <= 0:
                    raise ValueError("Expected two fragments with valid hand clearance")
                with np.load(folder / "damage.npz", allow_pickle=False) as damage:
                    d = array(damage["damage"], "damage")
                    n = len(d)
                    if not ((d >= 0) & (d <= 1)).all():
                        raise ValueError("Damage outside [0,1]")
                    result["peak_damage"] = float(d.max())
    for k in range(count):
        points = read_ply(folder / f"sim_{k:010d}.ply")
        if n is None:
            n = len(points)
        if len(points) != n:
            raise ValueError(f"Particle count changed at frame {k}")
        if kind != "pour":
            with np.load(folder / f"hand_{k:06d}.npz", allow_pickle=False) as hand:
                array(hand["centers"], "hand centres")
                if kind == "snow":
                    jp = array(hand["jp"], "plastic volume ratio")
                    if len(jp) != n or jp.min() <= 0:
                        raise ValueError("Invalid plastic volume ratio")
    result.update(frames=count, particles=n, positions_read=n * count)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("spec", type=Path)
    p.add_argument("--prepare", action="store_true")
    p.add_argument("--per-cell", type=int, help="Snow particles per grid cell along each axis")
    args = p.parse_args()
    folder = Path(os.environ["SW_OUT"]).resolve()
    if folder.is_relative_to(ROOT):
        p.error("SW_OUT must be external")
    cfg = sampling(json.loads(args.spec.read_text()), args.per_cell)
    kind = cfg["scene"]
    inputs = check_inputs(cfg)
    if kind == "snow":
        inputs.update(per_cell=int(cfg["args"][cfg["args"].index("--per-cell")+1]),
                      solver_args=cfg["args"])
    (folder / "inputs.json").write_text(json.dumps(inputs, indent=2) + "\n")
    if args.prepare:
        return
    output = folder / "run"
    arg = "--output" if kind == "pour" else "--out"
    if output.exists() or output.is_symlink() or any(a.startswith(("--out", "--checkpoint")) for a in cfg["args"]):
        p.error("Choose a fresh run directory. The launcher sets the output path.")
    start = time.monotonic()
    # An upstream scene can set its process umask to zero. Keep the parent private.
    output.mkdir(mode=0o700)
    result = subprocess.run([sys.executable, "-B", PROGRAMS[kind], *cfg["args"], arg, output], cwd=MPM)
    elapsed = time.monotonic() - start
    if result.returncode:
        raise ValueError(f"{kind} exited {result.returncode}. Inspect its physical verdict and log.")
    values = check_result(output, kind)
    values["end_to_end_s"] = elapsed
    if kind == "pour":
        values["simulated_s"] = inputs["simulated_s"]
        values["end_to_end_rtf"] = inputs["simulated_s"] / elapsed
    elif kind == "snow":
        values["nominal_motion_to_wall_ratio"] = values["nominal_motion_s"] / elapsed
    (folder / "comparison.json").write_text(json.dumps(values, allow_nan=False, indent=2) + "\n")


if __name__ == "__main__":
    main()
