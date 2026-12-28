"""Read-only source and station data. No controller or network transport."""
import argparse
import os
from pathlib import Path

import numpy as np

from ..io import atomic_json
from .geometry import arm_review
from .sources import load
from .station import compare, register


def run(args):
    out = Path(os.environ["H4D_RUN_DIR"])
    meta, tracks = load(args.source, args.task, args.frames)
    t, ids = tracks["time_s"], tracks["source_index"]
    window = dict(first=int(ids[0]), stop=int(ids[-1])+1, samples=len(t),
                  first_s=float(t[0]), last_s=float(t[-1]), max_gap_s=float(np.max(np.diff(t))))
    limits = ["Offline reference only. Controller identity, collision, load and contact are unverified"]
    review = dict(schema_version=1, source=meta, window=window, limits=limits,
                  hardware_commands=False, deployment_approved=False, links=len(tracks["link_names"]))
    if args.task in ("snowball", "harp"):
        review["arm_model"] = arm_review(tracks)
        limits.append("YAM render model diagnostics only. Estimated rotations are not hardware targets")
        for side, report in review["arm_model"].items():
            if any(j["outside_samples"] or j["fast_intervals"] for j in report["joints"]):
                limits.append(f"{side} arm exceeds sampled model range or speed")
    if args.task == "utra550":
        check = meta["motion"]
        peaks = check["travel_deg"] + check["speed_deg_s"]
        if check["jaw"]:
            peaks.extend(check["jaw"][key] for key in ("driver_rad", "driver_speed_rad_s"))
        if any(j["exceedances"] for j in peaks):
            limits.append("UTRA model range or speed exceeded")
    if meta.get("unnamed_geometry"):
        limits.append("Only indexed mesh poses available. Tool identity is missing")
    if args.station:
        cfg = register(args.station, review, tracks)
        if args.feedback:
            compare(args.feedback, cfg, review, tracks)
    else:
        limits.append("No station registration or material evidence")
    if not args.feedback:
        limits.append("No feedback")
    with (out / "reference.npz").open("xb") as stream:
        np.savez_compressed(stream, **tracks)
    atomic_json(out / "review.json", review)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source", type=Path)
    p.add_argument("task")
    p.add_argument("--frames", nargs=2, type=int)
    p.add_argument("--station", type=Path)
    p.add_argument("--feedback", type=Path)
    run(p.parse_args())
