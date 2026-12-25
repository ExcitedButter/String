"""Geometric temporal diagnostics; no dynamics and no automatic quality verdict."""
import argparse
import heapq
import math
import numpy as np
from .io import atomic_json, file_record, read_json, verify_record


def _times(value):
    t = np.asarray(value, dtype=float)
    if t.ndim != 1 or len(t) < 3 or not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        raise ValueError("Need at least three finite, strictly increasing native times")
    return t


def _summary(values):
    x = np.asarray(values, dtype=float).ravel()
    return {"count": len(x), **(dict(zip(("p50", "p95", "max"),
             map(float, np.quantile(x, [.5, .95, 1])))) if len(x) else
             {"p50": None, "p95": None, "max": None})}


def trajectory_metrics(times, positions, valid=None):
    """Measure consecutive samples of the SAME geometric point identity.

    A vertex index is not proof of material correspondence. Mask identity
    changes and unknowns; this function never bridges missing observations.
    """
    t = _times(times)
    p = np.asarray(positions, dtype=float)
    if p.ndim < 2 or p.shape[0] != len(t) or p.shape[-1] != 3 or p.size == 0:
        raise ValueError("Positions must have shape (time, ..., 3), in metres")
    mask = np.ones(p.shape[:-1], bool) if valid is None else np.asarray(valid, dtype=bool)
    if mask.shape != p.shape[:-1] or not np.isfinite(p[mask]).all():
        raise ValueError("Validity must match point axes; valid points must be finite")
    p = np.where(mask[..., None], p, 0).reshape(len(t), -1, 3)
    mask = mask.reshape(len(t), -1)
    dt = np.diff(t)
    pair = mask[:-1] & mask[1:]
    triple = pair[:-1] & pair[1:]
    step = np.diff(p, axis=0)
    velocity = step / dt[:, None, None]
    acceleration = np.diff(velocity, axis=0) / ((dt[:-1] + dt[1:]) / 2)[:, None, None]
    alpha = dt[:-1] / (dt[:-1] + dt[1:])
    interpolated = p[:-2] + (p[2:] - p[:-2]) * alpha[:, None, None]
    residual = np.linalg.norm(p[1:-1] - interpolated, axis=-1)
    locations = np.argwhere(triple)
    if np.isfinite(residual[triple]).all():
        worst = heapq.nlargest(10, locations.tolist(), key=lambda ij: residual[tuple(ij)])
    else:
        # Preserve the original ordering if finite inputs overflow during diagnostics.
        worst = sorted(locations.tolist(), key=lambda ij: residual[tuple(ij)], reverse=True)[:10]
    return {
        "state_count": len(t), "window_s": t[[0, -1]].tolist(),
        "mean_state_rate_hz": float((len(t) - 1) / (t[-1] - t[0])),
        "sample_gap_s": _summary(dt), "valid_point_samples": int(mask.sum()),
        "step_m": _summary(np.linalg.norm(step, axis=-1)[pair]),
        "speed_m_s": _summary(np.linalg.norm(velocity, axis=-1)[pair]),
        "acceleration_m_s2": _summary(np.linalg.norm(acceleration, axis=-1)[triple]),
        "neighbor_interpolation_deviation_m": _summary(residual[triple]),
        "worst_deviations": [{"time_s": float(t[i + 1]), "flat_point_index": j,
                               "deviation_m": float(residual[i, j])} for i, j in worst],
        "limitations": ["Acceleration and interpolation deviation include real motion; not ground-truth error.",
                        "Aggregate statistics do not certify absence of visible jitter or correct event timing."]}


def replay_metrics(times, frame_times, reference_indices):
    """Audit held-state frame maps; interpolating renderers need their own alpha map."""
    t, ft = _times(times), _times(frame_times)
    ids = np.asarray(reference_indices)
    if (ids.shape != ft.shape or not np.issubdtype(ids.dtype, np.integer) or
            np.any(ids < 0) or np.any(ids >= len(t)) or np.any(np.diff(ids) < 0)):
        raise ValueError("Frame map must contain ordered, in-range integer reference indices")
    starts = np.r_[0, np.flatnonzero(np.diff(ids) != 0) + 1, len(ids)]
    return {"output_frames": len(ids), "unique_reference_states": len(np.unique(ids)),
            "repeated_frames": int((np.diff(ids) == 0).sum()),
            "repeated_frame_fraction": float((np.diff(ids) == 0).sum() / len(ids)),
            "maximum_held_frames": int(np.diff(starts).max()),
            "mean_output_rate_hz": float((len(ft) - 1) / (ft[-1] - ft[0])),
            "reference_time_offset_s": _summary(abs(t[ids] - ft)),
            "interpretation": "Repeated source indices describe hold sampling, not necessarily scene jitter."}


REVIEW_CHECKS = {"native_time_and_sampling", "trajectory_jitter", "replay_resampling",
                 "source_motion_comparison", "event_timing_preserved", "geometry_preserved",
                 "final_full_replay", "residual_jitter_acceptable"}


def validate_temporal_review(receipt, verify_files=True):
    """Require scoped, source-bound evidence; the reviewer still judges motion quality."""
    prefix = "TEMPORAL_REVIEW: "
    record = receipt.get("temporal_review")
    if not isinstance(record, dict) or not record.get("path"):
        raise ValueError(prefix + "Missing structured temporal review")
    if verify_files:
        verify_record(record)
    review = read_json(record["path"])
    if (review.get("schema_version") != 1 or review.get("status") != "PASS" or
            not review.get("assessment") or review.get("unresolved_issues") != [] or
            any(review.get("checks", {}).get(k) is not True for k in REVIEW_CHECKS)):
        raise ValueError(prefix + "Incomplete review or unresolved jitter")
    for key in ("task_revision", "pipeline_digest", "dataset", "window_s"):
        if review.get(key) != receipt.get(key):
            raise ValueError(prefix + "Review scope differs: " + key)
    evidence_ids = {(x["path"], x["sha256"]) for x in receipt["evidence"]}
    files = [record]
    for role in ("geometry", "replay"):
        item = review.get(role)
        if not isinstance(item, dict) or (item.get("path"), item.get("sha256")) not in evidence_ids:
            raise ValueError(prefix + "Bind final " + role + " in target_4d evidence")
        files.append(item)
    for role in ("metrics", "visual_evidence"):
        items = review.get(role)
        if not isinstance(items, list) or not items or any(not isinstance(x, dict) for x in items):
            raise ValueError(prefix + "Missing " + role)
        files.extend(items)
    sampling = review.get("sampling")
    if not isinstance(sampling, dict) or not isinstance(sampling.get("interpolation"), str) or not sampling["interpolation"].strip():
        raise ValueError(prefix + "Describe actual replay interpolation/hold and native sampling")
    for key in ("state_count", "output_frames"):
        if type(sampling.get(key)) is not int or sampling[key] < 3:
            raise ValueError(prefix + "Invalid sampling " + key)
    for key in ("mean_state_rate_hz", "mean_output_rate_hz", "maximum_gap_s"):
        if type(sampling.get(key)) not in (int, float) or not math.isfinite(sampling[key]) or sampling[key] <= 0:
            raise ValueError(prefix + "Invalid sampling " + key)
    fraction = sampling.get("repeated_frame_fraction")
    if type(fraction) not in (int, float) or not math.isfinite(fraction) or not 0 <= fraction <= 1:
        raise ValueError(prefix + "Invalid repeated frame fraction")
    if verify_files:
        for item in files[1:]:
            verify_record(item)
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("geometry", help="NPZ with metric, identity-consistent point tracks")
    parser.add_argument("--times", default="relative_time_s")
    parser.add_argument("--positions", required=True)
    parser.add_argument("--valid", help="NPZ key with per-point validity/identity mask")
    parser.add_argument("--frame-map", help="Held-state JSON: frames with reference_index/output_target_time_s")
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    with np.load(args.geometry, allow_pickle=False) as z:
        result = {"schema_version": 1, "status": "MEASURED_NOT_ACCEPTED",
                  "input": file_record(args.geometry), "positions_key": args.positions,
                  "trajectory": trajectory_metrics(z[args.times], z[args.positions],
                                                   z[args.valid] if args.valid else None)}
        if args.frame_map:
            frames = read_json(args.frame_map)["frames"]
            result["frame_map"] = file_record(args.frame_map)
            result["replay"] = replay_metrics(z[args.times], [x["output_target_time_s"] for x in frames],
                                              [x["reference_index"] for x in frames])
    atomic_json(args.out, result)


if __name__ == "__main__":
    main()
