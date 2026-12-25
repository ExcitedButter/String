"""Compare corresponding image landmarks and event anchors on one source clock."""
from collections import Counter
import numpy as np


def _points(row, count):
    if row is None:
        return np.full((count, 2), np.nan)
    if (not isinstance(row, (list, tuple, np.ndarray))
            or (isinstance(row, np.ndarray) and row.ndim == 0) or len(row) != count):
        raise ValueError("Supply one pixel pair or null per named landmark")
    xy = np.full((count, 2), np.nan)
    for j, point in enumerate(row):
        if point is not None:
            p = np.asarray(point)
            if p.dtype.kind not in "fiu" or p.shape != (2,) or not np.isfinite(p).all():
                raise ValueError("A visible landmark must be a finite pixel pair")
            xy[j] = p
    return xy


def _track(samples, expected, count):
    if (not isinstance(samples, (list, tuple, np.ndarray))
            or (isinstance(samples, np.ndarray) and samples.ndim == 0) or len(samples) != expected):
        raise ValueError("Declare all frames, including null observations")
    return np.stack([_points(row, count) for row in samples])


def _errors(errors, indices):
    if not len(indices):
        return None
    peak = errors.argmax()
    return {"p50": float(np.median(errors)), "p95": float(np.quantile(errors, .95)),
            "max": float(errors[peak]), "worst_at": int(indices[peak])}


def _events(rows, times):
    if not isinstance(rows, (list, tuple)):
        raise ValueError("Provide a list of event observations")
    index = {}
    for row in rows:
        if not isinstance(row, dict) or not isinstance(row.get("id"), str) or not row["id"].strip():
            raise ValueError("Give every event occurrence its own identifier")
        name, i = row["id"], row.get("frame")
        if name in index or type(i) is not int or not 0 <= i < len(times):
            raise ValueError("Events need unique identifiers and in-range integer frames")
        index[name] = i
    return index


def _motion(t, a, b, ends, threshold):
    """Measure only intervals with both endpoints visible on both tracks."""
    dt = t[ends] - t[ends-1]
    v = (a[ends] - a[ends-1]) / dt[:, None]
    w = (b[ends] - b[ends-1]) / dt[:, None]
    va, vb = np.hypot(*v.T), np.hypot(*w.T)
    if not np.isfinite(va).all() or not np.isfinite(vb).all():
        raise ValueError("Motion exceeds numerical range")
    ref, pred = va > threshold, vb > threshold
    common = ref & pred
    unit_a = v[common] / va[common, None]
    unit_b = w[common] / vb[common, None]
    dot = np.sum(unit_a * unit_b, axis=1)
    cross = unit_a[:, 0]*unit_b[:, 1] - unit_a[:, 1]*unit_b[:, 0]
    angles = np.degrees(np.arctan2(np.abs(cross), dot))
    reverse = np.zeros(len(ends), dtype=bool)
    reverse[common] = angles > 90.

    def span(mask):
        indices = ends[mask]
        return {"intervals": len(indices), "duration_s": float(dt[mask].sum()),
                "first_end_frame": int(indices[0]) if len(indices) else None}

    return {"threshold_px_s": threshold, "compared_s": float(dt.sum()),
            "observed_moving": span(ref), "projected_moving": span(pred),
            "stopped_while_observed_moving": span(ref & ~pred),
            "moving_while_observed_stopped": span(pred & ~ref),
            "both_moving": span(common), "over_90_deg": span(reverse),
            "direction_error_deg": _errors(angles, ends[common])}


def reference_alignment(time_s, landmarks, observed_px, projected_px,
                        observed_events=None, projected_events=None, motion_threshold_px_s=None):
    """Report missing observations, spatial errors and timing differences.

    All pixels must share the same frame, crop, resolution and camera. Every
    index is an original presentation sample, including intervals of no motion.
    """
    t = np.asarray(time_s)
    if t.ndim != 1 or len(t) < 2 or t.dtype.kind not in "fiu" or not np.isfinite(t).all():
        raise ValueError("Use finite source timestamps")
    t = t.astype(float)
    if np.any(np.diff(t) <= 0) or not np.isfinite(t[-1]-t[0]):
        raise ValueError("Use strictly increasing timestamps")
    if (not isinstance(landmarks, (list, tuple)) or not landmarks
            or any(not isinstance(k, str) or not k.strip() for k in landmarks)
            or any(n > 1 for n in Counter(landmarks).values())):
        raise ValueError("Use unique nonempty landmark names")
    if motion_threshold_px_s is not None:
        limit = np.asarray(motion_threshold_px_s)
        if (limit.ndim != 0 or limit.dtype.kind not in "fiu" or
                not np.isfinite(limit) or limit < 0.):
            raise ValueError("Use a finite nonnegative motion threshold in pixels per second")
    observed = _track(observed_px, len(t), len(landmarks))
    projected = _track(projected_px, len(t), len(landmarks))
    result = {}
    for j, name in enumerate(landmarks):
        a, b = observed[:, j], projected[:, j]
        visible, predicted = np.isfinite(a[:, 0]), np.isfinite(b[:, 0])
        both = visible & predicted
        ids = np.flatnonzero(both)
        delta = b[ids] - a[ids]
        pos = np.hypot(delta[:, 0], delta[:, 1])
        ends = np.flatnonzero(both[1:] & both[:-1]) + 1
        dxy = (b[ends]-b[ends-1]) - (a[ends]-a[ends-1])
        rate = np.hypot(dxy[:, 0], dxy[:, 1]) / (t[ends]-t[ends-1])
        if not np.isfinite(pos).all() or not np.isfinite(rate).all():
            raise ValueError("Pixel values or times exceed numerical range")
        result[name] = {"observed": int(visible.sum()), "paired": len(ids),
                        "unobserved": int((~visible).sum()),
                        "missing_projection": int((visible & ~predicted).sum()),
                        "position_error_px": _errors(pos, ids),
                        "paired_intervals": len(ends), "velocity_error_px_s": _errors(rate, ends)}
        if motion_threshold_px_s is not None:
            result[name]["motion"] = _motion(t, a, b, ends, float(limit))
    event_comparison = None
    if (observed_events is None) != (projected_events is None):
        raise ValueError("Supply both event lists or omit both")
    if observed_events is not None:
        ref, test = (_events(rows, t) for rows in (observed_events, projected_events))
        shared = sorted(ref.keys() & test.keys(), key=lambda x: (ref[x], x))
        timing = [{"id": k, "source_frame": ref[k], "candidate_frame": test[k],
                   "delta_s": float(t[test[k]]-t[ref[k]])} for k in shared]
        inversions = [[a, b] for i, a in enumerate(shared) for b in shared[i+1:]
                      if ref[a] < ref[b] and test[a] >= test[b]]
        event_comparison = {"missing": sorted(ref.keys()-test.keys()),
                            "extra": sorted(test.keys()-ref.keys()), "timing": timing,
                            "lost_strict_order": inversions}
    return {"status": "computed", "samples": len(t), "landmarks": result, "events": event_comparison,
            "scope": "Same-camera image differences at supplied samples. No inferred hidden tracks, time warp, depth or contact verdict."}
