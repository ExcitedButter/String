"""Find how much of each open tail lies beyond its last approach to the other."""
import numbers

import numpy as np

from String_World.harness.measurements.common import array
from .shoelace import _strand


def _dot(a, b):
    return np.einsum("ij,ij->i", a, b)


def _ball_exit(q, u, radius, eps):
    """Largest t in [0,1] with ||q + t u|| <= radius, or -inf for a miss."""
    speed = np.linalg.norm(u, axis=1)
    moving = speed > eps
    denom = np.where(moving, speed, 1.)
    axis = np.where(moving[:, None], u / denom[:, None], 0.)
    along = -_dot(q, axis)
    gap = np.linalg.norm(q + along[:, None] * axis, axis=1)
    # Snap a tangent to a zero chord. Expanding the radius here would
    # introduce a spurious chord whose size grows as the square root of eps.
    gap = np.where(abs(gap - radius) <= eps, radius, gap)
    half = np.sqrt(np.maximum((radius - gap) * (radius + gap), 0.))
    # Also handles constant radial distance for parallel cylinder axes.
    valid = (gap <= radius) & (along + half >= -eps) & (along - half <= speed + eps)
    last = np.where(moving, np.clip(along + half, 0., speed) / denom, 1.)
    return np.where(valid, last, -np.inf)


def _capsule_exit(q, u, v, radius, eps):
    """Test q + t u against the capsule about the segment [0,v]."""
    last = np.maximum(_ball_exit(q, u, radius, eps), _ball_exit(q - v, u, radius, eps))
    length = np.linalg.norm(v, axis=1)
    axis = v / length[:, None]
    a, b = _dot(q, axis), _dot(u, axis)
    t = _ball_exit(q - a[:, None] * axis, u - b[:, None] * axis, radius, eps)
    projection = a + b * np.maximum(0., t)
    # If the cylinder exit is beyond a cap, the path either misses the
    # capsule or leaves through a sphere, already covered above.
    within = (projection >= -eps) & (projection <= length + eps)
    return np.where(within, np.maximum(last, t), last)


def _last(x, y, radius):
    a, u, _ = x
    b, v, _ = y
    first = second = -np.inf
    factor = 64 * np.finfo(float).eps
    scale_a = np.maximum(abs(a[1:]), abs(a[:-1])).max(axis=1)
    scale_b = np.maximum(abs(b[1:]), abs(b[:-1])).max(axis=1)
    eps = factor * max(scale_a.max(), scale_b.max(), radius)
    # Bound the temporary pair arrays even on densely sampled or folded tails.
    lo = np.minimum(b[1:], b[:-1]) - (radius + eps)
    hi = np.maximum(b[1:], b[:-1]) + (radius + eps)
    left = np.minimum(a[1:], a[:-1])
    right = np.maximum(a[1:], a[:-1])
    for start in range(0, len(u), 256):
        k = slice(start, start + 256)
        for offset in range(0, len(v), 256):
            m = slice(offset, offset + 256)
            keep = (right[k, None] >= lo[m]) & (left[k, None] <= hi[m])
            i, j = np.nonzero(keep.all(axis=2))
            if not len(i):
                continue
            i += start
            j += offset
            q = a[i] - b[j]
            # A distant part of a strand must not widen the local tolerance.
            tol = factor * np.maximum(np.maximum(scale_a[i], scale_b[j]), radius)
            first = max(first, np.max(i + _capsule_exit(q, u[i], v[j], radius, tol)))
            second = max(second, np.max(j + _capsule_exit(-q, v[j], u[i], radius, tol)))
    return first, second


def _pair(values, name):
    if values is None:
        return None, None
    if (not isinstance(values, (list, tuple, np.ndarray)) or
            (isinstance(values, np.ndarray) and not values.ndim) or len(values) != 2):
        raise ValueError(f"Expected a pair for {name}")
    return values


def _remaining(lengths, index, grip):
    if lengths is None or not np.isfinite(index):
        return None, None
    # Integrate from the tip so a short remainder on a long strand retains precision.
    i = min(int(index), len(lengths) - 1)
    to_tip = float(lengths[i + 1:].sum() + (i + 1 - index) * lengths[i])
    if grip is None:
        return to_tip, None
    if grip > i:
        gap = (i + 1 - index) * lengths[i] + lengths[i + 1:grip].sum()
    else:
        gap = -(index - i) * lengths[i] - lengths[grip:i].sum()
    return to_tip, float(gap)


def lace_tail_lengths(first_m, second_m, threshold_m, *, tip_grip_starts=None,
                      rest_lengths_m=None):
    """Measure both tails up to their last point within threshold of the other.

    Provide ordered centrelines from the start of each search interval to
    its tip. Indices and optional per-edge rest lengths use that same order.
    """
    if (isinstance(threshold_m, bool) or not isinstance(threshold_m, numbers.Real)
            or not np.isfinite(threshold_m) or threshold_m <= 0):
        raise ValueError("Use a finite positive threshold in metres")
    strands = _strand(first_m), _strand(second_m)
    grips = _pair(tip_grip_starts, "tip_grip_starts")
    rest = list(_pair(rest_lengths_m, "rest_lengths_m"))
    for k, (_, _, lengths) in enumerate(strands):
        if not np.isfinite(lengths.sum()):
            raise ValueError("Nonfinite arc length")
        grip = grips[k]
        if tip_grip_starts is not None and (
                isinstance(grip, bool) or not isinstance(grip, numbers.Integral)
                or not 0 <= grip <= len(lengths)):
            raise ValueError("Use one integer grip start index per tail")
        if rest_lengths_m is not None:
            rest[k] = array(rest[k], lengths.shape, "rest_lengths_m")
            if np.any(rest[k] <= 0) or not np.isfinite(rest[k].sum()):
                raise ValueError("Rest lengths must be finite and positive")
    last = _last(*strands, float(threshold_m))
    tails = []
    for k, index in enumerate(last):
        current, gap = _remaining(strands[k][2], index, grips[k])
        material, rest_gap = _remaining(rest[k], index, grips[k])
        tails.append(dict(material_index=float(index) if np.isfinite(index) else None,
                          distance_to_tip_m=current, grip_margin_m=gap,
                          rest_distance_to_tip_m=material, rest_grip_margin_m=rest_gap))
    return dict(status="measured", threshold_m=float(threshold_m), tails=tails,
                scope="Sampled open polylines. A near approach alone cannot establish contact or a lock.")
