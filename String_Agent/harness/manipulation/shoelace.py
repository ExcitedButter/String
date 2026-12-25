"""Track the two ends of a lace by material order instead of nearest image points."""
import numpy as np

from String_World.harness.measurements.common import array, rotation


def _strand(points):
    x = array(points, name="centerline")
    if x.ndim != 2 or x.shape[1] != 3 or len(x) < 2:
        raise ValueError("Each tail needs at least two ordered 3D samples")
    delta = np.diff(x, axis=0)
    lengths = np.linalg.norm(delta, axis=1)
    if np.any(lengths <= 0):
        raise ValueError("Remove duplicate consecutive samples")
    return x, delta, lengths


def _cross(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def lace_crossings(first_m, second_m, world_from_view, *, depth_tolerance_m=0.0):
    """Report transverse projected crossings in a right-handed frame with +Z toward the viewer."""
    basis = rotation(world_from_view)
    if not np.isfinite(depth_tolerance_m) or depth_tolerance_m < 0:
        raise ValueError("Depth tolerance must be finite and nonnegative")
    x, dx, l1 = _strand(first_m)
    y, dy, l2 = _strand(second_m)
    x, dx, y, dy = [a @ basis for a in (x, dx, y, dy)]
    hits = []
    # Use half-open segments, counting a shared internal vertex only once.
    # Keep memory bounded for high-resolution curves by scanning one tail at a time.
    for i, u in enumerate(dx):
        rel = y[:-1] - x[i]
        det = _cross(u, dy)
        transverse = np.abs(det) > 1e-12 * l1[i] * l2
        d = np.where(transverse, det, 1.0)
        s, t = _cross(rel, dy) / d, _cross(rel, u) / d
        on_first = (s <= 1) if i == len(dx) - 1 else (s < 1)
        on_second = t < 1
        on_second[-1] = t[-1] <= 1
        valid = transverse & (s >= 0) & (t >= 0) & on_first & on_second
        for j in np.flatnonzero(valid):
            gap = float(x[i, 2] + s[j] * u[2] - y[j, 2] - t[j] * dy[j, 2])
            order = "unresolved" if abs(gap) <= depth_tolerance_m else ("first" if gap > 0 else "second")
            hits.append(dict(first_index=float(i + s[j]), second_index=float(j + t[j]),
                             depth_difference_m=gap, toward_viewer=order))
    hits.sort(key=lambda c: (c["first_index"], c["second_index"]))
    return dict(status="measured", crossings=hits, arc_lengths_m=[float(l1.sum()), float(l2.sum())],
                scope="Projected segment intersections. Collinear spans are excluded. No knot or contact claim.")


def grasp_drift(samples_m, anchor_m, material_index):
    """Compare a marked material sample and a nearest-point proxy during a held interval."""
    samples = array(samples_m, name="samples_m")
    if samples.ndim != 3 or samples.shape[2] != 3 or not len(samples):
        raise ValueError("Expected frames by ordered material samples by XYZ")
    if type(material_index) is not int or not 0 <= material_index < samples.shape[1]:
        raise ValueError("Select one material index for the entire hold")
    anchor = array(anchor_m, (len(samples), 3), "anchor_m")
    distances = np.linalg.norm(samples - anchor[:, None], axis=-1)
    nearest = np.argmin(distances, axis=1)
    held = distances[:, material_index]
    return dict(status="measured", marked_distance_m=held.tolist(), nearest_index=nearest.tolist(),
                nearest_distance_m=distances.min(axis=1).tolist(),
                max_marked_distance_m=float(held.max()), worst_frame=int(held.argmax()),
                scope="Relative motion over the selected hold. An index change alone does not establish slip.")
