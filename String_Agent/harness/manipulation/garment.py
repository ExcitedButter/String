"""Local garment editing in material coordinates, independent of any renderer."""
import numpy as np

from String_World.harness.measurements.common import array


def _indices(value, n, width, name):
    ids = np.asarray(value)
    if ids.size == 0 and ids.shape == (0,):
        return np.empty((0, width), dtype=int)
    if (ids.ndim != 2 or ids.shape[1] != width or ids.dtype.kind not in "iu"
            or ids.min(initial=0) < 0 or ids.max(initial=0) >= n):
        raise ValueError(f"{name} must contain rows of {width} valid vertex indices")
    return ids.astype(np.intp, copy=False)


def _normals(v, faces):
    a, b, c = v[faces].transpose(1, 0, 2)
    return np.cross(b - a, c - a)


def _norm(v):
    return np.linalg.norm(v, axis=-1)


def relax_garment(vertices_m, triangles, weights, protected, max_shift_m, *,
                  iterations=8, guard_rings=2, pairs=(), clearance_m=None, margin_m=0.0,
                  max_edge_change=0.1):
    """Fair a selected patch. Keep protected vertices fixed and paired layers together.

    Supply absolute positions, a scalar field on the garment, and known pointwise
    distances to the body. All distances use metres. Recheck collisions on the
    finished surface, including between frames. This is an edit, not a dynamics step.
    """
    v = array(vertices_m, name="vertices_m")
    if v.ndim != 2 or v.shape[1] != 3 or len(v) < 3:
        raise ValueError("Expected at least three 3D vertices")
    n = len(v)
    faces = _indices(triangles, n, 3, "triangles")
    if not len(faces):
        raise ValueError("At least one face is required")
    p = np.asarray(protected)
    if p.ndim != 1:
        raise ValueError("List the protected vertex indices")
    pins = _indices(p[:, None], n, 1, "protected").ravel()
    pairs = _indices(pairs, n, 2, "pairs")
    if np.unique(pairs).size != pairs.size:
        raise ValueError("Layer pairs must be disjoint")
    w = array(weights, (n,), "weights").copy()
    if (np.any((w < 0) | (w > 1)) or not np.isfinite(max_shift_m) or max_shift_m < 0
            or not np.isfinite(margin_m) or margin_m < 0 or (margin_m and clearance_m is None)):
        raise ValueError("Use weights in [0, 1] and nonnegative limits with measured clearance")
    if (type(iterations) is not int or not 1 <= iterations <= 500
            or type(guard_rings) is not int or not 0 <= guard_rings <= 500):
        raise ValueError("Choose 1–500 passes and 0–500 edge rings")
    if not np.isfinite(max_edge_change) or not 0 <= max_edge_change < 1:
        raise ValueError("Use a fractional edge length budget in [0, 1)")
    caps = np.full(n, max_shift_m, dtype=float)
    if clearance_m is not None:
        clearance = array(clearance_m, (n,), "clearance_m")
        caps = np.minimum(caps, np.maximum(0, clearance - margin_m))
    normal = _normals(v, faces)
    if (_norm(normal) <= 1e-16).any():
        raise ValueError("Resolve zero-area faces before editing")
    edges = np.unique(np.sort(np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]],
                                               faces[:, [2, 0]]]), axis=1), axis=0)
    a, b = np.concatenate([edges, edges[:, ::-1]]).T
    # Even a small absolute adjustment can distort a short seam. Split each
    # edge's budget between its two ends to bound the relative length change.
    original_lengths = _norm(v[a] - v[b])
    np.minimum.at(caps, a, 0.5 * max_edge_change * original_lengths)
    degree = np.bincount(a, minlength=n)
    if (degree == 0).any():
        raise ValueError("Remove isolated vertices before editing")
    # Graph distance follows the sewn cloth instead of jumping across a narrow fold.
    reach = np.zeros(n, dtype=bool)
    reach[pins] = True
    w[pins] = 0
    for ring in range(1, guard_rings + 1):
        adjacent = np.zeros(n, dtype=bool)
        adjacent[b[reach[a]]] = True
        u = ring / (guard_rings + 1)
        w[adjacent & ~reach] *= u * u * (3 - 2 * u)
        reach |= adjacent
    i, j = pairs.T
    w[i] = w[j] = np.minimum(w[i], w[j])
    caps[i] = caps[j] = np.minimum(caps[i], caps[j])

    def laplacian(x):
        means = np.column_stack([np.bincount(a, weights=col[b], minlength=n)
                                 for col in x.T]) / degree[:, None]
        return means - x

    x = v.copy()
    for _ in range(iterations):
        step = laplacian(x)
        step[i] = step[j] = (step[i] + step[j]) * 0.5
        delta = x - v + (0.45 * w)[:, None] * step
        size = _norm(delta)
        x = v + delta * np.minimum(1, caps / np.maximum(size, 1e-30))[:, None]
    # A local fold-over is inadmissible even if the displacement budget was met.
    scale = 1.0
    while (np.einsum("ij,ij->i", normal, _normals(x, faces)) <= 0).any():
        x = v + (x - v) * 0.5
        scale *= 0.5
        if scale < 2**-20:
            raise ValueError("Unable to preserve face orientation")
    shifts = _norm(x - v)
    active = w > 0
    def roughness(y):
        return float(np.sqrt(np.mean(_norm(laplacian(y))[active] ** 2))) if active.any() else 0.0
    ratio = _norm(x[a] - x[b]) / original_lengths
    return dict(status="edited", vertices_m=x.tolist(), active_vertices=int(active.sum()),
                max_shift_m=float(shifts.max()), protected_shift_m=float(shifts[pins].max(initial=0)),
                pair_offset_error_m=float(_norm((x[i] - x[j]) - (v[i] - v[j])).max(initial=0)),
                laplacian_rms_before_m=roughness(v), laplacian_rms_after_m=roughness(x),
                edge_ratio_range=[float(ratio.min()), float(ratio.max())], orientation_scale=scale,
                clearance_applied=clearance_m is not None,
                scope="Single-frame mesh edit. No contact, strain or collision certification.")
