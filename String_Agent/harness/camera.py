"""Project measured 3D landmarks onto a specified image sequence.

Camera coordinates point right, down and forward. The caller supplies the
calibration and any known occlusion mask. No camera or visibility is inferred.
"""
import numpy as np


def _stack(value, count, shape, name):
    x = np.asarray(value)
    if x.dtype.kind not in 'ifu' or x.shape not in (shape, (count,) + shape):
        raise ValueError(f"Supply one {name} or one per frame, with shape {shape}")
    x = x.astype(float, copy=False)
    if not np.isfinite(x).all():
        raise ValueError(f"Nonfinite {name}")
    return np.broadcast_to(x, (count,) + shape)


def _rows(value, n):
    return (isinstance(value, (list, tuple, np.ndarray))
            and not (isinstance(value, np.ndarray) and value.ndim == 0) and len(value) == n)


def project_landmarks(time_s, landmarks, world_m, camera_from_world,
                      intrinsics_px, image_size, distortion=None, visible=None):
    """Return pixel pairs and explicit reasons for each missing projection."""
    time = np.asarray(time_s)
    if time.dtype.kind not in 'fiu' or time.ndim != 1 or not len(time):
        raise ValueError("Supply one or more source timestamps")
    time = time.astype(float)
    if not np.isfinite(time).all() or np.any(time[1:] <= time[:-1]):
        raise ValueError("Use ordered finite source timestamps")
    if (not isinstance(landmarks, (tuple, list)) or not landmarks
            or any(not isinstance(k, str) or not k.strip() for k in landmarks)
            or len(set(landmarks)) != len(landmarks)):
        raise ValueError("Supply unique landmark names")
    size = np.asarray(image_size)
    if size.dtype.kind not in 'iu' or size.shape != (2,) or (size <= 0).any():
        raise ValueError("Supply integer pixel width and height")
    n, m = len(time), len(landmarks)
    cam = _stack(camera_from_world, n, (4, 4), "camera_from_world")
    r = cam[:, :3, :3]
    if (not np.allclose(cam[:, 3], [0., 0., 0., 1.], atol=1e-7, rtol=0)
            or not np.allclose(r @ r.transpose(0, 2, 1), np.eye(3), atol=2e-6, rtol=0)
            or (np.linalg.det(r) <= 0).any()):
        raise ValueError("Use a right-handed camera transform")
    k = _stack(intrinsics_px, n, (3, 3), "intrinsic matrix")
    if (not np.allclose(k[:, 2], [0., 0., 1.], rtol=0, atol=1e-10)
            or (k[:, 1, 0] != 0).any() or (k[:, 0, 0] <= 0).any() or (k[:, 1, 1] <= 0).any()):
        raise ValueError("Expected positive focal lengths and upper triangular intrinsics")
    d = _stack(distortion if distortion is not None else [0.]*5, n, (5,), "distortion vector")
    mask = np.ones((n, m), dtype=bool) if visible is None else np.asarray(visible)
    if mask.dtype.kind != 'b' or mask.shape != (n, m):
        raise ValueError("Visibility must be a boolean per frame and landmark")
    if not _rows(world_m, n):
        raise ValueError("Supply all frames, including missing observations")
    points = np.zeros((n, m, 3))
    known = np.zeros((n, m), dtype=bool)
    for i, row in enumerate(world_m):
        if row is None:
            continue
        if not _rows(row, m):
            raise ValueError("Supply one location or null for every landmark")
        for j, xyz in enumerate(row):
            if xyz is None:
                continue
            v = np.asarray(xyz)
            if v.dtype.kind not in 'ifu' or v.shape != (3,) or not np.isfinite(v).all():
                raise ValueError("Supply finite world XYZ locations in metres")
            points[i, j] = v
            known[i, j] = True
    states = np.full((n, m), "unobserved", dtype=object)
    states[known & ~mask] = "occluded"
    px = np.empty((n, m), dtype=object)
    px.fill(None)
    try:
        with np.errstate(over='raise', divide='raise', invalid='raise'):
            cam_xyz = points @ r.transpose(0, 2, 1) + cam[:, None, :3, 3]
            front = cam_xyz[:, :, 2] > 0.
            states[known & mask & ~front] = "behind_or_on_plane"
            i, j = np.nonzero(known & mask & front)
            x, y, z = cam_xyz[i, j].T
            x, y = x / z, y / z
            k1, k2, p1, p2, k3 = d[i].T
            rr = x*x + y*y
            rad = 1. + rr*(k1 + rr*(k2 + rr*k3))
            a = x*rad + 2.*p1*x*y + p2*(rr + 2.*x*x)
            b = y*rad + p1*(rr + 2.*y*y) + 2.*p2*x*y
            u = k[i, 0, 0]*a + k[i, 0, 1]*b + k[i, 0, 2]
            v = k[i, 1, 1]*b + k[i, 1, 2]
            inside = (u >= 0.) & (u < size[0]) & (v >= 0.) & (v < size[1])
            states[i, j] = "outside"
            states[i[inside], j[inside]] = "projected"
            for h in np.flatnonzero(inside):
                px[i[h], j[h]] = [float(u[h]), float(v[h])]
    except FloatingPointError as e:
        raise ValueError("Projection exceeds numerical range") from e
    return {"status": "computed", "time_s": time.tolist(), "landmarks": list(landmarks),
            "projected_px": px.tolist(), "state": states.tolist(),
            "counts": {key: int((states == key).sum()) for key in sorted(set(states.flat))},
            "scope": "Supplied calibration and visibility only. No occlusion estimation, camera fit or clock adjustment."}
