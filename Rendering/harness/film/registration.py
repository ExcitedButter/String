"""Rigid registration for corresponding display and simulation vertices."""
import numpy as np


def rigid_pose(points, target):
    """Return R, t minimizing ||points @ R.T + t - target|| for a proper rotation."""
    x = np.asarray(points, dtype=float)
    y = np.asarray(target, dtype=float)
    if (x.shape != y.shape or x.ndim != 2 or x.shape[1] != 3 or len(x) < 3
            or not np.isfinite(x).all() or not np.isfinite(y).all()):
        raise ValueError("Expected finite corresponding vertices of shape (n, 3)")
    a, b = x.mean(axis=0), y.mean(axis=0)
    left, span, right = np.linalg.svd((x - a).T @ (y - b))
    if span[1] <= np.finfo(float).eps * span[0] * len(x):
        raise ValueError("Cannot register a point or a line")
    if np.linalg.det(left @ right) < 0:
        left[:, -1] *= -1
    rotation = (left @ right).T
    return rotation, b - rotation @ a
