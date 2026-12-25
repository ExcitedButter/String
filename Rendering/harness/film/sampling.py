"""Interpolate recorded fields and rigid poses, without a renderer or frame output."""
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial.transform import Rotation


class Samples:
    """Shape-preserving cubic interpolation with bounded temporary memory."""

    def __init__(self, times, values):
        self.t = np.asarray(times, dtype=float)
        self.y = np.asarray(values)
        if (self.t.ndim != 1 or len(self.t) < 2 or not np.all(np.diff(self.t) > 0)
                or not np.isfinite(self.t).all() or self.y.shape[:1] != self.t.shape
                or not self.y.size or not np.isfinite(self.y).all()):
            raise ValueError("Expected finite ordered keys on a single time axis")
        flat = self.y.reshape(len(times), -1)
        slopes = np.empty(flat.shape, dtype=np.result_type(self.y.dtype, np.float32))
        for first in range(0, flat.shape[1], 1024):
            take = slice(first, first + 1024)
            fit = PchipInterpolator(self.t, flat[:, take], axis=0)
            slopes[:, take] = fit(self.t, nu=1)
        self.slopes = slopes.reshape(self.y.shape)

    def at(self, time):
        if not self.t[0] <= time <= self.t[-1]:
            raise ValueError("The requested sample would extrapolate beyond the recording")
        i = min(len(self.t)-2, self.t.searchsorted(time, side="right")-1)
        h = self.t[i+1] - self.t[i]
        w = (time - self.t[i])/h
        left = self.y[i].astype(float)
        delta = self.y[i+1].astype(float) - left
        tangent = (1-w)*self.slopes[i].astype(float) - w*self.slopes[i+1].astype(float)
        return left + w*w*(3-2*w)*delta + h*w*(1-w)*tangent


def pose_curves(times, matrices):
    """Fit a position curve and an unnormalised, sign-continuous quaternion curve."""
    t = np.asarray(times, dtype=float)
    m = np.asarray(matrices, dtype=float)
    if (t.ndim != 1 or len(t) < 2 or not np.isfinite(t).all() or not np.all(np.diff(t) > 0)
            or not np.isfinite(m).all() or not m.size or m.ndim < 3
            or m.shape[:1] != t.shape or m.shape[-2:] != (4, 4)
            or not np.allclose(m[..., 3, :], [0, 0, 0, 1], atol=1e-8, rtol=0)):
        raise ValueError("Invalid rigid tracks or requested time")
    rot = m[..., :3, :3]
    if not np.allclose(rot @ np.swapaxes(rot, -1, -2), np.eye(3), atol=2e-6) or (np.linalg.det(rot) < 0).any():
        raise ValueError("Track contains a non-rigid transform")
    quat = Rotation.from_matrix(rot.reshape(-1, 3, 3)).as_quat().reshape(*m.shape[:-2], 4)
    flip = np.sum(quat[:-1]*quat[1:], axis=-1, keepdims=True) < 0
    quat[1:] *= np.cumprod(np.where(flip, -1, 1), axis=0)
    return PchipInterpolator(t, m[..., :3, 3], axis=0), PchipInterpolator(t, quat, axis=0)


def evaluate_poses(curves, requested):
    """Evaluate the same pose tracks on an arbitrary in-range clock."""
    position, orientation = curves
    q = np.asarray(requested, dtype=float)
    if (q.ndim != 1 or not q.size or not np.isfinite(q).all()
            or q.min() < position.x[0] or q.max() > position.x[-1]):
        raise ValueError("Invalid pose time or extrapolation")
    target = orientation(q)
    result = np.broadcast_to(np.eye(4), (*target.shape[:-1], 4, 4)).copy()
    result[..., :3, :3] = Rotation.from_quat(target.reshape(-1, 4)).as_matrix().reshape(*target.shape[:-1], 3, 3)
    result[..., :3, 3] = position(q)
    return result


def sample_poses(times, matrices, requested):
    """Interpolate translations and continuous quaternion components, then normalize."""
    return evaluate_poses(pose_curves(times, matrices), requested)


def fit_rotation(rest, moving):
    """Return a proper rotation mapping one centred point cloud to another."""
    a, b = np.asarray(rest, float), np.asarray(moving, float)
    if (a.shape != b.shape or a.ndim != 2 or a.shape[1] != 3 or len(a) < 3
            or not np.isfinite(a).all() or not np.isfinite(b).all()):
        raise ValueError("Need at least three corresponding 3D points")
    u, s, vt = np.linalg.svd((a - a.mean(0)).T @ (b - b.mean(0)))
    if s[1] <= np.finfo(float).eps * s[0]:
        raise ValueError("Degenerate rotation fit")
    if np.linalg.det(u @ vt) < 0:
        u[:, -1] *= -1
    return vt.T @ u.T
