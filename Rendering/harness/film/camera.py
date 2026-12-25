"""Recover camera parameters and projection matrices for the saved 30 Hz W2 presets."""
import json

import numpy as np


def sample_keys(keys, times):
    """Interpolate each component with smoothstep and hold outside the keys."""
    t = np.asarray([k["t"] for k in keys], float)
    times = np.asarray(times, float)
    if (t.ndim != 1 or len(t) < 2 or not np.all(np.diff(t) > 0) or not np.isfinite(t).all()
            or times.ndim != 1 or not np.isfinite(times).all()):
        raise ValueError("Invalid camera clock")
    i = np.clip(np.searchsorted(t, times) - 1, 0, len(t)-2)
    u = np.clip((times - t[i]) / (t[i+1] - t[i]), 0, 1)
    w = u*u*(3-2*u)
    fields = {}
    for name, dim in (("eye", 3), ("target", 3), ("focus_at", 3), ("shift", 2), ("lens", 1), ("fstop", 1)):
        src = np.array([k.get("shift", [0, 0]) if name == "shift" else k[name] for k in keys], float)
        shape = (len(t), dim) if dim > 1 else (len(t),)
        if src.shape != shape or not np.isfinite(src).all() or (dim == 1 and np.any(src <= 0)):
            raise ValueError(f"Invalid camera key for {name}")
        a = w[:, None] if dim > 1 else w
        fields[name] = (1-a)*src[i] + a*src[i+1]
    return fields


def normalized(v):
    length = np.linalg.norm(v, axis=1)
    if not np.all(length > 1e-12):
        raise ValueError("Degenerate camera basis")
    return v / length[:, None]


def project(matrix, points_m):
    """Project a set of 3D points through one calibrated view, without drawing any pixels."""
    points = np.asarray(points_m, dtype=float)
    if matrix.shape != (3, 4) or points.shape[-1:] != (3,) or not points.size:
        raise ValueError("Expected one 3x4 camera and 3D positions")
    q = points @ matrix[:, :3].T + matrix[:, 3]
    if not np.isfinite(q).all() or np.any(q[..., 2] <= 0):
        raise ValueError("Non-finite or behind-camera projection")
    return q[..., :2] / q[..., 2:]


def matrices(c, width=1280, height=720, sensor_mm=36):
    """Map homogeneous world coordinates to (u * depth, v * depth, depth) in pixels and metres."""
    eye = c["eye"]
    direction = normalized(c["target"] - eye)
    right = normalized(np.cross(direction, [0, 0, 1]))
    down = np.cross(direction, right)
    rotation = np.stack((right, down, direction), axis=1)
    f = c["lens"] * width / sensor_mm
    centre = c["shift"] * (width / 1280.) + np.array([width/2, height/2])
    k = np.zeros_like(rotation)
    k[:, 0, 0], k[:, 1, 1], k[:, 2, 2] = f, f, 1
    k[:, :2, 2] = centre
    a = k @ rotation
    projection = np.concatenate([a, -(a @ eye[:, :, None])], axis=2)
    target = np.column_stack((c["target"], np.ones(len(eye))))
    uvz = np.einsum("ijk,ik->ij", projection, target)
    if not np.all(uvz[:, 2] > 0) or not np.allclose(uvz[:, :2] / uvz[:, 2:], centre, atol=1e-8, rtol=0):
        raise ValueError("Optical axis misses the principal point")
    return projection


def camera(path, count):
    cfg = json.loads(path.read_text())
    if (cfg["frame_count"] != count or cfg["resolution"] != [1280, 720]
            or cfg["fps"] != 30 or cfg["sensor_width_mm"] != 36):
        raise ValueError("W2 camera clock or sensor differs from the shot")
    c = sample_keys(cfg["keys"], np.arange(count) / cfg["fps"])
    return dict(camera_eye_m=c["eye"], camera_target_m=c["target"], camera_lens_mm=c["lens"],
                camera_fstop=c["fstop"], camera_focus_m=np.linalg.norm(c["focus_at"] - c["eye"], axis=1),
                camera_shift_px=c["shift"], camera_projection=matrices(c))
