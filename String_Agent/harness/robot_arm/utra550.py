"""Offline UTRA 6-550 geometry and sampled motion diagnostics.

World matrices act on column vectors. Translational terms are in metres.
See harness/robot_arm/README.md for the model sources and the limits of this check.
"""
import numpy as np

# The mechanism is specific to the 550 mm variant. Use the mechanical
# ranges, not the uniformly wider limits in the visualization URDF.
TRAVEL_DEG = np.array([355., 355., 152., 355., 355., 355.])
SPEED_DEG_S = np.array([150., 150., 150., 180., 200., 200.])
ORIGINS_M = ((0, 0, 0), (0, 0, .0845), (0, 0, .2425),
             (0, 0, .211), (0, -.1075, .0965), (0, -.0665, 0))


def _numeric(value, shape, label):
    x = np.asarray(value)
    if x.dtype.kind not in "iuf" or x.shape != shape or not np.isfinite(x).all():
        raise ValueError(f"{label} requires finite numbers, shape {shape}")
    return x.astype(float, copy=False)


def _rigid(value, shape, label):
    x = _numeric(value, shape + (4, 4), label)
    r = x[..., :3, :3]
    if (not np.allclose(x[..., 3, :], [0, 0, 0, 1], atol=1e-7, rtol=0)
            or not np.allclose(r.swapaxes(-1, -2) @ r, np.eye(3), atol=2e-6, rtol=0)
            or np.any(np.linalg.det(r) <= 0)):
        raise ValueError(f"{label} must be a proper rigid transform")
    return x


def _rotation(axis, radians):
    c, s = np.cos(radians), np.sin(radians)
    r = np.empty(np.shape(c) + (3, 3))
    r[...] = np.eye(3)
    u, v = (axis + 1) % 3, (axis + 2) % 3
    r[..., u, u] = r[..., v, v] = c
    r[..., u, v], r[..., v, u] = -s, s
    return r


def forward_kinematics(joints_rad, world_from_base):
    """Return base and six link poses, [sample, link, row, column]."""
    q = np.asarray(joints_rad)
    if q.ndim != 2 or not len(q):
        raise ValueError("Supply one or more six-joint samples")
    q = _numeric(q, (len(q), 6), "joints_rad")
    base = _rigid(world_from_base, (), "world_from_base")
    links = np.empty((len(q), 7, 4, 4))
    links[:, 0] = base
    for i, (axis, sign) in enumerate(((2, 1), (1, -1), (1, 1), (1, -1), (2, 1), (2, 1))):
        local = np.broadcast_to(np.eye(4), (len(q), 4, 4)).copy()
        r = _rotation(axis, sign * q[:, i])
        if i == 5:
            r = _rotation(0, np.pi / 2) @ r
        local[:, :3, :3] = r
        local[:, :3, 3] = ORIGINS_M[i]
        links[:, i+1] = links[:, i] @ local
    return links


def _peaks(value, limit, indices):
    """Record actual samples. Never wrap an angular jump through a hard stop."""
    absolute = np.abs(value)
    out = []
    for x, bound in zip(absolute.T, limit):
        hits = np.flatnonzero(x > bound + 1.e-9)
        out.append({"limit": float(bound), "peak_abs": float(x.max()) if x.size else None,
                    "peak_at": int(indices[x.argmax()]) if x.size else None,
                    "exceedances": int(hits.size),
                    "first_exceedance_at": int(indices[hits[0]]) if hits.size else None})
    return out


def _distance_stats(x, indices):
    if not len(x):
        return None
    if not np.isfinite(x).all():
        raise ValueError("Pose error exceeds numerical range")
    return {"median": float(np.median(x)), "p95": float(np.quantile(x, .95)),
            "max": float(x.max()), "worst_at": int(indices[x.argmax()])}


def utra550_motion(time_s, joints_rad, world_from_base, flange_from_gripper,
                   jaw_rad=None, reference_gripper=None, cut_before=None):
    """Check physical-angle samples and optionally compare same-time gripper poses.

    reference_gripper holds one world matrix or null per sample. A cut before i
    removes only the velocity interval (i-1, i). Indices are zero-based.
    """
    t = np.asarray(time_s)
    if t.ndim != 1 or t.size < 2:
        raise ValueError("Provide at least two timestamps")
    n = len(t)
    t = _numeric(t, (n,), "time_s")
    dt = np.diff(t)
    if not np.isfinite(dt).all() or np.any(dt <= 0):
        raise ValueError("Timestamps must strictly increase")
    q = _numeric(joints_rad, (n, 6), "joints_rad")
    mounting = _rigid(flange_from_gripper, (), "flange_from_gripper")
    grip = forward_kinematics(q, world_from_base)[:, -1] @ mounting
    active = np.ones(n-1, dtype=bool)
    if cut_before is not None:
        cuts = np.asarray(cut_before)
        if (cuts.ndim != 1 or (cuts.size and cuts.dtype.kind not in "iu")
                or np.any(cuts < 1) or np.any(cuts >= n) or np.any(np.diff(cuts.astype(int)) <= 0)):
            raise ValueError("Cuts must be ordered, unique frame indices from 1 to n-1")
        active[cuts.astype(int)-1] = False
    ends = np.flatnonzero(active) + 1
    samples = np.arange(n)
    degrees = np.rad2deg(q)
    speeds = np.diff(degrees, axis=0)[active] / dt[active, None]
    if not np.isfinite(degrees).all() or not np.isfinite(speeds).all():
        raise ValueError("Angular values exceed numerical range")
    out = {"status": "computed", "samples": n, "window_s": [float(t[0]), float(t[-1])],
           "intervals_checked": len(ends), "cut_before": (np.flatnonzero(~active)+1).tolist(),
           "max_interval_s": float(dt[active].max()) if len(ends) else None,
           "travel_deg": _peaks(degrees, TRAVEL_DEG, samples),
           "speed_deg_s": _peaks(speeds, SPEED_DEG_S, ends),
           "gripper_position_bounds_m": [x(grip[:, :3, 3], axis=0).tolist() for x in (np.min, np.max)],
           "jaw": None, "comparison": None,
           "scope": "Sampled kinematics only. Contact, continuous speed, reference coverage and hardware require independent review."}
    if jaw_rad is not None:
        jaw = _numeric(jaw_rad, (n,), "jaw_rad")
        speed = np.diff(jaw)[active] / dt[active]
        if not np.isfinite(speed).all():
            raise ValueError("Jaw rate exceeds numerical range")
        out["jaw"] = {"driver_rad": _peaks(jaw[:, None], [1.57], samples)[0],
                      "driver_speed_rad_s": _peaks(speed[:, None], [2.], ends)[0],
                      "scope": "URDF driver limits only. Check pad clearance from the assembled meshes."}
    if reference_gripper is not None:
        if (not isinstance(reference_gripper, (list, tuple, np.ndarray))
                or (isinstance(reference_gripper, np.ndarray) and reference_gripper.ndim == 0)
                or len(reference_gripper) != n):
            raise ValueError("Supply a reference pose or null for every sample")
        ids = np.array([i for i, m in enumerate(reference_gripper) if m is not None], dtype=int)
        comparison = {"observed": len(ids), "missing": n-len(ids), "position_mm": None, "rotation_deg": None}
        if len(ids):
            ref = _rigid([reference_gripper[i] for i in ids], (len(ids),), "reference_gripper")
            pos = np.linalg.norm(grip[ids, :3, 3] - ref[:, :3, 3], axis=1) * 1000
            r = ref[:, :3, :3].transpose(0, 2, 1) @ grip[ids, :3, :3]
            skew = r - r.transpose(0, 2, 1)
            sin2 = np.linalg.norm(skew[:, [2, 0, 1], [1, 2, 0]], axis=1)
            cos2 = np.trace(r, axis1=1, axis2=2)-1
            angle = np.rad2deg(np.arctan2(sin2, cos2))
            comparison.update(position_mm=_distance_stats(pos, ids), rotation_deg=_distance_stats(angle, ids))
        out["comparison"] = comparison
    return out
