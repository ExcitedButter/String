"""Offline branch diagnostics for a fixed-base UTRA 6-550.

The screen looks for one regular branch over a continuous take. The result
summarises geometry only and never selects or sends a hardware command.
"""
import numpy as np

from .utra550 import (ORIGINS_M, SPEED_DEG_S, TRAVEL_DEG, _numeric, _rigid,
                      forward_kinematics)


def _solutions(flange):
    """Enumerate regular shoulder, wrist and elbow branches in the base frame."""
    height = ORIGINS_M[1][2]
    upper, fore = ORIGINS_M[2][2], ORIGINS_M[3][2]
    _, side, rise = ORIGINS_M[4]
    z_axis = flange[:, :3, 2]
    wrist = flange[:, :3, 3] + ORIGINS_M[5][1]*z_axis
    x, y, z = wrist.T
    # Resolve the two signs of the wrist projection along the rotating X axis.
    # The lateral wrist offset is fixed in that frame.
    radial2 = x*x + y*y - side**2
    for shoulder in (1, -1):
        radial = shoulder*np.sqrt(np.maximum(radial2, 0.))
        q1 = np.arctan2(y, x) - np.arctan2(side, radial)
        c1, s1 = np.cos(q1), np.sin(q1)
        zx = c1*z_axis[:, 0] + s1*z_axis[:, 1]
        zy = c1*z_axis[:, 1] - s1*z_axis[:, 0]
        sin5 = np.hypot(zx, z_axis[:, 2])
        for bend in (1, -1):
            q5 = np.arctan2(bend*sin5, -zy)
            tilt = np.arctan2(-bend*z_axis[:, 2], bend*zx)
            # The remaining arm is a two-link planar triangle.
            u = radial - rise*np.sin(tilt)
            v = z - height - rise*np.cos(tilt)
            cos3 = (u*u + v*v - upper**2 - fore**2)/(2.*upper*fore)
            regular = (radial2 > 1e-16) & (sin5 > 1e-8) & (np.abs(cos3) < 1.-1e-12)
            for elbow in (1, -1):
                q3 = elbow*np.arccos(np.clip(cos3, -1., 1.))
                q2 = np.arctan2(fore*np.sin(q3), upper+fore*np.cos(q3)) - np.arctan2(u, v)
                q4 = q3-q2-tilt
                # Recover the last joint from the two basis vectors before A6.
                q = np.stack([q1, q2, q3, q4, q5, np.zeros_like(q1)], axis=1)
                basis = forward_kinematics(q, np.eye(4))[:, -1, :3, :2]
                ax = np.einsum("nij,ni->nj", basis, flange[:, :3, 0])
                q[:, 5] = np.arctan2(ax[:, 1], ax[:, 0])
                yield (shoulder, bend, elbow), np.arctan2(np.sin(q), np.cos(q)), regular


def _winding(q):
    """Find the legal integer-turn interval for each joint over the whole take."""
    q = np.unwrap(q, axis=0)
    stops = np.deg2rad(TRAVEL_DEG)
    lo = np.ceil((-stops-q.min(axis=0)-1e-12)/(2*np.pi))
    hi = np.floor((stops-q.max(axis=0)+1e-12)/(2*np.pi))
    if np.any(lo > hi):
        return None
    centre = np.rint(-q.mean(axis=0)/(2*np.pi))
    return q+2*np.pi*np.clip(centre, lo, hi)


def utra550_reach(time_s, target_gripper, world_from_base, flange_from_gripper):
    """Check a continuous trajectory of world-space gripper base poses."""
    n = np.size(time_s)
    if n < 2:
        raise ValueError("Supply two or more poses on a continuous take")
    t = _numeric(time_s, (n,), "time_s")
    dt = np.diff(t)
    if not np.isfinite(dt).all() or np.any(dt <= 0):
        raise ValueError("Use ordered timestamps")
    target = _rigid(target_gripper, (n,), "target_gripper")
    base = _rigid(world_from_base, (), "world_from_base")
    mount = _rigid(flange_from_gripper, (), "flange_from_gripper")
    with np.errstate(over="raise", invalid="raise", divide="raise"):
        try:
            flange = np.linalg.inv(base) @ target @ np.linalg.inv(mount)
            return _review(flange, dt)
        except (FloatingPointError, np.linalg.LinAlgError) as exc:
            raise ValueError("Kinematic data exceeds numerical range") from exc


def _review(flange, dt):
    rows = []
    supported = np.zeros(len(flange), dtype=bool)
    for signs, q, regular in _solutions(flange):
        recomputed = forward_kinematics(q, np.eye(4))[:, -1]
        matrix_delta = np.abs(recomputed-flange).max(axis=(1, 2))
        valid = regular & (matrix_delta <= 3e-6)
        valid &= (np.abs(np.degrees(q)) <= TRAVEL_DEG+1e-9).all(axis=1)
        supported |= valid
        misses = np.flatnonzero(~valid)
        record = {"signs": list(signs), "covered": int(valid.sum()),
                  "first_uncovered": int(misses[0]) if len(misses) else None,
                  "continuous_winding": False, "peak_speed_ratio": None, "eligible": False}
        rows.append(record)
        if len(misses):
            continue
        trial = _winding(q)
        if trial is None:
            continue
        rate = np.abs(np.rad2deg(np.diff(trial, axis=0))) / dt[:, None] / SPEED_DEG_S
        peak = np.unravel_index(rate.argmax(), rate.shape)
        record.update(continuous_winding=True, peak_speed_ratio=float(rate[peak]),
                      peak_end_frame=int(peak[0])+1, peak_joint=int(peak[1])+1,
                      eligible=bool(rate[peak] <= 1.+1e-10))
    return {"status": "computed", "samples": len(flange), "branches": rows,
            "eligible_count": sum(r["eligible"] for r in rows),
            "without_regular_solution": np.flatnonzero(~supported).tolist(),
            "scope": "One nonsingular branch with a consistent winding and sampled speed limits. No collisions, contact, controller response or proof of impossibility."}
