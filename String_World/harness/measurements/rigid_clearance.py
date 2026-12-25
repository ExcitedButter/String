"""Rigid mesh checks at saved poses. Inputs are centimetres and rotations, output gaps in millimetres."""
import math

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial import ConvexHull


def motion_limits(curves, times, radii):
    """Upper bounds on point travel between any two instants of each PCHIP subinterval.

    Each component is monotone between its own consecutive keys. The bounding
    box of the two unnormalised quaternions therefore bounds the whole arc.
    Normalising changes the chord by at most the reciprocal of the shortest
    possible norm. Rotation moves a point by at most twice its radius times
    that unit-quaternion chord. Length units match the translation curve.
    """
    position, orientation = curves
    if not all(isinstance(c, PchipInterpolator) for c in curves):
        raise ValueError("Motion limits require component-wise shape preservation")
    t = np.asarray(times, float)
    radii = np.asarray(radii, float)
    keys = position.x
    if (t.ndim != 1 or len(t) < 2 or not np.isfinite(t).all() or np.any(np.diff(t) <= 0)
            or not np.array_equal(keys, orientation.x) or t[0] < keys[0] or t[-1] > keys[-1]
            or not np.isin(keys[(keys > t[0]) & (keys < t[-1])], t).all()):
        raise ValueError("Include all intervening pose keys in increasing time order")
    p, q = position(t), orientation(t)
    if (q.shape != (len(t), *radii.shape, 4) or p.shape != (len(t), *radii.shape, 3)
            or not np.isfinite(radii).all() or (radii < 0).any()
            or not np.isfinite(q).all() or not np.isfinite(p).all()):
        raise ValueError("Expected finite tracks and one enclosing radius per object")
    closest = np.where(q[:-1]*q[1:] > 0, np.minimum(abs(q[:-1]), abs(q[1:])), 0.)
    lower = np.linalg.norm(closest, axis=-1)
    delta = np.linalg.norm(np.diff(q, axis=0), axis=-1)
    motion = np.divide(2*radii*delta, lower, out=np.full_like(delta, np.inf), where=lower > 0)
    return np.linalg.norm(np.diff(p, axis=0), axis=-1) + motion


def clearance_grid(curves, radii, start, stop, tolerance, max_points=65536):
    """Refine until every pair can close by at most tolerance within each interval."""
    if not 0 < tolerance < math.inf or not start < stop or np.ndim(radii) != 1 or len(radii) < 2:
        raise ValueError("Expected two or more objects and a positive motion allowance")
    keys = curves[0].x
    t = np.r_[start, keys[(keys > start) & (keys < stop)], stop]
    while len(t) <= max_points:
        limits = motion_limits(curves, t, radii)
        closure = np.partition(limits, -2, axis=1)[:, -2:].sum(axis=1)
        split = closure > tolerance
        if not split.any():
            return t, float(closure.max())
        t = np.sort(np.r_[t, ((t[1:] + t[:-1])/2)[split]])
    raise ValueError("Unable to bound motion at the requested resolution")


def bounds(vertices, rotations, origins):
    """The extrema of a linear coordinate lie on hull vertices. Keep all original triangles for FCL."""
    points = vertices[ConvexHull(vertices).vertices]
    lo = np.empty_like(origins)
    hi = np.empty_like(origins)
    for start in range(0, len(origins), 256):
        sl = slice(start, start+256)
        rotated = rotations[sl] @ points.T
        lo[sl] = rotated.min(axis=2) + origins[sl]
        hi[sl] = rotated.max(axis=2) + origins[sl]
    return lo, hi


def bvh(vertices, faces):
    import fcl

    mesh = fcl.BVHModel()
    mesh.beginModel(len(faces), len(vertices))
    mesh.addSubModel(np.asarray(vertices, float), np.asarray(faces, int))
    mesh.endModel()
    return fcl.CollisionObject(mesh)


def paired_gap(objects, names, left, right, rotations, origins, lo, hi):
    """Find the minimum over all frames and every cross-side pair, and count frames with contact."""
    import fcl

    if not len(left) or not len(right):
        raise ValueError("Two nonempty groups required")
    contact, distance = fcl.CollisionRequest(), fcl.DistanceRequest()
    minimum = math.inf
    closest = None
    hits = []
    tests = 0
    for frame in range(len(rotations)):
        low, high = lo[frame], hi[frame]
        sep = np.maximum(low[left, None] - high[right], low[right] - high[left, None])
        lower = np.linalg.norm(np.maximum(0., sep), axis=-1).ravel()
        # A touching pair is still checked when an earlier frame reached zero.
        candidates = np.flatnonzero(lower <= minimum + 1e-8)
        for key in candidates[np.argsort(lower[candidates])]:
            if lower[key] > minimum + 1e-8:
                break
            a = left[key // len(right)]
            b = right[key % len(right)]
            tests += 1
            for j in (a, b):
                objects[j].setTransform(fcl.Transform(rotations[frame, j], origins[frame, j]))
            hit = fcl.collide(objects[a], objects[b], contact, fcl.CollisionResult()) > 0
            gap = 0. if hit else float(fcl.distance(objects[a], objects[b], distance, fcl.DistanceResult()))
            if not math.isfinite(gap) or gap < 0:
                raise ValueError(f"Invalid distance at frame {frame}")
            if gap < minimum:
                closest = dict(frame=frame, links=[names[a], names[b]], gap_mm=10*gap)
                minimum = gap
            if hit:
                hits.append(dict(frame=frame, links=[names[a], names[b]]))
                break
    return dict(closest=closest, contact_frames=len(hits), first_contact=hits[0] if hits else None,
                pairs_per_frame=len(left)*len(right), narrow_phase_tests=tests)


def fixture(vertices, names, rotations, origins, lo, hi, centre, half_widths, top):
    """Find mesh vertices below a finite horizontal surface and report the most negative height."""
    xy = np.asarray(centre, float)
    radii = np.asarray(half_widths, float)
    active = ((lo[:, :, :2] <= xy+radii) & (hi[:, :, :2] >= xy-radii)).all(axis=2)
    candidates = active & (lo[:, :, 2] < top)
    penetrations = {}
    worst = None
    for frame, link in zip(*np.nonzero(candidates)):
        points = vertices[link] @ rotations[frame, link].T + origins[frame, link]
        inside = (np.abs(points[:, :2] - xy) <= radii).all(axis=1)
        if not inside.any():
            continue
        z = float(points[inside, 2].min() - top)
        if z < 0:
            penetrations[int(frame)] = min(z, penetrations.get(int(frame), 0.))
            if worst is None or 10*z < worst["height_mm"]:
                worst = dict(frame=int(frame), link=names[link], height_mm=10*z)
    return dict(frames_below=len(penetrations), worst=worst,
                max_depth_mm=-worst["height_mm"] if worst else 0.)
