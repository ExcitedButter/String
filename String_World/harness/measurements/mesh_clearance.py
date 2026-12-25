"""Independent pairwise triangle mesh checks on discrete states using the optional FCL backend."""
import math

import numpy as np


def component_gaps(vertices, triangles, labels, clearance):
    """Measure the closest pair and count intersections and clearance deficits across objects."""
    import fcl

    x = np.asarray(vertices, dtype=float)
    f = np.asarray(triangles)
    ids = np.asarray(labels)
    if (x.ndim != 2 or x.shape[1] != 3 or ids.shape != (len(x),) or not np.isfinite(x).all()
            or not np.issubdtype(ids.dtype, np.integer) or not np.issubdtype(f.dtype, np.integer)
            or f.ndim != 2 or f.shape[1] != 3 or not f.size or f.min() < 0 or f.max() >= len(x)
            or not np.all(ids[f] == ids[f[:, :1]]) or not math.isfinite(clearance) or clearance < 0):
        raise ValueError("Invalid triangle mesh, component labels or clearance")
    a, b, c = x[f].transpose(1, 0, 2)
    if np.any(np.linalg.norm(np.cross(b - a, c - a), axis=1) == 0):
        raise ValueError("Degenerate triangle")
    owners = ids[f[:, 0]]
    objects = []
    for idx in np.unique(owners):
        selected = np.flatnonzero(owners == idx)
        indices, dense = np.unique(f[selected].reshape(-1), return_inverse=True)
        mesh = fcl.BVHModel()
        mesh.beginModel(len(selected), len(indices))
        mesh.addSubModel(x[indices], dense.reshape(-1, 3))
        mesh.endModel()
        objects.append((int(idx), fcl.CollisionObject(mesh)))
    if len(objects) < 2:
        raise ValueError("Need at least two objects with surface triangles")
    distance = fcl.DistanceRequest()
    contact = fcl.CollisionRequest()
    minimum = math.inf
    hits = violations = 0
    pair = None
    for j, (b_id, obj_b) in enumerate(objects):
        for a_id, obj_a in objects[:j]:
            overlap = fcl.collide(obj_a, obj_b, contact, fcl.CollisionResult()) > 0
            gap = 0. if overlap else float(fcl.distance(obj_a, obj_b, distance, fcl.DistanceResult()))
            if not math.isfinite(gap) or gap < 0:
                raise ValueError("Distance query failed")
            hits += overlap
            violations += gap < clearance
            if gap < minimum:
                minimum, pair = gap, [a_id, b_id]
    n = len(objects)
    return dict(tested_pairs=n*(n-1)//2, intersections=hits, below_clearance=violations,
                closest_pair=pair, min_gap=minimum)
