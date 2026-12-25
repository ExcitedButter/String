"""Measure triangle contact on articulated meshes at saved poses. Distances use cm internally."""

from itertools import combinations

import numpy as np


def nonadjacent_pairs(body_ids, sides, parent, child, movable):
    """Return same-side mesh pairs separated by at least two movable joints.

    Fixed adapters belong to the rigid body on either side of a joint. In a
    tree the symmetric difference of two root paths is the path between them.
    """
    inputs = [np.asarray(a) for a in (body_ids, sides, parent, child, movable)]
    ids, sides, parent, child, movable = inputs
    if (
        any(a.ndim != 1 for a in inputs)
        or ids.shape != sides.shape
        or not parent.shape == child.shape == movable.shape
        or len(set(child)) != len(child)
        or (child < 0).any()
        or (parent < -1).any()
    ):
        raise ValueError("Expected a tree with one incoming joint per body")
    links = dict(zip(child, zip(parent, movable)))
    paths = []
    for body in ids:
        seen, path = set(), set()
        while body != -1:
            if body in seen or body not in links:
                raise ValueError("Cycle or missing parent in body hierarchy")
            seen.add(body)
            previous, active = links[body]
            if active:
                path.add(body)
            body = previous
        paths.append(path)
    return np.array(
        [
            (i, j)
            for i, j in combinations(range(len(ids)), 2)
            if sides[i] == sides[j] and len(paths[i] ^ paths[j]) >= 2
        ],
        dtype=int,
    ).reshape(-1, 2)


def self_contacts(
    objects, names, pairs, rotations, origins, lo, hi, reference_pairs=None
):
    """Count triangle intersections, including multiple overlapping pairs on one frame."""
    import fcl

    request = fcl.CollisionRequest()
    left, right = pairs.T
    checks, frames, extra_frames = 0, 0, 0
    hits = {}
    for frame, (low, high) in enumerate(zip(lo, hi)):
        overlap = ((low[left] <= high[right]) & (low[right] <= high[left])).all(axis=1)
        ready = set()
        touched, extra = False, False
        for i, j in pairs[overlap]:
            checks += 1
            for k in (i, j):
                if k not in ready:
                    objects[k].setTransform(
                        fcl.Transform(rotations[frame, k], origins[frame, k])
                    )
                    ready.add(k)
            if fcl.collide(objects[i], objects[j], request, fcl.CollisionResult()) > 0:
                touched = True
                row = hits.setdefault(
                    (i, j), dict(links=[names[i], names[j]], first=frame, frames=0)
                )
                row["last"] = frame
                row["frames"] += 1
                if reference_pairs is not None:
                    row["also_in_default_pose"] = tuple(row["links"]) in reference_pairs
                    extra |= not row["also_in_default_pose"]
        frames += int(touched)
        extra_frames += int(extra)
    return dict(
        pairs_per_frame=len(pairs),
        narrow_phase_tests=checks,
        contact_frames=frames,
        frames_with_other_pairs=extra_frames if reference_pairs is not None else None,
        contacts=list(hits.values()),
    )


def clipped_height(triangle, lower, upper):
    """Lowest z on a triangle inside a closed XY rectangle, or infinity if disjoint.

    Clip in 3D so a vertical triangle or a face covering a whole corner of
    the fixture works without division by the projected area.
    """
    polygon = triangle
    for axis in (0, 1):
        for edge, sign in ((lower[axis], 1), (upper[axis], -1)):
            previous = polygon[-1]
            d0 = (previous[axis] - edge) * sign
            clipped = []
            for point in polygon:
                d1 = (point[axis] - edge) * sign
                if (d0 < 0) != (d1 < 0):
                    clipped.append(previous + (point - previous) * (d0 / (d0 - d1)))
                if d1 >= 0:
                    clipped.append(point)
                previous, d0 = point, d1
            if not clipped:
                return float("inf")
            polygon = clipped
    return min(point[2] for point in polygon)


def triangle_fixture(
    vertices, faces, names, rotations, origins, lo, hi, centre, half_widths, top
):
    """Check full mesh faces and count findings that a vertex-only check misses.

    A linear height field on a clipped triangle attains its extremes at a
    clipped vertex. Test original vertices first, then only faces that can
    beat the current minimum and straddle the fixture boundary.
    """
    centre, widths = np.asarray(centre, float), np.asarray(half_widths, float)
    if (
        centre.shape != (2,)
        or widths.shape != (2,)
        or (widths <= 0).any()
        or not np.isfinite([*centre, *widths, top]).all()
    ):
        raise ValueError("Invalid rectangular fixture")
    lower, upper = centre - widths, centre + widths
    overlap = ((lo[:, :, :2] <= upper) & (hi[:, :, :2] >= lower)).all(axis=2)
    frames, vertex_frames = set(), set()
    worst, vertex_min = None, top
    for frame, link in zip(*np.nonzero(overlap & (lo[:, :, 2] < top))):
        points = vertices[link] @ rotations[frame, link].T + origins[frame, link]
        xy, z = points[:, :2], points[:, 2]
        inside = ((xy >= lower) & (xy <= upper)).all(axis=1)
        height = z[inside].min(initial=top)
        if height < top:
            vertex_frames.add(frame)
            vertex_min = min(height, vertex_min)
        if (z < height).any():
            index = faces[link]
            index = index[(z < height)[index].any(axis=1)]
            triangles = points[index]
            possible = (
                (triangles[:, :, :2].min(axis=1) <= upper)
                & (triangles[:, :, :2].max(axis=1) >= lower)
            ).all(axis=1)
            for triangle in triangles[possible]:
                height = min(height, clipped_height(triangle, lower, upper))
        if height < top:
            frames.add(frame)
            depth = float((top - height) * 10)
            if worst is None or depth > -worst["height_mm"]:
                worst = dict(frame=int(frame), link=names[link], height_mm=-depth)
    return dict(
        frames_below=len(frames),
        worst=worst,
        max_depth_mm=-worst["height_mm"] if worst else 0.0,
        vertex_frames_below=len(vertex_frames),
        vertex_max_depth_mm=float((top - vertex_min) * 10),
        missed_by_vertices=sorted(map(int, frames - vertex_frames)),
    )
