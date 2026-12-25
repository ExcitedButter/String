"""Measure sampled unsigned distances to surfaces belonging to other objects."""
import numpy as np


def point_triangle_distance(points, triangles):
    """Return one Euclidean distance for each corresponding point and triangle."""
    p, faces = np.asarray(points, dtype=float), np.asarray(triangles, dtype=float)
    if (p.ndim != 2 or p.shape[1] != 3 or faces.shape != (len(p), 3, 3)
            or not np.isfinite(p).all() or not np.isfinite(faces).all()):
        raise ValueError("Expected N points and N matching finite triangles")

    def dot(x, y):
        return np.einsum("ij,ij->i", x, y)

    a, b, c = faces.transpose(1, 0, 2)
    normal = np.cross(b-a, c-a)
    area2 = dot(normal, normal)
    if (area2 <= 0).any():
        raise ValueError("Degenerate triangle")
    distance2 = dot(p-a, normal)**2 / area2
    # For each outside half-plane, the nearest feature lies on one of the
    # bounding segments. Clamp the line projection to include its two vertices.
    inside = np.ones(len(p), dtype=bool)
    edge2 = np.full(len(p), np.inf)
    for start, stop in ((a, b), (b, c), (c, a)):
        edge = stop - start
        diff = p - start
        inside &= dot(np.cross(edge, diff), normal) >= 0
        s = np.clip(dot(diff, edge) / dot(edge, edge), 0., 1.)
        off = diff - s[:, None] * edge
        edge2 = np.minimum(edge2, dot(off, off))
    return np.sqrt(np.where(inside, distance2, edge2))


def nearest_face_sample(vertices, faces, owner, *, candidates=40):
    """Sample each node against triangles among its nearest face centroids.

    Returns indices of node, face and distance. Work on one snapshot. A limited
    candidate set can miss a closer triangle or an edge-edge intersection.
    """
    x = np.asarray(vertices, dtype=float)
    f = np.asarray(faces)
    labels = np.asarray(owner)
    if (x.ndim != 2 or x.shape[1] != 3 or labels.shape != (len(x),) or not np.isfinite(x).all()
            or f.ndim != 2 or f.shape[1] != 3 or not np.issubdtype(f.dtype, np.integer)
            or not 1 <= candidates <= len(f) or f.min() < 0 or f.max() >= len(x)):
        raise ValueError("Invalid surface or candidate count")
    if not np.all(labels[f] == labels[f[:, :1]]):
        raise ValueError("Surface triangle crosses object labels")
    if candidates == len(f):
        near = np.broadcast_to(np.arange(len(f)), (len(x), candidates))
    else:
        from scipy.spatial import cKDTree
        centers = x[f].mean(axis=1)
        near = cKDTree(centers).query(x, k=candidates)[1].reshape(len(x), candidates)
    i, j = np.nonzero(labels[f[:, 0]][near] != labels[:, None])
    tri = near[i, j]
    return i, tri, point_triangle_distance(x[i], x[f[tri]])
