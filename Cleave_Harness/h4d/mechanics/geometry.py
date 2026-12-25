"""Actual triangle/plane sections, not sorted vertices from a narrow slab."""
import numpy as np
from .common import array, rotation, unit


def mesh_section(vertices_world_m, triangles, plane_origin_world_m, plane_normal_world,
                 material_face_ids=None, tolerance_m=1e-9):
    vertices = array(vertices_world_m)
    faces = np.asarray(triangles)
    origin, normal = array(plane_origin_world_m, (3,)), unit(plane_normal_world)
    if vertices.ndim != 2 or vertices.shape[1] != 3 or faces.ndim != 2 or faces.shape[1] != 3:
        raise ValueError("Require vertices Nx3 and triangle indices Mx3")
    if not np.issubdtype(faces.dtype, np.integer) or np.any(faces < 0) or np.any(faces >= len(vertices)):
        raise ValueError("Invalid triangle indices")
    if not np.isfinite(tolerance_m) or tolerance_m <= 0:
        raise ValueError("tolerance_m must be positive")
    if material_face_ids is not None and len(material_face_ids) != len(faces):
        raise ValueError("Material-face ID count differs from topology")
    # Explicit right-handed plane frame; no artificial adjacency is invented.
    helper = np.eye(3)[np.argmin(np.abs(normal))]
    u = unit(np.cross(helper, normal))
    v = np.cross(normal, u)
    segments, point_touches, coplanar, degenerate = [], [], [], []
    for i, face in enumerate(faces):
        p = vertices[face]
        if np.linalg.norm(np.cross(p[1]-p[0], p[2]-p[0])) <= tolerance_m**2:
            degenerate.append(i)
            continue
        signed = (p - origin) @ normal
        on = np.abs(signed) <= tolerance_m
        if on.all():
            coplanar.append(i)
            continue
        points = [q for q, selected in zip(p, on) if selected]
        for a, b in ((0, 1), (1, 2), (2, 0)):
            if not on[a] and not on[b] and signed[a] * signed[b] < 0:
                alpha = signed[a] / (signed[a] - signed[b])
                points.append(p[a] + alpha * (p[b] - p[a]))
        unique = []
        for q in points:
            if not any(np.linalg.norm(q - other) <= tolerance_m for other in unique):
                unique.append(q)
        identity = {"face_index": i, "material_face_id": None if material_face_ids is None else material_face_ids[i]}
        if len(unique) == 2:
            q = np.asarray(unique)
            segments.append({**identity, "endpoints_world_m": q.tolist(),
                             "endpoints_plane_m": ((q-origin) @ np.stack((u, v), axis=1)).tolist()})
        elif len(unique) == 1:
            point_touches.append({**identity, "position_world_m": unique[0].tolist()})
        elif len(unique) > 2:
            raise ValueError("Ambiguous triangle intersection; tighten geometry/tolerance")
    return {"status": "computed", "query": "mesh_section", "nature": "instantaneous_mesh_geometry",
            "plane_origin_world_m": origin.tolist(), "plane_normal_world": normal.tolist(),
            "plane_axes_world_columns": np.stack((u, v), axis=1).tolist(),
            "tolerance_m": tolerance_m, "segments": segments, "point_touches": point_touches,
            "coplanar_faces": coplanar, "degenerate_faces": degenerate,
            "scope": "One mesh/time slice; no inferred surface connectivity, contact or continuous collision claim"}


def pad_coordinates(points_world_m, pad_origin_world_m, world_from_pad, patch_bounds_uv_m=None):
    p = array(points_world_m)
    if p.ndim != 2 or p.shape[1] != 3:
        raise ValueError("points must be Nx3")
    frame, origin = rotation(world_from_pad), array(pad_origin_world_m, (3,))
    local = (p-origin) @ frame
    result = {"status": "computed", "query": "pad_coordinates", "points_pad_m": local.tolist(),
              "axes": "caller-defined u, v, outward normal; frame must follow actual pad geometry",
              "scope": "Geometric localization, not a friction/grasp certificate"}
    if patch_bounds_uv_m is not None:
        bounds = array(patch_bounds_uv_m, (2, 2))
        if np.any(bounds[:, 0] >= bounds[:, 1]):
            raise ValueError("Bounds are [[u_min,u_max],[v_min,v_max]]")
        margins = np.minimum(local[:, :2] - bounds[:, 0], bounds[:, 1] - local[:, :2])
        result["projected_rectangle_edge_margin_m"] = np.min(margins, axis=1).tolist()
        result["bound_limitation"] = "Caller-specified rectangular chart bound; not distance to curved physical pad boundary"
    return result
