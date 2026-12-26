"""Reconstruct the static W2 housing from axial sections, without changing the AERO collider."""
import hashlib
import json
from pathlib import Path

import numpy as np

SPEC = Path(__file__).with_name("housing.json")


def frame(spec):
    outlet = np.asarray(spec["outlet_m"])
    delta = np.asarray(spec["grip_m"]) - outlet
    y, z = delta[1:] / np.linalg.norm(delta[1:])
    rotation = np.array([[1., 0., 0.], [0., -z, -y], [0., y, -z]])
    return outlet, rotation


def rings(data, handle):
    """Revolve an axial profile, using an open stack for the handle under the head."""
    axis, radius = np.asarray(data["profile"]).T
    n = data["divisions"]
    angle = np.linspace(0., 2*np.pi, n, endpoint=False)
    v = np.column_stack((np.repeat(axis, n), np.outer(radius, np.cos(angle)).ravel(),
                         np.outer(radius, np.sin(angle)).ravel()))
    grid = np.arange(len(v)).reshape(-1, n)
    along = np.roll(grid, -1, axis=0)
    faces = np.stack([grid, np.roll(grid, -1, axis=1), np.roll(along, -1, axis=1), along], axis=2)
    if handle:
        v = v[:, [1, 2, 0]]
        faces = faces[:-1, :, ::-1]
    return v, faces.reshape(-1, 4), np.repeat(data["zones"], n)


def button(z, width, height, extension, side, n):
    """Capsule on a cylinder, dimensions in mm."""
    angle = np.r_[np.linspace(0., np.pi, n), np.linspace(np.pi, 2*np.pi, n)]
    azimuth = np.deg2rad(side) + (width/2)*np.cos(angle)/16
    height_map = z + (width/2)*np.sin(angle) + np.repeat([1., -1.], n)*(height-width)/2
    v = [np.column_stack((r*np.cos(azimuth), r*np.sin(azimuth), height_map))
         for r in (16+extension, 15.6)]
    center = [(16+extension)*np.cos(np.deg2rad(side)), (16+extension)*np.sin(np.deg2rad(side)), z]
    i = np.arange(2*n)
    j = (i+1) % (2*n)
    rim = np.column_stack([i, 2*n+i, 2*n+j, j])
    top = np.column_stack([np.full_like(i, 4*n), i, j, j])
    return np.vstack([*v, center]), np.vstack([rim, top]), np.full(4*n, 7 if side else 5)


def housing():
    spec = json.loads(SPEC.read_text())
    origin, rotation = frame(spec)
    parts = [rings(spec["axis_rings_mm"][k], k == "handle") for k in ("head", "nozzle", "handle")]
    parts.extend(button(*row) for row in spec["buttons"])
    vertices, faces, labels, zones = [], [], [], []
    offset = 0
    for part, (points, quads, materials) in enumerate(parts):
        if part >= 2:
            points[:, 0] -= spec["handle_offset_mm"]
        vertices.append(points/1000 @ rotation.T + origin)
        triangles = quads[:, [0, 1, 2, 0, 2, 3]].reshape(-1, 3)
        faces.append(triangles+offset)
        labels.extend([part]*len(triangles))
        zones.extend(np.repeat(materials, 2))
        offset += len(points)
    v, f = np.vstack(vertices), np.vstack(faces)
    digest = hashlib.sha256(np.rint(v*1e6).astype("<i4").tobytes()).hexdigest()
    if len(v) != spec["vertices"] or digest != spec["quantized_um_sha256"]:
        raise ValueError("Housing differs from the production model at micrometre resolution")
    # Collapse repeated pole and button vertices for edge adjacency. Preserve vertex IDs.
    _, first, index = np.unique(np.round(v, 12), axis=0, return_index=True, return_inverse=True)
    f = first[index.ravel()[f]]
    valid = np.all(np.diff(np.sort(f, axis=1), axis=1) > 0, axis=1)
    return dict(housing_vertices_m=v, housing_triangles=f[valid].astype("<i4"),
                housing_parts=np.asarray(labels, dtype=np.int8)[valid],
                housing_zones=np.asarray(zones, dtype=np.int8)[valid])
