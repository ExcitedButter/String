"""Recompute the W2 load estimate from a trajectory, including the paper nose mass."""
import json
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
CONFIG = HERE.parents[2] / "String_World/solvers/AERO/app/config/aero/teaser_rig_h100.json"
COLUMNS = ["frame", "normal_share_percent", "air_load_mN", "weight_supported_percent", "speed_m_s"]


def paper(vertices, triangles):
    """Element masses and upward resultant of the air-coupled faces in mesh coordinates."""
    config = json.loads(CONFIG.read_text())
    body = config["bodies"][0]
    material = config["materials"][body["material"]]
    patches = vertices[triangles]
    areas = area_vectors(patches)
    mass = np.linalg.norm(areas, axis=1) * material["density"] * material["thickness"]
    mask = np.zeros(len(mass), dtype=bool)
    for start, count, scale in body["mass_scale"]:
        mass[start:start + count] *= scale
    for start, count in body["air_triangles"]:
        mask[start:start + count] = True
    normal = areas[mask].sum(axis=0)
    normal /= np.linalg.norm(normal)
    if normal[2] < 0:
        normal = -normal
    if not np.all(mass > 0) or not np.isclose(mass.sum(), .00693, atol=5e-6):
        raise ValueError("Incorrect paper or clip mass")
    center = (patches.mean(axis=1) * mass[:, None]).sum(axis=0) / mass.sum()
    return mass, mask, center, normal


def area_vectors(faces):
    return .5 * np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])


def kinematics(centers, normals, mass):
    """Local quadratic at 50 Hz, followed by interpolation on the slow-motion clock."""
    velocity, forces = [], []
    for key in range(53, 86):
        window = np.arange(max(53, key - 4), key + 5)
        dt = (window - key) * .02
        system = np.column_stack((np.ones(len(dt)), dt, dt*dt))
        coeff = np.linalg.lstsq(system, centers[window], rcond=None)[0]
        velocity.append(coeff[1])
        forces.append(1000 * mass * (2 * coeff[2] + [0, 0, 9.81]))
    frames = np.arange(236, 393)
    keys = (1.06 + (frames - 234) / 360) / .02 - 53
    i = np.floor(keys).astype(int)
    t = (keys - i)[:, None]

    def blend(values):
        values = np.asarray(values)
        return values[i] * (1-t) + values[i+1] * t

    force = blend(forces)
    normal = blend(normals[53:86])
    normal /= np.linalg.norm(normal, axis=1)[:, None]
    return frames, force, normal, blend(velocity)


def measure(centers, normals, mass):
    frames, force, normal, velocity = kinematics(centers, normals, mass)
    speed = np.linalg.norm(velocity, axis=1)
    # The final panel calculated its projection from rounded vector entries.
    rounded = np.round(force, 3)
    magnitude = np.linalg.norm(rounded, axis=1)
    # No direction exists when the estimated vector vanishes at panel precision.
    # This happens in ballistic flight. Keep speed and net force measurable.
    projection = 100 * (rounded * np.round(normal, 4)).sum(axis=1)
    share = np.divide(projection, magnitude, out=np.zeros_like(projection), where=magnitude > 0)
    output = np.column_stack((frames, share, np.linalg.norm(force, axis=1), 100 * force[:, 2] /
                              (1000 * mass * 9.81), speed))
    if not np.isfinite(output).all() or not np.isfinite(normal).all():
        raise ValueError("Invalid force or velocity estimate")
    return output, magnitude > 0


def reference(vertices, triangles, positions, rotations):
    mass, _, center, normal = paper(vertices, triangles)
    values, defined = measure(rotations @ center + positions, rotations @ normal, mass.sum())
    if not defined.all():
        raise ValueError("Recorded display includes an undefined force direction")
    rows = json.loads((HERE / "shot.json").read_text())["panel_frames"]
    for (frame, ratio, load, weight, speed), row in zip(values, rows, strict=True):
        formatted = [int(frame), f"{ratio:.2f} %", f"{round(float(load), 2):.1f} mN",
                     f"{round(float(weight), 2):.1f} %", f"{round(float(speed), 4):.3f} m/s"]
        if row != formatted:
            raise ValueError(f"Air load at {frame} differs. {formatted} vs {row}")
    return values


def compare(vertices, triangles, positions, rotations, meshes):
    """Use identical time windows on solved and displayed motion. No smoothing of the error."""
    weights, coupled, center, up = paper(vertices, triangles)
    centers, normals = [], []
    for index, points in enumerate(meshes):
        faces = points[triangles]
        centers.append(np.average(faces.mean(axis=1), axis=0, weights=weights))
        resultant = area_vectors(faces[coupled]).sum(axis=0)
        n = resultant / np.linalg.norm(resultant)
        if n @ (rotations[index] @ up) < 0:
            n = -n
        normals.append(n)
    values, defined = measure(np.asarray(centers), np.asarray(normals), weights.sum())
    target = reference(vertices, triangles, positions, rotations)
    delta = values - target
    rows = values.tolist()
    for i in np.flatnonzero(~defined):
        rows[i][1] = None
    rms = {}
    for column, name in enumerate(COLUMNS[1:], start=1):
        errors = delta[defined, column] if column == 1 else delta[:, column]
        rms[name] = float(np.sqrt(np.mean(errors**2))) if len(errors) else None
    display = (rotations @ center + positions)[:len(centers)]
    return dict(estimate="Mass times COM acceleration minus gravity, fitted over up to nine keys. "
                         "The residual includes contact and fitting error, including in the no-air control.",
                rms=rms, undefined_normal_share_frames=values[~defined, 0].astype(int).tolist(),
                reference_315=target[79].tolist(), computed_315=rows[79],
                reference_com_m=display.tolist(), computed_com_m=np.asarray(centers).tolist(),
                columns=COLUMNS, observations=rows)
