"""Measure contour support for the estimated liquid camera in an existing W2 clip."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT))
from Rendering.harness.film.camera import project
from Rendering.harness.film.contours import gray_frames, summary, support
from tasks.daily_life.water_pour.trajectory import clock, fitted_camera, require


def contours(pose, eye, tube):
    """Sample the outer rim and two tangent generators. All positions are in the table frame."""
    base, axis = pose[:3, 3], pose[:3, 2]
    radius, lip, top = (.0145, .0155, .104) if tube else (.035, .0355, .095)
    eye_radial = (eye-base) - np.dot(eye-base, axis)*axis
    distance = np.linalg.norm(eye_radial)
    require(distance > lip, "Camera inside vessel")
    toward = eye_radial/distance
    across = np.cross(toward, axis)
    t = np.arange(96)[:, None] * (2*np.pi/96)
    radial = toward*np.cos(t) + across*np.sin(t)
    # The spout is not on the circular profile.
    include = np.ones(len(t), bool) if tube else (radial @ pose[:3, 0] > -.85)
    yield base + top*axis + lip*radial[include], radial[include]
    u = radius/distance
    z = np.linspace(.006, top-.008, 48)[:, None]
    for sign in (-1, 1):
        radial = toward*u + across*(sign*np.sqrt(1-u*u))
        yield base + z*axis + radius*radial, np.broadcast_to(radial, (len(z), 3))


def visible_samples(pose, eye, matrix, tube, frame):
    segments = []
    for i, (world, radial) in enumerate(contours(pose, eye, tube)):
        points = project(matrix, world) - .5
        if i == 0:
            # Curve tangent lies in the vessel's horizontal plane.
            tangent = project(matrix, world+.0001*np.cross(pose[:3, 2], radial)) - .5 - points
        else:
            tangent = np.broadcast_to(points[-1]-points[0], points.shape)
        x, y = points.T
        inside = (x > 31) & (x < 1248) & (y > 31) & (y < 688)
        if frame >= 222:
            inside &= x < 805
        elif 5 <= frame <= 185:
            inside &= ~(((x < 455) & (y > 516)) | ((x > 862) & (y > 408)))
        normals = tangent[:, ::-1] * [1, -1]
        normals /= np.maximum(1.e-12, np.linalg.norm(normals, axis=1, keepdims=True))
        segments.append(np.column_stack((points[inside], normals[inside])))
    return np.vstack(segments)


def verify(archive, clip):
    spec = json.loads((HERE / "shot.json").read_text())
    frames, layers, source = clock()
    camera = fitted_camera(source)
    with np.load(archive, allow_pickle=False) as data:
        for name, values in dict(shot_frame=frames, layer=layers, sample=source, **camera).items():
            require(np.allclose(data[name], values, atol=1e-10, rtol=0), f"Incorrect {name}")
        names = data["body_names"].tolist()
        poses = data["body_poses"][:, [names.index("beaker"), names.index("large_tube")]]
    # Omit the double exposure, whose edges combine two different instants.
    ids = {int(f): i for i, f in enumerate(frames) if not 210 <= f < 222}
    require(len(ids) == 323, "Unexpected number of single-exposure frames")
    counts = {key: np.zeros(4, np.int64) for key in ("glass", "tube", "field_glass", "field_tube")}
    for f, frame in enumerate(gray_frames(clip, spec)):
        if f not in ids:
            continue
        k = ids[f]
        for b, name in enumerate(("glass", "tube")):
            points = visible_samples(poses[source[k], b], camera["camera_eye_m"][k],
                                     camera["camera_projection"][k], b == 1, f)
            counts[("field_" if layers[k] else "") + name] += support(frame, points)
    return dict(clip_sha256=spec["sha256"], inspected_frames=len(ids), skipped_crossfade=12, **summary(counts))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", type=Path)
    parser.add_argument("clip", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.out.resolve().is_relative_to(ROOT) or args.out.exists() or args.out.suffix != ".json":
        parser.error("Choose a fresh report path outside the checkout")
    result = verify(args.trajectory, args.clip)
    args.out.parent.mkdir(exist_ok=True, parents=True)
    with args.out.open("x") as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write("\n")
    print(result["contours"])
