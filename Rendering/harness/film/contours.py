"""Measure geometric contour support in an existing W2 clip without saving frames."""
import hashlib
import subprocess

import numpy as np
from scipy.ndimage import map_coordinates
from scipy.spatial import cKDTree


def gray_frames(clip, spec):
    if (clip.stat().st_size != spec["bytes"] or
            hashlib.sha256(clip.read_bytes()).hexdigest() != spec["sha256"]):
        raise ValueError(f"Expected the original {spec['clip']} clip")
    command = ["ffmpeg", "-v", "error", "-nostdin", "-threads", "2", "-i", str(clip.resolve()),
               "-filter_threads", "1", "-pix_fmt", "gray", "-f", "rawvideo", "pipe:1"]
    with subprocess.Popen(command, stdout=subprocess.PIPE) as decoder:
        try:
            for _ in range(spec["frames"]):
                chunk = decoder.stdout.read(1280 * 720)
                if len(chunk) != 1280 * 720:
                    raise ValueError("Incomplete video frame")
                yield np.frombuffer(chunk, np.uint8).reshape(720, 1280)
            if decoder.stdout.read(1) or decoder.wait():
                raise ValueError("Unexpected clip length or decoder failure")
        finally:
            if decoder.poll() is None:
                decoder.terminate()


def support(luma, samples, *, lengths=False):
    """Look along the normal within ±3 pixels. Repeat at two displaced positions."""
    xy, n = samples[:, :2], samples[:, 2:4]
    offsets = np.array([0, -24, 24])[:, None] + np.arange(-5., 6.)[None, :]
    coords = xy[:, None, None, :] + n[:, None, None, :]*offsets[None, :, :, None]
    values = map_coordinates(luma, np.moveaxis(coords[..., ::-1], -1, 0), order=1, output=float)
    difference = np.abs(values[:, :, 4:] - values[:, :, :-4])
    hits = difference.max(axis=2) >= 30
    counts = np.r_[len(samples), hits.sum(axis=0)]
    if lengths:
        w = samples[:, 5]
        return counts, np.r_[w.sum(), w @ hits]
    return counts


def summary(counts, lengths=None):
    rows = {}
    for key, (n, exact, minus, plus) in counts.items():
        if n <= 0:
            raise ValueError(f"No samples for {key}")
        rows[key] = dict(samples=int(n), supported=int(exact), fraction=float(exact/n),
                         shifted_minus_24_px=float(minus/n), shifted_plus_24_px=float(plus/n))
        if lengths is not None:
            total, w, left, right = lengths[key]
            rows[key].update(length_px=float(total), length_fraction=float(w/total),
                             length_shifted_minus_24_px=float(left/total),
                             length_shifted_plus_24_px=float(right/total))
    return dict(radius_px=3, baseline_px=4, minimum_gray_change=30, contours=rows)


def cross(a, b):
    return a[..., 0]*b[..., 1] - a[..., 1]*b[..., 0]


def exterior(samples, triangles):
    """Reject samples covered on both sides, even on an internal diagonal or reversed face."""
    centre = triangles.mean(axis=1)
    radii = np.linalg.norm(triangles - centre[:, None], axis=2).max(axis=1)
    epsilon = 1e-5
    matches = cKDTree(samples[:, :2]).query_ball_point(centre, radii + epsilon, return_sorted=False)
    n = np.fromiter(map(len, matches), int, len(matches))
    i = np.repeat(np.arange(len(n)), n)
    j = np.fromiter((k for g in matches for k in g), int, len(i))
    a, b, c = triangles[i].transpose(1, 0, 2)
    covered = np.ones(len(samples), bool)
    nonzero = np.abs(cross(b-a, c-a)) > 1e-10
    for side in (-epsilon, epsilon):
        z = samples[j, :2] + side*samples[j, 2:4]
        signs = np.stack([cross(b-a, z-a), cross(c-b, z-b), cross(a-c, z-c)])
        inside = (signs.min(axis=0) >= -1e-10) | (signs.max(axis=0) <= 1e-10)
        covered &= np.bincount(j[inside & nonzero], minlength=len(samples)) > 0
    return ~covered


def line_samples(uv, edges, depth, spacing=3.):
    """Sample pixel x, y, unit normal x, y, depth and represented projected length."""
    a, b = uv[edges].transpose(1, 0, 2)
    delta = b-a
    length = np.linalg.norm(delta, axis=1)
    n = np.ceil(length / spacing).astype(int)
    row = np.repeat(np.arange(len(n)), n)
    fraction = (np.arange(len(row)) + .5 - np.cumsum(n)[row] + n[row]) / n[row]
    xy = a[row] + fraction[:, None]*delta[row]
    normals = delta[row, ::-1]*[1, -1] / length[row, None]
    da, db = depth[edges].T
    z = 1 / ((1-fraction)/da[row] + fraction/db[row])
    # Keep both 24-pixel controls and each full 11-sample probe in the image.
    inside = (xy[:, 0] > 31) & (xy[:, 0] < 1248) & (xy[:, 1] > 31) & (xy[:, 1] < 688)
    return np.column_stack((xy[inside], normals[inside], z[inside], length[row[inside]]/n[row[inside]]))


class Outline:
    """Precompute triangle adjacency and sample only the outer boundary of a projected mesh."""

    def __init__(self, faces):
        self.faces = np.asarray(faces)
        if (self.faces.ndim != 2 or self.faces.shape[1] != 3 or not len(self.faces)
                or self.faces.dtype.kind not in "iu" or np.min(self.faces) < 0):
            raise ValueError("Expected non-negative triangle indices")
        edges = np.sort(np.concatenate([self.faces[:, [0, 1]], self.faces[:, [1, 2]],
                                        self.faces[:, [2, 0]]]), axis=1)
        self.third = np.concatenate([self.faces[:, 2], self.faces[:, 0], self.faces[:, 1]])
        self.edges, inverse, self.counts = np.unique(edges, axis=0, return_inverse=True, return_counts=True)
        self.index = inverse.ravel()

    def sample(self, uv, depth, spacing=3.):
        # An edge can be on the outline only if all adjacent faces are on the same side.
        a, b = uv[self.edges].transpose(1, 0, 2)
        signs = np.sign(cross((b-a)[self.index], uv[self.third]-a[self.index]))
        score = np.bincount(self.index, weights=signs)
        boundary = self.edges[np.abs(score) == self.counts]
        samples = line_samples(uv, boundary, depth, spacing)
        if not len(samples):
            return samples
        return samples[exterior(samples, uv[self.faces])]
