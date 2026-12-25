"""Tacmap deform maps (Su et al., arXiv:2602.21625) computed with numpy.

A port of the sensor of sharpa-robotics/sharpa-tacmap (tacmap_sensor/sharpa_tacmap_vbts.py): one ray per sensor pixel, cast
from the sensing surface along the inward normal; the pixel's value is how far the object reaches into the surface there
(zero unless the pixel's start point is inside the object); Sharpa's quantisation to uint8 and its 9 x 9 Gaussian blur.

Targets: `CapsuleChain` (a simulated string, intersected analytically) and `MeshTarget` (a closed triangle surface, with the
two-pass inside test of the original). All lengths are metres."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World_Solver").is_dir() and (p / "Objects").is_dir())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World_Solver import paths as _sw
import os
import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
MAP_DIR = os.path.join(HERE, "assets", "sharpa")
MAPS = {"4F": ("tactileSensor_map_4F_point_origin.npy", "tactileSensor_map_4F_normal_origin.npy"),   # index, middle, ring, pinky
        "TH": ("tactileSensor_map_TH_point.npy", "tactileSensor_map_TH_normal.npy")}                 # thumb
RES = 240
MAX_DISTANCE = 0.015                                                                                 # Sharpa's ray length


def load_sensor_map(kind):
    """Points (m) and outward unit normals of the 240 x 240 sensor grid in the elastomer link's frame, and the mask of
    pixels the map defines (the others are stored as zeros)."""
    pf, nf = MAPS[kind]
    P = np.load(os.path.join(MAP_DIR, pf)).astype(np.float64) * 1e-3
    N = np.load(os.path.join(MAP_DIR, nf)).astype(np.float64)
    valid = (np.abs(P).sum(-1) > 0) & (np.linalg.norm(N, axis=-1) > 0.5)
    N[valid] /= np.linalg.norm(N[valid], axis=-1, keepdims=True)
    return P, N, valid


def deform_quantize(depth_m):
    """Sharpa's torch_jit_utils.deform_quantize: below 0.5 mm one level per 0.005 mm, above it one per 0.03 mm, 0..255."""
    d = np.asarray(depth_m, np.float64) * 1e3
    q = np.where(d < 0.5, d / 5e-3, (d - 0.5) / 3e-2 + 100.0)
    return np.clip(q, 0, 255).astype(np.uint8)              # truncation, as torch's .to(uint8)


def deform_dequantize(level):
    """Depth (m) at the lower edge of a quantisation level."""
    q = np.asarray(level, np.float64)
    return np.where(q < 100, q * 5e-3, (q - 100.0) * 3e-2 + 0.5) * 1e-3


_K = np.exp(-0.5 * (np.arange(-4, 5) / 1.5) ** 2); _K /= _K.sum()


def blur(img_u8):
    """torchvision GaussianBlur(kernel_size=9, sigma=1.5) on a uint8 image: reflect padding, rounded back to uint8."""
    x = img_u8.astype(np.float32)
    x = ndimage.correlate1d(x, _K, axis=-1, mode="mirror"); x = ndimage.correlate1d(x, _K, axis=-2, mode="mirror")
    return np.clip(np.rint(x), 0, 255).astype(np.uint8)


def deform_map(depth_m, valid):
    """Depth per valid pixel (m) -> the 240 x 240 uint8 deform map."""
    img = np.zeros(valid.shape, np.uint8); img[valid] = deform_quantize(depth_m)
    return blur(img)


# ---------------------------------------------------------------------------------------------------------------- targets
def _seg_dist(P, A, B):
    """Distance of points P (n,3) to segments A[k]->B[k] (k,3): (n,k)."""
    AB = B - A; L2 = np.maximum((AB * AB).sum(-1), 1e-30)
    s = np.clip(((P[:, None, :] - A[None]) * AB[None]).sum(-1) / L2[None], 0.0, 1.0)
    return np.linalg.norm(P[:, None, :] - (A[None] + s[..., None] * AB[None]), axis=-1)


def _sphere_exit(O, U, C, r):
    """Largest t with |O + t U - C| = r (nan if the line misses the sphere)."""
    oc = O - C; b = (oc * U).sum(-1); c = (oc * oc).sum(-1) - r * r; disc = b * b - c
    return np.where(disc >= 0, -b + np.sqrt(np.maximum(disc, 0)), np.nan)


def capsule_exit(O, U, A, B, r):
    """Rays O + t U (U unit) starting inside the capsule A->B of radius r: the t > 0 at which each leaves it.
    All arguments broadcast over the leading axis. The capsule is convex, so the ray's inside set is one interval and the
    exit is the largest exit among its three parts (the finite cylinder and the two end spheres)."""
    AB = B - A; L = np.linalg.norm(AB, axis=-1); W = AB / np.maximum(L, 1e-30)[..., None]
    oa = O - A; uw = (U * W).sum(-1); ow = (oa * W).sum(-1)
    Up = U - uw[..., None] * W; Op = oa - ow[..., None] * W                       # components across the axis
    a = (Up * Up).sum(-1); b = (Op * Up).sum(-1); c = (Op * Op).sum(-1) - r * r
    disc = b * b - a * c
    with np.errstate(divide="ignore", invalid="ignore"):
        t_side = np.where((a > 1e-18) & (disc >= 0), (-b + np.sqrt(np.maximum(disc, 0))) / a, np.inf)   # leaves the infinite cylinder
        t_side_in = np.where((a > 1e-18) & (disc >= 0), (-b - np.sqrt(np.maximum(disc, 0))) / a, -np.inf)
        t0 = np.where(np.abs(uw) > 1e-12, (0 - ow) / uw, np.where((ow >= 0) & (ow <= L), -np.inf, np.nan))  # slab 0 <= axial <= L
        t1 = np.where(np.abs(uw) > 1e-12, (L - ow) / uw, np.where((ow >= 0) & (ow <= L), np.inf, np.nan))
    lo = np.maximum(t_side_in, np.fmin(t0, t1)); hi = np.minimum(t_side, np.fmax(t0, t1))
    t_cyl = np.where((hi >= lo) & (hi > 0), hi, np.nan)                            # exit of the finite cylinder, if the ray crosses it
    t = np.fmax(np.fmax(t_cyl, _sphere_exit(O, U, A, r)), _sphere_exit(O, U, B, r))
    return np.where(np.isfinite(t) & (t > 0), t, 0.0)


class CapsuleChain:
    """A string: consecutive nodes joined by capsules of radius r."""

    def __init__(self, nodes, radius):
        self.A = np.asarray(nodes[:-1], np.float64); self.B = np.asarray(nodes[1:], np.float64); self.r = float(radius)

    def near(self, centre, reach):
        """The part of the chain within `reach` of a point (None if there is none)."""
        m = (np.linalg.norm(self.A - centre, axis=-1) < reach + self.r) | (np.linalg.norm(self.B - centre, axis=-1) < reach + self.r)
        if not m.any(): return None
        c = CapsuleChain.__new__(CapsuleChain); c.A = self.A[m]; c.B = self.B[m]; c.r = self.r
        return c

    def depth(self, O, U, max_distance=MAX_DISTANCE):
        """Penetration depth along each ray (0 where the start point is outside the string)."""
        out = np.zeros(len(O))
        d = _seg_dist(O, self.A, self.B)                                            # (rays, segments)
        inside = d < self.r
        ri, si = np.nonzero(inside)
        if len(ri) == 0: return out
        t = capsule_exit(O[ri], U[ri], self.A[si], self.B[si], self.r)
        np.maximum.at(out, ri, t)
        # the chain bends: a ray that leaves one capsule inside its neighbour goes on to that one's exit
        for _ in range(2):
            ri = np.nonzero(out > 0)[0]
            if len(ri) == 0: break
            Q = O[ri] + (out[ri] + 1e-9)[:, None] * U[ri]
            dq = _seg_dist(Q, self.A, self.B); a, s = np.nonzero(dq < self.r)
            if len(a) == 0: break
            t2 = capsule_exit(Q[a], U[ri[a]], self.A[s], self.B[s], self.r) + out[ri[a]] + 1e-9
            np.maximum.at(out, ri[a], t2)
        return np.minimum(out, max_distance)


class MeshTarget:
    """A closed triangle surface, with the two-pass test of the original sensor: the first ray finds the surface ahead, a
    second ray cast back from just before that hit must find the surface behind the start, or the pixel reads zero."""

    def __init__(self, vertices, faces):
        from String_World_Solver.Tactile.fem.raycast import RayMesh
        V = np.asarray(vertices, np.float64)
        self.rm = RayMesh(V, faces); self.lo = V.min(0); self.hi = V.max(0)

    def near(self, centre, reach):
        return self if np.all(centre > self.lo - reach) and np.all(centre < self.hi + reach) else None

    def depth(self, O, U, max_distance=MAX_DISTANCE, back_distance=0.5):
        out = np.zeros(len(O))
        idx = np.nonzero(np.all(O > self.lo, axis=1) & np.all(O < self.hi, axis=1))[0]   # a start outside the box is outside the body
        if len(idx) == 0: return out
        t1 = self.rm.first_hit(O[idx], U[idx], max_distance)
        hit = np.isfinite(t1); idx = idx[hit]; t1 = t1[hit]
        if len(idx) == 0: return out
        Q = O[idx] + (t1 - 1e-4)[:, None] * U[idx]                                  # Sharpa's cpd_eps: 0.1 mm before the hit
        keep = np.isfinite(self.rm.first_hit(Q, -U[idx], back_distance))
        out[idx[keep]] = t1[keep]
        return out


def closest_on_mesh(P, V, F, chunk=400):
    """Closest point of the triangle mesh (V, F) to each point of P, and its distance, by brute force over all triangles
    (small meshes only): the nearer of the triangle's plane where the projection falls inside it and its three edges.
    Sliver and zero-area triangles, which a decimated collider has, are handled by their edges."""
    V = np.asarray(V, np.float64); F = np.asarray(F); P = np.asarray(P, np.float64)
    A = V[F[:, 0]]; B = V[F[:, 1]]; C = V[F[:, 2]]
    n = np.cross(B - A, C - A); area2 = np.linalg.norm(n, axis=1); ok = area2 > 1e-14
    nh = n / np.maximum(area2, 1e-30)[:, None]
    E0 = np.concatenate([A, B, C]); E1 = np.concatenate([B, C, A]); EB = E1 - E0; L2 = np.maximum((EB * EB).sum(-1), 1e-30)
    dist = np.empty(len(P)); Q = np.empty((len(P), 3))
    for s in range(0, len(P), chunk):
        p = P[s: s + chunk]; r = np.arange(len(p))
        u = np.clip(((p[:, None, :] - E0[None]) * EB[None]).sum(-1) / L2[None], 0.0, 1.0)
        qe = E0[None] + u[..., None] * EB[None]; de = np.linalg.norm(p[:, None, :] - qe, axis=-1); ie = de.argmin(1)
        h = ((p[:, None, :] - A[None]) * nh[None]).sum(-1)                         # signed height over each plane
        q = p[:, None, :] - h[..., None] * nh[None]
        inside = ok[None] & (((np.cross(B - A, q - A[None]) * nh).sum(-1) >= 0) & ((np.cross(C - B, q - B[None]) * nh).sum(-1) >= 0)
                             & ((np.cross(A - C, q - C[None]) * nh).sum(-1) >= 0))
        df = np.where(inside, np.abs(h), np.inf); jf = df.argmin(1)
        face = df[r, jf] < de[r, ie]
        dist[s: s + len(p)] = np.where(face, df[r, jf], de[r, ie]); Q[s: s + len(p)] = np.where(face[:, None], q[r, jf], qe[r, ie])
    return Q, dist


def point_mesh_distance(P, V, F, chunk=400):
    """Exact distance of points P to the triangle mesh (V, F)."""
    return closest_on_mesh(P, V, F, chunk)[1]


def sense(O, U, targets, reach=None):
    """Depth (m) along rays O + t U against several targets: the deepest."""
    centre = O.mean(0); reach = reach if reach is not None else float(np.linalg.norm(O - centre, axis=1).max()) + MAX_DISTANCE
    out = np.zeros(len(O))
    for tg in targets:
        tg = tg.near(centre, reach)
        if tg is not None: out = np.maximum(out, tg.depth(O, U))
    return out
