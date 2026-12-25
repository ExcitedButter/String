"""First hit of rays on a triangle mesh, with NVIDIA Warp's BVH (the library the original sensor casts its rays with).
Runs on the CPU by default; set TACTILE_DEVICE=cuda:0 to use a GPU."""
import os
import numpy as np
import warp as wp

wp.config.quiet = True
DEVICE = os.environ.get("TACTILE_DEVICE", "cpu")


@wp.kernel
def _cast(mesh: wp.uint64, o: wp.array(dtype=wp.vec3), u: wp.array(dtype=wp.vec3), max_t: float, t: wp.array(dtype=float),
          face: wp.array(dtype=int), bary: wp.array(dtype=wp.vec2)):
    i = wp.tid()
    q = wp.mesh_query_ray(mesh, o[i], u[i], max_t)
    if q.result:
        t[i] = q.t
        face[i] = q.face
        bary[i] = wp.vec2(q.u, q.v)
    else:
        t[i] = -1.0
        face[i] = -1


@wp.kernel
def _dist(mesh: wp.uint64, p: wp.array(dtype=wp.vec3), max_d: float, d: wp.array(dtype=float)):
    i = wp.tid()
    q = wp.mesh_query_point_no_sign(mesh, p[i], max_d)
    if q.result:
        d[i] = wp.length(wp.mesh_eval_position(mesh, q.face, q.u, q.v) - p[i])
    else:
        d[i] = max_d


class RayMesh:
    def __init__(self, vertices, faces):
        self.V = wp.array(np.asarray(vertices, np.float32), dtype=wp.vec3, device=DEVICE)
        self.I = wp.array(np.asarray(faces, np.int32).ravel(), dtype=wp.int32, device=DEVICE)
        self.mesh = wp.Mesh(points=self.V, indices=self.I)

    def first_hit(self, O, U, max_t, with_face=False):
        """Distance to the first hit along each ray O + t U (inf where there is none within max_t).
        Single precision: about 1e-7 of the coordinates' size, 0.1 micron for a scene of a metre.
        with_face: also the triangle hit (-1: none) and the weights (w0, w1, w2) of its three vertices at the hit point."""
        n = len(O); out = np.full(n, np.inf)
        if n == 0: return (out, np.zeros(0, int), np.zeros((0, 3))) if with_face else out
        o = wp.array(np.asarray(O, np.float32), dtype=wp.vec3, device=DEVICE); u = wp.array(np.asarray(U, np.float32), dtype=wp.vec3, device=DEVICE)
        t = wp.zeros(n, dtype=float, device=DEVICE); face = wp.zeros(n, dtype=int, device=DEVICE); bary = wp.zeros(n, dtype=wp.vec2, device=DEVICE)
        wp.launch(_cast, dim=n, inputs=[self.mesh.id, o, u, float(max_t)], outputs=[t, face, bary], device=DEVICE)
        t = t.numpy().astype(np.float64); ok = t >= 0
        out[ok] = t[ok]
        if not with_face: return out
        b = bary.numpy().astype(np.float64)
        return out, face.numpy(), np.stack([b[:, 0], b[:, 1], 1.0 - b[:, 0] - b[:, 1]], 1)

    def distance(self, P, max_d=0.05):
        """Distance of points to the surface (single precision)."""
        n = len(P)
        if n == 0: return np.zeros(0)
        p = wp.array(np.asarray(P, np.float32), dtype=wp.vec3, device=DEVICE); d = wp.zeros(n, dtype=float, device=DEVICE)
        wp.launch(_dist, dim=n, inputs=[self.mesh.id, p, float(max_d)], outputs=[d], device=DEVICE)
        return d.numpy().astype(np.float64)
