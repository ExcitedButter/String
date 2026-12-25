"""The gel pad of a GelSight-type sensor as a soft tet body of the String_World FEM solver, and what is read from it.

The pad is a block nx x ny x nz cells in its own frame: x, y across the pad, z from the sensing face (z = 0, k = 0) to the back
(z = thick, k = nz), which is bonded to the sensor's window: the back layer is a Dirichlet set that follows the sensor's pose.
Vertex id = (i * (ny + 1) + j) * (nz + 1) + k. Units m."""
import os
import numpy as np


class Pad:
    def __init__(self, size=(0.018, 0.018), thick=0.003, cell=0.0003, sag=0.0005):
        """sag: the sensing face is a shallow dome, its corners this much behind its apex (0 = flat)."""
        self.size = np.array(size, float); self.thick = thick; self.sag = sag; self.n = (int(round(size[0] / cell)), int(round(size[1] / cell)), int(round(thick / cell)))
        nx, ny, nz = self.n; gx = np.linspace(-size[0] / 2, size[0] / 2, nx + 1); gy = np.linspace(-size[1] / 2, size[1] / 2, ny + 1); rc2 = (size[0] ** 2 + size[1] ** 2) / 4
        self.V = np.array([[x, y, (zf := sag * (x * x + y * y) / rc2) + (thick - zf) * k / nz] for x in gx for y in gy for k in range(nz + 1)]); idx = lambda i, j, k: (i * (ny + 1) + j) * (nz + 1) + k; T = []
        for i in range(nx):
            for j in range(ny):
                for k in range(nz):
                    c = [idx(i + a, j + b, k + d) for a in (0, 1) for b in (0, 1) for d in (0, 1)]
                    for p in ((1, 2, 4), (1, 4, 2), (2, 1, 4), (2, 4, 1), (4, 1, 2), (4, 2, 1)): T.append([c[0], c[p[0]], c[p[0] + p[1]], c[7]])
        T = np.array(T); V = self.V
        vol = np.einsum("ij,ij->i", V[T[:, 1]] - V[T[:, 0]], np.cross(V[T[:, 2]] - V[T[:, 0]], V[T[:, 3]] - V[T[:, 0]])) / 6; T[vol < 0] = T[vol < 0][:, [0, 2, 1, 3]]; self.T = T
        ids = np.arange(len(V)).reshape(nx + 1, ny + 1, nz + 1); self.face = ids[:, :, 0]; self.back = ids[:, :, nz].ravel(); self.ids = ids; self.face_rest = V[self.face.ravel(), 2].reshape(self.face.shape)

    # ---- reading the solved pad -------------------------------------------------------------------------------------------
    def local(self, X, R, p):
        """Solved vertex positions (world) in the pad's frame at pose R, p."""
        return (X - p) @ R

    def height(self, X, R, p):
        """How far each node of the sensing face is pushed in along the pad's normal (m, >= 0 inward), on the face grid."""
        return self.local(X[self.face.ravel()], R, p)[:, 2].reshape(self.face.shape) - self.face_rest

    def force(self, X, R, p, mat):
        """The force the pad puts on its window (N, pad frame; z > 0 = pressed in): the elastic nodal forces of the solved state on
        the bonded back nodes, with the solver's own energy and the run's own material (`mat`: its entry of resolved_config.json).
        SNH as in the solver (MS 3.2, src/fem/elastic_models.cuh): Psi = mu/2 (I_C - 3) + lam_hat/2 (J - alpha_hat)^2,
        mu = E / 2(1 + nu), lam_hat = lam + mu with the re-parameterisation flag, alpha_hat = 1 + mu / lam_hat."""
        assert mat["model"] == "SNH"; E, nu = mat["E"], mat["nu"]; mu = E / (2 * (1 + nu)); lam = E * nu / ((1 + nu) * (1 - 2 * nu)); lam = lam + mu if mat.get("snh_lambda_reparam", True) else lam
        x = self.local(X, R, p); T = self.T; Dm = np.stack([self.V[T[:, i]] - self.V[T[:, 0]] for i in (1, 2, 3)], 2); Ds = np.stack([x[T[:, i]] - x[T[:, 0]] for i in (1, 2, 3)], 2)
        Bm = np.linalg.inv(Dm); W = np.abs(np.linalg.det(Dm)) / 6; F = Ds @ Bm
        J = np.linalg.det(F); dJ = np.stack([np.cross(F[:, :, 1], F[:, :, 2]), np.cross(F[:, :, 2], F[:, :, 0]), np.cross(F[:, :, 0], F[:, :, 1])], 2)
        P = mu * F + (lam * (J - 1 - mu / lam))[:, None, None] * dJ; H = -W[:, None, None] * (P @ np.swapaxes(Bm, 1, 2))      # columns: forces on nodes 1..3
        f = np.zeros_like(x)
        for i in (1, 2, 3): np.add.at(f, T[:, i], H[:, :, i - 1])
        np.add.at(f, T[:, 0], -H.sum(2))
        return f[self.back].sum(0)                                               # the window holds the back nodes against the elastic force on them


def run_order(x0, rest, tol=1e-6):
    """The solver numbers free vertices before prescribed ones. Returns idx with x_saved[idx] = the vertices in the order of `rest`
    (their world positions at step 0), matched on the run's first saved frame."""
    from scipy.spatial import cKDTree
    d, i = cKDTree(x0).query(rest); assert d.max() < tol and len(set(i.tolist())) == len(i), (d.max(), len(set(i.tolist())), len(i)); return i


# ---- the picture a GelSight camera takes of the pad ------------------------------------------------------------------------
# Appearance read from the real tactile frames on the ACTS page (ref/bg_<side>.png = the untouched gel of each sensor, median of a clip).
# In those frames a slope that falls away toward the image's lower left turns red, toward the right green, toward the top blue,
# and the opposite slope loses that colour; the change is faint (a sharp edge under a few newtons moves a channel by 25 to 80 of 255).
LIGHTS = [((-0.71, 0.71), (1.0, 0.0, 0.0)), ((0.97, 0.26), (0.0, 1.0, 0.0)), ((-0.26, -0.97), (0.0, 0.0, 1.0))]   # image direction (x right, y down), channel
AMP, SLOPE0 = 90.0, 0.9                                                           # levels at saturation; slope at which the response bends over
_BG = {}


def background(side, px):
    if (side, px) not in _BG:
        from PIL import Image
        _BG[side, px] = np.asarray(Image.open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "ref", f"bg_{side}.png")).convert("RGB").resize((px, px), Image.BICUBIC), float)
    return _BG[side, px]


VIEW = 0.0143                                                                     # side of the square the image shows (m): a GelSight Mini's 18.6 x 14.3 mm sensing area, centre-cropped as ACTS does


def gelsight_image(h, size, px=320, side="L", seed=0, view=VIEW):
    """h: indentation of the sensing face on its node grid (m); size: pad extent (m). Returns uint8 [px, px, 3]:
    the real untouched-gel frame of that sensor plus the colour change the slope of the solved indentation would give."""
    from scipy.ndimage import zoom, gaussian_filter
    pf = int(round(px * size[0] / view)); o = (pf - px) // 2
    H = zoom(np.asarray(h, float), (pf / h.shape[0], pf / h.shape[1]), order=3); H = gaussian_filter(H, 1.5).T[::-1]          # image: x right, y down
    gy, gx = np.gradient(H, size[0] / pf); gy, gx = gy[o:o + px, o:o + px], gx[o:o + px, o:o + px]; im = background(side, px).copy()
    for (dx, dy), c in LIGHTS:
        im += AMP * np.tanh(-(gx * dx + gy * dy) / SLOPE0)[..., None] * np.array(c)                                             # falls away toward the light: brighter
    im = gaussian_filter(im, (1.2, 1.2, 0)) + np.random.default_rng(seed).normal(0, 1.0, im.shape)
    return np.clip(im, 0, 255).astype(np.uint8)


def write_mesh(path, V, T):
    with open(path, "w") as f:
        f.write("MeshVersionFormatted 1\nDimension 3\nVertices\n%d\n" % len(V))
        for p in V: f.write("%.9g %.9g %.9g 0\n" % tuple(p))
        f.write("Tetrahedra\n%d\n" % len(T))
        for t in T: f.write("%d %d %d %d 0\n" % tuple(t + 1))
        f.write("End\n")


def write_obj(path, V, F):
    with open(path, "w") as f:
        for v in V: f.write("v %.9g %.9g %.9g\n" % tuple(v))
        for t in F: f.write("f %d %d %d\n" % tuple(np.asarray(t) + 1))


def box_mesh(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float); V = np.array([[x, y, z] for z in (lo[2], hi[2]) for y in (lo[1], hi[1]) for x in (lo[0], hi[0])])
    F = np.array([[0, 2, 3], [0, 3, 1], [4, 5, 7], [4, 7, 6], [0, 1, 5], [0, 5, 4], [2, 6, 7], [2, 7, 3], [0, 4, 6], [0, 6, 2], [1, 3, 7], [1, 7, 5]]); return V, F


def solver_blocks(dt, frames, name, save_every=1):
    return {
        "simulation": {"dt": dt, "frames": frames, "gravity": [0, 0, -9.81], "output_dir": f"output/{name}", "save_bgeo": False, "save_npy": True, "save_every": save_every, "abort_after_capped_steps": 20},
        "contact": {"enable": True, "d_hat": 1e-5, "epsilon": 1e-3, "K_min": 2, "max_outer_iters": 500, "decay_factor": 0.9, "decay_remove_threshold": 0.01, "mu_mode": "diag_max", "mu_scale": 0.1,
                    "alpha_lower_bound": 1e-6, "stall": {"iters": 50, "alpha": 1e-4, "mu_factor": 2.0, "d_hat_factor": 0.5, "max_adaptations": 0},
                    "ccd": {"s": 0.1, "max_iter": 100, "float_screen": False, "rebuild_quality_ratio": 1.5}, "inversion_free": "off", "self_collision_default": False,
                    "friction": {"enable": True, "eps_v": 1e-3, "normal_force": "paper"}},
        "newton": {"inner_max_iters": 8, "line_search": {"max_halvings": 30, "energy_tolerance": 1e-12}},
        "linear_solver": {"type": "pcg", "preconditioner": "block_jacobi", "rel_tol": 1e-5, "max_iters": 5000, "check_interval": 8, "rigid_coarse": True},
        "planes": [], "spheres": [], "logging": {"level": "info", "stats_csv": "stats.csv", "timing": False}}
