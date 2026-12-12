"""Tactile image from the solved gel, with Taxim's optical model (Si & Yuan, "Taxim: An Example-based Simulation Model for
GelSight Tactile Sensors", RA-L 2022; https://github.com/Robo-Touch/Taxim, commit 4936657, MIT license: taxim_calibs/LICENSE.Taxim).

String World gives the gel's deformation directly: how far each node of the sensing face is pushed in (height map, gel.Pad.height).
Taxim turns a height map into the sensor's picture: at each pixel, the surface slope (its magnitude and direction) picks a cell
of a calibrated table, and that cell's polynomial in the pixel position gives the colour change from the untouched frame. The
table was fitted to real presses of a ball on a real sensor. Only the optical part of Taxim is used here: Taxim's own
approximate gel deformation is not needed, since the solver's is used instead. Shadows are not drawn.
Calibrations shipped with Taxim, copied to taxim_calibs/: gelsight_r1.5 (640 x 480 px portrait, 0.0295 mm/px) and digit
(480 x 640, 0.0266 mm/px). gelsight_mini_react_L / _R: fitted by mini_calib.py to the GelSight Mini frames of the React recordings
(240 x 320, the middle 70 % of the gel, 0.041 mm/px)."""
import os, json, numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates
HERE = os.path.dirname(os.path.abspath(__file__))
PIXMM = {"gelsight_r1.5": 0.0295, "digit": 0.0266}


class Taxim:
    def __init__(self, sensor="gelsight_r1.5"):
        d = np.load(f"{HERE}/taxim_calibs/{sensor}/polycalib.npz"); self.grad = np.stack([d["grad_r"], d["grad_g"], d["grad_b"]]); self.bins = self.grad.shape[1]
        self.bg = np.load(f"{HERE}/taxim_calibs/{sensor}/real_bg.npy").astype(float); self.H, self.W = self.bg.shape[:2]
        info = f"{HERE}/taxim_calibs/{sensor}/info.json"; self.pixmm = json.load(open(info))["pixmm"] if os.path.exists(info) else PIXMM[sensor]
        yy, xx = np.mgrid[0:self.H, 0:self.W]; x, y = xx.ravel().astype(float), yy.ravel().astype(float)
        self.A = np.stack([x * x, y * y, x * y, x, y, np.ones_like(x)], 1)                  # Taxim's per-cell polynomial in the pixel position

    def height_px(self, h, size):
        """The solved face indentation h [nx, ny] (m) over a pad of size (sx, sy) m, sampled on the sensor's pixel grid (pixels of
        depth). The image's long side is the pad's x. Outside the pad: 0."""
        long_ax, short_ax = (self.H, self.W) if self.H >= self.W else (self.W, self.H)
        u = (np.arange(long_ax) - (long_ax - 1) / 2) * self.pixmm * 1e-3; v = (np.arange(short_ax) - (short_ax - 1) / 2) * self.pixmm * 1e-3
        U, V = np.meshgrid(u, v, indexing="ij"); iu = (U / size[0] + 0.5) * (h.shape[0] - 1); iv = (V / size[1] + 0.5) * (h.shape[1] - 1)
        Z = map_coordinates(np.asarray(h, float), [iu, iv], order=1, mode="constant", cval=0.0) / (self.pixmm * 1e-3)
        return Z if self.H >= self.W else Z.T

    def render(self, h, size, blur=2.0, min_slope=0.01):
        Z = gaussian_filter(self.height_px(h, size), blur)
        dzdx = np.zeros_like(Z); dzdy = np.zeros_like(Z); dzdx[1:-1, 1:-1] = (Z[2:, 1:-1] - Z[:-2, 1:-1]) / 2; dzdy[1:-1, 1:-1] = (Z[1:-1, 2:] - Z[1:-1, :-2]) / 2
        mag = np.hypot(dzdx, dzdy); mag[mag < min_slope] = 0.0; gm = np.arctan(mag); gd = np.where(mag > 0, np.arctan2(dzdx, dzdy), 0.0)       # as Taxim's generate_normals
        binm = self.bins - 1; ix = np.clip(np.floor(gm / (0.5 * np.pi / binm)).astype(int), 0, binm); iy = np.clip(np.floor((gd + np.pi) / (2 * np.pi / binm)).astype(int), 0, binm)
        im = self.bg.copy()
        for c in range(3):
            P = self.grad[c][ix.ravel(), iy.ravel()]; im[..., c] += np.einsum("ij,ij->i", self.A, P).reshape(self.H, self.W)
        return np.clip(gaussian_filter(im, (1.0, 1.0, 0)), 0, 255).astype(np.uint8)
