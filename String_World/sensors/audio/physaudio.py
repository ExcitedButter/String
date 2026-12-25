"""Physically based contact sound for the String_World audio scenes.

What is computed from physics, and what is still assumed:
  modes of objects   finite elements (10-node tetrahedra, scikit-fem) on the object's mesh with the real material's E, nu, rho
                     (fem_modes); radiation of each mode = its surface normal velocity integrated over directions (a far-field
                     Rayleigh-type sum, direction-averaged). The solver runs softer bodies for stability; the sound uses the
                     real material.
  damping            Rayleigh, decay rate d_k = (alpha + beta w_k^2) / 2 per material (MATERIALS).
  impacts            Hertz: contact time tau = 2.87 (m*^2 / (R* E*^2 v))^(1/5); the force is a half-sine of that length and of
                     the simulated impulse, so faster impacts are shorter and brighter (hertz_tau, pulse_spectrum).
  floors, tables     thin simply supported plates with analytic bending modes, the plate material's Rayleigh damping plus a
                     support damping, radiating as a baffled plate: p = rho_air / (2 pi r) * volume acceleration (Plate).
  rigid click        the object's own acceleration during the contact, a dipole: p ~ rho_air R^3 / (2 c r) * d(a)/dt (rigid_click).
  room               image sources + ray tracing (pyroomacoustics) to two points at the ears, direct path removed; the direct
                     path keeps the spherical-head model of Audio/binaural.py (Room).
Material and surface values are those of a published simulator's tables (steel ... rubber; hardwood floor ... wooden table);
'board' and 'abs_wall' and the block's contact radius are this project's own assumptions. Not modelled: sliding and rolling
noise, shadowing by furniture, the outer ear."""

# Locate this checkout for standalone invocation (including Python -I).
from pathlib import Path as _Path
import sys as _sys
_sw_root = next(p for p in _Path(__file__).resolve().parents if (p / "String_World/paths.py").is_file())
if str(_sw_root) not in _sys.path:
    _sys.path.insert(0, str(_sw_root))
from String_World import paths as _sw
import hashlib, os
from tempfile import NamedTemporaryFile
from threading import Lock
import numpy as np
CACHE = os.path.join(_sw.OUT, "cache", "physaudio")
RHO_AIR, C_AIR = 1.204, 343.0
DEFAULT_SEED = 2026
_ROOM_LOCK = Lock()

# density kg/m3, Young's modulus Pa, Poisson ratio, Rayleigh alpha 1/s, beta s, restitution on a hard floor
MATERIALS = {
    "steel":    dict(rho=7850, E=200e9, nu=0.29, alpha=5,   beta=3e-8, e=0.75),
    "aluminum": dict(rho=2700, E=70e9,  nu=0.33, alpha=3,   beta=4e-8, e=0.70),
    "glass":    dict(rho=2600, E=62e9,  nu=0.20, alpha=1,   beta=1e-7, e=0.70),
    "ceramic":  dict(rho=2700, E=74e9,  nu=0.19, alpha=6,   beta=1e-7, e=0.60),
    "wood":     dict(rho=750,  E=11e9,  nu=0.25, alpha=60,  beta=2e-6, e=0.50),
    "plastic":  dict(rho=1070, E=1.4e9, nu=0.35, alpha=30,  beta=1e-6, e=0.55),
    "rubber":   dict(rho=1100, E=0.03e9, nu=0.45, alpha=400, beta=3e-5, e=0.80),
}
# plate material, thickness m, support damping 1/s, plate size m
SURFACES = {
    "hardwood_floor": dict(material="wood",    h=0.020, damp=25,  size=(1.2, 0.9)),
    "tile":           dict(material="ceramic", h=0.012, damp=120, size=(0.3, 0.3)),
    "metal_sheet":    dict(material="steel",   h=0.003, damp=6,   size=(1.0, 0.7)),
    "glass_table":    dict(material="glass",   h=0.010, damp=8,   size=(1.0, 0.6)),
    "wood_table":     dict(material="wood",    h=0.025, damp=15,  size=(1.2, 0.8)),
    "board":          dict(material="wood",    h=0.012, damp=25,  size=(0.5, 0.5)),     # assumed: a loose plywood board
    "abs_wall":       dict(material="plastic", h=0.002, damp=0,   size=(0.1, 0.07)),    # assumed: 2 mm box wall
}


def decay(material, w):
    m = MATERIALS[material]; return 0.5 * (m["alpha"] + m["beta"] * w ** 2)


def e_star(m1, m2):
    a, b = MATERIALS[m1], MATERIALS[m2]; return 1.0 / ((1 - a["nu"] ** 2) / a["E"] + (1 - b["nu"] ** 2) / b["E"])


def hertz_tau(m_eff, r_eff, mat1, mat2, v):
    """Contact time (s) of an elastic impact at normal speed v (m/s)."""
    return 2.87 * (m_eff ** 2 / (r_eff * e_star(mat1, mat2) ** 2 * max(v, 1e-3))) ** 0.2


def pulse_spectrum(w, tau):
    """Fourier transform of a unit-area half-sine of length tau starting at t = 0."""
    x = np.asarray(w, dtype=float) * tau
    delta = np.abs(x) - np.pi
    near = np.abs(delta) < 1e-4
    den = np.where(near, 1., np.pi**2 - x**2)
    response = np.pi**2 * (1 + np.exp(-1j*x)) / (2*den)
    if np.any(near):
        # At x = +/- pi the numerator and denominator both vanish. Cancel the
        # common factor analytically to retain the phase and the pi/4 amplitude.
        d = delta[near]
        sign = np.sign(x[near])
        response = np.asarray(response)
        response[near] = (-.5j * sign * np.pi**2 * np.exp(-.5j*sign*d)
                          * np.sinc(d / (2*np.pi)) / (2*np.pi + d))
    return response[()] if response.ndim == 0 else response


def _accel(w, wk, dk, ck, chunk=64):
    """sum_k ck * (-w^2) / (wk^2 - w^2 + 2 i dk w): acceleration response of a modal bank, per unit force."""
    H = np.zeros(len(w), complex)
    for i in range(0, len(wk), chunk):
        s = slice(i, i + chunk); H += ((-w[None] ** 2) / (wk[s, None] ** 2 - w[None] ** 2 + 2j * dk[s, None] * w[None]) * ck[s, None]).sum(0)
    return H


class Plate:
    def __init__(self, surface, size=None, fmax=16000.0):
        s = dict(SURFACES[surface]); mat = MATERIALS[s["material"]]; self.a, self.b = size or s["size"]; self.ms = mat["rho"] * s["h"]
        D = mat["E"] * s["h"] ** 3 / (12 * (1 - mat["nu"] ** 2)); nmax = int(np.sqrt(fmax / (np.pi / 2 * np.sqrt(D / self.ms))) * max(self.a, self.b)) + 2
        mm, nn = np.meshgrid(np.arange(1, nmax), np.arange(1, nmax), indexing="ij"); mm = mm.ravel(); nn = nn.ravel()
        f = np.pi / 2 * np.sqrt(D / self.ms) * ((mm / self.a) ** 2 + (nn / self.b) ** 2)
        keep = (f < fmax) & (mm % 2 == 1) & (nn % 2 == 1)                      # even modes move no net volume: they do not radiate here
        self.mm, self.nn = mm[keep], nn[keep]; self.w = 2 * np.pi * f[keep]; self.d = s["damp"] + decay(s["material"], self.w)
        norm = 2 / np.sqrt(self.ms * self.a * self.b)                          # mass-normalised mode shape amplitude
        self.vol = norm * self.a * self.b * 4 / (self.mm * self.nn * np.pi ** 2); self.norm = norm; self.surface = surface

    def H(self, w, uv):
        """Force at uv (0..1, 0..1) -> pressure at 1 m (Pa per N)."""
        u, v = np.clip(uv, 0.03, 0.97); psi = self.norm * np.sin(self.mm * np.pi * u) * np.sin(self.nn * np.pi * v)
        return RHO_AIR / (2 * np.pi) * _accel(w, self.w, self.d, self.vol * psi)


def fem_modes(p, t, material, n_modes=64, fmax=20000.0, tag=""):
    """Free vibration modes of a tet mesh (p: [nv,3] m, t: [nt,4]). Returns dict(f Hz, d 1/s, phi [nv,3,k] mass-normalised at the
    vertices, rad [k] direction-averaged far-field factor m^2 / sqrt(kg), surf vertex ids, normals). Cached on disk."""
    mat = MATERIALS[material]
    # Separate the deterministic mode basis from older, randomly initialized caches.
    settings = (material, sorted(mat.items()), n_modes, fmax, DEFAULT_SEED, "modes-v3")
    key = hashlib.sha256(np.ascontiguousarray(p).tobytes() + np.ascontiguousarray(t).tobytes()
                         + repr(settings).encode()).hexdigest()[:16]
    path = f"{CACHE}/{tag}_{key}.npz"
    if os.path.exists(path):
        with np.load(path, allow_pickle=False) as cached:
            return dict(cached)
    from skfem import MeshTet, ElementVector, ElementTetP2, Basis, asm, BilinearForm
    from skfem.models.elasticity import linear_elasticity, lame_parameters
    from skfem.helpers import dot
    from scipy.sparse.linalg import eigsh
    m = MeshTet(np.ascontiguousarray(p.T, dtype=float), np.ascontiguousarray(t.T, dtype=np.int64)); ib = Basis(m, ElementVector(ElementTetP2()))
    K = asm(linear_elasticity(*lame_parameters(mat["E"], mat["nu"])), ib)
    M = asm(BilinearForm(lambda u, v, _: mat["rho"] * dot(u, v)), ib)
    size = np.ptp(p, axis=0).max(); cs = np.sqrt(mat["E"] / (2 * (1 + mat["nu"])) / mat["rho"]); sig = -(0.2 * cs / size) ** 2      # well below the first mode
    lam, vec = eigsh(K.tocsc(), k=n_modes + 6, M=M.tocsc(), sigma=sig, which="LM", rng=DEFAULT_SEED)
    o = np.argsort(lam); lam, vec = lam[o][6:], vec[:, o][:, 6:]
    f = np.sqrt(np.maximum(lam, 0)) / (2 * np.pi); keep = f < fmax; f = f[keep]; vec = vec[:, keep]
    phi = np.stack([vec[ib.nodal_dofs[c]] for c in range(3)], 1)              # [nv, 3, k]
    bf = m.boundary_facets(); tri = m.facets[:, bf].T; x = p[tri]; nrm = np.cross(x[:, 1] - x[:, 0], x[:, 2] - x[:, 0]); area = np.linalg.norm(nrm, axis=1) / 2
    nrm /= (2 * area)[:, None]; cen = x.mean(1); inside = p[m.t[:, m.f2t[0, bf]]].mean(0); flip = ((cen - inside) * nrm).sum(1) < 0; nrm[flip] *= -1
    vn = np.einsum("fck,fc->fk", phi[tri].mean(1), nrm) * area[:, None]       # normal volume velocity of each face, per mode
    i = np.arange(48) + 0.5; z = 1 - 2 * i / 48; th = np.pi * (1 + 5 ** 0.5) * i; dirs = np.stack([np.sqrt(1 - z * z) * np.cos(th), np.sqrt(1 - z * z) * np.sin(th), z], 1)
    k = 2 * np.pi * f / C_AIR; ph = np.exp(1j * (cen - cen.mean(0)) @ dirs.T)  # [faces, dirs] at k = 1
    rad = np.array([np.sqrt((np.abs((vn[:, j, None] * ph ** k[j]).sum(0)) ** 2).mean()) for j in range(len(f))]) if len(f) else np.zeros(0)
    vnrm = np.zeros_like(p); np.add.at(vnrm, tri.ravel(), np.repeat(nrm * area[:, None], 3, axis=0)); surf = np.unique(tri); vnrm[surf] /= np.linalg.norm(vnrm[surf], axis=1)[:, None]
    out = dict(f=f, d=decay(material, 2 * np.pi * f), phi=phi, rad=rad, surf=surf, normals=vnrm, p=p)
    os.makedirs(CACHE, exist_ok=True)
    # A second process can read a complete cache entry as soon as it appears.
    with NamedTemporaryFile(dir=CACHE, delete=False) as stream:
        temporary = _Path(stream.name)
        try:
            np.savez(stream, **out)
            stream.close()
            os.replace(temporary, path)
        finally:
            temporary.unlink(missing_ok=True)
    return out


def sphere_mesh(radius):
    from skfem import MeshTet
    m = MeshTet.init_ball(); p = m.p.T.copy(); r = np.linalg.norm(p, axis=1); p *= radius / r.max(); return p, m.t.T.copy()


def box_tets(half, n=5):
    from skfem import MeshTet
    m = MeshTet.init_tensor(*[np.linspace(-h, h, n) for h in half]); return m.p.T.copy(), m.t.T.copy()


class Modal:
    """An object's own ringing. H(w, point, normal): force along -normal at a body-frame point -> pressure at 1 m."""
    def __init__(self, modes): self.m = modes

    def H(self, w, point, normal=None):
        m = self.m
        if not len(m["f"]): return np.zeros(len(w), complex)
        s = m["surf"]; i = s[np.argmin(np.linalg.norm(m["p"][s] - np.asarray(point)[None], axis=1))]; n = m["normals"][i] if normal is None else np.asarray(normal)
        return RHO_AIR / (4 * np.pi) * _accel(w, 2 * np.pi * m["f"], m["d"], m["rad"] * np.abs(m["phi"][i].T @ n))


def rigid_click(w, radius, mass):
    """The body's own acceleration F / m during the contact, radiated as a dipole (direction-averaged)."""
    return RHO_AIR * radius ** 3 / (2 * np.sqrt(3) * C_AIR * mass) * (1j * w)


def impact(J, tau, t_frac, fs, n, transfers):
    """Pressure at 1 m (n samples) of an impact of impulse J (N s), contact time tau, starting t_frac s into the buffer."""
    nfft = 1 << int(np.ceil(np.log2(n))); w = 2 * np.pi * np.fft.rfftfreq(nfft, 1 / fs)
    F = J * pulse_spectrum(w, tau) * np.exp(-1j * w * t_frac); H = sum(tr(w) for tr in transfers)
    return np.fft.irfft(F * H, nfft)[:n] * fs                                  # a continuous spectrum sampled at fs


def drive(force, fs, transfers):
    """Pressure at 1 m for a sampled force signal (N)."""
    n = len(force); nfft = 1 << int(np.ceil(np.log2(n + fs))); w = 2 * np.pi * np.fft.rfftfreq(nfft, 1 / fs)
    return np.fft.irfft(np.fft.rfft(force, nfft) * sum(tr(w) for tr in transfers), nfft)[:n]


class Room:
    """Shoebox room around a listener. World coordinates: listener's feet at `origin` (room coordinates), facing +y, +x to the right.
    reverb(x, p): the room's answer (2 ears, direct path removed) to a source signal x (pressure at 1 m) at world point p."""
    def __init__(self, fs, dims=(6.0, 5.0, 3.0), origin=(2.6, 3.4, 0.0), rt60=0.4, ear=0.0875, head_z=1.4,
                 max_order=12, seed=DEFAULT_SEED):
        import pyroomacoustics as pra
        self.seed = seed
        self.pra = pra; self.fs = fs; self.dims = dims; self.origin = np.array(origin); self.rt60 = rt60; self.max_order = max_order
        self.e_abs, _ = pra.inverse_sabine(rt60, dims); self.ears = np.array([[-ear, 0, head_z], [ear, 0, head_z]]); self._cache = {}

    def rir(self, p):
        # this pyroomacoustics version returns the direct path as 1 / r (checked in validate.py), the convention of ear_filter
        key = tuple(np.round(np.asarray(p) / 0.05).astype(int))
        if key in self._cache: return self._cache[key]
        pra = self.pra; src = np.clip(np.asarray(p, float) + self.origin, 0.03, np.array(self.dims) - 0.03)
        # Pyroomacoustics uses shared NumPy and native generators. Give each 5 cm
        # cache cell a stable stream independent of which other cells were visited.
        with _ROOM_LOCK:
            threads = pra.constants.get("num_threads")
            try:
                if self.seed is not None:
                    pra.constants.set("num_threads", 1)
                    pra.random.seed([self.seed, *(int(v) % (1 << 32) for v in key)])
                room = pra.ShoeBox(self.dims, fs=self.fs, materials=pra.Material(self.e_abs),
                                   max_order=self.max_order, ray_tracing=True, air_absorption=True)
                room.set_ray_tracing(receiver_radius=0.3, n_rays=4000)
                room.add_source(src)
                room.add_microphone_array((self.ears + self.origin).T)
                room.compute_rir()
            finally:
                pra.constants.set("num_threads", threads)
        out = []
        for i in range(2):
            h = np.array(room.rir[i][0]); r = np.linalg.norm(src - (self.ears[i] + self.origin))
            h[: int(round(r / C_AIR * self.fs)) + pra.constants.get("frac_delay_length") // 2 + 41] = 0; out.append(h[pra.constants.get("frac_delay_length") // 2:])
        n = max(len(h) for h in out); res = np.zeros((2, n))
        for i, h in enumerate(out): res[i, : len(h)] = h
        self._cache[key] = res; return res

    def reverb(self, x, p, n=None, on_floor=False):
        """on_floor: x is the half-space radiation of a floor (rho / 2 pi r already holds the floor's mirror image); the room model
        adds that image again for every wall reflection, so the source strength is halved."""
        from scipy.signal import fftconvolve
        h = self.rir(p) * (0.5 if on_floor else 1.0); y = np.stack([fftconvolve(x, h[i]) for i in range(2)]); n = n or len(x)
        if y.shape[1] < n: y = np.pad(y, ((0, 0), (0, n - y.shape[1])))
        return y[:, :n]


def to_rest_frame(X_rest, X_now, p_world):
    """A world point at the time of X_now, in the body's rest frame (rigid fit of the vertices)."""
    c0, c1 = X_rest.mean(0), X_now.mean(0); U, _, Vt = np.linalg.svd((X_now - c1).T @ (X_rest - c0)); R = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    return R.T @ (np.asarray(p_world) - c1) + c0, R
