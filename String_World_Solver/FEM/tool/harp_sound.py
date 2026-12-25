#!/usr/bin/env python
"""The sound of a harp run by simulation of the instrument's body: the solver's recorded bridge forces (audio.f32, every string's
force on its soundboard anchor at 48 kHz) drive a finite-element model of the soundboard coupled to the soundbox's air cavity,
and the sound pressure at a microphone in front of the harp is the radiation of that board and of the sound holes.

  uv run python tool/harp_sound.py output/output/harp_play --out output/demo/harp_play.wav [--mic 1.0] [--report FILE]
  uv run python tool/harp_sound.py output/output/harp_play --wav harp_play.wav --mux clip_silent.mp4 --out clip.mp4

The body (one-way coupled: the strings' end loss, calibrated on the measured decay of a string on the real harp, already holds
the board's absorption, so the board is not fed back into the string module):
  soundboard  the tapered spruce plate of the layout (1.33 m, 50 cm wide at the base to 12 at the shoulder), an orthotropic
              Kirchhoff plate (grain across the board, as a harp's is: E 10.8 GPa across, 0.84 GPa along, G 0.69 GPa, nu 0.37,
              rho 450 kg/m3, Wood Handbook values for Sitka spruce) of thickness --thickness (10 mm at the bass end to 3 mm at
              the treble), with the centre strip that carries the strings (--rib-width, --rib-thickness, hardwood with its
              aluminium bar, rho 800) as a stiff lengthwise band; all edges clamped to the box. Discretised with Morley
              (nonconforming cubic) triangles by scikit-fem; its modes up to --fmax by a shift-invert eigensolve.
  cavity      the air in the soundbox (--volume 0.029 m3, measured on the Camac Atlantide Prestige by Le Carrou et al.) as a
              compliance acting on every board mode through its volume displacement, and the air plug of the five elliptical
              sound holes (--hole-area 0.047 m2, their measured dimensions) as a mass on a spring: the harp's T1 / A0 pair
  calibration three constants that cannot be read off the instrument are set from Le Carrou's measurements of the Camac's body
              (--T1 152.2 Hz, --A0 168.5 Hz, the strings-damped modes; --f-air-over-board, the uncoupled air / board frequency
              ratio of his identified two-degree-of-freedom model; --mass-scale, the board's areal mass against the spruce plate's,
              7.5, chosen so that the model's drive-point mobility at the G2 anchor matches the identified 4.4e-3 m/s/N at T1):
              the plate's moduli are scaled so that its first mode sits at the uncoupled board frequency (which makes the effective
              modulus 40 GPa across the grain: the Camac's board is a carbon laminate), and the cavity's effective compliance and the
              air plug's mass follow in closed form from the pair's sum and product; the measured dampings (2.3 %, 1.4 %) go on the
              pair, --zeta on the other modes
  radiation   the board as a baffled planar radiator (Rayleigh integral: the retarded acceleration of every element, at the
              microphone --mic m in front of the board's centre on its normal) plus the sound holes' volume velocity as a
              monopole at the back of the box; the result is a pressure in pascals, reported as peak and RMS sound level
What is written: the pressure normalised to --peak dBFS as a 16-bit WAV (the physical gain is printed), and with --report a
JSON of the plate's modes, the coupled modes, the calibration and the levels."""
import argparse, json, math, os, subprocess, sys, wave
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RHO_AIR, C_AIR = 1.204, 343.0


def load_forces(run):
    meta = json.load(open(os.path.join(run, "strings_meta.json")))
    ns = meta["n_strings"]; ch = meta["audio"].get("channels", 1); rate = meta["audio"]["rate"]
    a = np.fromfile(os.path.join(run, meta["audio"]["file"]), dtype=np.float32)
    a = a[: (len(a) // (ns * ch)) * ns * ch].reshape(-1, ns, ch)
    F = a[:, :, 0].astype(np.float64)                                  # the force along the soundboard's normal, toward the strings
    F -= np.median(F[: max(1, int(0.05 * rate))], axis=0)              # the static tension
    return meta, rate, F


# ------------------------------------------------------------------------------------------------------------ the plate
class Soundboard:
    """The soundboard's plate model: mesh, orthotropic Kirchhoff stiffness with the tapered thickness and the rib, mass, clamped
    edges, modes. Coordinates: x across the board (m), s along it from the base (m)."""

    def __init__(self, a, layout):
        import skfem
        from skfem import MeshTri, Basis, ElementTriMorley, BilinearForm, LinearForm, asm
        from skfem.helpers import dd
        opt = layout["options"]
        self.L = float(opt["board_len"]); w0, w1 = float(opt["box_width_bottom"]), float(opt["box_width_top"])
        self.width = lambda s: w0 + (w1 - w0) * np.clip(s / self.L, 0.0, 1.0)
        ns, nx = a.mesh_along, a.mesh_across
        S, XI = np.meshgrid(np.linspace(0, self.L, ns + 1), np.linspace(-1, 1, nx + 1), indexing="ij")
        X = XI * self.width(S)[..., None][:, :, 0] / 2.0 if False else XI * (self.width(S) / 2.0)
        P = np.stack([X.ravel(), S.ravel()])                                  # (2, n_vertices): x, s
        idx = np.arange((ns + 1) * (nx + 1)).reshape(ns + 1, nx + 1)
        T = []
        for i in range(ns):
            for j in range(nx):
                a0, a1, b0, b1 = idx[i, j], idx[i, j + 1], idx[i + 1, j], idx[i + 1, j + 1]
                if (i + j) % 2 == 0: T += [(a0, a1, b1), (a0, b1, b0)]
                else: T += [(a0, a1, b0), (a1, b1, b0)]
        self.mesh = MeshTri(P, np.array(T).T)
        self.basis = Basis(self.mesh, ElementTriMorley())
        h0, h1 = a.thickness; rib_w, rib_h = a.rib_width, a.rib_thickness
        E_L, E_R, G, nu_LR, rho = a.spruce_EL, a.spruce_ER, a.spruce_G, a.spruce_nu, a.spruce_rho
        nu_RL = nu_LR * E_R / E_L; den = 1.0 - nu_LR * nu_RL
        E_rib, rho_rib = a.rib_E, a.rib_rho * a.mass_scale; rho = rho * a.mass_scale
        self.rib_scale = 1.0; self.plate_scale = 1.0

        def props(w):
            x, s = w.x[0], w.x[1]
            h = h0 + (h1 - h0) * np.clip(s / self.L, 0.0, 1.0)
            rib = (np.abs(x) < rib_w / 2.0)
            return h, rib

        def stiffness(u, v, w):
            h, rib = props(w)
            Hu, Hv = dd(u), dd(v)                                             # Hessians: [xx, xs; sx, ss]
            # plate: grain across the board (x) -> E_L bends about s... D11 governs curvature in x, D22 in s
            sc = self.plate_scale
            D11 = sc * E_L * h ** 3 / (12 * den); D22 = sc * E_R * h ** 3 / (12 * den); D12 = nu_RL * D11; D66 = sc * G * h ** 3 / 12
            # the rib (the spruce centre bar with its aluminium bar): an isotropic band of its own thickness, scaled with the plate
            Dr = sc * E_rib * rib_h ** 3 / 12
            D11 = np.where(rib, Dr, D11); D22 = np.where(rib, Dr, D22)
            D12 = np.where(rib, 0.3 * Dr, D12); D66 = np.where(rib, Dr * 0.35, D66)
            return (D11 * Hu[0, 0] * Hv[0, 0] + D22 * Hu[1, 1] * Hv[1, 1] + D12 * (Hu[0, 0] * Hv[1, 1] + Hu[1, 1] * Hv[0, 0])
                    + 4 * D66 * Hu[0, 1] * Hv[0, 1])

        def mass(u, v, w):
            h, rib = props(w)
            m = np.where(rib, rho_rib * rib_h, rho * h)
            return m * u * v

        def area(v, w): return 1.0 * v
        self._K = BilinearForm(stiffness); self._M = BilinearForm(mass); self._A = LinearForm(area); self._asm = asm
        self.D = self.basis.get_dofs()                                        # the boundary: every edge is clamped
        self.interior = self.basis.complement_dofs(self.D)
        self.M = asm(self._M, self.basis).tocsc()
        self.area_vec = asm(self._A, self.basis)

    def modes(self, n_modes, fmax):
        from scipy.sparse.linalg import eigsh
        K = self._asm(self._K, self.basis).tocsc()
        I = self.interior
        Ki, Mi = K[I][:, I], self.M[I][:, I]
        vals, vecs = eigsh(Ki, k=n_modes, M=Mi, sigma=0.0, which="LM")
        order = np.argsort(vals); vals, vecs = vals[order], vecs[:, order]
        om = np.sqrt(np.maximum(vals, 0.0)); keep = om / (2 * np.pi) <= fmax
        Phi = np.zeros((self.basis.N, int(keep.sum()))); Phi[I] = vecs[:, keep]
        # mass-normalise (eigsh does, but make sure) and give every mode a positive volume displacement where possible
        for k in range(Phi.shape[1]):
            Phi[:, k] /= math.sqrt(Phi[:, k] @ (self.M @ Phi[:, k]))
            if (self.area_vec @ Phi[:, k]) < 0: Phi[:, k] *= -1
        return om[keep], Phi

    def point_values(self, Phi, pts):
        """Mode values at points (x, s) in the plate: the nearest mesh vertex (Morley vertex dofs are the deflections)."""
        V = self.mesh.p.T; nv = V.shape[0]
        out = np.zeros((len(pts), Phi.shape[1]))
        for k, (x, s) in enumerate(pts):
            j = int(np.argmin((V[:, 0] - x) ** 2 + (V[:, 1] - s) ** 2)); out[k] = Phi[j]
        return out

    def element_field(self, Phi):
        """Per element: centroid (x, s), area, and the mode values (mean of the vertex dofs)."""
        t = self.mesh.t.T; V = self.mesh.p.T; nv = V.shape[0]
        c = V[t].mean(1); d1 = V[t[:, 1]] - V[t[:, 0]]; d2 = V[t[:, 2]] - V[t[:, 0]]
        area = 0.5 * np.abs(d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0])
        phi = Phi[t[:, 0]] + Phi[t[:, 1]] + Phi[t[:, 2]]
        return c, area, phi[: , :] / 3.0 if False else (Phi[t[:, 0]] + Phi[t[:, 1]] + Phi[t[:, 2]]) / 3.0


def coupled_modes(om, Vn, kappa, S_h, m_h):
    """Undamped modes of the board's modal coordinates and the sound-hole plug coupled through the cavity's compliance:
    K = diag(om^2, 0) + kappa v v^T with v = [Vn; S_h] (per unit modal mass; the plug's equation divided by its mass)."""
    n = len(om); v = np.concatenate([Vn, [S_h]])
    Mi = np.concatenate([np.ones(n), [m_h]])                                 # modal masses: 1 for the board modes, m_h for the plug
    K = np.diag(np.concatenate([om ** 2, [0.0]])) + kappa * np.outer(v, v)
    # generalised eigenproblem with diagonal mass
    Msq = 1.0 / np.sqrt(Mi); Kt = (Msq[:, None] * K) * Msq[None, :]
    lam, U = np.linalg.eigh(Kt); Psi = Msq[:, None] * U
    return np.sqrt(np.maximum(lam, 0.0)), Psi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run"); ap.add_argument("--out", required=True); ap.add_argument("--wav", default=None, help="an existing WAV to mux")
    ap.add_argument("--mux", default=None, help="a clip to mux the WAV into (--out is then the clip)")
    ap.add_argument("--layout", default="asset/harp/harp_layout.json")
    ap.add_argument("--mic", type=float, default=1.0, help="m in front of the soundboard's centre, on its normal")
    ap.add_argument("--thickness", type=float, nargs=2, default=[0.010, 0.003], help="m at the bass end and at the treble end")
    ap.add_argument("--rib-width", type=float, default=0.05); ap.add_argument("--rib-thickness", type=float, default=0.02)
    ap.add_argument("--rib-E", type=float, default=12e9); ap.add_argument("--rib-rho", type=float, default=800.0)
    ap.add_argument("--spruce-EL", type=float, default=10.8e9); ap.add_argument("--spruce-ER", type=float, default=0.84e9)
    ap.add_argument("--spruce-G", type=float, default=0.69e9); ap.add_argument("--spruce-nu", type=float, default=0.37); ap.add_argument("--spruce-rho", type=float, default=450.0); ap.add_argument("--mass-scale", type=float, default=7.5, help="scale on the board's areal mass: the T1 mode carries the box's mass too; set so that the model's drive-point mobility at the G2 anchor matches the identified body's")
    ap.add_argument("--volume", type=float, default=0.029, help="m3 of air in the soundbox (measured)")
    ap.add_argument("--hole-area", type=float, default=0.047, help="m2, the five sound holes (measured)")
    ap.add_argument("--hole-depth", type=float, default=0.006, help="m, the shell's thickness at the holes")
    ap.add_argument("--T1", type=float, default=152.2); ap.add_argument("--A0", type=float, default=168.5, help="Hz, the measured coupled modes the model is calibrated to")
    ap.add_argument("--f-air-over-board", type=float, default=166.4 / 162.5, help="ratio of the identified uncoupled air and board frequencies (Le Carrou: 166.4 / 162.5 Hz)")
    ap.add_argument("--zeta-T1", type=float, default=0.023); ap.add_argument("--zeta-A0", type=float, default=0.014); ap.add_argument("--zeta", type=float, default=0.02, help="damping ratio of the other board modes")
    ap.add_argument("--no-calibrate", action="store_true"); ap.add_argument("--rib-scale", type=float, default=1.0, help="starting (or fixed, with --no-calibrate) scale of the rib's lengthwise stiffness")
    ap.add_argument("--fmax", type=float, default=6000.0); ap.add_argument("--n-modes", type=int, default=400)
    ap.add_argument("--mesh-along", type=int, default=90); ap.add_argument("--mesh-across", type=int, default=16)
    ap.add_argument("--peak", type=float, default=-1.0, help="dBFS of the WAV"); ap.add_argument("--report", default=None); ap.add_argument("--raw", default=None, help="write the pressure (Pa) as float32 .npy")
    a = ap.parse_args()
    if a.mux:
        import imageio_ffmpeg
        ff = imageio_ffmpeg.get_ffmpeg_exe()
        subprocess.check_call([ff, "-y", "-loglevel", "error", "-i", a.mux, "-i", a.wav, "-map", "0:v:0", "-map", "1:a:0", "-c:v", "copy", "-c:a", "aac", "-b:a", "192k", "-shortest", a.out])
        print("muxed", a.out); return

    layout = json.load(open(a.layout if os.path.isabs(a.layout) else os.path.join(ROOT, a.layout)))
    meta, rate, F = load_forces(a.run)
    names = [s["name"] for s in meta["strings"]]
    foot = np.array(layout["frame"]["foot"]) / 100.0; b = np.array(layout["board_dir"]); nrm = np.array(layout["board_normal"])
    s_anchor = np.array([(np.array(s["anchor_cm"]) / 100.0 - foot) @ b for s in layout["strings"]])     # along the board (m)
    print("soundboard %.2f m, %d strings anchored at s = %.2f..%.2f m; forces %.1f s at %d Hz" % (float(layout["options"]["board_len"]), len(names), s_anchor.min(), s_anchor.max(), F.shape[0] / rate, rate))

    board = Soundboard(a, layout)
    print("plate mesh: %d vertices, %d triangles, %d Morley dofs (%d clamped)" % (board.mesh.p.shape[1], board.mesh.t.shape[1], board.basis.N, len(board.D)))
    kappa = RHO_AIR * C_AIR ** 2 / a.volume
    S_h = a.hole_area
    a_eq = math.sqrt(S_h / 5 / math.pi)                                   # an equivalent hole radius for the end correction

    def body(rib_scale, neck, n_modes=None, fmax=None):
        board.rib_scale = rib_scale
        om, Phi = board.modes(n_modes or a.n_modes, fmax or a.fmax)
        Vn = board.area_vec @ Phi                                          # volume displacement per unit modal coordinate
        m_h = RHO_AIR * S_h * neck
        Om, Psi = coupled_modes(om, Vn, kappa, S_h, m_h)
        return om, Phi, Vn, m_h, Om, Psi

    def coupled_pair(Om, Psi, Vn):
        # the two coupled modes that pump the cavity most: largest |net volume velocity| among the lowest modes
        v = np.concatenate([Vn, [S_h]]); pump = np.abs(Psi.T @ v) * Om
        cand = np.argsort(Om)[:6]; two = sorted(cand[np.argsort(pump[cand])[::-1][:2]], key=lambda i: Om[i])
        return Om[two] / (2 * np.pi), two

    # calibration, in closed form from Le Carrou's measurements (thesis 4.4: the body's T1 / A0 pair at 152.2 / 168.5 Hz and the
    # identified two-degree-of-freedom matrices, whose uncoupled board and air frequencies are 162.5 and 166.4 Hz):
    #   1. the plate's moduli are scaled so that its first mode sits at the identified board frequency (corrected so that the
    #      pair's product is honoured: f_b f_H = f- f+), as Le Carrou scaled his beam's modulus to the first mode;
    #   2. the cavity's effective compliance (the rigid 29 litres plus the give of the plywood back and hoops the measured
    #      coupling implies) follows from the pair's sum, and the sound holes' air-plug mass from the Helmholtz frequency.
    from scipy.optimize import brentq
    w_m, w_p = 2 * np.pi * a.T1, 2 * np.pi * a.A0
    ratio = a.f_air_over_board                                              # identified uncoupled air / board frequency ratio
    w_b = math.sqrt(w_m * w_p / ratio); w_H = ratio * w_b                    # uncoupled board and Helmholtz frequencies
    c_target = w_m ** 2 + w_p ** 2 - w_b ** 2 - w_H ** 2                     # kappa_eff V1^2
    def first_mode(scale):
        board.rib_scale = scale; board.plate_scale = scale
        om, Phi = board.modes(6, 3000.0); V = board.area_vec @ Phi
        k = int(np.argmax(np.abs(V[:3])))                                    # the first volume-pumping mode (T1)
        return om[k], V[k]
    om1, V1 = first_mode(1.0)
    f_scale = brentq(lambda sc: first_mode(sc)[0] - w_b, 0.05, 20.0, xtol=1e-3) if not a.no_calibrate else 1.0
    om1, V1 = first_mode(f_scale)
    kappa_eff = c_target / V1 ** 2 if c_target > 0 else kappa
    m_h = kappa_eff * S_h ** 2 / w_H ** 2; neck = m_h / (RHO_AIR * S_h)
    kappa = kappa_eff
    om, Phi, Vn, m_h, Om, Psi = body(f_scale, neck)
    f_pair, two = coupled_pair(Om, Psi, Vn)
    f_H = w_H / (2 * np.pi)
    vv = np.concatenate([Vn, [S_h]]); pump = np.abs(Psi.T @ vv)
    print("calibration: plate moduli x %.2f (E across %.1f GPa, along %.2f), uncoupled board mode %.1f Hz (V1 %.3f m3), Helmholtz %.1f Hz with an air-plug mass of %.1f g (neck %.0f mm); "
          "cavity compliance %.1f x the rigid %.0f-litre box's" % (f_scale, f_scale * a.spruce_EL / 1e9, f_scale * a.spruce_ER / 1e9, om1 / (2 * np.pi), V1, f_H, m_h * 1000, neck * 1000, RHO_AIR * C_AIR ** 2 / a.volume / kappa_eff, a.volume * 1000))
    print("coupled T1 %.1f Hz, A0 %.1f Hz (measured %.1f / %.1f)" % (f_pair[0], f_pair[1], a.T1, a.A0))
    print("lowest plate modes (Hz, volume displacement m3 per unit coordinate):", [(round(float(f), 1), round(float(v), 4)) for f, v in zip(om[:6] / (2 * np.pi), Vn[:6])])
    print("lowest coupled modes (Hz, pump):", [(round(float(Om[i] / (2 * np.pi)), 1), round(float(pump[i]), 4)) for i in np.argsort(Om)[:8]])
    print("plate alone: first modes %s Hz; coupled body: %s Hz (%d modes to %.0f Hz)" % (np.round(om[:8] / (2 * np.pi), 1).tolist(), np.round(np.sort(Om)[:8] / (2 * np.pi), 1).tolist(), len(Om), a.fmax))
    rib_scale = f_scale

    # the model's drive-point mobility at the G2 anchor (Le Carrou's measurement point w34) around T1 / A0, against the identified body's
    zeta_chk = np.full(len(Om), a.zeta); zeta_chk[two[0]] = a.zeta_T1; zeta_chk[two[1]] = a.zeta_A0
    iG2 = names.index("G2") if "G2" in names else 12
    psi_g2 = board.point_values(Phi, [(0.0, s_anchor[iG2])])[0] @ Psi[:-1, :]
    fchk = np.linspace(100, 250, 1501); Y = np.zeros(len(fchk))
    for k, fk in enumerate(fchk):
        w = 2 * np.pi * fk; Y[k] = abs(np.sum(1j * w * psi_g2 ** 2 / (Om ** 2 - w * w + 2j * zeta_chk * Om * w)))
    print("drive-point mobility at the G2 anchor: peak %.2e m/s/N at %.1f Hz (identified body: 4.4e-3 at T1, 9.3e-4 at A0); at 152 Hz %.2e, at 168.5 Hz %.2e" % (Y.max(), fchk[int(np.argmax(Y))], Y[np.argmin(abs(fchk - 152.2))], Y[np.argmin(abs(fchk - 168.5))]))
    # damping per coupled mode: the measured values on the T1 / A0 pair, --zeta elsewhere (the plug's own loss is in A0's)
    zeta = np.full(len(Om), a.zeta); zeta[two[0]] = a.zeta_T1; zeta[two[1]] = a.zeta_A0
    # the string forces in the coupled modal basis: f_c(t) = sum_i Psi[n, c] phi_n(anchor_i) F_i(t)
    phi_anchor = board.point_values(Phi, [(0.0, s) for s in s_anchor])     # (n_strings, n_modes)
    G = phi_anchor @ Psi[:-1, :]                                           # (n_strings, n_coupled)
    # radiation geometry: element centroids on the board plane -> 3d (rig frame), the mic 1 m in front of the board's centre
    cen, area, phi_el = board.element_field(Phi)                           # phi_el: (n_el, n_modes)
    X = np.array([1.0, 0, 0])
    el3 = foot[None, :] + cen[:, 1:2] * b[None, :] + cen[:, 0:1] * X[None, :]
    mic = foot + 0.5 * board.L * b + a.mic * nrm
    r_el = np.linalg.norm(el3 - mic[None, :], axis=1)
    delay = np.round(r_el / C_AIR * rate).astype(int); d0 = delay.min()
    psi_el = phi_el @ Psi[:-1, :]                                          # (n_el, n_coupled): board acceleration field per unit Q_ddot
    # the hole monopole: the holes sit on the back of the box, about a box depth behind the board's lower half
    hole3 = foot + 0.4 * board.L * b - 0.25 * nrm; r_h = float(np.linalg.norm(hole3 - mic)); dh = int(round(r_h / C_AIR * rate))
    print("microphone at %s (rig, m), %.2f m from the board's centre; element delays %d..%d samples" % (np.round(mic, 2).tolist(), a.mic, delay.min(), delay.max()))

    from scipy.signal import cont2discrete, lfilter, fftconvolve
    n = F.shape[0]; ntap = delay.max() - d0 + 1
    p = np.zeros(n + ntap + dh + 8)
    kern = np.zeros((len(Om), ntap))
    for c in range(len(Om)):                                               # Rayleigh kernels: rho/(2 pi) sum_e area_e psi_e(c) delta(t - tau_e) / r_e
        np.add.at(kern[c], delay - d0, RHO_AIR / (2 * np.pi) * area * psi_el[:, c] / r_el)
    hole_w = RHO_AIR * S_h * Psi[-1, :] / (4 * np.pi * r_h)                # the plug's acceleration per unit Q_ddot -> monopole pressure
    for c in range(len(Om)):
        w = float(Om[c]); z = float(zeta[c])
        if w < 2 * np.pi * 5.0: continue                                   # a near-rigid-body mode (none expected with clamped edges)
        # the resonator's acceleration response Q_ddot / f_c, bilinear discretisation
        num, den, _ = cont2discrete(([1.0, 0.0, 0.0], [1.0, 2 * z * w, w * w]), 1.0 / rate, method="bilinear")
        q_dd = lfilter(num[0], den, F @ G[:, c])
        p[d0: d0 + n + ntap - 1] += fftconvolve(q_dd, kern[c])
        p[dh: dh + n] += hole_w[c] * q_dd
    p = p[: n]
    rms = math.sqrt(np.mean(p ** 2)); peak = float(np.abs(p).max())
    print("pressure at the microphone: peak %.3f Pa (%.0f dB SPL), RMS %.4f Pa (%.0f dB SPL) over %.1f s" % (peak, 20 * math.log10(peak / 2e-5), rms, 20 * math.log10(rms / 2e-5), n / rate))
    if a.raw: np.save(a.raw, p.astype(np.float32))
    gain = 10 ** (a.peak / 20) / peak
    y = np.clip(p * gain, -1, 1)
    with wave.open(a.out, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate); w.writeframes((y * 32767).astype("<i2").tobytes())
    print("wrote %s: %.2f s, gain %.1f dB re 1 Pa -> full scale" % (a.out, n / rate, 20 * math.log10(gain)))
    if a.report:
        json.dump(dict(plate_modes_hz=(om / (2 * np.pi)).tolist(), coupled_modes_hz=np.sort(Om / (2 * np.pi)).tolist(), T1_A0_hz=f_pair.tolist(),
                       calibration=dict(plate_scale=f_scale, uncoupled_board_hz=om1 / (2 * np.pi), V1=V1, kappa_eff=kappa_eff, cavity_compliance_factor=RHO_AIR * C_AIR ** 2 / a.volume / kappa_eff, plug_mass_kg=m_h, neck_m=neck, helmholtz_hz=f_H),
                       mic_m=mic.tolist(), peak_pa=peak, rms_pa=rms, gain_db=20 * math.log10(gain), options=vars(a)), open(a.report, "w"), indent=1)


if __name__ == "__main__":
    main()
