#!/usr/bin/env python
"""A concert pedal harp (47 strings, C1 to G7) standing on the floor in front of the YAM + Sharpa rig, with the strings of the
Camac Atlantide Prestige in their real materials, and the scene configs that play it.

  uv run python tool/gen_harp.py                       # asset/harp/: harp_frame.obj, harp_strings.json, harp_layout.json, plectrum.obj
                                                       # app/config/: harp_rest.json (strings at rest), harp_pluck.json (a plectrum plucks one string)
  uv run python tool/gen_harp.py --plectrum-dir 0.8,0.6,0 --out-name harp_pluck_angled
  uv run python tool/gen_harp.py --hands               # app/config/harp_play.json: the baked hands of asset/harp/hand_meta.json play it
  (--blender /path/to/blender, or Blender on PATH: the frame is built by tool/blender_harp.py as a smooth, connected body; without
   it harp_frame.obj is the simple frame of this script, which is always written as harp_frame_simple.obj for the IK's checks)

Geometry (rig frame, metres: z up, the robot's table top at z = 0, the robot bases at (+-0.2667, 0), the robot facing +y). A
concert harp is a floor instrument that leans on the seated harpist's shoulder, so it stands on the floor --table-height
(0.75 m) below the table, its soundbox leaning back toward the robot (--board-tilt from vertical) up to the shoulder,
--shoulder-y in front of the bases and between them, the column at the far end, the neck joining them. The string plane is
x = 0: the left hand plays from x < 0 and the right from x > 0, as a harpist's two hands do, at --play-height above the table
(a seated harpist's hands are 0.9 to 1.1 m above the floor; the robot's table is its lap).

The strings are those of the Camac Atlantide Prestige, measured by Le Carrou (thesis, Universite du Maine 2006, Annexe A):
for each of the 47 strings 00G to 7C its frequency, speaking length (7.7 to 154 cm), diameter (0.5 to 2.96 mm), the angle it
makes with the soundboard (44 deg at the treble to 31 at the bass) and its anchor's position along the board (126.3 to 4 cm:
the anchors are 2.0 cm apart at the treble and 3.2 at the bass, 14 to 16.5 mm perpendicular to the strings). The harp comes
out 1.71 m tall (the thesis: 1708 mm), the shoulder 1.27 m above the floor. The table lists the flat position of the pedals
(C-flat major); with the pedals in the natural position (--tuning natural, the default, C major) the first disc of every
string shortens it by a semitone, and the string's fixed upper end is that disc. The angle column is given to the degree;
it is smoothed by a cubic in the anchor position so that neighbouring strings stay parallel (two strings whose listed angles
differ by a degree would come 7 mm closer half-way up).

Strings (real materials; the solver reads them from harp_strings.json, see doc/strings.md):
  G6..G7 (8)   nylon monofilament   rho 1100 kg/m3, E 3.0 GPa, breaking stress 307 MPa (Lynch-Aird & Woodhouse 2024: 1080-1150 kg/m3;
                                    Sligo Harps' Tynex table: 0.0385 lb/in3, 44,600 psi)
  A2..F6 (27)  natural gut          rho 1320 kg/m3 (Lynch-Aird & Woodhouse 2023/2024), E 3.0 GPa (Bell & Firth 1986, the values Le Carrou
                                    uses: 2.5 to 3.4 GPa along the scale); the stress is reported against 350 MPa, the upper end of
                                    the stress the top gut strings of a concert harp run at, "very close to their breaking stress"
                                    (Lynch-Aird & Woodhouse 2024, Fig. 1)
  C1..G2 (12)  steel-core wound     a music-wire core (rho 7850, E 200 GPa, breaking 2.2 GPa) sized for --core-stress (0.9 GPa), wrapped
                                    with copper (8900 kg/m3) over a fibre underlay to the table's outer diameter (wrap packing 0.5);
                                    the core carries the tension and the bending stiffness, the wrap only mass
  Diameters from the table; every string's tension follows from its pitch, length and linear density, T = mu (2 L f)^2: 45 N at the
  top, 75-320 N in the gut, 290-470 N in the wires, 12 kN in all (Camac quotes 12-20 kN for the structure).
  Losses (Cuesta & Valette's air damping as given by Desvages, Bilbao & Ducceschi, ICA 2016, plus the material bending loss of
  Woodhouse): 1/Q = 1/Q_air(f) + 1/Q_bend(f) + 1/Q_end, with Q_air from the air's density and viscosity and the string's radius
  and density, Q_bend = (T0 + EI k^2) / (eta_E EI k^2) with eta_E = 0.04 for nylon (euphonics.org 7.2.2), 0.02 for gut (lower
  internal damping than nylon, Woodhouse & Lynch-Aird 2019; no measured value) and 0.001 for the steel cores, and Q_end (--q-end,
  700) the soundboard and end losses, the one calibrated number: Le Carrou measured the first partial of the Camac's 5th-octave C
  (string 31, 123.5 Hz) decaying at 0.68 s^-1 in the polarisation the soundboard takes energy from (0.15 in the other), and the
  model's C3 decays at 0.67 s^-1 (T60 10.3 s). The time-domain string carries losses 2 sigma0 u_t + 2 sigma1 u_txx (Bilbao);
  sigma0, sigma1 are fitted to that Q(f) over the first eight partials, and the fit's decay times are written next to the targets.
"""
import argparse, json, math, os
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SEMI = {"C": 0, "D": 2, "E": 4, "F": 5, "G": 7, "A": 9, "B": 11}
# Le Carrou 2006, Annexe A.1, Camac Atlantide Prestige: number, note (flat position), f [Hz], speaking length [cm], diameter [mm],
# angle to the soundboard [deg], anchor position along the soundboard [cm], material (00 at the treble, 45 at the bass)
CAMAC = """00 G 2960 7.7 0.5 44 126.3 nylon
0 F 2637 8.4 0.52 44 124.3 nylon
1 E 2489 9.1 0.54 44 122.3 nylon
2 D 2217 10.4 0.56 42 120.3 nylon
3 C 1975 11.2 0.58 42 118.3 nylon
4 B 1865 11.7 0.6 40 116.4 nylon
5 A 1661 12.8 0.62 40 114.2 nylon
6 G 1480 13.8 0.64 40 111.5 nylon
7 F 1319 15.2 0.66 38 109.2 gut
8 E 1245 16.3 0.68 37 106.8 gut
9 D 1109 17.6 0.7 37 104.8 gut
10 C 987.8 19.3 0.72 37 101.8 gut
11 B 932.3 20.9 0.78 36 99.2 gut
12 A 830.6 22.6 0.82 36 96.9 gut
13 G 740.0 24.5 0.9 36 94.4 gut
14 F 659.3 26.5 0.94 36 91.8 gut
15 E 622.3 28.8 0.98 36 89.4 gut
16 D 554.4 31 1.02 36 86.5 gut
17 C 493.9 33.3 1.06 36 83.8 gut
18 B 466.2 36 1.1 36 81.4 gut
19 A 415.3 39 1.16 36 78.8 gut
20 G 370.0 42.4 1.22 35 76.2 gut
21 F 329.6 46 1.24 35 73.5 gut
22 E 311.1 50 1.28 35 70.8 gut
23 D 277.2 54.2 1.32 35 68.2 gut
24 C 246.9 58.8 1.4 35 65.5 gut
25 B 233.1 64.3 1.48 34 62.8 gut
26 A 207.7 70 1.58 32 60 gut
27 G 185.0 76.8 1.68 32 57.2 gut
28 F 164.8 83.8 1.78 32 54.4 gut
29 E 155.6 90.7 1.9 32 51.6 gut
30 D 138.6 97.5 1.96 32 48.8 gut
31 C 123.5 103 2.1 32 45.8 gut
32 B 116.5 108.1 2.2 32 43 gut
33 A 103.8 113.2 2.36 32 40 gut
34 G 92.5 117.2 1.6 31 37 steel
35 F 82.4 121.8 1.74 31 34.2 steel
36 E 77.8 125.4 1.8 31 31.2 steel
37 D 69.3 128.8 1.94 31 28.2 steel
38 C 61.7 132.3 2.04 31 25.2 steel
39 B 58.3 136 2.1 31 22.2 steel
40 A 51.9 138.9 2.2 31 19.2 steel
41 G 46.2 142.8 2.3 31 16.2 steel
42 F 41.2 144.7 2.44 31 13.2 steel
43 E 38.9 148 2.72 31 10.2 steel
44 D 34.6 151.4 2.72 31 7.2 steel
45 C 30.9 154 2.96 31 4 steel"""
MAT = {
    "nylon": dict(rho=1100.0, E=3.0e9, sigma_break=307e6, eta_E=0.04, label="nylon monofilament"),
    "gut": dict(rho=1320.0, E=3.0e9, sigma_break=350e6, eta_E=0.02, label="natural gut"),
    "steel": dict(rho=7850.0, E=200e9, sigma_break=2.2e9, eta_E=0.001, label="steel-core wound (copper)"),
}
RHO_COPPER, WRAP_PACKING = 8900.0, 0.5
RHO_AIR, NU_AIR = 1.225, 1.619e-5     # kg/m3, m2/s (Desvages et al. 2016, Table 1)
MAX_NODES = 256                        # one CUDA block per string in the solver


def camac_table():
    """The table, bass first, with the natural-position names C1..G7 (the flat position's Cb1..Gb7)."""
    rows = [l.split() for l in CAMAC.strip().splitlines()][::-1]
    out = []; octave = 1; prev = None
    for r in rows:
        letter = r[1]
        if prev == "B" and letter == "C": octave += 1
        prev = letter
        out.append(dict(number=r[0], letter=letter, octave=octave, f_flat_table=float(r[2]), L_flat=float(r[3]) / 100, diameter=float(r[4]) * 1e-3,
                        angle_deg=float(r[5]), position=float(r[6]) / 100, material=r[7]))
    return out


def freq(letter, octave):
    return 440.0 * 2.0 ** ((SEMI[letter] + 12 * (octave - 4) - 9) / 12.0)


# ----------------------------------------------------------------------------------------------------------------- losses
def q_air_inv(f, r, rho_s):
    """Cuesta & Valette's air damping (Desvages, Bilbao & Ducceschi 2016, eq. 6): rho_a / rho_s (sqrt2 / (2M) + 1 / (2M^2)),
    M = r / 2 sqrt(omega / nu_a)."""
    M = 0.5 * r * np.sqrt(2 * np.pi * f / NU_AIR)
    return (RHO_AIR / rho_s) * (np.sqrt(2.0) / (2 * M) + 1.0 / (2 * M * M))


def q_bend_inv(f, T0, EI, c, eta_E):
    """Material loss of the bending restoring force: a complex modulus E (1 + i eta_E) on the EI k^2 part of the mode's stiffness
    (Woodhouse, euphonics.org 7.2.2)."""
    k = 2 * np.pi * f / c
    return eta_E * EI * k * k / (T0 + EI * k * k)


def fit_losses(f0, T0, mu, EI, r, rho_s, eta_E, q_end, n_part=8):
    """sigma0, sigma1 of the time-domain string (amplitude decay rate alpha = sigma0 + sigma1 k^2, k = omega / c) fitted in least
    squares to the target alpha = omega / (2 Q(omega)) over the first n_part partials, with sigma0, sigma1 >= 0. The fit is
    weighted by the relative error, the fundamental four times more: the end loss grows in proportion to the frequency, which
    the constant-plus-k^2 form cannot follow, so the fundamental's decay is matched and the upper partials' approximated."""
    c = math.sqrt(T0 / mu)
    n = np.arange(1, n_part + 1)
    f = n * f0
    qinv = q_air_inv(f, r, rho_s) + q_bend_inv(f, T0, EI, c, eta_E) + 1.0 / q_end
    alpha = 2 * np.pi * f * qinv / 2.0
    k2 = (2 * np.pi * f / c) ** 2
    A = np.stack([np.ones_like(k2), k2], 1)
    wgt = 1.0 / alpha; wgt[0] *= 2.0
    s0, s1 = np.linalg.lstsq(A * wgt[:, None], alpha * wgt, rcond=None)[0]
    if s1 < 0: s1, s0 = 0.0, alpha.mean()
    if s0 < 0: s0, s1 = 0.0, float((alpha * k2).sum() / (k2 * k2).sum())
    fit = s0 + s1 * k2
    return float(s0), float(s1), dict(f=f.tolist(), Q=(1.0 / qinv).tolist(), T60_target=(math.log(1000.0) / alpha).tolist(),
                                      T60_fit=(math.log(1000.0) / np.maximum(fit, 1e-9)).tolist(),
                                      Q_air=(1.0 / q_air_inv(f, r, rho_s)).tolist(),
                                      Q_bend=(1.0 / np.maximum(q_bend_inv(f, T0, EI, c, eta_E), 1e-30)).tolist())


# ---------------------------------------------------------------------------------------------------------------- strings
def design_strings(a):
    rows = camac_table()
    semitone = 2.0 ** (1.0 / 12.0)
    out = []
    for row in rows:
        mat = MAT[row["material"]]
        if a.tuning == "natural":
            name = row["letter"] + str(row["octave"]); f = freq(row["letter"], row["octave"]); L = row["L_flat"] / semitone
        else:
            name = row["letter"] + "b" + str(row["octave"]); f = freq(row["letter"], row["octave"]) / semitone; L = row["L_flat"]
        d = row["diameter"]; c = 2 * L * f                      # the transverse wave speed the pitch needs
        if row["material"] != "steel":
            A = math.pi * d * d / 4
            mu = mat["rho"] * A; EA = mat["E"] * A; EI = mat["E"] * math.pi * d ** 4 / 64
            d_core = d; T0 = mu * c * c; stress = T0 / A
        else:
            # core area for the chosen core stress: T = (rho_st A_c + p rho_cu (A_o - A_c)) c^2 = sigma A_c
            A_o = math.pi * d * d / 4; pw = WRAP_PACKING * RHO_COPPER
            A_c = pw * A_o * c * c / (a.core_stress - (mat["rho"] - pw) * c * c)
            d_core = math.sqrt(4 * A_c / math.pi)
            mu = mat["rho"] * A_c + pw * (A_o - A_c); EA = mat["E"] * A_c; EI = mat["E"] * math.pi * d_core ** 4 / 64
            T0 = mu * c * c; stress = T0 / A_c
        r = d / 2
        rho_s = mu / (math.pi * r * r)                           # the effective density the air damping sees
        s0, s1, loss = fit_losses(f, T0, mu, EI, r, rho_s, mat["eta_E"], a.q_end)
        B = math.pi ** 2 * EI / (T0 * L ** 2)                    # inharmonicity coefficient: f_n = n f0 sqrt(1 + B n^2)
        n_nodes = min(MAX_NODES, int(round(L / a.node_spacing)) + 1)
        out.append(dict(name=name, number=row["number"], f0=float(f), length=float(L), material=mat["label"], kind=row["material"],
                        diameter=d, core_diameter=d_core, mu=mu, tension=T0, EA=EA, EI=EI, radius=r, sigma0=s0, sigma1=s1, n=n_nodes,
                        angle_deg=row["angle_deg"], position=row["position"], stress_MPa=stress / 1e6, percent_break=100 * stress / mat["sigma_break"],
                        feel_N_per_mm=4 * T0 / L / 1000, wave_speed=c, longitudinal_speed=math.sqrt(EA / mu), inharmonicity_B=B, loss=loss))
    return out


# --------------------------------------------------------------------------------------------------------------- geometry
def harp_geometry(a, strings):
    """Anchors, string directions, pins (the strings' fixed upper ends) and the pluck points, in the rig frame (metres)."""
    n = len(strings)
    beta = math.radians(a.board_tilt)
    s = np.array([st["position"] for st in strings])
    theta_meas = np.radians([st["angle_deg"] for st in strings])
    theta = np.polyval(np.polyfit(s, theta_meas, 3), s)              # the table's integer degrees, smoothed
    board_dir = np.array([0.0, -math.sin(beta), math.cos(beta)])      # up the soundboard, leaning toward the robot
    floor = -a.table_height
    A0 = np.array([0.0, a.shoulder_y + a.board_len * math.sin(beta), floor + a.base_height])   # the board's bottom edge centre
    anchors = A0[None, :] + s[:, None] * board_dir[None, :]
    alpha = theta - beta                                              # each string's lean toward the column, from vertical
    U = np.stack([np.zeros(n), np.sin(alpha), np.cos(alpha)], 1)
    L = np.array([st["length"] for st in strings])
    pins = anchors + L[:, None] * U
    normal = np.array([0.0, math.cos(beta), math.sin(beta)])          # the soundboard's normal, toward the strings (the pickup)
    h = (a.play_height - anchors[:, 2]) / U[:, 2]                                           # up the string to the playing height
    h = np.maximum(h, a.play_board_min / np.sin(theta))                                       # but at least --play-board-min from the board
    h = np.clip(h, a.play_min * L, a.play_max * L)
    pluck = anchors + h[:, None] * U
    return dict(anchors=anchors, pins=pins, U=U, board_dir=board_dir, normal=normal, beta=beta, alpha=alpha, s=s, A0=A0, floor=floor,
                pluck=pluck, h=h, theta=theta, theta_meas=theta_meas)


def perp_gap(G, i, j, q):
    """Distance from the point q on string i to the line of string j, perpendicular to j."""
    v = q - G["anchors"][j]; u = G["U"][j]
    return float(np.linalg.norm(v - (v @ u) * u))


class Mesh:
    def __init__(self):
        self.V, self.F, self.groups = [], [], []

    def add(self, V, F, name):
        V = np.asarray(V, float); F = np.asarray(F, int)
        if np.einsum("ij,ij->i", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum() < 0: F = F[:, ::-1]   # outward faces
        o = len(self.V)
        self.V += [tuple(map(float, v)) for v in V]
        self.F += [(int(f[0]) + o, int(f[1]) + o, int(f[2]) + o) for f in F]
        self.groups.append((name, o, len(self.V)))

    def write(self, path):
        with open(path, "w") as fh:
            fh.write("# harp frame, metres, rig frame\n")
            for v in self.V: fh.write("v %.6f %.6f %.6f\n" % v)
            gi = 0
            for k, f in enumerate(self.F):
                while gi < len(self.groups) and f[0] >= self.groups[gi][2]: gi += 1
                if k == 0 or (gi < len(self.groups) and self.F[k - 1][0] < self.groups[gi][1] <= f[0]):
                    fh.write("o %s\n" % self.groups[min(gi, len(self.groups) - 1)][0])
                fh.write("f %d %d %d\n" % (f[0] + 1, f[1] + 1, f[2] + 1))


def loft(rings):
    """Closed quad tube through rings of equal size (lists of 3d points), capped at both ends; outward orientation for rings
    ordered counter-clockwise seen from the tube's end."""
    V = np.vstack(rings); m = len(rings[0]); F = []
    for r in range(len(rings) - 1):
        for k in range(m):
            a, b = r * m + k, r * m + (k + 1) % m
            c, d = a + m, b + m
            F += [(a, b, d), (a, d, c)]
    c0 = len(V); V = np.vstack([V, rings[0].mean(0, keepdims=True), rings[-1].mean(0, keepdims=True)])
    for k in range(m):
        F.append((c0, (k + 1) % m, k))
        base = (len(rings) - 1) * m
        F.append((c0 + 1, base + k, base + (k + 1) % m))
    return V, F


def rect_ring(center, e1, e2, h1, h2):
    c = np.asarray(center); return np.array([c - h1 * e1 - h2 * e2, c + h1 * e1 - h2 * e2, c + h1 * e1 + h2 * e2, c - h1 * e1 + h2 * e2])


def poly_ring(center, e1, e2, r, m=8):
    c = np.asarray(center); return np.array([c + r * (math.cos(t) * e1 + math.sin(t) * e2) for t in np.linspace(0, 2 * math.pi, m, endpoint=False)])


def box(lo, hi):
    lo, hi = np.asarray(lo), np.asarray(hi)
    V = np.array([[x, y, z] for z in (lo[2], hi[2]) for y in (lo[1], hi[1]) for x in (lo[0], hi[0])])
    F = [(0, 2, 3), (0, 3, 1), (4, 5, 7), (4, 7, 6), (0, 1, 5), (0, 5, 4), (2, 6, 7), (2, 7, 3), (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5)]
    return V, F


def build_frame(a, strings, G):
    M = Mesh()
    X = np.array([1.0, 0, 0]); Z = np.array([0.0, 0, 1.0])
    anchors, pins, U = G["anchors"], G["pins"], G["U"]
    bd, nrm = G["board_dir"], G["normal"]
    floor = G["floor"]; zb = floor + a.base_height
    # soundbox: a frustum whose front face (the soundboard) holds the anchor line; its bottom rectangle lies on the base, its top is
    # the shoulder; wide and deep at the bottom, narrow at the top, like a pedal harp's
    foot = G["A0"]                                                           # the soundboard's bottom edge centre
    top = foot + a.board_len * bd                                            # the soundboard's top edge centre (the shoulder)
    wb, wt = a.box_width_bottom / 2, a.box_width_top / 2
    db, dt_ = a.box_depth_bottom, a.box_depth_top
    back = np.array([0.0, -1.0, 0.0])
    ring_b = np.array([foot - wb * X, foot + wb * X, foot + wb * X + db * back, foot - wb * X + db * back])
    ring_t = np.array([top - wt * X, top + wt * X, top + wt * X - dt_ * nrm, top - wt * X - dt_ * nrm])
    V, F = loft([ring_b, ring_t]); M.add(V, F, "soundbox")
    # the centre strip of the soundboard (the string rib) as a thin raised band along the anchors
    rib_w = a.rib_width; rib_h = 0.005
    r0 = rect_ring(anchors[0] - 0.03 * bd + 0.5 * rib_h * nrm, X, nrm, rib_w / 2, rib_h / 2)
    r1 = rect_ring(anchors[-1] + 0.03 * bd + 0.5 * rib_h * nrm, X, nrm, rib_w / 2, rib_h / 2)
    V, F = loft([r0, r1]); M.add(V, F, "string_rib")
    # neck: a beam through the strings' upper ends (offset up along each string so the discs sit on its underside), from the
    # shoulder to the column; its polyline is the harmonic curve the measured lengths and angles give
    off = a.neck_height / 2 + 0.004
    C = pins + off * U
    shoulder = top + (a.neck_height / 2 + 0.01) * Z
    column_top = C[0] + np.array([0, a.column_overhang, 0.0])
    P = np.vstack([shoulder, C[::-1], column_top])                            # treble (shoulder) -> bass -> column
    Ps = P.copy()
    for _ in range(3):
        Ps[1:-1] = 0.25 * Ps[:-2] + 0.5 * Ps[1:-1] + 0.25 * Ps[2:]
    rings = []
    for i in range(len(Ps)):
        t = (Ps[min(i + 1, len(Ps) - 1)] - Ps[max(i - 1, 0)]); t /= np.linalg.norm(t)
        n2 = np.cross(t, X); n2 /= np.linalg.norm(n2)
        rings.append(rect_ring(Ps[i], X, n2, a.neck_width / 2, a.neck_height / 2))
    V, F = loft(rings); M.add(V, F, "neck")
    # column: an octagonal tapered column from the base to the neck's bass end, a capital under the neck, a crown above it
    pb = np.array([0.0, column_top[1], zb])
    pt = column_top - np.array([0, 0, a.neck_height / 2])
    axis = pt - pb; axis /= np.linalg.norm(axis)
    n2 = np.cross(axis, X); n2 /= np.linalg.norm(n2)
    V, F = loft([poly_ring(pb, X, n2, a.column_radius), poly_ring(pb + 0.12 * axis, X, n2, a.column_radius), poly_ring(pt - 0.12 * axis, X, n2, a.column_radius * 0.8),
                 poly_ring(pt, X, n2, a.column_radius * 0.8)])
    M.add(V, F, "column")
    cr = a.column_radius * 1.6
    V, F = box([-cr, column_top[1] - cr, pt[2] - 0.10], [cr, column_top[1] + cr, pt[2]]); M.add(V, F, "capital")
    V, F = box([-cr * 0.7, column_top[1] - cr * 0.7, column_top[2] + a.neck_height / 2], [cr * 0.7, column_top[1] + cr * 0.7, column_top[2] + a.neck_height / 2 + 0.05]); M.add(V, F, "crown")
    V, F = box([-cr, column_top[1] - cr, zb], [cr, column_top[1] + cr, zb + 0.10]); M.add(V, F, "column_foot")
    # base (the pedal box) from the column foot to the back of the soundbox, on the floor; seven pedals toward the harpist
    y0 = ring_b[:, 1].min() - 0.03; y1 = column_top[1] + cr + 0.02
    V, F = box([-a.base_width / 2, y0, floor], [a.base_width / 2, y1, zb]); M.add(V, F, "base")
    for k, x in enumerate((-0.17, -0.11, -0.05, 0.05, 0.11, 0.17, 0.23)):
        V, F = box([x - 0.012, y0 - a.pedal_length, floor + 0.03], [x + 0.012, y0 + 0.01, floor + 0.05]); M.add(V, F, "pedal_%d" % k)
    # tuning pins: short cylinders through the neck above every string (cosmetic)
    for i, p in enumerate(pins):
        c = p + (off + a.neck_height / 2 + 0.008) * U[i]
        ring0 = c - 0.04 * X; ring1 = c + 0.04 * X
        side = np.cross(U[i], X)
        circ = lambda cc, u=U[i], sd=side: np.array([cc + 0.003 * (math.cos(t) * u + math.sin(t) * sd) for t in np.linspace(0, 2 * math.pi, 8, endpoint=False)])
        V, F = loft([circ(ring0), circ(ring1)]); M.add(V, F, "pin_%s" % strings[i]["name"])
    height = float(max(Ps[:, 2].max() + a.neck_height / 2, column_top[2] + a.neck_height / 2 + 0.05))
    return M, dict(foot=foot.tolist(), top=top.tolist(), shoulder=shoulder.tolist(), column_top=column_top.tolist(), column_base=pb.tolist(),
                   height=height, height_above_floor=height - floor, floor=floor, base_y=[float(y0), float(y1)],
                   box_at_table=[float(v) for v in box_section(a, G, foot, top, 0.0)],
                   groups={n: [o, e] for n, o, e in M.groups})                  # vertex ranges of the parts (the IK's clearance check)


def box_section(a, G, foot, top, z):
    """The soundbox's y extent (back face, soundboard) where it crosses the height z (for the table slab of the render)."""
    t = (z - foot[2]) / (top[2] - foot[2])
    y_front = foot[1] + t * (top[1] - foot[1])
    y_back = (foot[1] - a.box_depth_bottom) + t * ((top[1] - a.box_depth_top * G["normal"][1]) - (foot[1] - a.box_depth_bottom))
    return y_back, y_front


def icosphere_obj(path, radius, subdiv=2):
    import trimesh
    m = trimesh.creation.icosphere(subdivisions=subdiv, radius=radius)
    with open(path, "w") as fh:
        fh.write("# plectrum sphere, radius %.4f m\n" % radius)
        for v in m.vertices: fh.write("v %.6f %.6f %.6f\n" % tuple(v))
        for f in m.faces: fh.write("f %d %d %d\n" % (f[0] + 1, f[1] + 1, f[2] + 1))
    return len(m.vertices), len(m.faces)


# ---------------------------------------------------------------------------------------------------------------- configs
def solver_block(a, frames, name, extra_colliders, strings_colliders, restart=None):
    cfg = {
        "simulation": {"dt": a.dt, "frames": frames, "gravity": [0, 0, -9.81], "output_dir": "output/%s" % name,
                       "save_bgeo": False, "save_npy": True, "save_every": a.save_every, "checkpoint_every": a.checkpoint_every},
        "contact": {"enable": False},
        "colliders": [{"name": "harp_frame", "type": "tri", "file": "harp/harp_frame.obj", "thickness": 0.0, "friction": 0.5}] + extra_colliders,
        "strings": {"file": "harp/harp_strings.json", "colliders": strings_colliders, "node_spacing": a.node_spacing, "courant": a.courant,
                    "contact": {"stiffness": a.k_contact, "damping_ratio": a.contact_damping, "friction": a.mu_pluck, "offset": a.contact_offset,
                                "eps_v": 1e-3, "every": a.contact_every},
                    "audio": {"rate": a.audio_rate, "file": "audio.f32"}, "margin": 0.02, "group_nodes": 6, "candidate_cap": 2048},
        "logging": {"level": "info", "stats_csv": "stats.csv", "timing": True},
    }
    if restart: cfg["simulation"]["restart"] = restart
    return cfg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--asset", default="harp"); ap.add_argument("--out-name", default=None, help="config name of the pluck test (default harp_pluck)")
    # strings
    ap.add_argument("--tuning", default="natural", choices=["natural", "flat"], help="pedal position: natural (C major, the table's lengths shortened a semitone by the first disc) or flat (the table as measured)")
    ap.add_argument("--core-stress", type=float, default=0.9e9, help="tensile stress of the wound strings' steel cores (Pa): 41%% of music wire's breaking stress")
    ap.add_argument("--q-end", type=float, default=700.0, help="constant Q of the soundboard / end losses (see the header)")
    # placement and frame
    ap.add_argument("--table-height", type=float, default=0.75, help="the robot's table top above the floor the harp stands on (m)")
    ap.add_argument("--shoulder-y", type=float, default=0.10, help="y of the shoulder (the soundboard's top edge) in front of the robot's bases (m)")
    ap.add_argument("--board-tilt", type=float, default=28.0, help="soundboard lean toward the robot, deg from vertical (the longest string then leans 3 deg toward the column, the shortest 16)")
    ap.add_argument("--board-len", type=float, default=1.33, help="soundboard length from the base to the shoulder (m); the anchors run from 0.04 to 1.263")
    ap.add_argument("--base-height", type=float, default=0.10, help="the base (pedal box) the soundbox stands on")
    ap.add_argument("--play-height", type=float, default=0.28, help="height above the table of the pluck points (m), clamped to --play-min..--play-max of each string's length from the soundboard")
    ap.add_argument("--play-min", type=float, default=0.25); ap.add_argument("--play-max", type=float, default=0.8)
    ap.add_argument("--play-board-min", type=float, default=0.14, help="m: a pluck point is at least this far from the soundboard's plane (moved up its string if the playing height would put it closer), because the hand, palm toward the harpist, is 14-16 cm deep; without it the 5th-octave strings, plucked 8-12 cm from the board, forced the IK to tilt the hand 20-32 deg off its finger direction")
    ap.add_argument("--box-width-bottom", type=float, default=0.50); ap.add_argument("--box-width-top", type=float, default=0.12)
    ap.add_argument("--box-depth-bottom", type=float, default=0.40); ap.add_argument("--box-depth-top", type=float, default=0.12)
    ap.add_argument("--rib-width", type=float, default=0.05)
    ap.add_argument("--neck-width", type=float, default=0.055); ap.add_argument("--neck-height", type=float, default=0.12)
    ap.add_argument("--column-radius", type=float, default=0.045); ap.add_argument("--column-overhang", type=float, default=0.08, help="the column axis this far beyond the bass string's upper end")
    ap.add_argument("--base-width", type=float, default=0.44); ap.add_argument("--pedal-length", type=float, default=0.12)
    ap.add_argument("--blender", default=None, help="the Blender executable (default: $BLENDER or 'blender' on PATH) that builds the smooth frame, tool/blender_harp.py")
    ap.add_argument("--no-blender", action="store_true", help="use the simple frame as harp_frame.obj")
    # solver
    ap.add_argument("--dt", type=float, default=0.002); ap.add_argument("--save-every", type=int, default=1); ap.add_argument("--checkpoint-every", type=int, default=250)
    ap.add_argument("--node-spacing", type=float, default=0.003, help="m; a string gets at most %d nodes, so the long wires are coarser" % MAX_NODES); ap.add_argument("--courant", type=float, default=0.5)
    ap.add_argument("--k-contact", type=float, default=2e4); ap.add_argument("--contact-damping", type=float, default=0.3); ap.add_argument("--contact-offset", type=float, default=0.0005)
    ap.add_argument("--contact-every", type=int, default=4); ap.add_argument("--mu-pluck", type=float, default=0.3, help="friction between the strings and the colliders")
    ap.add_argument("--audio-rate", type=int, default=48000)
    # the plectrum test
    ap.add_argument("--pluck", default="A4", help="string the plectrum plucks"); ap.add_argument("--plectrum-radius", type=float, default=0.008)
    ap.add_argument("--plectrum-speed", type=float, default=0.3, help="m/s along --plectrum-dir"); ap.add_argument("--plectrum-from", type=float, default=0.025, help="m before the plane")
    ap.add_argument("--plectrum-dir", default="1,0,0", help="direction of the plectrum's travel: x (through the plane), w (across the string, in the plane, toward the soundboard), u (along the string), e.g. '0.8,0.6,0'")
    ap.add_argument("--rest-seconds", type=float, default=1.0); ap.add_argument("--ring-seconds", type=float, default=3.0)
    # the playing config
    ap.add_argument("--hands", action="store_true", help="also write app/config/<play-name>.json: the baked hands of asset/<asset>/hand_meta.json play the harp")
    ap.add_argument("--play-name", default="harp_play"); ap.add_argument("--substeps", type=int, default=10, help="solver steps per recorded frame (= 0.02 / dt)")
    ap.add_argument("--start-frame", type=int, default=-1); ap.add_argument("--end-frame", type=int, default=-1)
    ap.add_argument("--play-save-every", type=int, default=10)
    a = ap.parse_args()

    strings = design_strings(a)
    G = harp_geometry(a, strings)
    asset_dir = os.path.join(ROOT, "asset", a.asset); os.makedirs(asset_dir, exist_ok=True)
    M, frame = build_frame(a, strings, G)
    M.write(os.path.join(asset_dir, "harp_frame_simple.obj"))        # the convex-part frame: the IK's clearance check (it contains the Blender body)
    nv, nf = icosphere_obj(os.path.join(asset_dir, "plectrum.obj"), a.plectrum_radius)
    names = [st["name"] for st in strings]

    # the solver's string file (metres, rig frame) and the layout (cm, for the IK and the renderer)
    sol = []
    for st, p0, p1 in zip(strings, G["anchors"], G["pins"]):
        sol.append({k: st[k] for k in ("name", "f0", "tension", "mu", "EA", "EI", "radius", "sigma0", "sigma1", "n")} |
                   {"p0": p0.tolist(), "p1": p1.tolist(), "pickup": G["normal"].tolist(), "material": st["material"], "diameter": st["diameter"]})
    json.dump({"_comment": "strings of the concert harp (tool/gen_harp.py, the Camac Atlantide Prestige's strings after Le Carrou 2006): ends in metres "
                           "(p0 soundboard, p1 the disc / nut at the neck), tension N, mu kg/m, EA N, EI N m^2, radius m, losses sigma0 1/s and "
                           "sigma1 m^2/s (Bilbao's stiff string), n nodes, pickup = the soundboard normal",
               "strings": sol}, open(os.path.join(asset_dir, "harp_strings.json"), "w"), indent=1)
    gaps = []
    for i in range(len(strings)):
        g = [perp_gap(G, i, j, G["pluck"][i]) * 1e3 for j in (i - 1, i + 1) if 0 <= j < len(strings)]
        gaps.append(min(g))
    layout = {"units": "cm, rig frame (z up, the robot's table top z = 0, the robot bases at x = +-26.67, y = 0; the harp stands on the floor at z = floor_cm)",
              "string_plane": "x = 0", "floor_cm": G["floor"] * 100, "table_height_cm": a.table_height * 100, "play_height_cm": a.play_height * 100,
              "frame": {k: (np.asarray(v) * 100).tolist() if isinstance(v, list) else v if isinstance(v, dict) else v * 100 for k, v in frame.items()},
              "string_dir": G["U"].mean(0).tolist(), "board_dir": G["board_dir"].tolist(), "board_normal": G["normal"].tolist(),
              "strings": [dict(name=st["name"], camac_number=st["number"], f0=st["f0"], length_cm=st["length"] * 100, anchor_cm=(p0 * 100).tolist(), pin_cm=(p1 * 100).tolist(),
                               dir=u.tolist(), pluck_cm=(q * 100).tolist(), pluck_frac=float(h / st["length"]), neighbour_gap_mm=gp,
                               material=st["material"], diameter_mm=st["diameter"] * 1e3, core_mm=st["core_diameter"] * 1e3, tension_N=st["tension"], mu_kg_per_m=st["mu"],
                               EA_N=st["EA"], EI_Nm2=st["EI"], n_nodes=st["n"], stress_MPa=st["stress_MPa"], percent_break=st["percent_break"], feel_N_per_mm=st["feel_N_per_mm"],
                               wave_speed=st["wave_speed"], longitudinal_speed=st["longitudinal_speed"], inharmonicity_B=st["inharmonicity_B"],
                               sigma0=st["sigma0"], sigma1=st["sigma1"], loss=st["loss"], angle_to_board_deg=float(np.degrees(th)), angle_table_deg=st["angle_deg"])
                          for st, p0, p1, u, q, h, gp, th in zip(strings, G["anchors"], G["pins"], G["U"], G["pluck"], G["h"], gaps, G["theta"])],
              "options": vars(a)}
    json.dump(layout, open(os.path.join(asset_dir, "harp_layout.json"), "w"), indent=1)

    # the frame the solver and the renderer use: Blender's smooth, connected body (tool/blender_harp.py) when Blender is at hand,
    # else the simple frame
    import shutil, subprocess
    blender = a.blender or os.environ.get("BLENDER") or shutil.which("blender")
    frame_path = os.path.join(asset_dir, "harp_frame.obj")
    if blender and not a.no_blender:
        cmd = [blender, "-b", "--python", os.path.join(ROOT, "tool", "blender_harp.py"), "--", "--layout", os.path.join(asset_dir, "harp_layout.json"), "--out", frame_path]
        out = subprocess.run(cmd, capture_output=True, text=True)
        line = [l for l in out.stdout.splitlines() if l.startswith("blender harp")]
        if out.returncode != 0 or not line: raise SystemExit("Blender failed:\n" + out.stdout[-2000:] + out.stderr[-2000:])
        print(line[0])
    else:
        shutil.copyfile(os.path.join(asset_dir, "harp_frame_simple.obj"), frame_path)
        print("no Blender (give --blender or put it on PATH): harp_frame.obj is the simple frame")

    # configs: the harp at rest, and the plectrum pluck of one string
    cfg_dir = os.path.join(ROOT, "app", "config")
    n_rest = int(round(a.rest_seconds / a.dt))
    json.dump(solver_block(a, n_rest, "harp_rest", [], []), open(os.path.join(cfg_dir, "harp_rest.json"), "w"), indent=1)
    k = names.index(a.pluck)
    P = G["pluck"][k]
    u = G["U"][k]; w = np.cross(np.array([1.0, 0, 0]), u); w /= np.linalg.norm(w)      # across the string in the plane, toward the soundboard
    cx, cw, cu = [float(v) for v in a.plectrum_dir.split(",")]
    d = cx * np.array([1.0, 0, 0]) + cw * w + cu * u; d /= np.linalg.norm(d)
    travel = 2 * a.plectrum_from / max(d[0], 0.2)
    t_move = travel / a.plectrum_speed
    start_frame = int(round(0.1 / a.dt)); end_frame = start_frame + int(round(t_move / a.dt))
    frames = end_frame + int(round(a.ring_seconds / a.dt))
    start = P - 0.5 * travel * d
    plectrum = {"name": "plectrum", "type": "tri", "file": "harp/plectrum.obj", "thickness": 0.0, "friction": a.mu_pluck,
                "translation": [float(v) for v in start],
                "motion": {"type": "translation", "velocity": [float(v) for v in a.plectrum_speed * d], "start_frame": start_frame, "end_frame": end_frame}}
    name = a.out_name or "harp_pluck"
    cfg = solver_block(a, frames, name, [plectrum], ["plectrum"])
    cfg["_pluck"] = {"string": a.pluck, "point_m": P.tolist(), "start_frame": start_frame, "end_frame": end_frame, "plectrum_radius": a.plectrum_radius,
                     "direction": d.tolist(), "speed": a.plectrum_speed}
    json.dump(cfg, open(os.path.join(cfg_dir, name + ".json"), "w"), indent=1)

    # the playing config: the baked hands (tool/bake_hand_motion.py --out asset/harp) as keyframed colliders the strings feel
    if a.hands:
        meta = json.load(open(os.path.join(asset_dir, "hand_meta.json"))); first = int(meta["first"]); last = int(meta["last"])
        start = first if a.start_frame < 0 else a.start_frame; end = last if a.end_frame < 0 else a.end_frame
        assert first <= start < end <= last, "the bake covers frames %d..%d" % (first, last)
        n = a.substeps; frames = (end - start) * n
        hands = []
        for side in ("left", "right"):
            kf = np.load(os.path.join(asset_dir, "hand_%s_kf.npy" % side))[start - first: end - first + 1]
            fn = "%s_hand_%s" % (a.play_name, side)
            np.save(os.path.join(asset_dir, fn + "_kf.npy"), kf.astype(np.float32))
            hands.append({"name": "hand_%s" % side, "type": "tri", "file": "%s/hand_%s.obj" % (a.asset, side), "thickness": 0.0, "friction": a.mu_pluck,
                          "motion": {"type": "keyframes", "file": "%s/%s_kf.npy" % (a.asset, fn), "substeps": n}})
        cfg = solver_block(a, frames, a.play_name, hands, ["hand_left", "hand_right"])
        cfg["simulation"]["save_every"] = a.play_save_every
        json.dump(cfg, open(os.path.join(cfg_dir, a.play_name + ".json"), "w"), indent=1)
        sim = dict(asset=a.asset, motion=meta["motion"], start=start, end=end, preroll=0, substeps=n, save_every=a.play_save_every, dt=a.dt,
                   phases=meta.get("phases", {}), options=vars(a))
        json.dump(sim, open(os.path.join(asset_dir, a.play_name + "_sim.json"), "w"), indent=1)
        print("playing config %s: recording frames %d..%d, %d steps of %g s, hands %s" % (a.play_name, start, end, frames, a.dt, [h["file"] for h in hands]))

    # report
    print("harp: %d strings, %.2f m above the floor (%.2f above the table), shoulder at y %.2f z %.2f, column at y %.2f, base y %.2f..%.2f (floor z %.2f); "
          "the soundbox crosses the table plane at y %.2f..%.2f; frame %d vertices / %d triangles, plectrum %d/%d" %
          (len(strings), frame["height_above_floor"], frame["height"], frame["top"][1], frame["top"][2], frame["column_top"][1], frame["base_y"][0], frame["base_y"][1],
           G["floor"], frame["box_at_table"][0], frame["box_at_table"][1], len(M.V), len(M.F), nv, nf))
    print("%-3s %7s %6s  %-26s %5s %5s %6s %7s %7s %5s %6s %6s %8s %8s %7s %7s %4s %5s %6s" %
          ("", "f0 Hz", "L cm", "material", "d mm", "core", "T N", "mu g/m", "stress", "%BS", "feel", "c m/s", "T60 f0", "T60 8f0", "sig0", "sig1", "n", "gap", "pluck"))
    for st, gp, h, q in zip(strings, gaps, G["h"], G["pluck"]):
        lo = st["loss"]
        print("%-3s %7.1f %6.1f  %-26s %5.2f %5.2f %6.1f %7.2f %7.1f %5.1f %6.2f %6.0f %8.2f %8.2f %7.3f %7.1e %4d %5.1f %6.2f" %
              (st["name"], st["f0"], st["length"] * 100, st["material"], st["diameter"] * 1e3, st["core_diameter"] * 1e3, st["tension"], st["mu"] * 1e3, st["stress_MPa"],
               st["percent_break"], st["feel_N_per_mm"], st["wave_speed"], lo["T60_fit"][0], lo["T60_fit"][7], st["sigma0"], st["sigma1"], st["n"], gp, h / st["length"]))
    print("total tension %.0f N; pluck points y %.1f..%.1f cm, z %.1f..%.1f cm (C3..C5: y %.1f..%.1f); smallest neighbour gap at a pluck point %.1f mm (%s); "
          "pluck test: %s at %s m, plectrum frames %d..%d, %d steps" %
          (sum(s["tension"] for s in strings), G["pluck"][:, 1].min() * 100, G["pluck"][:, 1].max() * 100, G["pluck"][:, 2].min() * 100, G["pluck"][:, 2].max() * 100,
           G["pluck"][names.index("C5"), 1] * 100, G["pluck"][names.index("C3"), 1] * 100, min(gaps), names[int(np.argmin(gaps))],
           a.pluck, np.round(P, 3).tolist(), start_frame, end_frame, frames))


if __name__ == "__main__":
    main()
