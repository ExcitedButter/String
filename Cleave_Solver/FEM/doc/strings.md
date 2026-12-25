# Vibrating strings (the harp)

`src/strings/`, configured by the `"strings"` block of a scene (doc §4 below), built by `tool/gen_harp.py`.
A string is a one-dimensional body with its own explicit, fine-stepped integrator inside every solver step.
It exists because the audible vibration of a harp string (130 to 1050 Hz here, partials to 10 kHz) is far
above what the contact solver's 2 ms backward-Euler step can carry: that integrator damps anything above
about 80 Hz within a few steps, and 2 ms is above the Nyquist limit of every string. The strings touch only
the keyframed colliders the config names (the hands), never a free vertex of the solver, so the contact
stage never sees them and a scene of colliders and strings alone has no linear system at all
(`Stepper::step` takes the shortcut for `n_free == 0`).

## 1. Model

A string of speaking length $L$, linear density $\mu$, tension $T_0$, axial stiffness $EA$, bending
stiffness $EI$ and radius $r$ is a chain of $n$ nodes $\mathbf{x}_i$ with stretched spacing $h_s = L/(n-1)$
and unstretched spacing $h_0 = h_s / (1 + T_0/EA)$. Both ends are fixed (the soundboard anchor $\mathbf{p}_0$
and the neck pin $\mathbf{p}_1$). The force on an interior node is

$$
\mathbf{f}_i = \underbrace{EA\Big(\tfrac{|\mathbf{d}_i|}{h_0}-1\Big)\hat{\mathbf{d}}_i - EA\Big(\tfrac{|\mathbf{d}_{i-1}|}{h_0}-1\Big)\hat{\mathbf{d}}_{i-1}}_{\text{stretching}}
\;-\; \underbrace{\tfrac{EI}{h_s^3}\,(\mathbf{x}_{i-2}-4\mathbf{x}_{i-1}+6\mathbf{x}_i-4\mathbf{x}_{i+1}+\mathbf{x}_{i+2})}_{\text{bending}}
\;+\; m\Big(-2\sigma_0\mathbf{v}_i + \tfrac{2\sigma_1}{h_s^2}(\mathbf{v}_{i-1}-2\mathbf{v}_i+\mathbf{v}_{i+1})\Big)
\;+\; m\mathbf{g} + \mathbf{f}^c_i ,
$$

with $\mathbf{d}_i = \mathbf{x}_{i+1}-\mathbf{x}_i$ and $m = \mu h_s$. The stretching term is the
geometrically exact axial force: on the straight tuned string it is $T_0$ (which carries the transverse
waves at $c = \sqrt{T_0/\mu}$), it carries the longitudinal waves at $\sqrt{EA/\mu}$, and it holds the
tension modulation of a large pluck (the pitch glide, the "phantom partials" of harps). The bending term is
Euler-Bernoulli with simply supported ends (the ghost node mirrors the end node), the source of the
inharmonicity $f_k = k f_0 \sqrt{1 + B k^2}$, $B = \pi^2 EI / (T_0 L^2)$. The two loss terms are Bilbao's
($2\sigma_0 u_t + 2\sigma_1 u_{txx}$): a mode of wavenumber $k$ decays in amplitude at
$\alpha = \sigma_0 + \sigma_1 k^2$. The generator fits $\sigma_0, \sigma_1$ per string to the loss model of
§3. Gravity is kept for completeness (a 30 N string sags 20 µm).

Time integration is symplectic Euler at the fine step $\delta t$: $\mathbf{v} \mathrel{+}= \delta t\,\mathbf{f}/m$,
$\mathbf{x} \mathrel{+}= \delta t\,\mathbf{v}$. The stable step is the smallest of the longitudinal
Courant limit $h_s / \sqrt{EA/\mu}$ (the binding one: 1.7 to 3.8 µs for these strings), the bending limit
$h_s^2 / (2\sqrt{EI/\mu})$, the $\sigma_1$ diffusion limit $h_s^2/(4\sigma_1)$ and the contact spring's
$2\sqrt{m/k_c}/\text{every}$ (the penalty force is held over `contact.every` fine steps); the fine step is
`courant` (0.5) times that, rounded so that one solver step holds a whole number of audio samples
(96 at 48 kHz), 1000 to 2200 fine steps per 2 ms solver step for the harp. One CUDA block per string, one
thread per node (at most 256: the concert harp's 1.45 m wires get 5.7 mm nodes, the rest 3 mm), the
nodes in shared memory, two barriers per fine step. The transverse waves run at a Courant number of 0.05
to 0.2 in this scheme, so their numerical dispersion is negligible: the measured fundamental of the
plucked gut A4 (36.8 cm, 146 N) is 440.04 Hz (+0.1 cents), its partials 880.0 and 1320.7 Hz (stretched
by $B$ as they should be), and the first longitudinal mode at 2094 Hz, which is
$\sqrt{(EA + T_0)/\mu}\,/\,2L$ of the prestressed string (2049 Hz without the $T_0$).

## 2. Contact with the colliders

The colliders move linearly over the solver step from $\mathbf{x}^t$ to the step's targets; at fine step
$k$ of $K$ their vertices are at the fraction $(k+1)/K$. Broad phase once per solver step: the nodes are
grouped by `group_nodes` (6), each group's box (grown by `margin`, 2 cm) is tested against the swept box
of every collider triangle (one thread per triangle, 30k triangles for two hands), and the overlapping
triangles are appended to the group's candidate list with their swept bounding sphere. A list that
overflows its capacity grows it and the broad phase runs again, so the lists are always complete.
Narrow phase every `contact.every` (4) fine steps: all (node, candidate) pairs of the string are spread
over the block's threads; a pair is first rejected by the node's distance to the candidate's bounding
sphere (nearly all of them: the group boxes are centimetres, the contact radius is a millimetre), the rest
compute the closest point on the triangle, and an atomic minimum on an ordered key (distance bits above the
triangle index) leaves every node its nearest candidate, independent of the list order. The node's own
thread then evaluates the force against that triangle: a penalty $f_n = k_c\,(r_{\text{eff}} - d) - c\,v_n$
along the direction from the surface point to the node, within the contact radius
$r_{\text{eff}} = r + \text{offset}$ ($k_c$ 2e4 N/m: a 4 N pluck sinks 0.2 mm; $c$ a fraction
`damping_ratio` of critical for the node mass), and regularised Coulomb friction
$\mathbf{f}_t = -\mu_f f_n \mathbf{v}_t / \sqrt{|\mathbf{v}_t|^2 + \epsilon_v^2}$ against the collider
surface's velocity. No face normal decides an inside or outside: the hand colliders are unions of
overlapping link meshes whose inner faces lie about that, and with the penalty worth 16 N at full depth
against string forces of a few newtons a node never tunnels (a first version that pushed "inside" nodes
out along the nearest face's normal pulled whole strings into the fingers through those inner faces).

## 3. The strings' data (what `tool/gen_harp.py` writes)

The strings are those of a measured concert pedal harp, the Camac Atlantide Prestige of Le Carrou's thesis
(*Vibro-acoustique de la harpe de concert*, Université du Maine, 2006, Annexe A): for each of the 47 strings
00G to 7C its frequency, speaking length (7.7 to 154 cm), diameter (0.5 to 2.96 mm), the angle it makes with
the soundboard (44° at the treble to 31° at the bass) and its anchor's position along the board (126.3 to
4 cm). The table is the pedals' flat position; the generator's default is the natural position (C major),
where the first disc shortens every string by a semitone, so the speaking lengths are the table's divided by
$2^{1/12}$ and the string's fixed upper end is the disc. Materials, all from published data:

- G6 to G7 (8 strings): nylon monofilament, $\rho$ 1100 kg/m³, $E$ 3.0 GPa, breaking stress 307 MPa
  (Lynch-Aird & Woodhouse, *The sound of a harp string*, 2024: 1080 to 1150 kg/m³; Sligo Harps' string-design
  table: Tynex 0.0385 lb/in³, 44,600 psi).
- A2 to F6 (27 strings): natural gut, $\rho$ 1320 kg/m³ (Lynch-Aird & Woodhouse 2023, 2024), $E$ 3.0 GPa
  (Bell & Firth's values as used by Le Carrou: 2.5 to 3.4 GPa along the scale); the stress is reported against
  350 MPa, the upper end of the range the top gut strings of a concert harp run at, "very close to their
  breaking stress" (Lynch-Aird & Woodhouse 2024, Fig. 1).
- C1 to G2 (12 strings): steel-core wound wires: a music-wire core ($\rho$ 7850, $E$ 200 GPa, breaking
  2.2 GPa) sized for a core stress of 0.9 GPa, wrapped with copper over a fibre underlay to the table's outer
  diameter (packing 0.5); the core carries the tension and the bending stiffness, the wrap only mass.

Every tension follows from the pitch, the length and the linear density, $T_0 = \mu (2Lf)^2$: 45 N at the top,
73 to 320 N in the gut, 290 to 510 N in the wires, 9.9 kN in all (Camac quotes 12 to 20 kN for the
structure); the feel $4T_0/L$ runs 0.8 to 2.5 N/mm, the range Lynch-Aird & Woodhouse plot for pedal harps.

Losses: $1/Q(f) = 1/Q_{\text{air}} + 1/Q_{\text{bend}} + 1/Q_{\text{end}}$ with the air damping of
Cuesta & Valette as given by Desvages, Bilbao & Ducceschi (ICA 2016, eq. 6),
$Q_{\text{air}}^{-1} = \frac{\rho_a}{\rho_s}\big(\frac{\sqrt 2}{2M} + \frac{1}{2M^2}\big)$,
$M = \frac{r}{2}\sqrt{\omega/\nu_a}$ ($\rho_a$ 1.225 kg/m³, $\nu_a$ 1.619e-5 m²/s); the material bending
loss $Q_{\text{bend}}^{-1} = \eta_E\, EI k^2 / (T_0 + EI k^2)$ with $\eta_E = 0.04$ for nylon
(euphonics.org §7.2.2), 0.02 for gut (its internal damping is lower than nylon's, Woodhouse & Lynch-Aird
2019; no measured value) and 0.001 for the steel cores; and a constant $Q_{\text{end}} = 700$ for the
soundboard and end losses, the one calibrated number: Le Carrou measured the first partial of the real
harp's 5th-octave C (string 31, 123.5 Hz) decaying at 0.68 s⁻¹ in the polarisation the soundboard takes
energy from (0.15 s⁻¹ in the other), and the model's C3 decays at 0.71 s⁻¹ (T60 9.7 s). $\sigma_0, \sigma_1$
are the least-squares fit of $\alpha(f) = \pi f / Q(f)$ over the first eight partials, weighted by the
relative error with the fundamental counted twice (the end loss grows with the frequency, which the
constant-plus-$k^2$ form cannot follow, so the fundamental is matched within 6 % and the upper partials
approximated); the file records the fit's decay times next to the targets. The bass wires keep ringing
(C1: 42 s), as a harp's do until the harpist damps them.

Per string the file holds: `name, p0, p1` (m), `f0`, `tension`, `mu`, `EA`, `EI`, `radius`, `sigma0`,
`sigma1`, `n` (nodes: at most 256, so the 1.45 m wires are 5.7 mm apart, the rest 3 mm), `pickup` (the
soundboard normal); `spacing` may replace `n`.

## 4. Configuration

```json
"strings": {
  "file": "harp/harp_strings.json",
  "colliders": ["hand_left", "hand_right"],     // absent: every collider; []: none
  "node_spacing": 0.003, "courant": 0.5, "substeps": 0,
  "group_nodes": 6, "candidate_cap": 2048, "margin": 0.02, "save": true,
  "settle": 1.0, "settle_damping": 50,            // s of settling under gravity before step 0, with the losses scaled
  "contact": {"stiffness": 2e4, "damping_ratio": 0.3, "friction": 0.3, "offset": 0.0005, "eps_v": 1e-3, "every": 4},
  "audio": {"rate": 48000, "file": "audio.f32"}
}
```

`simulation.restart.strings` names a `ckpt_strings_<step>.npy` to continue from. The strings start straight and sag
under gravity (micrometres for gut, 0.3 mm for the bass wires); `settle` runs that many seconds of the fine loop before
step 0 with $\sigma_0, \sigma_1$ scaled by `settle_damping` (reduced per string where the scaled losses would leave
the explicit scheme's limits) and no colliders, so the recording starts from rest: without it the 47 strings of the
concert harp hummed at -31 dB for a second before the first note.

## 5. Output

- `strings_<step>.npy` with every saved frame: float32 [n_nodes, 3], the nodes of all strings in file order
  (`strings_meta.json`: per string `first`, `n`, the parameters, the fine step).
- `ckpt_strings_<step>.npy` with every checkpoint: float64 [2, n_nodes, 3] (positions, velocities).
- `audio.f32`: the bridge force of every string, raw float32 `[sample][string][2]` at the audio rate, from
  step 0 (a restart truncates it to its step and appends): channel 0 along the pickup (the soundboard
  normal: what the soundboard hears), channel 1 out of the string plane. The force is the first segment's
  axial force, averaged over the fine steps of each sample (a box filter against aliasing).
- `stats.csv`: `strings_contact` (strings touched by a collider in the step), `strings_amp_mm` (largest
  transverse displacement from the rest line over the step), `ms_strings`.
- The log line after each step: `strings: k of 22 in contact, largest displacement x mm`.

`tool/analyze_harp.py` reads these back (peak frequency and cents, partials, T60 of the fundamental,
largest displacement per string), `tool/harp_audio.py` makes the WAV and muxes it into a clip,
`tool/render_harp.py` draws the strings as tubes with the robot replay.

## 6. Cost

The concert harp of 47 strings, 8,800 nodes: 34 ms per solver step without a collider near the strings (the fine loops
alone; the 22-string lap harp of the first version took 15 ms), 35 to 41 ms with a 320-triangle plectrum at one string,
more with the two hands' 30k triangles at the strings during a strum (the pair loop; the sphere test keeps the full
closest-point evaluations to the few pairs within a millimetre). The shipped playing run's cost is in the README.

## 7. From the bridge forces to a sound (`tool/harp_sound.py`)

The solver's `audio.f32` is a force, not a sound: the string's pull on its anchor on a soundboard the solver treats as
rigid. `tool/harp_sound.py` simulates the body that force drives, one way (the strings' end loss $Q_{\text{end}}$, calibrated
on the measured decay of a string on the real harp, already holds the board's absorption, so nothing is fed back):

- the soundboard as an orthotropic Kirchhoff plate of the layout's tapered outline (1.33 m, 0.50 to 0.12 m wide), thickness
  10 to 3 mm, grain across the board, with the centre bar as a stiff band, all edges clamped; Morley triangles (scikit-fem,
  2880 elements, 5973 dofs), its modes up to 6 kHz by a shift-invert eigensolve, mass-normalised;
- the soundbox's air (29 litres, measured) as a compliance $\kappa = \rho c^2/V$ on the modes' volume displacements $V_n$,
  and the five sound holes' air plug ($S_h$ = 0.047 m², measured) as a mass on it: the coupled modal problem
  $K = \mathrm{diag}(\omega_n^2, 0) + \kappa\, v v^T$, $v = (V_n, S_h)$, with masses $(1, m_h)$, solved once; every coupled
  mode is then a second-order resonator driven by the projected string forces (bilinear discretisation at 48 kHz);
- the radiation: the board as a baffled planar source, the Rayleigh integral $p = \frac{\rho}{2\pi}\sum_e \Delta A_e\,
  a_e(t - r_e/c)/r_e$ over the elements to a microphone 1 m in front of the board's centre on its normal, plus the sound
  holes' volume velocity as a monopole at the back of the box.

Three constants are calibrated to Le Carrou's measurements of the Camac's body (thesis §4.4: the strings-damped modes T1
152.2 Hz and A0 168.5 Hz, and the identified two-degree-of-freedom matrices $M, B, K$ of the air piston and the board point
$w_{34}$, whose uncoupled frequencies are 166.4 and 162.5 Hz and whose drive-point mobility at $w_{34}$ peaks at
4.4e-3 m/s/N): the board's areal mass (`--mass-scale` 7.5: the T1 mode moves the box with the board), set so that the model's
mobility at the G2 anchor matches (4.0e-3 at T1; at A0 the model is 5.0e-3 against the identified 0.9e-3, the one place it
is wrong, the mass coupling of the identified $M$ having no counterpart here); the plate's moduli, scaled so that its first
mode sits at the uncoupled board frequency corrected for the pair's product ($f_b f_H = f_- f_+$), which makes the
effective modulus 40 GPa across the grain, a carbon laminate's, and the Camac's board is one (thesis §1.2.2: carbon fibre
with maple veneers, a spruce centre bar and an aluminium bar); and the cavity's effective compliance from the pair's sum
($\omega_-^2 + \omega_+^2 = \omega_b^2 + \omega_H^2 + \kappa_{\text{eff}} V_1^2$), 1.6 times the rigid box's; the
air-plug mass follows from $\omega_H$ (6.5 g, an effective neck of 115 mm). The calibrated coupled pair is 152.0 / 168.1 Hz.
The measured dampings (2.3 % and 1.4 %) go on that pair, 2 % on the other modes. The plate is a calibrated stand-in whose
higher modes are its own; the pressure it radiates for this run peaks at 0.61 Pa at 1 m (90 dB SPL, 72 dB RMS).
