# Bread material: CD-MPM phase-field fracture (and predecessors)

`run_tear.py` now defaults to `--material cdmpm` — a CD-MPM style
phase-field damage model (Wolper et al., *CD-MPM*, SIGGRAPH 2019; local
Miehe-type variant without the Laplacian regularization). It replaced the
first-cut `bread` damage model below because that one degraded the *entire*
stress with damage: broken and half-broken material lost its compressive
integrity too, and the loaf read as mud. The phase-field model splits the
principal Kirchhoff stresses and degrades **only tension** by
`g(d) = (1-d)^2` — crumbs and crack faces still push back when squeezed, so
the torn halves stay chunky and hold their shape like real crumb.

> **Verified against the official code**: the elastic energy, stress,
> tensile split, and degradation are transcribed from ZIRAN
> (`reference/ziran2019`, gitignored) and match it to float precision —
> see [CDMPM_VERIFICATION.md](CDMPM_VERIFICATION.md) and
> `check_cdmpm_ref.py`. The elasticity is NeoHookeanBorden (volumetric-
> deviatoric split on J), not the spectral split described below in
> historical notes; nu defaults to 0.4 per the paper's bread.

## cdmpm (`material == 8`, `cdmpm_return_mapping` / `kirchoff_stress_cdmpm`)

Per particle: a tensile-energy threshold `psi_cr` (J/m³) and damage
`d ∈ [0,1)`. Each substep the tensile part of the strain energy (spectral
split on principal log strains) is measured; a history field
`H = max_t(psi+ − psi_cr)` records the worst overshoot, gated on **positive
volumetric strain** (crack closure: a finger indenting the loaf bulges it
tangentially but must not tear it — only genuine opening drives damage).
Damage relaxes viscously (time scale `--damage-eta`) toward
`d_eq = H / (H + alpha)`, and the stress kernel degrades tensile principal
stresses by `g(d)`. A constant-yield von Mises return gives mild plastic
denting on top.

Defaults (all validated together) now follow the **paper's bread**:
`E 160000` (their stiffness ratio E/(ρgL) ≈ 180 mapped to our loaf),
`nu 0.4`, `density 250`, `body-yield 1e9` (their bread is purely elastic),
`psi-cr 300` (small; the reference has no threshold), `damage-alpha` auto
= σ_c/(4·l₀·(1−k)) with σ_c from a 1% isotropic stretch (their pfPercent)
and l₀ = 1.4 cells (grid-dependent, ≈2800 at 128³ / ≈5600 at 256³),
`damage-eta 0.005`, `rpic-damping -1` (pure PIC, their flip_pic_ratio=0),
`strain-jitter 0.4`, `fiber-jitter 0.5`. `--dt` is auto-derived from
CFL 0.3 at the P-wave speed (their bread's CFL) — at E=160 kPa that is
6.3e-5 at 128³ and 3.2e-5 at 256³. The stiffness is the anti-cheesecake
parameter: the crack propagates through a barely-deformed loaf, and the
halves are rigid chunks, not pillows. The fragment gates count d ≥ 0.75
(g ≈ 5% stiffness) as broken, since the soft paper α lets stretched web
material ride d = 0.75–0.9 without being structural.

**Elastic resistance vs. stickiness.** Too much plastic drawing or too-slow
damage reads as sticky dough. Bread resists *elastically*: to raise the
tearing force without changing how far it stretches, scale `E` and
`psi-cr` together (breaking strain ≈ sqrt(psi_cr/mu) stays fixed while
breaking stress doubles), keep `body-yield` above the breaking strain
(yield/2mu > sqrt(psi_cr/mu)), and keep `damage-eta` short so strands snap
after a brief draw. The E=30000/psi=700/eta=0.02 combination produced long
gooey webs; the current defaults double the elastic resistance and halve
the strand lifetime.

**Ductile fibrous tearing (wire-drawing).** A clean brittle snap reads as
cheesecake, not bread. Three mechanisms make the tear fibrous:

- *Damage degrades the yield too* (`y_eff = yield * max((1-d)^2, 0.08)` in
  the return mapping): material in the damage process zone flows
  plastically at a fraction of the intact yield, so it DRAWS into strands
  across the opening crack instead of letting go — wire-drawing is plastic
  drawing. The 0.08 floor keeps drawn strands carrying tension so they
  stretch, thin, and only then rupture; the residual `k = 0.01` in `g(d)`
  serves the same purpose on the elastic side.
- *Slow damage* (`--damage-eta 0.02`, up from 0.003) keeps partially
  damaged strands alive while they stretch.
- *3D strength blobs* (`--fiber-jitter 0.5`, ~1.2 cm trilinear noise — the
  gluten network): strong blobs survive as strands bridging the tear while
  the weak matrix around them fails, and the crack front is ragged in all
  three dimensions instead of a flat plane.

With `--psi-cr 700` the loaf also resists longer: zero damage through the
whole grasp, tearing only under the pull (crust cracks first, the pale
crumb necks and webs, strands draw and snap, ragged porous faces remain).

**Gripping a paper-stiff loaf** (found at E = 160 kPa; soft loaves hide
both problems):

- *The glue capture skin must be constant in world units*, not grid cells
  (`glue_skin` in coupling.py, one 128³-cell ≈ 7.8 mm): a grip that held
  at 128³ slipped at 256³ purely because the glued shell halved.
- *Damage protection must cover what the hands actually touch* (spheres at
  the grasp keyframe + 1.2 cm, computed by FK on the recorded grasp pose),
  not just the x-axis end zones: deep fingers put the surface ring around
  each fingertip in hoop tension (dilating, so the crack-closure gate
  admits it), the gripped surface shreds, and the hands slide off leaving
  the loaf on the table. The un-touched channels between thumbs and finger
  arcs stay breakable, so the tear still runs there.
- *Do NOT let the gripped zone yield plastically* (`--grip-yield` stays
  1e9): conforming sounds physical but tested worse — the held material
  flows and squeezes out of the glued grip.

Four calibration lessons, each learned from a concrete failure:

1. **`alpha` must be ≪ `psi_cr`.** With `d_eq = H/(H+alpha)`, full breakage
   needs `H ≈ 9·alpha`. At `alpha = 0.5·psi_cr` every cross-section is deep
   into damage before the weakest one finishes — the whole span
   disintegrates (29 % crumbs). Small `alpha` makes softening sharp, the
   weakest section localizes, and the rest unloads.
2. **Stiff and light, or carrying destroys the tails.** The material between
   grip and crack is a ~10 cm cantilever during the carry. Self-weight
   bending energy scales like `(rho·g·L²/h)² / 2E`: at the old E=10 kPa /
   rho=450 it was ~550 J/m³ — above any workable threshold, so the dangling
   tails ground themselves away frame after frame (damage kept climbing
   long after the tear). Real crumb values (E=30 kPa, rho=250) put bending
   an order of magnitude below threshold; the damage curve now saturates
   the moment the crack completes.
3. **Yield must exceed the damage-threshold strain** (`sigma_y/2mu >
   sqrt(psi_cr/mu)` roughly), or the span flows like taffy before it can
   crack.
4. **Grip protection must be tapered AND absolute**: a hard threshold jump
   at the held-zone edge is a clamped-edge stress concentrator (the loaf
   then cracks just inboard of BOTH grips and drops the middle), but a
   fixed-multiple taper (x31) is not protection at all once `psi_cr` is
   small relative to `alpha` — the glued plug then tears out of the loaf.
   The taper is exponential, `psi_cr * 10^(6s)` over ~3 cm: smooth at the
   edge, x1e6 at full depth.

## bread (`material == 7`) — kept as `--material bread`

The first-generation damage material (the old recipe is kept as
`--material plasticine`). It fixed two things the plasticine
recipe got wrong:

1. **It bounced.** The plasticine loaf body had its yield set so high
   (5000 Pa) that outside the scored band it was a *pure elastic* solid, and
   no velocity damping was enabled. Real bread crumb is damped and dents
   permanently.
2. **The fracture was prescribed.** The loaf only broke because a weak band
   (`score_yield = 25`) was painted across the middle before the simulation
   started. The crack path was an input, not an outcome.

Its remaining flaw — why cdmpm superseded it — is that `(1 − D)` scales the
whole stress tensor, so damaged material is mush in compression too.

### The model (`bread_return_mapping` in `mpm_utils.py`)

**Plastic denting.** Von Mises return mapping with a *constant* yield stress
(default 1500 Pa, `--body-yield`). No
hardening, no softening: squeezing past yield flows plastically and the
energy is dissipated — a finger dent stays a dent instead of springing back.

**Tensile continuum damage.** Each particle carries a fracture strain
`fracture_strain[p]` and a damage variable `D ∈ [0, 1]`. Every substep, if
the largest principal log strain of the trial elastic state exceeds the
particle's fracture strain **and** the volumetric strain is positive
(dilation), damage grows:

    dD/dt = damage_rate * (eps_max − fracture_strain)

The Kirchhoff stress is scaled by `(1 − D)`; a fully damaged particle
carries no stress at all and behaves as a loose crumb. Cracks therefore
open wherever the material is actually stretched past its limit — no
scored path.

The **dilation gate** is the Rankine-style pressure cutoff and it is
essential: a finger indenting the loaf 40 mm produces principal stretches
well above any workable threshold, but under compressive confinement.
Without the gate the grasp itself crumbles rings of material around both
thumbs and the middle of the loaf drops out (3 fragments, 28 % crumbs);
with it, only the pull — which genuinely opens volume — grows damage
(16 % crumbs, 2 fragments).

**Correlated strength heterogeneity.** `fracture_strain` is sampled per
particle as base value × (1 ± `--strain-jitter` × noise), where the noise is
*smooth along the loaf axis* (~2 cm correlation, knot interpolation) plus
±10 % fine iid grain. The correlation matters: the recorded trajectory is
mirror-symmetric, so both grip edges load identically, and iid noise
averages out over a cross-section — the loaf then breaks at *both* edges at
once and drops the middle. A correlated field gives one weakest
cross-section; the first crack there sheds the load (elastic unloading of
the rest of the span) and wins, exactly like real bread with its pore
structure. The gripped end zones (`offset > hl − grip_margin`) keep
`fracture_strain = 1e6` and `yield = 1e9` so the hands cannot crumble what
they hold.

**Damping.** `--rpic-damping 1.0` (RPIC transfer: only the rigid-rotation
part of the affine velocity survives p2g, damping shear/stretch ringing
while conserving angular momentum) and `--grid-damping 0.9999` per substep
(≈ 3 % velocity loss per frame at dt = 1e-4). Together with plastic
dissipation this removes the bounce entirely: pre-contact centroid motion
after settling measures 0.0 mm.

## Fragment counting is damage-aware

Fully damaged particles (D ≥ 0.99) are excluded from the S1/S2 proximity
graph (`fragment_stats(..., intact=...)`). They are physically loose crumbs,
and they tend to lie in an unbroken trail between the torn halves — counting
them as structural bonds made the two halves register as one fragment at any
bond radius.

## Validated commands (all 5 gates pass, cdmpm defaults)

Standard resolution (128³, ~34k particles, ~2.5 min):

    uv run python run_tear.py --traj-file outputs/keyframes.npz \
        --loaf-y 0.300 --loaf-r 0.048 --loaf-hl 0.13 \
        --settle-s 1.5 --out outputs/tear_elastic

High resolution (192³, ~113k particles, dt scaled with dx, ~6 min):

    uv run python run_tear.py --traj-file outputs/keyframes.npz \
        --loaf-y 0.300 --loaf-r 0.048 --loaf-hl 0.13 \
        --settle-s 1.5 --n-grid 192 --dt 7e-5 --out outputs/tear_elastic_hi

## Bread rendering (`render_mesh.py --bread`)

Half of "looks like mud" was never the physics: one flat orange isosurface,
heavily blurred, is mud by construction. `--bread` renders crust and crumb
as separate surfaces: particles that START within `--crust-cm` (7 mm) of
the loaf surface are crust (the initial loaf is convex, so distance to the
frame-0 convex hull measures it; particle order is stable across frames).
Crust renders as a golden-brown shell (its thin-slab density needs a lower
iso level, 0.5x), crumb as a pale rough interior that becomes visible
exactly where the loaf tears — which is what actually makes torn bread
read as bread.

The reconstruction must be TIGHT or the porosity vanishes: a voxel much
larger than the particle spacing plus a wide Gaussian inflates the surface
by ~1 cm, filling the pores and rounding the tear into cheesecake. Use a
voxel near the particle spacing (0.26 cm at 192³), light blur, and a
moderate iso so surface dimples and tear-web holes survive:

    EGL_DEVICE=0 uv run python render_mesh.py outputs/tear_elastic_hi --bread \
        --voxel 0.28 --sigma 0.8 --iso-frac 0.6 \
        --cam-pos 0 130 50 --cam-target 0 30 8

256³ paper-parameter result (268k particles, ~22 min): exactly 2 major
fragments (50.4 % + 49.2 %), 0.4 % crumbs, gap 0.39 m, S3 motion 0.0 mm.
128³: 48.5 % + 49.5 %, 2 % crumbs, attachment −2/−3 mm, ~110 s.
High-res render: `--voxel 0.22 --sigma 0.8 --iso-frac 0.6`.
The per-frame damage log is the health check: it should CLIMB during the
pull and SATURATE once the crack completes — damage that keeps climbing
during the carry means the tails are grinding away (see lesson 2).

Notes: tall soft loaves sag under gravity — give them `--settle-s 1.5` or
S3 (pre-contact motion) fails while the loaf is still settling. Fragment
gates exclude broken particles (d ≥ 0.9 cdmpm / 0.99 bread): crumb dust
lies in a trail between the halves and would otherwise weld the proximity
graph into one component.
