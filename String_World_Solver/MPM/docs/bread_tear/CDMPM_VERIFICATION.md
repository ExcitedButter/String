# CD-MPM implementation verified against ZIRAN (penn-graphics-research)

Reference: `reference/ziran2019` (gitignored), the official code for Wolper
et al., *CD-MPM*, SIGGRAPH 2019 — specifically `Projects/fracture/`
(`PhaseField.h`, `FractureSimulation.h`) and
`Lib/Ziran/Physics/ConstitutiveModel/NeoHookeanBorden.{h,cpp}`.
The paper's bread (Fig. 1, Table 2) is `FractureInit3D.h` test 2.

## Numerical verification: `check_cdmpm_ref.py`

Runs the warp functions (`kirchoff_stress_cdmpm`, `psi_pos_borden`) on ~2000
random deformation gradients (dilating, compressed, strongly sheared, with
random damage) against an independent NumPy transcription of the C++:

    kirchhoff  max rel err vs ZIRAN transcription: 3.1e-07
    psi_pos    max rel err vs ZIRAN transcription: 3.9e-06
    damage law identity |H/(H+a) - (1 - 1/(1+H/a))|: 1.1e-16
    CDMPM-vs-ZIRAN: PASS

## Element-by-element correspondence

| Component | ZIRAN | ours | status |
|---|---|---|---|
| Elastic energy & stress | NeoHookeanBorden: `psi_dev = mu/2 (J^(-2/3) tr(FF^T) - 3)`, `psi_vol = kappa/2 ((J^2-1)/2 - log J)`, `kappa = 0.666666 mu + lambda` | transcribed exactly (`psi_pos_borden`, `kirchoff_stress_cdmpm`) | **identical** |
| Tensile split | volumetric-deviatoric: g degrades tau_dev always, tau_vol only when J >= 1; psi+ = psi_dev (+ psi_vol iff J >= 1) | same | **identical** |
| Degradation | `g = c^2 (1-k) + k`, `k = residual_phase = 0.002` (bread scene) | same, with d = 1 - c | **identical** |
| Damage equilibrium | lumped local limit of their weak form: `c = 1 / (1 + 4 l0 (1-k) H / sigma_c)` | `d_eq = H / (H + alpha)` — the SAME function (`1 - 1/(1+H/alpha)`), with `alpha` playing `sigma_c / (4 l0 (1-k))` | **equivalent** |
| Monotone damage | `c = max(min(c, new_c), 0)` | d only ever grows, clamped to 1 | **equivalent** |
| Rate limiting | parabolic mobility `M` (bread: M = 1, "smaller M -> slower propagation") | viscous relaxation time `--damage-eta` | equivalent role |
| Velocity damping | pure PIC transfer (`flip_pic_ratio = 0`) + triple RPIC filtering per step after frame 38 | RPIC transfer + per-substep grid damping | same intent |
| nu | 0.4 (bread) | 0.4 (cdmpm default) | **adopted** |

## Documented deviations (deliberate)

1. **No Laplacian regularization.** ZIRAN solves the full phase-field PDE
   on the grid with CG (`4 l0^2 grad c . grad w` term); we use the lumped
   LOCAL limit, so crack width comes from grid resolution + the correlated
   strength field rather than l0. ZIRAN itself ships a local variant
   (`solvePhaseFieldSystemNaive`, a stress-based c update) — locality is a
   sanctioned approximation in the reference codebase.
2. **History threshold.** ZIRAN's H is the raw running max of psi+ (damage
   begins at any tension; sigma_c only scales it). Ours subtracts a
   threshold: `H = max_t <psi+ - psi_cr>`. This is Miehe's
   threshold-variant, and it is what keeps the loaf pristine while the
   hands grasp it (our gates require zero pre-tear damage motion).
3. **Dilation gate on H.** In the reference, deviatoric energy drives
   damage in compression too. Their bread is pinched lightly by tong
   spheres; our hands indent the loaf 40 mm, and ungated shear damage
   crumbles rings around the thumbs (measured: 3 fragments, 28% crumbs).
   H grows only when J >= 1.
4. **Plasticity.** The reference bread is purely elastic (its von Mises
   line is commented out in the scene). We keep a high-yield von Mises
   return (denting under the deep grip) whose yield degrades with damage
   (the fibrous wire-drawing the demo calls for). Set `--body-yield 1e9`
   for the reference-pure behavior.

## Parameter correspondence with Table 2 (bread row)

Their world is scaled (gravity -2, rho 2, E 500, frame_dt 1/480 slow-mo),
so parameters only transfer as dimensionless ratios, and run_tear's cdmpm
defaults now implement the mapping:

- **Stiffness**: E/(rho g L) theirs ~ 180 (loaf ~0.7 units between tongs)
  -> ours E = 180 * 250 * 9.8 * 0.36 ~ 1.6e5 Pa. nu = 0.4.
- **sigma_c**: pfPercent = 0.01 -> sigma_c = psi((1.01) I). For isotropic F
  the deviatoric part vanishes, leaving psi_vol = kappa/2((J^2-1)/2 - lnJ);
  with their kappa this gives 0.379 — exactly Table 2's PFF G = 3.79e-1,
  which confirms the reading. With our kappa: sigma_c ~ 121 J/m^3.
- **alpha** (our lumped-local softening scale) = sigma_c/(4 l0 (1-k)) with
  l0 = 1.4 cells, matching their l0 = (1/128)/2 ~ 1.4 dx. Grid-dependent
  (2.8e3 at 128^3, 5.6e3 at 256^3), as l0-regularized damage should be.
- **Timestep**: their bread runs CFL ~ 0.31 at the P-wave speed; --dt is
  auto-derived at CFL 0.3.
- **Transfer**: pure PIC (flip_pic_ratio = 0) -> --rpic-damping -1.
- **Plasticity**: none (--body-yield 1e9), matching the commented-out von
  Mises in their scene.
- Our small psi_cr = 300 (threshold variant) remains as the carrier of the
  tapered grip protection; the reference has no threshold.
