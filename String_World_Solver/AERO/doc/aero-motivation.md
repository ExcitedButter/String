# Thin shells in air: motivation

**Status:** v0.1, 2026-10-01. Written after the design discussion of 2026-10-01 that started
this repository. Companion of [`aero-design-spec.md`](aero-design-spec.md), which says what to
build. This file says why the project exists, which physics forces the design, and what the
prior work leaves open.

---

## 1. The goal

**A paper with its own method.** The method is a strongly coupled time step for very light thin
shells, such as a sheet of paper, in incompressible air.

- The shell keeps its frictional self-contact, solved by the augmented-Lagrangian contact solver
  of [Z25] (this repository's base).
- The air lives on a GPU adaptive octree (Cirrus [W25]).
- The coupling converges to the joint solution even when the air's added mass is as large as the
  paper's own mass.

**The teaser.** A robot arm holds a folded paper plane, and a second arm holds a hair dryer.

1. The dryer is switched on, and its jet starts with a vortex ring.
2. Once the jet reaches the plane, the gripper opens.
3. The plane is blown out of the jet, flies and lands.

Several things act at once: the jet's pressure, the plane's folded layers pressed together, the
gripper, and the floor. That is the case the method is for.

## 2. The physics that sets the design

Values: air ρ = 1.2 kg/m³, ν = 1.5e-5 m²/s, c = 343 m/s. Office paper of 80 g/m²: areal density
σ = 0.08 kg/m², t ≈ 0.1 mm, E ≈ 3.5 GPa, ν ≈ 0.3. A dryer outlet about 4 cm wide at 10 to 20 m/s.
A plane of mean chord c ≈ 10 to 15 cm.

| Quantity | Value | Consequence |
| --- | --- | --- |
| Mach number, jet / plane | 15/343 = 0.044 / 5/343 = 0.015 | Density changes by Ma²/2 ≈ 1e-3 or less, so the air is **incompressible**. |
| Explicit compressible step at h = 2 mm | h/(c+U) ≈ 5.6 µs | About 24 times more steps than the jet's advective CFL step (0.13 ms), all spent on sound. Implicit low-Mach schemes reduce to the same Poisson equation. |
| Reynolds number, jet / plane | UD/ν ≈ 4e4 / Uc/ν ≈ 5e4 | The boundary layer (millimetres, Blasius) cannot be resolved at any affordable cell size. Solve **inviscid** (Euler) with slip walls. The paper's sharp edges fix where the flow separates, so a coarse inviscid grid sheds vortices in the right places. |
| Added mass / paper mass, 2D strip | ρπc/(4σ) = 1.2 (c = 10 cm) to 1.8 (15 cm) | Explicit (staggered) coupling is unstable above about 1, and smaller steps do not help [CGN05]. The coupling **must be strong**. |
| Added mass / paper mass, 3D disk of radius 7.5 cm | (8ρa³/3)/(σπa²) ≈ 0.95 | Same conclusion. |
| Jet dynamic pressure at 30 cm / paper weight per area | ½ρ(12 m/s)² ≈ 86 Pa / σg ≈ 0.78 Pa | The air dominates. The round-jet centreline decays as u/U₀ ≈ 6D/x, which gives 12 m/s at 30 cm. In the jet's core the sheet reaches the air speed within σ/(½ρC_D u) ≈ 10 ms. |
| Paper bending stiffness at mesh scale / inertia, h = 2 mm, dt = 0.25 ms | (Et³/(12(1−ν²))/h⁴) / (σ/dt²) ≈ 2.0e7/1.3e6 ≈ 16 | A coupling that sees only the paper's mass (Section 4) predicts sheet motions that the elastic step then rejects. Contact is stiffer still. |
| Contact | Folded layers, gripper, floor, other sheets | Contact acts on the same vertices as the air in the same step. It has to stay inside the coupled solve. |

## 3. Which air model, and why not the cheaper ones

- **Compressible Navier-Stokes.** This is the wrong model at these Mach numbers (Section 2).
- **Boundary-only models.** No volume flow is solved.
  - **Per-triangle quasi-steady forces.** Drag plus flat-plate lift, as in the falling-plate model
    of [APW05] and [PW04]. They give a glide in days, but miss the wake, downwash and memory.
    Flutter and tumble appear only through fitted terms.
  - **Potential flow (panel or unsteady vortex-lattice).** Without a Kutta condition and a shed
    wake it gives zero lift and zero drag. With them it gives lift and an unsteady wake at small
    angles of attack. It misses leading-edge separation, which on a sharp flat plate governs stall,
    tumbling and the response to gusts. That response is the point of a plane in a jet.
  - Neither boundary-only model can carry a jet, the air trapped under a landing sheet, or the
    air between folded layers.
- **Incompressible Euler on an adaptive grid.** This is the choice. Cirrus [W25] gives the
  octree, cell-centred pressure with MAC face velocities, and a multigrid-preconditioned CG.

## 4. Prior work and the gap

A literature search of 2026-10-01 covered graphics and CFD/FSI work from 2004 to 2026. It found
the closest competitors, listed here with what each leaves open:

| Work | Air / fluid | Thin shells | Coupling | Contact |
| --- | --- | --- | --- | --- |
| Guendelman et al. 2005 [G05] | Smoke and water, uniform grid and octree, CPU | Cloth, rigid shells; ray-cast visibility | Partitioned semi-implicit: the shell's mass enters the pressure solve | Cloth self-collision [Bridson 2002] |
| Robinson-Mosher et al. 2008, 2011 [RM08, RM11] | Smoke, water, uniform grid, CPU | Yes | Monolithic, stable for light solids; SPD form in [RM11] | No barrier or AL contact |
| Liu, Sun et al. 2026 [L26] | **Liquid** level set, uniform MAC grid, GPU MGPCG | Shells and rods | One monolithic barrier optimization with incompressibility | Barrier, **frictionless, no solid–solid self-contact** |
| Chen et al. 2024 [C24] | Smoke on particle flow maps, uniform grid, GPU | Flags, a T-shirt, a leaf, a parachute (XPBD, mass-springs) | **Weak, explicit** (immersed boundary) | None described |
| Lyu et al. 2021 [LLDL21]; Li et al. 2020 [L20] | Lattice Boltzmann, uniform grid, GPU; turbulent wind, a jet blowing boxes [L20] | Thin rigid shells, leaves | Explicit momentum exchange | Rigid bodies only |
| Xie et al. 2023 [X23] | Weakly compressible SPH **liquid**, CPU | Cloth, rods | Contact-proxy splitting | IPC with friction |
| Azevedo et al. 2016 [ABO16]; Panuelos et al. 2026 [PGL26] | Static or prescribed thin obstacles [ABO16]; conforming mesh, two-way [PGL26] | Exact topology near thin walls | — / two-way | None |

**The gap.** No found work has all four of the following:

1. deformable thin shells with frictional self-contact by an IPC-type or AL contact solver;
2. incompressible air on an adaptive GPU grid;
3. strong two-way coupling that holds at added-mass ratios of 1 and above;
4. a paper plane or a sheet driven by a jet.

No graphics paper shows a paper plane or a hair dryer.

**Claims we must not make,** because they are already taken:

- "first thin shells two-way coupled on an octree": [G05];
- "first flow maps with cloth": [C24];
- "first barrier contact with an incompressible grid and shells": [L26].

**What must be read closely before the method is fixed:**

- [L26]: its monolithic optimization, and what it does about light shells.
- [G05]: its coupling is our first sweep (design spec §5).
- [RM11]: the monolithic SPD form we compare against.
- The CFD partitioned schemes with Robin transmission conditions [BNV08] and the AMP schemes for
  shells [BHS14]. Our coupled step is a Robin-type partitioned scheme. The novelty is therefore
  in the combination with AL contact, the structure of the sweep, and the choice of the penalty.
  It is not in Robin coupling itself.

## 5. The claim (draft)

To be sharpened after the reading above.

1. **A strongly coupled step for very light thin shells in incompressible air.** The shell's
   elasticity and frictional contact stay inside [Z25]'s solver. The air enters through a consensus
   ADMM, and its first sweep is [G05]'s mass-in-pressure projection. The step converges to the
   coupled solution at added-mass ratios of 1 and above, with contact active during the coupling.
2. **Watertight moving thin walls on a GPU octree.** A face is closed when the segment between its
   two cell centres crosses the sheet. The wall flux operator and its transpose then give pressure
   forces consistent with the flux.
3. **Experiments.** A mass-ratio sweep against the staggered and [G05] schemes, falling cards, a
   sheet landing on the floor, and the teaser.

## 6. Why start from contact_solver and Cirrus

**contact_solver** ([Z25], this repository's history) brings:

- a GPU Newton solver with AL contact, friction and CCD-certified steps;
- shells with a membrane and discrete-shell bending, whose rest dihedral angles come from the
  input mesh, so a pre-folded plane has stress-free creases;
- prescribed regions with a release frame, which models the gripper.

**Cirrus** ([W25], `src/cirrus/`, unmodified) brings:

- the 2:1-balanced GPU octree of 8³-cell tiles;
- cell-centred pressure with MAC face velocities and a symmetric coarse–fine stencil;
- a multigrid-preconditioned CG;
- particle flow-map advection, which keeps vortices alive.

**What neither has** is the substance of this project (design spec §3–§6):

- thin moving walls in the air;
- per-face coefficients and a coarse operator that respects them;
- general moving-solid boundary conditions;
- a pressure and force readout;
- a per-vertex coupling term in the shell solve;
- the coupled step itself.

The sibling repository duo_solver (garment–filler coupling) holds a consensus ADMM of the same
shape: v5, `doc/coupling-v5-admm-proposal.md` there. Its lessons apply here: the penalty chosen
from effective masses, warm-started re-solves, and sweep caps at impacts.

## References

- [ABO16] V. C. Azevedo, C. Batty, M. M. Oliveira. Preserving geometry and topology for fluid
  flows with thin obstacles and narrow gaps. ACM TOG 35(4), 2016.
- [APW05] A. Andersen, U. Pesavento, Z. J. Wang. Unsteady aerodynamics of fluttering and tumbling
  plates. J. Fluid Mech. 541, 2005.
- [BBB07] C. Batty, F. Bertails, R. Bridson. A fast variational framework for accurate solid-fluid
  coupling. ACM TOG 26(3), 2007.
- [BHS14] J. W. Banks, W. D. Henshaw, D. W. Schwendeman. Added-mass partitioned (AMP) algorithms
  for fluid–structure interaction; Part II covers structural shells. J. Comput. Phys. 2014.
- [BNV08] S. Badia, F. Nobile, C. Vergara. Fluid–structure partitioned procedures based on Robin
  transmission conditions. J. Comput. Phys. 227, 2008.
- [C24] D. Chen, Z. Li, J. Zhou, F. Feng, T. Du, B. Zhu. Solid-fluid interaction on particle flow
  maps. ACM TOG (SIGGRAPH Asia) 2024. arXiv 2409.09225.
- [CGN05] P. Causin, J.-F. Gerbeau, F. Nobile. Added-mass effect in the design of partitioned
  algorithms for fluid–structure problems. CMAME 194, 2005.
- [G05] E. Guendelman, A. Selle, F. Losasso, R. Fedkiw. Coupling water and smoke to thin deformable
  and rigid shells. ACM TOG 24(3), 2005.
- [L20] W. Li, Y. Chen, M. Desbrun, C. Zheng, X. Liu. Fast and scalable turbulent flow simulation
  with two-way coupling. ACM TOG 39(4), 2020.
- [L26] J. Liu, Y. Sun, Y. Yang, C. Jiang, M. Li, B. Zhu. Penetration-free solid-fluid interaction
  on shells and rods. IEEE TVCG 32(7), 2026. arXiv 2505.12539.
- [LLDL21] C. Lyu, W. Li, M. Desbrun, X. Liu. Fast and versatile fluid-solid coupling for turbulent
  flow simulation. ACM TOG 40(6), 2021.
- [PGL26] Panuelos, Grinspun, Levin. Topology- and geometry-exact coupling for incompressible
  fluids and thin deformables. arXiv 2602.03988, 2026.
- [PW04] U. Pesavento, Z. J. Wang. Falling paper: Navier-Stokes solutions, model of fluid forces,
  and center of mass elevation. Phys. Rev. Lett. 93, 2004.
- [RM08] A. Robinson-Mosher, T. Shinar, J. Gretarsson, J. Su, R. Fedkiw. Two-way coupling of
  fluids to rigid and deformable solids and shells. ACM TOG 27(3), 2008.
- [RM11] A. Robinson-Mosher, C. Schroeder, R. Fedkiw. A symmetric positive definite formulation
  for monolithic fluid structure interaction. J. Comput. Phys. 230(4), 2011.
- [W25] M. Wang, F. Feng, J. Li, B. Zhu. Cirrus: adaptive hybrid particle-grid flow maps on GPU.
  ACM TOG 44(4), 2025.
- [X23] T. Xie, M. Li, Y. Yang, C. Jiang. A contact proxy splitting method for Lagrangian
  solid-fluid coupling. ACM TOG 42(4), 2023.
- [Z25] Zheng, Luo, Li. Robust and efficient penetration-free elastodynamics without barriers.
  arXiv 2512.12151, 2025.
