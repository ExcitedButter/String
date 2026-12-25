# air

The air solver of aero_solver: Cirrus [W25] (upstream `main` @ 4f5331e, vendored in `src/cirrus/`)
built by CMake as the static library `air`, plus our additions in this directory. It is sub-project
S1 of the design spec ([`doc/aero-design-spec.md`](../../doc/aero-design-spec.md) §3.1, §7, §8).
The provenance of the import, its missing upstream license and every local delta are in
[`src/cirrus/IMPORT.md`](../cirrus/IMPORT.md). "Measurements" below is
[`doc/aero-s1-measurements.md`](../../doc/aero-s1-measurements.md).

Cirrus solves incompressible Euler flow on an adaptive octree of 8³-cell tiles, advects it with
particle flow maps, and stores float32. What S1 changed in the import:

- VTK is compiled out behind `AIR_WITH_VTK` (never defined);
- the format strings that fmt 10 checks at compile time are wrapped in `fmt::runtime()`;
- frames are written as `AIRDUMP1` dumps, with the scene key `dump_stride`;
- a scene type `"test": "box"` takes its geometry from the JSON.

| Path | Content |
| --- | --- |
| `src/air/CMakeLists.txt` | Target `air`: Cirrus's `common/*.cpp`, `src/*.cu` and `src/GPUTimer.cpp` listed one by one (`src/main.cpp` is left out), and `air_euler_handle.cu`, `air_solver.cu`, `wall_block.cu`, `sheets.cu`, `walls.cu`, `components.cu`, `robin.cu`, `robin_ldlt.cpp`, `boundaries.cu`, `snapshot.cu` and `air_test_hooks.cu`, C++17, separable CUDA compilation, `/bigobj` on MSVC; not `/utf-8`, unlike the rest of the tree, because `src/PoissonIOFunc.h` has GBK-encoded comments. Target `air_facade`: `air_facade.cu`, C++17, linking `air` PRIVATE (see The facade). |
| `src/air/air_dump.h` | The frame dumps, header-only: `AIRDUMP1` (writer and reader, unchanged since S1) and `AIRDUMP2` (writer; see Dumps). |
| `src/air/air_dump_reader.h` | The reader of both formats into plain structs (`DumpHeader`, `DumpTileData`), header-only, standard library only: no Cirrus header, so that C++17 and C++20 code may include it (see Dumps). |
| `src/air/air_ledger.h` | The per-step ledger: its columns as one table (`AIR_LEDGER_COLUMNS`), the row struct and the CSV writer; header-only, standard library only (see The ledger). |
| `src/air/air_euler_handle.h`, `.cu` | `air::EulerHandle`: a `FluidEuler` built from a scene object inside `air`, with its grid, `project` and `mLastSolve`, for the tests, which cannot include `FluidEuler.h` (see Tests). |
| `src/air/air_solver.h`, `.cu` | `air::AirSolver`: a `FluidEuler` stepped by its caller, one step as `begin_step` and `commit` (see The step in two halves), with a sheet (`set_sheet`, or the scene's `sheets` and `step_prescribed`) whose walls `begin_step` builds (see Walls), the Robin solves between the two and the commit with the walls closed (see The Robin solve and the commit), whose J is the step's pressure impulse (`flowmap_phase()`, `last_commit_J()`; see The gauge), and the scene's solids, whose tiles it locks and whose mass balance it checks every step (see Boundaries); the call order's checks, and `snapshot`, `restore` and `discard` (see Snapshot, restore and discard). |
| `src/air/air_types.h` | The plain structs of the step interface (S2 §8: `StepInfo`, `CommitInfo`, `SolveInfo`, `Wall`, `WallList`, `Component`, `SheetMesh`, `SheetState`), which the facade passes on; standard library only. |
| `src/air/air_facade.h`, `.cu` | `air::Air`, the facade S3 includes (S2 §8, P15): an `AirSolver` behind a private implementation pointer, with the facade's own checks; the header includes `air_types.h` only, no Cirrus header (see The facade). |
| `src/air/wall_block.cuh`, `.cu` | The wall bits of the cell-type byte, the side table's `WallSlot` and `WallBlock`, its device array `WallBlockArray` and `ResetWallBlocks` (see Walls). A device header for Cirrus's kernels and `air`'s `.cu` files, not for the tests. |
| `src/air/face_rule.cuh` | `faceFactor`, the one face rule of the Poisson operator, the smoother, the restriction and the gradient (see Walls). Device header, as `wall_block.cuh`. |
| `src/air/sheets.h`, `.cu` | The scene's prescribed sheets: the OBJ reader, the rigid motions and the strict parse of `sheets` (see Sheets). Standard library and nlohmann json only: a test may include it. |
| `src/air/walls.h`, `.cu` | The per-tile triangle lists, the band's lock, the wall build with its checks, the tile-hash load check, and the advection's view of the sheet with its counters (see Walls, Advection at walls). Device header, as `wall_block.cuh`. |
| `src/air/wall_cross.cuh` | The segment–triangle predicate of the wall build, the lists' device lookup, and the advection at walls: its view of the sheet at xⁿ (`AdvectionWalls`), a particle's step against its tile's triangles, the voxel walk of a segment against a grid's wall bits and the semi-Lagrangian value of a band face (see Advection at walls). Device header, as `wall_block.cuh`: `walls.cu`, Cirrus's `FMParticles.cu`, `FlowMap.cu` and `FluidEuler.h` include it. |
| `src/air/components.h`, `.cu` | The components of the fluid cells: the labelling, the table (cells, open flag, A_W, the shared areas, each wall's two components), the recentring per component, the fixed-order sums per component and the solids' flux into each (see Components). Device header, as `wall_block.cuh`. |
| `src/air/robin.h`, `.cu` | The Robin solve's and the commit's pieces: the datum write, the readouts J and Q, the components' means of x, the recentring flags, the pocket correction and the level shift, the copy of x_c into channel 4, the warm start, and the flow-map gauge: the previous commit's x traced back to the walls' cells, the kinetic term and the per-cell pressure impulse P (see The Robin solve and the commit, The gauge). Device header, as `wall_block.cuh`. |
| `src/air/robin_ldlt.h`, `.cpp` | The commit's pocket system G c = Q by Eigen's LDLT in double, a host translation unit (nvcc warns about Eigen's triangular solve in a `.cu` file). Standard library only. |
| `src/air/boundaries.h`, `.cu` | The box scene's boundaries: the open sides' zero-gradient rule, the solids (`BoxSolid`: containment, face velocities, the lock's geometry) and their strict parse, the dryer's discrete areas, dye source and mass balance (see Boundaries). Device header: Cirrus's `FluidParams.h` includes it. |
| `src/air/snapshot.h`, `.cu` | The snapshot of the particles and the host values before a step and its restore: `ParticleStore` (the particles' persistent fields, 68 bytes each, to pinned host memory and back), `FluidSnapshot`, `SaveFluidSnapshot`, `RestoreFluidSnapshot` and `AirSolver`'s `SolverSnapshot` (see Snapshot, restore and discard). Device header, as `wall_block.cuh`. |
| `src/air/air_test_hooks.h`, `.cu` | Host functions inside `air` through which the tests reach what they cannot include: synthetic walls on an `AirSolver`'s grid, the operator, its diagonal, the gradient, the solve and the boundary conditions applied to vectors, the leaf cells and the particles (positions and seeding times, and a test's own particles), the last wall build's counts, the locked leaf tiles, the tile counts per level, a test-only capacity for the tile-hash load check, the components' labels, shared areas, walls' components, pass count and recentring, for the Robin solve a channel of the leaf cells, the walls' two cells, the datum-only divergence, J of a given x, the prescribed N v and the last J_c, the step's gauge terms and the last commit's J_x (`LastGauge`), the solids' last mass balance, the advection at walls switched off and the faces it replaced, and for the snapshot the particles' persistent fields, the particle vector's storage and the ring's grids. No Cirrus header. |
| `app/air_run/main.cpp` | The runner `air_run <scene.json>`: Cirrus's `main.cpp` without the VTK include and without the built-in default scene, with exit codes and its diagnostics on stderr (upstream returns 0 even after an error); a box scene with sheets or solids runs through `air::AirSolver` in the Driver's loop, with the probe, the ledger (and, with sheets, `J_per_step.csv`) and AIRDUMP2 (see Run a scene). |
| `app/config/air/` | The scenes `smokesphere.json`, `box_smokesphere.json`, `teaser_box.json`, `teaser_box_open_sides.json`, `dryer_alone.json`, V2's `v2_plate_impulsive.json`, `v2_plate_impulsive_l5.json`, `v2_plate_oscillate.json`, `v2_disk_impulsive.json`, `v2_strip_impulsive.json`, V3's `v3_plate_aoa5.json`, `v3_plate_aoa10.json`, `v3_plate_aoa15.json`, the folded layers' `folded_layers_1cells.json`, `folded_layers_2cells.json`, `folded_layers_4cells.json`, `folded_v60.json`, `folded_v20.json`, the landing pocket's `pocket_landing.json`, and the cost benchmark's `teaser_sheet.json`. |
| `tool/air_dump.py`, `tool/air_compare.py`, `tool/air_stats.py`, `tool/air_ledger.py`, `tool/air_v2.py`, `tool/air_v3.py` | Dump reader (both formats), comparison of two dump directories (the channels they share), per-step cost tables (S1's from the logs, the cost benchmark's from the ledgers, and the jet's vortices from the dumps; see Costs), ledger summary and plot, V2's added-mass analysis of a run, V3's lift, momentum balance, divergence, vorticity and tangential jump, and the landing pocket's pressure (see Run a scene). |
| `tool/gen_air_assets.py`, `asset/air/` | The sheet meshes of the air scenes and tests, and their generator (see Sheets), which also writes the cost benchmark's 18 scenes (`--benchmark`, see Costs). |
| `test/test_air_*.cu` | `test_air_dump_roundtrip`, `test_air_box_scene`, `test_air_box_equals_smokesphere`, `test_air_fixes`, `test_air_solver_split`, `test_air_face_rule`, `test_air_walls`, `test_air_components`, `test_air_robin`, `test_air_boundaries`, `test_air_open_sides`, `test_air_advection_walls`, `test_air_snapshot`, `test_air_probe`, `test_air_dump_v2`, `test_air_facade` (through the facade alone), `test_air_v2_beta`, `test_air_gauge`, `test_air_folded`; and `test_air_dump_reader_cxx20.cpp` and `test_air_facade_cxx20.cpp`, C++20 ones. |

## The C++17 boundary rule

Cirrus is C++17 and contact_solver is C++20, and no translation unit includes both (design spec
§7). Nothing under `src/air`, `app/air_run` or `test/test_air_*` includes a contact_solver header,
and nothing under `src/{core,...,solver}` includes a Cirrus header. `air`, `air_facade`, `air_run` and the
`test_air_*` tests are C++17 targets that link `air` only (`test/CMakeLists.txt` builds every
`test_air_*` that way), but for `test_air_*_cxx20`, a C++20 translation unit that includes a header of `src/air` made to
include no Cirrus header (`air_dump_reader.h`) and links nothing of `air`, and for `test_air_facade*`, which link `air_facade`
instead (`test_air_facade_cxx20` at C++20). The coupling reaches `air` through the C++17 facade `air::Air` (`air_facade.h`), with
host arrays per wall and the sheet's device pointers: its header includes no Cirrus header, and `air_facade` links `air` PRIVATE
(see The facade).

## Build

Windows 11, VS 2022 17.11, CUDA 12.6, CMake ≥ 3.26 (3.30 used), RTX 4090. The first configure
fetches the tree's dependencies (Eigen, nlohmann_json, fmt 10.2.1, spdlog, cuda-api-wrappers, zlib),
so it needs network.

```
cmake --preset win-release-double
cmake --build --preset win-release-double --target air_run
```

This builds `air` and `air_run` only, into `build/win-release-double/Release/air_run.exe`; the tests
below need the full build (`cmake --build --preset win-release-double`).

## Run a scene

From the repository root (the paths inside a scene, `output_base_dir` among them, are relative to
the working directory):

```
build/win-release-double/Release/air_run.exe app/config/air/smokesphere.json
```

Exit code 0 on success; 1 on a JSON error, an error that Cirrus raises (a missing key of a box
scene, for example) or any other exception (a file the run cannot write, memory); 2 without exactly
one argument (it prints `usage: air_run <scene.json>`), on a scene file that cannot be opened, or on
a `simulator` other than `euler`. These messages go to stderr; Cirrus's own progress output goes to
stdout. Upstream's `main.cpp` runs a built-in default scene when no file is given, returns 0 after a
JSON error, an unreadable file or an unknown `simulator`, and aborts on a Cirrus error, which it does
not catch. The run writes, below `output_base_dir`: `config.json` (the scene with Cirrus's defaults
filled in), `logs/simulator_stat_NNNN.txt` and `logs/frame_driver_infoNNNN.txt` (timers, counts and
wall time per frame), and `fluidNNNN.airdump` every `dump_stride` frames (default 1; 0 writes none).
A dump that cannot be written is reported on stderr (`air::WriteDump failed: ...`) and the run goes
on.

**Scenes with sheets or solids** (S2 §3.2, §4.8, §4.10, §4.12). A box scene with `sheets` or `solids` runs through
`air::AirSolver`, whose steps lock the solids and the band, build the walls and check the mass balance (the Driver's `Advance`
does none of this, and `FluidEuler::init` refuses such a scene for it): `air_run` builds the solver from the scene, writes
`config.json` (the scene with Cirrus's defaults filled in, `AirSolver::config()`), and runs the Driver's own loop
(`DriverFunc::Advance`) on a `Simulator` whose `Advance` is `AirSolver::step_prescribed` at the Driver's time and step size and
whose `CFL_Time` is the solver's: the frames, the step rule (the CFL step size, the last two steps of a frame shortened to land on
its end), `logs/frame_driver_infoNNNN.txt` and the per-step lines `tool/air_stats.py` reads (`frame N dt`, the phase timers,
`MGPCG ... at N iters`, `Iteration ... cost`) are the Driver's (a step with a pocket prints the MGPCG lines of its Robin solve
before the commit's), and `Output` writes `fluidNNNN.airdump`
every `dump_stride` frames in the scene's `dump_format` and `logs/simulator_stat_NNNN.txt`. Every `probe_stride` steps from the
first, the step runs the added-mass probe (see The added-mass probe) and prints `probe at step N: tr M_a ... kg (M_xx, M_yy,
M_zz), sum of m_a ... kg, ... PCG iterations`; its solves print no MGPCG line. With `ledger` true each step appends its row to
`ledger.csv` below `output_base_dir`, which a run starts anew (see The ledger), and with sheets a line to `J_per_step.csv` beside it,
also started anew: `step,t,h,Jx,Jy,Jz,J_norm,n_walls`, the step's number, start time and size, Σ_f J_c,f n_t(f), the air's impulse
on the sheet in the step (kg m/s; J_c,f the commit's J of wall f, the step's pressure impulse, `AirSolver::last_commit_J()`, and
n_t(f) the unit normal of its triangle at the step's start, from the scene's sheets in double), the ledger's `J_norm` and the walls
(doubles with 10 significant digits, as the ledger's). Until Task 16 the file held the readout of Cirrus's projection, the flow
map's gauge, which repeats the cycle's total within a flow-map cycle (measurements §2.2); the solver now converts it to the step's
pressure impulse (see The gauge), and the ledger's `phase` gives each step's flow-map phase. `python tool/air_v2.py <output_dir>
--reference plate|disk|strip [--oscillate]` compares a run's impulses with the potential-flow added mass (S2 §7 test 11; its options
in the script). `python tool/air_v3.py <output_dir>` analyses a V3 run (S2 §7 test 12): the lift from `J_per_step.csv` over the run's
last 0.2 s and per flow-map phase against the Polhamus form, the impulse's direction, `mom_tan` against the impulse, the ledger's
residuals, the momentum balance through the six control planes from the dumps, the staircase impulse S = Σ_f A_f (q⁻ − q⁺) e_f (the
pressure's impulse on the sheet through the staircase faces, with J's sign: the air's momentum changes by −S; it differs from Σ J n by
`mom_tan`) against the step's J, the band's divergence, the vorticity and the tangential jump at mid-span; `--reduce [--delete --keep F
...]` reduces each dump to a line of `dump_summary.csv` (and deletes it unless kept: a run of `fine_level` 6 writes 40 to 100 MB a
frame), which can run beside the run (a summary of an older version's columns takes new lines only with `--rewrite-summary`, which
rewrites it first); the analyses write nothing into the run's directory (they reduce the dumps not in the summary in memory);
`--pocket` analyses the landing pocket (S2 §7 test 14).
Every other
scene (the smoke sphere, a box scene without sheets or solids) runs through `Run_FluidEuler` as before.

Two warnings, yellow lines on stdout, report what Cirrus did silently before S2 P12:
`MGPCG did not converge: relative residual R after N iterations, tolerance 1.000000e-06` follows the
step's `MGPCG speed ... at N iters` line when the projection's solve ends above its tolerance (at its
1000 iterations; the result is used anyway, as before), and `particles: N needed, capacity A grown to
B` when reseeding outgrows the particle vector, whose capacity (`reserve_particles_m` at the start)
then grows by half, or to the size needed if that is more. `GMGSolver::solve` returns a `SolveResult`
(`iters`, `residual` = |r|/|b| at the end, `converged` = residual within the tolerance) and
`FluidEuler::mLastSolve` holds the last projection's; `tool/air_stats.py` still reads the iterations
from the unchanged `at N iters` line. `GMGSolver::solve` scales b by the power of two 2^k that brings max |b| over the
leaf cells into [0.5, 1), runs upstream's PCG (`GMGSolver::solvePcg`) and scales x back (S2 §4.4, `src/cirrus/IMPORT.md`):
the scaling is exact, so a solve whose values are normal floats gives the same bits as upstream's (`test_air_robin` (i),
orders 1e-3 and 1e3), and a b near 0 (the divergence of a datum of 1e-17 m/s, a sheet at rest) no longer makes the float
products of the dot products subnormal, where upstream's PCG stopped after a few iterations at a residual of exactly 0
with x off by up to 8 %.

| Scene | Content |
| --- | --- |
| `smokesphere.json` | The upstream smoke sphere (`"test": "smokesphere"`), 100 frames at 200 fps, levels 1 to 6, `dump_stride` 10. With `dump_stride` 0 it takes 55.381 s on the RTX 4090 (measurements §3.2). |
| `box_smokesphere.json` | The same scene written as a `box` scene. `test_air_box_equals_smokesphere` runs both at a small resolution and compares them. |
| `teaser_box.json` | The cost scene of measurements §3: a 12 m/s stream along x through a 4 × 2 × 2 m box (inflow side `x-`, outflow `x+`, the other four sides closed), a 10 cm sphere at (2, 1, 1), two refine boxes forced to level 6 from frame 0, 5 frames. It takes 488.3 s and the GPU peak reaches 21.6 of 22.5 GiB (§3.1 and §3.4), so run it with nothing else on the GPU. |
| `teaser_box_open_sides.json` | `teaser_box.json` with `y-`, `y+` and `z+` `open` (the configuration that diverged in S1, measurements §3.5), `dump_stride` 5 (frames 0 and 5) and its output in `output/s2/teaser_box_open_sides`: S2 §7 test 13, the acceptance of the open-side rule (see Boundaries; `test_air_open_sides` checks its kept run, or makes its own). As heavy as `teaser_box.json`. |
| `dryer_alone.json` | S2 §7 test 15: the dryer (a cylinder of 4 cm diameter and 15 cm length along x at (1, 1, 1), 12 m/s with a ramp of 0.1 s) alone in the teaser's 4 × 2 × 2 m domain, the floor `neumann` and the five other sides `open`, no inflow, `fine_level` 5, `particle_life` 0.05 s, `particles_per_cell` 8, 20 frames at 200 fps. A scene with solids: `air_run` steps it through `air::AirSolver` (see Run a scene; AIRDUMP2 by default), and `test_air_boundaries` (b) steps it the same way in the test. |
| `v2_plate_impulsive.json` | S2 §7 test 11, V2's impulsive start: the 10 cm plate (`plate_10x10.obj`, an interface sheet, σ_s 0.08 kg/m²) normal to z at the centre of a 1 m box with all six sides `open`, still air, ρ 1.2 kg/m³, `fine_level` 6, `band_cells` 2, no particles (no seed region), `motion` `impulsive` at 0.2 m/s along +z, `probe_stride` 1, `ledger` true, `dump_stride` 0, `fps` 200, `cfl` 0.5, `last_frame` 4 (12 steps: the first, of 5 ms from t = 5 ms, is the impulsive start). `_l5`: the same at `fine_level` 5 (`last_frame` 6, 11 steps). |
| `v2_plate_oscillate.json` | V2's oscillation: `v2_plate_impulsive.json` with `motion` `oscillate` along z, 2 mm at 2 Hz, `last_frame` 49 (the first half-cycle, t from 5 ms to 0.25 s, 51 steps). |
| `v2_disk_impulsive.json`, `v2_strip_impulsive.json` | V2's disk (`disk_r5.obj`) and 2D strip (`strip_10x100.obj`, with `y-` and `y+` `neumann`, the four other sides `open`), otherwise `v2_plate_impulsive.json`. Each of the five runs in under 8 s (measurements §2). |
| `v3_plate_aoa5.json`, `v3_plate_aoa10.json`, `v3_plate_aoa15.json` | S2 §7 test 12, V3: the 20 × 20 cm plate turned by 5, 10 or 15° about y (`plate_20x20_aoa5.obj`, `_aoa10`, `_aoa15`; an interface sheet, σ_s 0.08, `static`) at (0.5, 0.5, 0.5) m in a 2 × 1 × 1 m box, `x-` `neumann` with `inflow_velocity` [6, 0, 0] (the stream, and the initial velocity everywhere), the other five sides `open`, ρ 1.2, `fine_level` 6, `band_cells` 2, `particles_per_cell` 8 seeded in the band (`seed` ["band"]), `particle_life` 0.1 s, `probe_stride` 0, `ledger` true, frames 1 to 99 at 200 fps (t from 5 ms to 0.5 s), `dump_stride` 1. The plan's seed also had an inflow slab, {"min": [0, 0, 0], "max": [0.2, 1, 1]}: a seed box's tiles start at `fine_level`, and every tile its particles then reach refines to it, and at level 6 the first run filled the card's 22.4 GiB in its initial refinement (measurements §3.1). A run takes 4,500 to 7,000 steps of 0.03 to 0.11 ms, 1.6 to 2 h on the RTX 4090 shared by two runs (the particles' wake behind the plate: at most 3.6 to 6.0 M leaf cells and 6.1 to 8.4 M particles), and writes 40 to 100 MB a frame: `tool/air_v3.py --reduce --delete` beside it keeps a summary per frame (measurements §3). |
| `folded_layers_1cells.json`, `folded_layers_2cells.json`, `folded_layers_4cells.json`, `folded_v60.json`, `folded_v20.json` | S2 §7 test 3, the folded layers: two interface sheets (σ_s 0.08) moving together at 0.2 m/s along +z from t = 0 (`impulsive`) in a closed 1 m box at rest, ρ 1.2, `fine_level` 6, `band_cells` 2: `plate_10x10.obj` and the same plate 1, 2 or 4 cells of level 6 above it (`plate_10x10_dz1.obj`, `_dz2`, `_dz4`), or folded back over it about their common x+ edge (`plate_10x10_fold60.obj`, `_fold20`: a V of 60 or 20°); `probe_stride` 0 (a closed box has no open component to probe), `ledger` true, `dump_stride` 0, frames 1 to 4 as V2's. Each runs in under a minute; `test_air_folded` reads them (measurements §4). |
| `pocket_landing.json` | S2 §7 test 14, the landing pocket: the 20 × 20 cm sheet `plate_20x20_floor10.obj`, 10 cells of level 5 above the floor of a closed 1 m box (z = 0.1015625 m, the floor at 0.0625 m), descending at 0.5 m/s from t = 0 (`impulsive`; σ_s 0.08), `fine_level` 5, frames 1 to 14 (t from 5 to 75 ms: the sheet's walls vanish at 74.2 ms, within half a cell of the floor), `dump_stride` 1, `ledger` true; about 70 s (measurements §5). |
| `teaser_sheet.json` | S2 §6 and §7 test 16, the cost benchmark: the teaser's 4 × 2 × 2 m domain (the floor `neumann`, the five other sides `open`, still air), `dryer_alone.json`'s dryer at 12 m/s from the first step (`ramp` 0: up to t = 30 ms the teaser's 0.1 s ramp would hold the outlet below 3.6 m/s) and `a4_folded_60.obj` (an A4 sheet folded once, two 21 × 15 cm halves opened to 60°; σ_s 0.08, `static`) with its fold 30 cm downstream of the outlet on the jet's axis, its halves opening downstream; `fine_level` 6, `band_cells` 2, `particles_per_cell` 8 seeded in the band and the nozzle (`seed` ["band", "nozzle"]), `particle_life` 0.05 s, `flowmap_stride` 5, `reserve_particles_m` 10, `probe_stride` 20, `ledger` true, `dump_stride` 5, frames 1 to 5 at 200 fps (the committed case of the 18 that `python tool/gen_air_assets.py --benchmark` writes; see Costs). A 5-frame run takes 62 to 102 s at L_b 6 and 18 to 28 s at L_b 5 on the idle RTX 4090 (151 to 239 ms and 95 to 138 ms per step; about 2.2 M leaf cells and 0.9 to 3.1 M particles at L_b 6); the jet reaches the sheet at frame 10, and by frame 30 the sheet's wake holds 5.7 to 5.8 M cells at L_b 6 (1.4 M at L_b 5; measurements §6). Run it with nothing else on the GPU. |

### The `box` scene

`"test": "box"` reads the object `scene.box`. A level-0 tile is 1 m wide (cell size 1/8 m at level
0, halved per level).

| Key | Meaning |
| --- | --- |
| `domain_tiles` | Required. `[nx, ny, nz]` level-0 tiles: the domain is nx × ny × nz m. |
| `boundary` | Required. The six sides `x-`, `x+`, `y-`, `y+`, `z-`, `z+`, each `neumann` or `open`. A `neumann` side is a wall or the inflow side, and the velocity on its faces is `inflow_velocity` (a wall therefore carries the stream's velocity tangentially, measurements §3); an `open` side has p = 0, and its layer's velocity is the zero gradient of the air inward of it (see Boundaries; until S2 P7 the layer's velocity was held at zero, and an `open` side parallel to the stream diverged, measurements §3.5). |
| `inflow_velocity` | Required. `[u, v, w]` in m/s: the velocity of the `neumann` faces and the initial velocity everywhere. |
| `spheres` | Up to 8 solid spheres, `{"center": [x, y, z], "radius": r}`. |
| `refine` | `spheres` (`{center, radius}`) and `boxes` (`{min, max}`): regions where particles are seeded, which keeps their tiles at `fine_level`; `"initial": true` also starts the tiles that meet a region at the fine level at frame 0. Without `refine` (and without `seed`), each sphere grown by `sdf_isovalue` is the refine region. A scene with `seed` has no `refine` (an error). |
| `rho` | The air density in kg/m³, a number > 0; default 1.2. The walls' default Robin factor uses it (see Walls). |
| `band_cells` | k_b, the band's dilation around a sheet in cells of `fine_level`, an integer from 2 to 64 (CM §3.1: at least 2); default 2 (see Walls). |
| `sheets` | A list of prescribed sheets (see Sheets). Only `air::AirSolver` steps a scene with sheets: `air_run` runs it through `AirSolver` (see Run a scene); `Run_FluidEuler` (the Driver) refuses it at its initialisation. |
| `solids` | Up to 8 solids whose faces carry a prescribed velocity: a `box`, a `cylinder` or a `sphere`, and the dryer (see Boundaries). Only `air::AirSolver` steps a scene with solids (it locks their tiles and checks their mass balance every step): `air_run` runs it through `AirSolver`; `Run_FluidEuler` refuses it at its initialisation. |
| `particles_per_cell` | The particles the reseeding puts into an empty cell of a seed region, an integer from 1 to 64; default 8 (upstream's constant `FluidEuler::mNumParticlesPerCell`, which it replaces; the smoke sphere keeps 8). |
| `seed` | The regions the reseeding fills (S2 §4.6), a list whose union is seeded: `"band"`, the sheet's band (the leaf tiles of `fine_level` whose box meets the sheet's dilated triangles, `PoissonTile::mIsBand`, which the band's marking sets: the reseeding on the previous grid fills the band of the previous step, so the first step seeds no band), `"nozzle"`, the dryers' nozzle volumes (it needs a dryer), and up to 8 boxes `{"min": [x, y, z], "max": [x, y, z]}` (cells whose centre is inside), whose tiles start at `fine_level` (a particle survives only in a tile of `fine_level`: the fine-level sort drops the others) and count in the tile-hash estimate. An entry twice, an unknown entry or key, a box with min above max, and `seed` with `refine` are errors. Without `seed` the scene seeds as before: its refine regions and its dryers' nozzles. |
| `probe_stride` | `air_run`'s added-mass probe every `probe_stride` steps from the first (see The added-mass probe), an integer from 0 (none) to 10^6; default 20. Read by `air_run` for a scene with sheets (a scene without walls has nothing to probe). |
| `dump_format` | 1 (AIRDUMP1) or 2 (AIRDUMP2, with the committed x_c and the step's pressure impulse P; see Dumps): the format of `air_run`'s and `AirSolver::dump`'s dumps; default 2 for a scene with `sheets` or `solids`, 1 otherwise (the smoke sphere always writes AIRDUMP1). 2 needs `AirSolver`'s steps: a scene that `air_run` runs through the Driver (no sheets, no solids) is refused. |
| `ledger` | `true` or `false` (default): `air_run` appends a row per step to `ledger.csv` (see The ledger). Needs `AirSolver`'s steps, as `dump_format` 2. |

A missing required key, an unknown key (a misspelled `domain_tiles`), a list longer than 8, a
boundary other than `neumann` or `open`, `rho` not above 0, `band_cells` outside 2 to 64, and a value of
`particles_per_cell`, `seed`, `probe_stride`, `dump_format` or `ledger` out of its range are errors
that name the key, and so is every error of `sheets` (see Sheets) and of `solids` (see Boundaries); nothing falls back to a default
(`test_air_box_scene`, `test_air_walls`). So is an unknown key of the box scene's `scene` and `driver` objects (S2 §4.12). Cirrus
reads their keys each with a default and ignores any other (`scene`: `test`, `flowmap_stride`, `coarse_level`, `fine_level`,
`refine_threshold`, `gravity`, `particle_life`, `dump_stride`, `sdf_isovalue`, `reserve_particles_m`, `box`; `driver`:
`output_base_dir`, `fps`, `cfl`, `min_step_frame_fraction`, `first_frame`, `last_frame`, `snapshot_stride`, `queue_size`), so
`air::CheckKnownKeys` (`air_solver.h`) refuses any other with `std::invalid_argument`, naming the key and the object's keys, when
`air::AirSolver` (and so the facade) is built from the scene and when `air_run` reads it, whichever path then runs it; no key is
exempt, a `_comment` neither, as in `box` (`test_air_box_scene` 8, which also checks every scene of `app/config/air/` and the air
part of every scene of `app/config/aero/`). The smoke sphere's `scene` and `driver` are read as upstream reads them (an unknown key
there is ignored). The tile hash of each level (2^16 entries, 2^18 at level 6) is
checked in two ways, each at a load limit of one half, since a full hash fails on its first lookup
of a missing tile. Before the grid exists, an estimate (the domain's tiles at `coarse_level`, the tiles the refine
regions' bounding boxes and the seed boxes cover at `fine_level`, and the band of the sheets,
N_band = A (|n_x| + |n_y| + |n_z|) (⌈(2K + 1)/8⌉ + 1) / T² tiles of `fine_level`, A (|n_x| + |n_y| + |n_z|) summed over the
triangles at their initial positions, T the tile's size, K = `band_cells` + 1: the band is a slab 2K + 1 cells thick
around the sheet, with one cell of motion per step (the CFL bound), which meets up to ⌈(2K + 1)/8⌉ + 1 layers of tiles,
2 at the default `band_cells`; S2 §6's A Σ|n_a| (1 + 2 k_b/8) / T² had neither the motion nor the layers, and a plate
moving along its normal reached twice it) refuses a scene before anything is allocated. After
the initial refinement, and again after the refinement around the obstacles, the grid's actual tile
count of every level (ghost tiles included) is checked; it can exceed the estimate, because tiles
that only touch a region are refined too. Either error names the level. During a run of `air::AirSolver`,
the tile count of every level (ghost tiles included) is also checked after the adaptation of every
step, and with a sheet before every refine and coarsen pass of it (`TileLoadCheck`, `walls.h`): above half
of the level's hash one `Warn` line per step and level, `air: step N, after the adaptation: level L holds
C tiles, more than half of the E entries of its tile hash`, and above 3/4 a `std::runtime_error` that names
the level. The Driver's runs (`air_run`) are not checked during the run.

### Sheets

`scene.box.sheets` lists S2's own prescribed sheets (S2 §4.12; `sheets.h`); S3's sheet comes through `set_sheet` and
`begin_step` instead. All the sheets of a scene make one sheet of the solver, their vertices and triangles one after
the other. Each entry is an object with these keys, parsed strictly (an unknown key, a missing required key, a value
of the wrong type or out of range is a `std::runtime_error` that names the key, as
`box scene: sheets[0].motion: unknown key amplitde`):

| Key | Meaning |
| --- | --- |
| `mesh` | Required. An OBJ file, relative to the working directory: its `v` and `f` lines (a face index may carry `/vt/vn` and may be negative; a polygon becomes a fan of triangles), every other line skipped. |
| `sigma_s` | The sheet's areal density in kg/m², a number > 0. Required unless `known` is true: the walls' default Robin factor and `step_prescribed`'s Robin solve (β = σ_s A_f \|τ_f\|) use it (see Walls, The Robin solve and the commit). |
| `known` | `true`: every vertex is held or prescribed, and the sheet's faces are solid faces (S2 §4.1); default `false`, an interface sheet. |
| `motion` | Required. `{"type": ...}` with exactly the keys of its type: `static`; `oscillate` (`axis`, `amplitude` ≥ 0 in m, `frequency` > 0 in Hz): x₀ + A sin(2πft) along the axis; `impulsive` (`velocity`): at rest before t = 0, then x₀ + v t; `rotate` (`axis`, `point`, `rate` in rad/s): about the axis through the point; `keyframes` (`keyframes`: a non-empty list of `{"t", "translation", "quaternion"}`, t increasing, the quaternion [w, x, y, z]): R(q(t)) x₀ + T(t), T linear and q normalised-linear (the shorter way round) between the keys, the first key before them and the last after. An axis or a quaternion must not be zero; x₀ is the OBJ's positions. |

`AirSolver::step_prescribed(t, h)` evaluates the sheets at t, takes their velocity over the step as
(x(t + h) − x(t)) / h (S2 §3.2), uploads both with the known flags and runs `begin_step` (`begin_prescribed`, which a
test may call alone); when the step has a pocket it runs one `robin_solve` at the walls' default β, which defines the
pockets' level, then `commit(w_c = τ N v)` (see The Robin solve and the commit); it returns both halves' results. The scene's sheets are loaded before the `FluidEuler`, whose tile-hash estimate counts their
band (see The `box` scene).

The meshes are in `asset/air/`, written by `python tool/gen_air_assets.py`: `plate_10x10.obj`, a 10 × 10 cm plate of
20 × 20 quads, each split into two triangles along the diagonal from its (i, j) corner to its (i + 1, j + 1) one
(441 vertices, 800 triangles, area 0.01 m²), centred at (0.5, 0.5, 0.5) m in the plane z = 0.5 m with normal +z, the
centre of a 1 m box scene; `plate_10x10_alt.obj`, the same vertices split along the other diagonals (the
second triangulation of `test_air_walls`); and `plate_90x90.obj`, a 90 × 90 cm plate of 18 × 18 quads (361 vertices,
648 triangles, area 0.81 m²) at the same centre, which reaches into the 6.25 cm NEUMANN layers of a closed 1 m box with
`coarse_level` 1 on all four sides and so cuts the box (`test_air_components`); and `plate_20x20_x.obj`, a 20 × 20 cm plate
of 20 × 20 quads of 1 cm (441 vertices, 800 triangles, area 0.04 m²) at the same centre in the plane x = 0.5 m with normal +x,
its coordinates those of a plate normal to z cycled (`test_air_advection_walls`); `disk_r5.obj`, a disk of radius 5 cm, the
regular 64-gon inscribed in the circle as a fan of 64 triangles around its centre (65 vertices, area 7.8414e-3 m² against
π r² = 7.8540e-3), at the same centre with normal +z (V2's disk); and `strip_10x100.obj`, a 10 × 100 cm strip of 20 × 200 quads of
5 mm split as `plate_10x10.obj`'s (4221 vertices, 8000 triangles, area 0.1 m²), its chord along x and its span along y from 0 to
1 m, through the y− and y+ NEUMANN layers of a 1 m box (V2's strip: its walls span the air between them, 0.875 m). Task 14's:
`plate_20x20.obj`, a 20 × 20 cm plate of 20 × 20 quads of 1 cm normal to z at the same centre (`plate_20x20_x.obj`'s vertices with the
coordinates cycled); `plate_20x20_aoa5.obj`, `plate_20x20_aoa10.obj` and `plate_20x20_aoa15.obj`, it turned by 5, 10 and 15° about the
y axis through its centre (normal (sin α, 0, cos α), its x− edge, the leading edge in a stream along +x, up: V3's plates);
`plate_20x20_floor10.obj`, it moved down to z = 0.1015625 m (the landing pocket); `plate_10x10_dz1.obj`, `plate_10x10_dz2.obj` and
`plate_10x10_dz4.obj`, `plate_10x10.obj` moved up by 1, 2 and 4 cells of level 6 (1/512 m), and `plate_10x10_fold60.obj` and
`plate_10x10_fold20.obj`, it turned by 60 and 20° about the y axis through its x+ edge, (0.55, y, 0.5) m, folded back over the plate
(the folded layers). Task 15's: `a4_folded_60.obj`, an A4 sheet folded once and opened to 60°, two 21 × 15 cm halves of 42 × 30 quads of
5 mm sharing their 21 cm fold as one connected mesh (2623 vertices, 5040 triangles, area 0.063 m²), the fold along y through (1.375, 1.0,
1.0) m and the halves opening toward +x at 30° above and below the x axis, the outside of the V the triangles' counterclockwise side: in
the teaser's domain, 30 cm downstream of `teaser_sheet.json`'s dryer outlet on its axis, the fold facing the jet (the cost benchmark).
`python tool/gen_air_assets.py --diagonal std|alt [--size S --quads Q --span S2 --span-quads Q2 --normal x|y|z] --out FILE` writes
one plate (by default 10 cm, 20 quads per side, normal z; `--span` and `--span-quads` its second side, square by default), and
`python tool/gen_air_assets.py --disk R [--segments N --normal x|y|z] --out FILE` one disk (64 segments by default); with
`--rotate A [--rotate-axis x|y|z --pivot X Y Z] [--offset DX DY DZ]` the plate or disk is turned by A degrees (right-handed) about the
axis (y by default) through the pivot (its centre by default), then moved by the offset (m).
`python tool/gen_air_assets.py --benchmark [--bench-dir DIR] [--last-frame N]` writes the cost benchmark's 18 scenes (see Costs).

## The step in two halves: `air::AirSolver`

Cirrus's step, `FluidEuler::Advance`, is split in two (S2 §3.2, `src/cirrus/IMPORT.md`): `AdvanceBegin` is
everything before the projection (the ring; `adaptAndAdvect`: the particles, the adaptation, the P2G and the NFM
advection; the external force; the boundary conditions), which leaves u* on the new grid, and `AdvanceCommit` the rest
(the projection, the vorticity, the step counter). `Advance`, which the Driver calls, runs the two in turn, so a run of
`air_run` is the same as before.

`air::AirSolver` (`air_solver.h`) builds a `FluidEuler` from a scene file's JSON as `Run_FluidEuler` does (the
`driver` object read as the Driver reads it, for the CFL number; the `scene` object by `FluidEuler::init`) and leaves
the stepping to its caller. `begin_step(t, h)` runs `AdvanceBegin` for the step of size h from time t (with a sheet,
`begin_step(t, h, d_x, d_v, d_known)`, see Walls); `commit()` runs `AdvanceCommit`'s two statements, the projection and
`AdvanceCommitEnd`, with the committed x copied into channel 4 between them (AIRDUMP2's xc, see Dumps), and advances the time by h
(a step with a sheet runs Robin solves and `commit(w_c, J_c)` instead, see The Robin solve and the commit); `initial_dt_cfl()` is the CFL step size of the current grid (`CFL_Time`
with the scene's `cfl`); `dump(path, format)` writes the current grid as AIRDUMP1 or AIRDUMP2 (format 0, the default, the scene's
`dump_format`); `floor_z()` is the air's floor (see Boundaries); `probe(m_a)` is the added-mass probe and `ledger_row(path)` the
ledger (see The added-mass probe, The ledger); `config()` is the scene with Cirrus's defaults, `run_settings()` the keys `air_run`
reads (`dump_stride`, `dump_format`, `probe_stride`, `ledger`), and `set_frame(f)` and `write_frame_stats()` give `air_run` the
Driver's frame number in the log lines and its `logs/simulator_stat_NNNN.txt`.
`begin_step` returns a `StepInfo`: the new grid's leaf cells, the particles and the solid faces (the scene's solids' faces
next to the air and the sheet's solid faces, see Boundaries), with a sheet also the band's cell size, the band tiles, the
walls, the components, the pockets (see Components) and the counters of the advection at walls (see Advection at walls), and the cost of the snapshots and restores since the previous `begin_step` (see Snapshot, restore and discard); with solids, `begin_step` locks their tiles in the adaptation and
checks their mass balance after it (see Boundaries); `commit` gives the projection its array of wall blocks and the components when
`label_components` ran. `commit` returns a `CommitInfo`: the projection's solve (`mLastSolve`),
`dt_cfl` (the CFL step size of u^{n+1}, for the next step) and the leak (0 without a sheet). These plain structs are in `air_types.h`,
which includes no Cirrus header, since the facade includes it (see The facade). `air_solver.h` declares `FluidEuler`
without including it, so that a test can include it; `euler()` gives the `FluidEuler` to `air`'s own `.cu` files.
The call order is checked (S2 §8): `begin_step`, then any number of `robin_solve`, then exactly one `commit` or `discard`;
a `begin_step` during a step, a `commit`, `robin_solve` or `discard` outside one, and a second `commit` throw
`std::logic_error` naming the call ("AirSolver::commit: step 3 is committed already (a second commit)"). A `commit` that
throws (a pocket without a level, a sealed group's inflow, a bad argument) leaves its step in progress. A `begin_step` that
throws after its checks leaves a failed step, whose state is half changed (the warm start's flags at once; from a late
failure the ring's rotation and the particles' advection too): `begin_step`, `snapshot`, `commit`, `robin_solve`,
`warm_start_J`, `probe`, `walls`, `components`, `initial_dt_cfl`, `ledger_row` and `dump` then throw "AirSolver::snapshot: step N
failed in begin_step: discard() or restore() first" (a snapshot of that state would replace the good one, a second `begin_step`
would rotate the ring again, and the walls would be half a build's), until
`discard()` or `restore()` takes the run back to a snapshot taken before it (see Snapshot, restore and discard); without one the
run cannot go on. The Driver (`Run_FluidEuler`, which `air_run` uses for the scenes without sheets or solids) steps
`FluidEuler::Advance` and is not concerned.

To repeat a Driver run, the caller takes the Driver's step sizes (`src/cirrus/common/Driver.cpp`): frame f's steps run
from f/fps to (f + 1)/fps (frame 1 starts at 1/fps, not at 0); a step's size is the CFL step size clamped to
[`min_step_frame_fraction`, 1] frame times; a step that would reach the frame's end is cut there, and one that would
leave less than a step for the next ends half way to it (the last two steps of a frame are shortened).
`test_air_solver_split` does this.

**The ring.** The flow-map ring holds `flowmap_stride + 2` grids (`FluidEuler::ringCapacity()`), 7 at the scenes'
stride 5 (upstream holds `flowmap_stride + 1`). It grows by a copy of the newest grid per step until it is full; from
then on each step recycles the oldest grid, grid 0, into the new one. A step's NFM chain reads the grids from
`nfm_start_idx` (from which the impulse is also sampled) to the one before the new grid, and `adaptAndAdvect` checks at
every step, with Cirrus's `Assert` (it throws, in every build), that once the ring is full the chain starts at grid 1
or later. Grid 0 of a full ring is therefore a spare: the step before the one that recycles it did not read it, which
the restore relies on (S2 §4.9): it undoes a step's rotation (`FluidEuler::rotateRing`) with `rotateRingBack`, and since
a step that appends a grid cannot be undone that way, a snapshot needs the full ring (see Snapshot, restore and
discard). With upstream's `flowmap_stride + 1` grids the check fails at the cycle's last
phase, where the chain starts at grid 0. The spare costs one grid of memory, 33,104 bytes per tile.

## Walls: the wall bits, the side table and the face rule

S2's walls are the faces of the grid that a sheet crosses (S2 §4.1, §4.2, P2, P3, P4): `begin_step` builds them every
step from the sheet at xⁿ (`walls.h`), stores them in the cells' type bytes and a side table, and the projection reads
them through one face rule.

- **The bits.** Bits 4–6 of a cell's type byte (`PoissonTile::mCellType`) say that its lower x, y, z face is a wall
  (`isWallFace`); bits 0–3 stay Cirrus's `CellType`. A test of a cell's type masks them off (`kCellTypeBits = 0x0F`):
  the reseeding test, which was the one exact comparison of a type byte in Cirrus's compiled code, does; every other
  test was a bitwise `&` already. The per-step type assignment of the leaf cells keeps them (`kWallBits = 0x70`), so
  that walls set before it survive.
- **The side table** (`wall_block.cuh`). A tile with a wall face has a block of 3 × 512 `WallSlot`s
  `{triangle, b[3], tau, gamma, datum}` (28 bytes of fields, aligned to 32), one per lower face, axis-major:
  `slot[axis * 512 + i*64 + j*8 + k]`. `PoissonTile::mWallBlock` is the block's index, −1 for a tile without one (the
  default member initializer, which ghost tiles and `childTile` get); it fills the tile's tail padding, so a tile is
  still 33,104 bytes (`static_assert`). The blocks are two device arrays that `air::AirSolver` owns (S2 §4.3 v0.5, Task 17),
  the newest grid's (`wall_blocks()`, a `WallBlockArray`) and the previous grid's, which the gauge's material trace reads (see The
  gauge); each `begin_step` with a sheet swaps the two before its build, and restore and discard swap them back. Each is empty at
  construction and grows by half, or to the size needed, with one `Warn` line `wall blocks: N needed, capacity A grown to B (M MB)`. It is stored as `WallSlot`s, because a
  `thrust::device_vector<WallBlock>` cannot grow: its fill kernel would take the 48 KB block as a parameter, and CUDA
  allows 32 KB. `ResetWallBlocks(grid)` sets −1 on every tile of a grid (the test hooks use it). A wall bit without a
  block is a closed face.
- **The face rule** (`face_rule.cuh`). `faceFactor(ctype_c, ctype_n, axis, cell offset of c, blocks, block of c)`, for
  the face between cell c and its lower neighbour n (c owns it), is the face's conductance factor: 0 if either cell is
  NEUMANN, or the face is a wall whose slot has gamma 0 (a closed wall, a solid face), or a wall bit has no block; the
  slot's gamma for a Robin wall; 1 for an open face. The Poisson operator's face coefficient is `faceFactor` times
  Cirrus's geometric one (`NegativeLaplacianCoeff`, which no longer tests NEUMANN), and the Gauss–Seidel diagonal and
  the restriction's residual go through the same function (`GMGSolver.cu`, `negativeLap`); the gradient adds
  `faceFactor × (x⁺ − x⁻)/δ_f` (a face with factor 0 is left as it is); the divergence is unchanged, since it sums the
  stored face velocities and a wall's is its datum; the boundary clear (`ClearAllNeumannNeighborFaces`) skips wall
  faces. A cell's upper face is its upper neighbour's lower face: the smoother's tile loader reads the block indices of
  the x+, y+, z+ neighbour tiles with its halos. `GMGSolver::wall_blocks`, `FullNegativeLaplacian`,
  `AddGradientToFaceCenters`, `FluidEuler::project` and `AdvanceCommit` take the array; `nullptr`, which the Driver's
  `Advance` passes, is a grid without walls.
- **The sheet in a step.** `set_sheet(n_vertices, n_triangles, triangles, sigma_s)` gives the topology once (the
  scene's `sheets` are set by the constructor); `begin_step(t, h, d_x, d_v, d_known)` takes the sheet at xⁿ as device
  doubles (positions, velocities over the step, 1 for a held or prescribed vertex) and runs S2 §3.2's steps 2, 4 and
  5 inside `AdvanceBegin`, through `FluidEuler::AdaptHooks` (and the advection at walls of steps 3 and 6, see Advection at
  walls): the float copies, the triangle normals and |v|_max (a
  triangle of no area at xⁿ, |(B − A) × (C − A)| not above 1e-12 L² with L its longest edge, has no normal: it is refused
  with `std::invalid_argument` naming it); the
  per-tile triangle lists at xⁿ; the band's lock before every refine and every coarsen pass; between the coarsen and
  the P2G, the new grid's reset (bits 4–6 cleared on every leaf cell, every tile's block index −1, one kernel) and the
  wall build. Without a sheet none of this runs and the step is the old one (the new grid's bits and block indices
  are left as they are: nothing sets them). After `AdvanceBegin` the slots' datum goes into the face velocities, the
  walls go to the device and the components are labelled (see The Robin solve and the commit). `walls()` gives the
  step's walls; `step_prescribed(t, h)` runs a step of the scene's sheets (see Sheets).
- **The lists.** Every triangle's box, in cells of `fine_level` (dx_b), dilated by k_b + ⌈h |v|_max / dx_b⌉ cells
  (`band_cells` and the step's motion; 1e-6 cell is taken off before the ceiling, so that a sheet moving exactly one
  cell per step, whose finite-difference velocity rounds to 1 + 1e-14 cells, counts one cell), meets tiles at every
  level; the lists hold, per tile coordinate (level, i, j, k), the triangles whose box meets it, in ascending order
  (count, scan, fill, a stable sort by key: no atomics). They are geometric, keyed by the coordinate rather than by a
  tile of a grid, so the same lists serve every pass of the adaptation, which creates and deletes tiles.
- **The lock** (S2 P2, §4.6). `MarkLockedTiles` sets `mIsLockedRefine` = (the tile's list is not empty) on every leaf
  tile at every level, before every refine and coarsen pass (`RefineWithParticles`, `CoarsenWithParticles`); the
  adaptation's level target is `fine_level` for a locked tile. `childTile` does not copy the lock, so a locked coarse
  tile refines one level per pass and only its children that meet the band are locked next. The band tiles are the
  leaf tiles of `fine_level` with a list.
- **The build** (S2 §4.1). For every band tile and every triangle of its list, the tile's cells in the triangle's box
  dilated by one cell are candidates; each candidate's lower face along each axis, the segment from the lower
  neighbour's centre to the cell's centre, is tested against the triangle: the segment's ends strictly on opposite
  sides of the triangle's plane (orientations in double), or its upper end, the cell's centre, exactly on the plane and
  its lower end off it (a sheet through a row of cell centres walls the faces below those centres, one per column,
  whichever way its triangles are oriented: CM §3.1's orientation invariance; the faces above them, whose lower end is
  on the plane, are not walls), and the line through it on the inner side of the three edges, each edge's orientation
  computed with its vertices in ascending global id, so the two triangles of an edge evaluate the same expression on
  the same operands and exactly one of them sees the line inside; an orientation of exactly 0 counts for the edge's triangle of lowest index only.
  The barycentric weights are the three edge orientations over their sum. Of several crossings of a face the one
  nearest the face centre wins: a 64-bit `atomicMin` on (the distance's float bits << 32 | triangle) per face in
  shared memory. The winners get their slot {triangle, b, τ = e_axis · n_t, γ, datum} and their bit; the tiles with a
  wall get the array's next blocks, in band order (the array grows as needed); the walls go to the host list in the
  canonical order (tile serial index = the index in the grid's tile array of `fine_level`, cell offset, axis), with
  b and τ in double and A_f = dx_b². A crossing of a triangle whose three vertices are known is a solid face: bit
  and slot, γ 0, not in the list. A face with a NEUMANN side is not a wall: a sheet within a cell of the floor closes
  no face. The candidates' cell types are those `cellType` gives at the step's time (the type bytes still hold another
  step's: the assignment comes after the P2G). The checks, each a `std::runtime_error` naming the step, the face's
  position and the kind: a candidate face with a DIRICHLET side (the sheet reaches an open side's layer: keep it
  `band_cells` cells inside it), a candidate face whose lower cell is not a leaf of `fine_level` (the band's dilation
  failed), a leaf tile with a list below `fine_level` (the band was not refined).
- **The slot's γ and datum.** The build writes γ = ρ dx_b |τ| / σ_s, the Robin factor of the default
  β = σ_s A_f |τ| (S2 §4.2; 0 for a solid face, or when the sheet has no σ_s), and datum = τ (n_t · v) with v
  interpolated at the crossing by its barycentric weights; `begin_step` writes every slot's datum into its face
  velocity (S2 §3.2 step 7), and each Robin solve and the commit write their own datum and γ into the walls' slots
  and face velocities (see The Robin solve and the commit).
- **Without walls nothing changes.** Every factor is then exactly 1 or 0, and the operator's sums are written with
  intrinsics in the form upstream's kernels compiled them (an `fma` per off-diagonal term, an `add` per diagonal one):
  the face rule's branches had changed the compiler's choice in one kernel, which moved the operator by an ulp at
  cells next to ghost tiles. The operator, its diagonal and a whole projection from the initial state are
  byte-identical to the code before (the closed box scene, the box with an open side, the smoke sphere), and the smoke
  sphere's oracle comparison is unchanged (`src/cirrus/IMPORT.md`).

## Components: labels, table, recentring per component

S2's components (S2 §4.4, P6; CM §3.6) are the INTERIOR leaf cells connected through open faces (`components.h`).

- **Open faces.** Two leaf cells are neighbours across an open face when neither is NEUMANN and the face is not a wall
  (the owner's wall bit clear: a wall's conductance is the Robin term's, not the open operator's). A face between two
  levels, a fine leaf cell next to a ghost tile whose cells stand for the coarse leaf cell (their parent), is open
  unless a side is NEUMANN: no wall crosses one (S2 P2). A component with an open face to a DIRICHLET cell is *open*,
  one without is a *pocket* (CM §3.6).
- **The labelling** (`LabelComponents`), after `AdvanceBegin`, whose wall build set the step's wall bits and whose
  `CalcCellTypesFromLeafs` ends the step's typing. The leaf cells are indexed like the tests' `LeafCells`: leaf serial
  (the leaf tiles in the grid's order, level by level) × 512 + cell offset. Each leaf tile's six neighbours are first
  resolved through the grid's hash: a leaf tile of the same level, a ghost tile's parent (one level coarser) or a
  non-leaf tile's children (one level finer); a ghost tile whose parent is not a leaf, or a non-leaf neighbour whose
  children on that side are not all leaves (the 2:1 balance), is a `std::logic_error`. Each INTERIOR cell starts with
  the key (closed << 31) | its index, closed = 0 when it has an open face to a DIRICHLET cell, so the open flag rides in
  the minimum. A pass (one kernel, a block per leaf tile) takes each cell's minimum over its neighbours in other tiles
  from the previous pass's keys, then iterates the minimum over the tile's own open faces in shared memory until
  nothing changes; passes repeat until one changes no key. The keys are double-buffered, so the labels and the pass
  count are the same in every run; no float atomics. A stable sort by key numbers the components 0 … n − 1 in the order
  of their keys: the open ones first, then the pockets. S7 A10 (phase 1 Task 9): the passes run on the device, as a CUDA
  graph with a conditional WHILE node (`air::WhileGraph`, rebuilt when an array it holds moves, the leaf tiles' count or
  the cap changes): each pass picks its input buffer from a parity word, a one-thread kernel counts it and decides
  another pass (a key changed and fewer than the cap, 1,000, ran), with no host round trip a pass; the pass count goes
  into the step's record (the ledger's `labelling_passes`, read at the step's end, where more than 200 passes log a
  `Warn`), and a labelling stopped by the cap with a key still changing throws there ("the component labelling did not
  settle in N passes"; `test_air_reseed_label`). 83a5db6's host-checked loop is kept as the test-only crosscheck
  (`kCheckLabelling`: the labels and the pass count equal). Measured (`test_air_components`, `fine_level` 5): 14 passes for two
  20 cm plates in the 1 m box, 45 for the box cut in three by two 90 cm plates (3.9 M cells), whose labelling with its
  table took 10 ms (a pass about 47 µs on the GPU).
- **The table** (`BuildComponentTable`; `AirSolver::components`, S2 §8): per component its cells, open flag, A_W and
  `area_internal`; per wall its two components, c⁻'s (the lower cell) and c⁺'s (the owner). A wall between two
  different components (s = +1 for one, −1 for the other) adds its A_f to the A_W of both, CM §5.5's diagonal G_PP, and
  to their shared area, the adjacency (−G_PP′); a wall with both cells in one component (s = 0, CM §3.6) adds A_f once
  to that component's `area_internal`, a readout (sums in the walls' order; the shared areas after a stable sort of the
  pairs). Q and the mean of x are the last Robin solve's or commit's (see The Robin solve and the commit), 0 after
  the labelling. Each wall of `walls()` gets its `pocket_side` there (S2 §8): 1 when the component of either side is a pocket
  (a component index of `n_open` or more: the open ones come first), else 0.
- **The recentring** (`RecentrePerComponent`, called by `ReCenterLeafVoxels`): the projection's residual is recentred
  per group of components, on every component whose `recentre` flag is set, by the mean over its group's cells: the
  labelling makes every component a group of its own and flags every pocket (no DIRICHLET cell), Cirrus's pure-Neumann
  rule made per component; a Robin solve sets the groups and flags by CM §7.3's criterion and the commit makes every
  pocket a flagged group of its own again (`SetRecentreGroups`; see The Robin solve and the commit). The means are in double,
  each INTERIOR cell counted once, and the sums run in a fixed order, so the same channel gives the same bits in every
  run (`test_air_components` (e)): each component's cells, in component order, cut into chunks of at most 4096
  (`kSumChunk`, at the labelling), `cub::DeviceSegmentedReduce` over the chunks (a thread block each, no look-back
  between blocks), then over each component's chunk sums, then over each group's components in their order (a thread per
  group; a group of one gives the component's mean as before the groups). A device-wide reduce-by-key (cub's or thrust's) combines the
  blocks' partial sums by a decoupled look-back whose grouping depends on timing: its sums differed in the last digits
  between identical calls; one block per component would put a component of a million cells on one block (0.29 ms per
  call). Measured on `test_air_components` (b)'s grid (1.85 M INTERIOR cells, 455 chunks): the sums take 13.5 µs per
  call, the subtraction 38 µs. A cell whose faces are all NEUMANN or walls is a one-cell
  component, recentred like any other: its residual is removed (the smoother's zero-diagonal guard keeps its update
  finite), where a global recentring leaves it and the solve stalls (`test_air_components` (d)). The same sums serve
  the means of x (`ComponentChannelSums`) and the solids' flux into each component (`ComponentSolidFlux`: per INTERIOR
  cell in double the flux through its faces with a NEUMANN side and its solid faces, as the divergence sums them; a
  solid face between two cells of one component cancels exactly), see The Robin solve and the commit.
- **Which recentring.** `begin_step` with a sheet labels the new grid, and `robin_solve` and `commit` give the solve
  the components (`GMGSolver::components`): the solve recentres per component, whatever `mIsPureNeumann` says. Without a
  sheet (`begin_step(t, h)`, and the Driver's `Advance`, so `air_run`) no component is built, and the projection
  recentres as Cirrus does: by the global mean of the INTERIOR leaf cells when the scene is pure Neumann (the smoke
  sphere, a closed box), each cell counted once in every scene since S2 P6 (upstream counted each twice, so its
  recentring removed half of the mean; `src/cirrus/IMPORT.md`).
## The Robin solve and the commit

Between `begin_step` with a sheet and the next step, S2 §3.2's steps 7 to 9 (`robin.h`; S2 §4.3, §4.4; CM §5.1, §5.5,
§5.6, §7). Per-wall arrays are host doubles in the order of `walls()`, SI.

- **The datum.** At the end of `begin_step` every wall-bit face of the new grid gets its slot's datum as its face
  velocity: a wall the build's τ (n_t · v), u* on the wall until a Robin solve or the commit writes its own; a solid
  face (a triangle whose three vertices are known) its u_S, which nothing writes again. A Robin solve writes per wall
  u_f = τ_f σ̃_f and γ_f = ρ κ_f δ_f / A_f with κ_f = A_f² τ_f² / β_f (δ_f = dx_b, the walls lying between two cells of
  `fine_level`), the commit u_f = w_c,f and γ_f = 0, each into the slot and the owner's face velocity.
- **`robin_solve(σ̃, β, J, ν, info)`** (CM §5.1 step 2, §7.1): the datum, b = D u* (`FluidEuler::projectDivergence`),
  the recentring flags, the solve from x = 0 (`projectSolve`, tolerance 1e-6), and the readouts from x (channel 0):
  J_f = ρ τ_f A_f (x⁺ − x⁻), ν_f = σ̃_f + J_f / β_f, and per component Q_P and its mean of x (`components()`). Nothing is
  applied to u, so the next call starts from the same u*, and two calls with the same inputs give the same bits.
  β_f must be above 0; +∞ closes the wall (ν = σ̃). x is the flow map's gauge: the datum written is σ̃ shifted by the step's
  gauge terms and the J returned is the step's pressure impulse, J_x − J_prev,mat − K (see The gauge).
- **The signs** (S2 §4.3). x = −q/ρ is Cirrus's unknown; c⁺ is a wall's owner, the cell whose lower face it is (the
  gradient's p1, the slot's tile), c⁻ the cell below it along the axis; J_f = τ_f A_f (q(c⁻) − q(c⁺)) (CM §3.4). A plate
  with n = +e_z pushed up has the higher pressure above it: x⁺ < x⁻, J_f < 0 (`test_air_robin` (c): Σ J_f = −5.70e-4
  kg m/s for the 10 cm plate pushed at 1 m/s against nearly closed walls, 1.045 times the square plate's added mass
  C_A ρ (π/4) c³). For a component P, s_{P,f} = +1 when P holds c⁻ only, −1 when it holds c⁺ only, else 0 (CM §3.6).
- **The recentring criterion** (S2 §4.4, CM §7.3 and its amendment). In a Robin solve the components are joined into
  groups by a union-find over the walls with γ_f > 0 (κ_f > 0 exactly where the operator's float γ_f is) whose two
  sides lie in different components. A group without an open component is recentred as one unit, by the mean over the
  union of its cells: adding one constant to all its components leaves every x⁺ − x⁻ across its walls unchanged, so the
  group's constant is a null vector of the Robin operator (a sheet spanning a closed box: two pockets, one constant). A
  group with an open component is not recentred: its Robin walls tie its constant to the DIRICHLET cells, and
  recentring its pocket alone made the solve diverge (1000 iterations, residual 930). A component without a Robin wall
  to another is a group of one, recentred iff it has no DIRICHLET cell (Σ_f |s_{P,f}| κ_f = 0). After the solve x's mean
  on each recentred group is set to 0: the solve leaves the null vector's coefficient where its iterations put it (2.8e-3,
  39 % of max |x|, on the spanning plate under the old per-component criterion), and the group's level saved for the
  commit must not depend on that. At the commit (κ = 0 everywhere) every pocket is a group of its own and recentred.
- **Q** (CM §3.6). Q_P = Σ_f s_{P,f} A_f w_f + the solids' flux into P: the walls' term on the host in double in the
  walls' order (w = τ σ̃ in a Robin solve, w_c at the commit), the solids' term at the labelling (`ComponentSolidFlux`,
  see Components), from the boundary conditions' face velocities and the solid faces' datum.
- **`commit(w_c, J_c)`** (CM §5.5): the pocket correction, the datum with the walls closed, b, every pocket recentred,
  the solve, the level shift, the per-cell pressure impulse P into channel 5 (see The gauge), the gradient through the face rule
  (a closed wall gets nothing) and the boundary conditions (u^{n+1}), J_c per wall (the step's pressure impulse, see The gauge;
  also `last_commit_J()`), x copied into channel 4, then the rest of Cirrus's step (`AdvanceCommitEnd`: the
  vorticity, which overwrites channels 0 to 2, and the counters) and the time. It returns the solve, the CFL step size
  of u^{n+1} and the leak. `commit()` without arguments is a step without a sheet (Cirrus's `AdvanceCommit`, unchanged,
  the Driver's path); with a sheet it throws `std::logic_error`.
- **The pocket correction.** Pockets that share walls form groups (a union-find over the shared areas); a group with
  no wall to an open component is sealed: its Σ Q_P must be at most 1e-9 × its A_W × its largest |w_f| + 1e-6 × the sum
  of |A_f u_f| over its pockets' solid faces (`ComponentSolidFlux`'s absolute sum, at the labelling), else
  `std::runtime_error` "scene error: sealed group with net inflow" (CM §5.5's solid pumping into a sealed region; a
  pocket without a wall and with Q ≠ 0 is one), and its lowest pocket is grounded (c = 0). The walls' w are doubles,
  hence 1e-9; the solids' face velocities are floats, whose net flux a solid keeps to 1e-6 (see Boundaries), and the
  wall term alone is 0 for a sheet at rest: a dryer pumping inside a sealed group nets its outlet and intake to float
  rounding (1.4e-10 m³/s in `test_air_boundaries` (d), which Task 7's threshold, 0 there, refused). G c = Q over the other
  pockets (G_PP = A_W(P), G_PP′ = −their shared area, c = 0 on the open components) is solved in double by Eigen's
  LDLT (`robin_ldlt.cpp`), and every wall between two components gets w_f −= c(c⁻) − c(c⁺). The leak is h |Q_P| per
  pocket before the correction, its sum and maximum in `CommitInfo`. The datum written is float(w_c,f) −
  float(c(c⁻) − c(c⁺)), each rounded to float before the subtraction: a correction that cancels w_c (a pocket sealed by
  a sheet in uniform motion) leaves exactly 0, where the difference in double left ±1e-17 m/s, whose divergence the
  float solve could not resolve (its float dot products underflowed: 1000 iterations at a relative residual of 1e10;
  the solve now also scales b by a power of two, see Run a scene, which this exact cancellation does not need).
- **The pocket level** (CM §5.5). Each `robin_solve` saves every component's mean of x (each INTERIOR cell once, the
  fixed-order sums of `components.h`); after the commit's solve each pocket's x is shifted by a constant to its saved
  mean, so that J_c on its walls is continuous with what the sheet felt. `commit` throws `std::logic_error` "pocket
  level undefined: run robin_solve first" when the step has a pocket and no `robin_solve` ran since `begin_step`.
  `components()` gives the last solve's Q and mean of x; after the commit, Q after the correction (0 on the pockets)
  and the means after the shift.
- **The warm start** (CM §5.6, §7.7). The commit writes the step's pressure impulse per cell P into channel 5 of its grid and
  copies x into channel 4 (z, dead after the solve), neither of which the next step writes while the grid is `last` (it counts the
  reseeding in channel 3 of `last` and the P2G in channel 4 of the new grid; the gauge writes the node values of `last`'s x into its
  channel 3). `warm_start_J(J0)`, after `begin_step`, looks each wall's two cell centres up on `last`, from `fine_level` down to the
  leaf that holds them (a coarser leaf after a band move gives its own value, a cell that is not INTERIOR 0), and gives
  J0_f = ρ τ_f A_f (P⁺ − P⁻), the previous step's pressure impulse on the current walls; all zeros when the previous step committed
  no P (the first step, a commit without a sheet). Until Task 16 it gave ρ τ_f A_f (x_c⁺ − x_c⁻), the cycle's gauge. P's k reads
  the walls' velocity of the commit (w_c) where J_c's K reads `begin_step`'s datum: the two differ by the change of the wall's
  velocity times the difference of the two cells' other faces along the axis, over 4, which is 0 where w_c is the build's datum
  (S2's prescribed scenes, a sheet at rest) and second order in S3, and reaches only the warm start's agreement with J_c and `pc`,
  never J or J_c.
- **`step_prescribed`** (S2 §3.2, S2's own scenes): `begin_prescribed` (the scene's sheets at t and their velocity over
  the step, `begin_step`, and per wall (N v)_f = n_f · v at the crossing); when the step has a pocket, one `robin_solve`
  with σ̃ = N v and the default β_f = σ_s A_f |τ_f| (σ_s of the wall's sheet, which the scene requires of an interface
  sheet when it loads; a wall with τ 0 closed), which defines the pockets' level; then `commit(w_c = τ N v)`.
- **Determinism.** No float atomics: the datum write, J, the warm start and the level shift are per wall or per cell,
  the means and the solids' flux the fixed-order sums of `components.h`, Q, G and the correction host loops in the
  walls' order. Two Robin solves with the same inputs give the same x, J and ν bit for bit, and a commit after Robin
  solves the same u^{n+1} and J_c as a commit without one on an open component (`test_air_robin` (d)).
  **Amendment (2026-10-27, S7 ruling R11).** Under S7's s7 profile the Robin solve is warm-started (`acceleration.robin_warm`, true
  under s7, false under legacy; the solve starts from the previous solve's x, the commit from the step's last Robin solve's): two
  solves of the same inputs in one step no longer give the same bits, and a commit after a Robin solve no longer gives the same
  u^{n+1} as one without; the tests that assert it run with `robin_warm` false (S7 §7.3 (i);
  [doc/aero-s7-measurements.md](../../doc/aero-s7-measurements.md) §3.1.2).
- **On the device** (S7 A11, A13, §9.2; the plan's Task 10). `robin_solve_device(d_σ̃, d_β, d_J, d_ν, tol, warm)` runs the
  Robin solve's statements above in their order with device arrays (one double per wall of `walls()`): the input check, the
  air's datum σ_air and the Robin factor (`RobinDatumAsync`), b, the recentring flags, the solve (`projectSolveAsync`: the CG
  graph without a readback, or the loop under the legacy profile), the solve's `SolveInfo` into the step record's next slot
  (`CgSlotKernel`, `CgResult`'s cases on the device; `HostSlotKernel` for the loop), the recentring, the walls' sides and the
  readouts J_x, J and ν (`RobinReadoutAsync`; J = J_x − J_prev,mat − K with `__dadd_rn`, the host's operand order: Task 11, Task
  10's review M-1). Nothing synchronises: the input check (β ≤ 0, σ̃ not finite) and the ν check are error words of the step
  record, thrown at the step's end (the commit's read) with `robin_solve`'s messages; the step's iterations come from the slots
  (`record_solves`, the ledger's `poisson_iters`). At most `kMaxRobinSolves` = 64 a step (the 65th throws `std::logic_error`);
  `warm` must be 0 and `tol` > 0 (`std::invalid_argument`). `robin_solve` (host arrays) is the same path after an upload through
  pinned staging, with one packed readback and both checks thrown at once (83a5db6's behaviour). `walls_device()` is `walls()`'s
  bytes on the device (uploaded at the labelling with their components, no synchronisation); `warm_start_J_device(d_J0)` and
  `probe_device(d_m_a)` are `warm_start_J` and `probe` into device arrays (the probe's three slots and its sums M_dd, Σ m_a in the
  record: the ledger's probe columns at the step's end; `ProbeSumsKernel` adds each sum in the walls' order on one thread, the
  host's order); `robin_sweep_words_device()` points at the record's copy of the last Robin solve's words (`RobinSweepWords`: its
  `SolveSlot` and the ν check's first wall, for the driver's per-sweep copy). The recentring flags without γ (a step without a
  pocket, or with one component) are what `LabelComponents` leaves, so `SetRecentreFlags` is skipped while the labelling's groups
  stand (`RobinState::identity_flags`, cleared by a solve with γ and at a dropped step, set again by the commit;
  `air::RecentreFlagsMatchSkipped` checks the state word for word, `test_air_robin_device` (f)). The kernels are the host loops'
  expressions operand for operand: `test_air_robin_device` compares every readout bit for bit with 83a5db6's host loops on the
  same downloads (`kCheckRobinDevice`, test-only).

## The gauge: the step's pressure impulse

CM §7.7, S2 §4.3 v0.4 and P16 (`robin.h`, `air_solver.cu`). Cirrus transports the velocity as a covector along its flow map: every
face of a flow-map cycle takes u* = matTᵀ m₀(ψ), m₀ sampled on the cycle's first grid (the impulse is reinitialised at flow-map phase
0, every `flowmap_stride` steps), and since (∇u)ᵀu = ∇(|u|²/2) the projection removes the gradient of a gauge φ with
Dφ/Dt = p/ρ − |u|²/2 accumulated along the fluid paths since the reinitialisation, not of the pressure. Cirrus's x is that gauge
(measurements §2.2): its jump J_x,f = ρ τ_f A_f (x⁺ − x⁻) repeats the cycle's total within a cycle (V2's impulsive plate committed
−1.140144968e-4 kg m/s at its steps 1 to 4), and at phase 0 it holds the kinetic jump h ρ τ A [|u|²/2] beside the pressure's. The
solver converts it per wall into the step's pressure impulse J_f = ρ τ_f A_f ([Δ_mat x] − h [|u*|²/2]), jumps c⁺ − c⁻ (CM §7.7):

- **The phase.** `flowmap_phase()` is `time_step_counter % flowmap_stride` of the step being built: the step in progress between
  `begin_step` and its commit, the next step outside one. Phase 0 restarts the gauge. The ledger's column `phase` holds each step's.
- **The gauge terms** (`begin_step` with a sheet, after the walls are built, uploaded and their build datum written into u*): per
  wall, at its owner c⁺ and its lower cell c⁻, k = |u*|²/2 (per axis the mean of the cell's lower face and of the next cell's: a
  leaf of its level, a coarser leaf's lower face or the mean of the four finer ones; squared, summed, halved) and, at a phase above
  0 when the previous grid holds a committed x, xp = the previous commit's x at the cell centre traced back one step:
  ψ(c) = `SemiLagrangianBackwardPosition(last, c, h, …)` with uⁿ's node velocities (channels 0 to 2 of `last`, the step's
  advection's), moved onto the cell's present side of the current walls and x sampled there on ψ's side of `last`'s walls (below);
  xp = 0 at phase 0. Then J_prev,mat,f = ρ τ_f A_f (xp⁺ − xp⁻) and K_f = h ρ τ_f A_f (k⁺ − k⁻), one kernel over the walls (part of
  the ledger's `walls_ms`).
- **The present side and the trace's side** (Task 16's review; S2 §4.3 v0.5, Task 17). A cell next to a wall of the current grid has
  a present side along the wall's axis: above a wall on its lower face (it is the wall's c⁺), below a wall on its upper face (its c⁻);
  a cell between two walls of the current grid has both. Each such wall has a **predecessor**, its own sheet's previous position: of
  `last`'s walls on the faces F−1, F and F+1 of the cell's column (F the wall's face; the CFL keeps a sheet within half a cell per
  step), each identified with its material point (the previous grid's side table holds the wall's triangle t and barycentric point
  b; x_t(b) at xⁿ, the sheet's current positions), the one whose material point lies within 0.5 Δx + 1e-3 Δx of the current wall's
  triangle plane, its distance along that triangle's normal from the wall's crossing point (Task 17's fix round 2; before it the
  distance to F's plane along the axis, which lost the walls of a sheet moving along itself), the nearest when several do (ties: the
  lower face). The clamp keeps v0.4's trigger and plane: when the cell of `last` that holds ψ has a wall W of `last` on its face
  toward the present side, ψ moves across W's plane onto the present side, 1e-3 Δx beyond it (`SemiLagrangianAtWalls`'s clamp,
  `wall_cross.cuh`), if W lies at the predecessor's face F′ or ψ's column has no wall of `last`
  at F′ (a tilted sheet's wall a face off in the next column). A W elsewhere while ψ's column has a wall of `last` at F′ is another
  sheet's previous position (a sheet that left, the far side of a layer) and is crossed freely: ψ stays. In the cell's own column
  only the predecessor's wall is crossed; with one layer per column every W is, as before, so that a single sheet's results are
  Task 16's bit for bit. A cell with walls on both faces applies both, so ψ ends between the two predecessors' faces (the previous
  layer), and neither wall's clamp crosses the other wall's predecessor face: not where ψ's column has no wall of `last` at F′
  either, as when a stream carries ψ past the edge of the shorter of two layers (`test_air_folded` (c7): the edge cell's P against
  its neighbour's 0.011 of the jump across the lower layer, 1.012 before Task 17's fix round 1). A layer thinner than half a cell,
  whose two sheets' crossings shared a face F′ of `last` (a face keeps one wall, the nearer crossing), gives both walls of its cells
  F′ as their predecessor; such a cell samples the mean of `last`'s two one-sided values at F′ (ψ placed 1e-3 Δx below and above
  F′'s plane, each clamped along the other axes; Task 17's fix round 4): `last` does not resolve the layer, and the mean is the
  unbiased estimate of its x. The ledger's `trace_shared_face` counts those cells, one per pair of walls: 2704 in `test_air_folded`
  (c9), where each sheet takes −0.028 and −0.045 |J₁| (about ±0.5 with either side alone), and 52 at the 60° V's steps 5 and 12
  and the 20° V's step 3, the fold's last column with two walls. A wall without a predecessor (no wall of `last` within a face of it
  whose material point lies within half a cell of the wall's plane: a sheet that moved more than that, or entered the column, or
  whose old wall lies more than a face from its face, or whose old crossing shared a face of `last` with another sheet's nearer one)
  takes v0.4's clamp, W crossed (not the face of the cell's other wall's predecessor, another sheet's old position), and is counted:
  the ledger's `trace_no_predecessor`. It is 0 in every step of V2's runs, of the parallel folded scenes and of `test_air_folded`
  (c1) to (c7) and (c9) and `test_air_snapshot`; in the V scenes 0 at 8 of the 60° V's 9 traced steps and 5 of the 20° V's, 52 or
  520 at the others (measurements §4.6): a row the folded plate's free edge enters; at the 20° V's first traced step, after the 5 ms
  first step, crossings along x slid 1.41 faces, two faces in 8 of its 18 rows, beyond the faces F ± 1 searched; and in its column
  two cells from the fold, where the plates cross 0.76 Δx apart, a face both crossed in `last`, which held only the nearer crossing
  (with the distance to F's plane along the axis, before fix round 2, 156 to 988 per traced step: the inclined plate's walls along
  x, whose crossings slide along x as it rises); 2704, every wall, in (c8), a plate moved 1.64 Δx in one step (outside the CFL on purpose: its walls two faces up), where
  the fallback takes the cell under the new wall across the old one (its P against the cell two below 0.018 of the jump across the
  old wall; −0.997 with the fallback's crossing taken out). A cell that changed sides since `last`'s walls (the sheet passed its
  centre between the two builds, S2 §4.7(e)) so takes its present side's x, not the other side's, whose jump is the cycle's
  accumulated gauge. The walls' kernel and the cells' pass take the sides from the same device function (`PresentSides`,
  `src/air/robin.cu`). Task 14's guard (no clamp in a cell of `last` between two walls of `last`) and its exception are gone: the wall
  bits could not tell one sheet's old face from another's, the material point can.
- **The two side tables** (S2 P3 and §4.9 v0.5). The predecessors read `last`'s slots, which a single array would lose to the step's
  build: `AirSolver` keeps two `WallBlockArray`s and swaps them at each `begin_step` with a sheet before the build (no copy).
  `wall_blocks()` is the newest grid's, which the face rule, the datum write and the solids' flux read as before; restore and discard
  swap them back (see Snapshot, restore and discard). The side table's memory doubles: Task 14's scenes needed 16 to 784 blocks of
  48 KB, 0.8 to 36.8 MB, now twice that.
- **Measured** (`test_air_folded` (c); measurements §4.5, §4.6; impulses over |J₁|, J₁ the sheets' first step, so with their own
  signs). Where the sheets move together, each sheet at the layer change: one cell apart moving up +0.047 and −0.024 (Task 16's code,
  the joining cell sampling the outside: +0.553 and −0.530), moving down +0.027 and −0.015 (+0.533, −0.521), two cells apart moving
  up +0.031 and +0.013 (+0.542 and +0.013; the pair +0.044 against +0.556). Where one sheet departs, the cell still in the layer
  against the cell that joined it, P over the first commit's jump: 0.0047 and 0.0011 as before, and 0.0047 for the top one of three
  sheets (1.0045 with Task 14's exception, which crossed the departed sheet's old face; the three sheets' sum then +10.4, now +0.21);
  each sheet there carries the widening layer's suction, about ±4. The scenes' layer change (step 5, phase 4): `folded_layers_1cells`
  +0.357 and −0.327 (J_norm 0.686 against 1.624), `_2cells` +0.175 and −0.121 (the pair +0.054 against +0.547): within 0.08 and 0.10
  of what the same steps give without any trace (`flowmap_stride` 1, every step at phase 0), whose own layer change is below.
- **Not covered** (what remains):
  - **A close pair's layer change itself.** At the scenes' layer change each sheet takes about ±0.3 |J₁| (one cell apart: +0.28 and
    −0.34) and ±0.2 (two cells: +0.17 and −0.22) with opposite signs at `flowmap_stride` 1 too, without any trace, the pair's sum
    within 0.06: the discrete layer jumping a face, S2 §4.7(e)'s staircase artifact for a layer between two sheets (a single plate's
    is about 0.1 m_a v per crossing). In a one-cell layer at phases 2 to 4 each sheet takes up to ±0.095 more where many of the
    layer's band faces take the semi-Lagrangian fallback (`faces_replaced_sl`, S2 §4.7(b): another gauge than their neighbours'),
    which stride 1 does not show; Task 17's change does not touch it (the scenes' other steps are as before to the seventh digit).
  - **A wall without its own old wall within the search**: a sheet faster than half a cell per step ((c8)); a crossing that slides
    more than a face along the wall's axis in a step (a sheet inclined to the axis moving off its normal: the 20° V's 5 ms first
    step, 1.41 faces); a sheet that entered the column (a free edge); a face both of two layers crossed in `last`, which holds only
    the nearer crossing (two layers within a cell of each other: the 20° V's column two cells from its fold). No predecessor, v0.4's
    clamp, counted in `trace_no_predecessor`. A sheet moving along itself keeps its predecessors since fix round 2 (the distance to
    the current wall's plane). The search stays F ± 1 (Task 17's fix round 3): the 20° V's walls two faces off needed a first step
    outside the CFL (the plates 0.51 Δx up in 5 ms from rest, the air's speed 0), which the coupled runs cannot take. Inside a layer
    the fallback can again cross another sheet's old face, the error Task 14's guard was for, unless that face is the predecessor of
    the cell's other wall. A cell the sheet passed by more than a cell (two faces in a step) takes no clamp at all where its point lies
    a cell or more beyond the old wall (v0.4's limit).
  - **A layer thinner than half a cell** (a fold's last cells; `test_air_folded` (c9)): the mean of `last`'s two one-sided values
    at the shared face estimates the layer's x, which `last` does not hold; it is the layer's own only for a layer whose x lies
    midway between the outsides' (two sheets moving together, (c9): the ratio of the cell's P against the cell above's to the jump
    across the face −0.033, each sheet −0.028 and −0.045 |J₁|; either side alone, fix rounds 2 and 3: +0.48 and −0.54, each sheet
    about ±0.5). Since the step is linear in the traced x, the V scenes' three steps with such cells sit between the two sides' (the
    60° V's step 5: each sheet −0.022 and +0.011 |J₁|, −0.016 and +0.007 above, −0.029 and +0.016 below; measurements §4.6).
  - **ψ outside the cell's column** is matched by face index: W counts as the predecessor's sheet when it lies at F′ or ψ's column has
    no wall of `last` at F′, so two tilted layers whose other sheet's previous wall lies at F′ in ψ's column leave the own sheet's (a
    face off) uncrossed; and where ψ's column has no wall of `last` at F′ (the own sheet absent there) any W is crossed, another
    sheet's old face included. Covered (Task 17's fix round 1): that face is never crossed when it is the predecessor of the cell's
    other wall, a cell between two layers whose ψ leaves past the edge of the shorter one ((c7)). Not covered: a cell with one wall,
    where only two layers whose edges meet without overlapping can put another sheet's old face there. ψ more than a cell beyond the
    predecessor's face is not clamped, as before (the CFL keeps ψ within it).
- **The sample on ψ's side.** In `last`'s band (a locked leaf tile of `fine_level`, where `last`'s walls are), xp is the x of the
  leaf cell that holds ψ plus, per axis, ψ's offset from its centre times the difference to a neighbour of its level that is
  INTERIOR and that no wall of `last` separates from it: toward ψ when there is one (an interpolation), else on the other side (an
  extrapolation), else none. Elsewhere it is Cirrus's `InterpolateCellValue` with `last`'s node values of x (written into channel 3
  of `last` by `CalcLeafNodeValuesFromCellCenters`, which also refreshes `last`'s ghost x from their parents). CM §7.7 and the plan
  take Cirrus's sampling everywhere; its node values average the cells around a node on both sides of a wall, so at the walls'
  cells it mixed the two sides' x, whose jump is the cycle's gauge, into the material increment: V2's plate committed 11.6 % of
  −m_a v₀ at steps 2 to 5 at h = 1 ms (16.5 % at the Driver's 1.41 ms), about the fraction of a cell the fluid moves per step, where
  0 is due. On ψ's side it commits 0.16 % (`test_air_gauge` (a)).
- **`robin_solve(σ̃, β, J, ν, info)`** writes the air's datum σ̃_air,f = σ̃_f − (J_prev,mat,f + K_f)/β_f (σ̃ at β = +∞), so that the
  solve's own ν = σ̃_air + J_x/β is σ̃ + J/β with J = J_x − J_prev,mat − K, and returns that J and ν = σ̃ + J/β (checked against the
  solve's ν to 1e-12 of the terms; `std::logic_error` otherwise). Q and the means of x are the solve's (Q of the datum τ σ̃_air).
- **`commit(w_c, J_c)`** returns J_c = J_x,c − J_prev,mat − K with the same terms (`last_commit_J()` keeps it, and `air_run`'s
  `J_per_step.csv`, the ledger's `J_norm` and `mom_tan`, with the step's jump [x] − [xp] − h [k], read it). Between the level shift
  and the gradient one kernel over the leaf tiles writes P = (x − xp) − h k into channel 5 on every INTERIOR leaf cell (0 on the
  others), xp and k by the same device functions as the walls' (the node values of `last`'s x those of the walls' pass: they are
  computed once per step, nothing writing channel 3 of `last` in between; k from u*, whose walls hold w_c): the step's pressure
  impulse in x's units, p = −ρ P / h (AIRDUMP2's `pc`). The two passes together cost 1.2 ms per step at phases 1 to 4 on V2's plate
  (405,504 leaf cells, level 6; `test_air_gauge` (a)): the walls' pass with the node values 0.93 ms (part of `walls_ms`), the cells'
  pass 0.28 ms (part of `commit_ms`), about 3 ns per leaf cell, 4.5 ms per step at S2 §6's 1.5 M cells; computing the node values
  in each pass cost 2.0 ms.
- **Measured** (`test_air_gauge`, measurements §2.2). V2's impulsive plate: step 1 (phase 0, from rest: J_prev,mat = 0 and K = 0
  exactly) commits Task 13's −1.140144968e-4 kg m/s; steps 2 to 4 commit 0.16 % of it, where the gauge repeated it; the warm start
  equals the previous J_c to 1.7e-8 of max |J_c| at step 2 and 1.1e-7 at step 6 (phase 0). A static 20 × 20 cm plate at 10° in a
  6 m/s stream (level 5, 0.3 s): C_L 0.286 from J over the last 0.1 s; the kinetic term K is C_L 0.030, a tenth of J, where
  Bernoulli outside the sheet would make it J itself: the walls' cells lie in a slow layer of a few cells along the staircase
  (u 0.5 to 3.5 m/s at c⁻ and c⁺ against about 6 m/s outside it), where |u|²/2 is small; the committed flow's own kinetic jump
  there is C_L 0.051. The steps' J of a flow-map cycle sum to its phase-4 J_x less its K's within 0.9 % (with Cirrus's two-sided
  sampling in the trace, 40 %).
- **Layer changes.** When the walls move to the next face layer at a phase above 0, the cells between the old wall and the new one
  change sides; with the present side their material increment is their new side's (measurements §2.2). The level-5 V2 plate's
  layer change at step 2 (phase 1) commits 5.2 % of m_a v₀ along the motion (the gauge's increment there was 6.4 %; with the trace
  one-sided to `last`'s walls alone, 104 %: `test_air_gauge` (a) bounds it at 10 %), its next at step 10 (phase 4) 12.4 % against it
  (14.3 %; 21.1 %), the strip's at step 7 (phase 1) 8.6 % (8.7 %; 10.6 %), and the oscillating plate's at step 44 (phase 3) 5.9 times
  the model's reaction (6.0; 10.7), whose in-phase fit is 1.0825 of the reference again (1.0745; 1.1522). What is left is S2
  §4.7(e)'s staircase artifact of a layer change, about 0.1 m_a v per crossing, as before Task 16.
- **What it does not do.** (1) A flow-map-phase sawtooth: on the lifting plate the step's J gives C_L 0.40 at phase 0 and 0.30,
  0.25, 0.27, 0.21 at phases 1 to 4, the same in every cycle. `flowmap_stride` 1 makes every step a phase-0 step (no trace,
  J = J_x − K) and removes the pattern, at the cost of the flow map's long-range transport; S2's cost benchmark (Task 15) and S3's V4
  measure strides 5, 3 and 1. (2) The approximations CM §7.7 accepts: one semi-Lagrangian step for the trace, u* in the kinetic term,
  the faces whose back-march crosses a wall in another gauge.
- **Without a sheet** (the Driver's runs, `begin_step(t, h)` and `commit()`) none of this runs: no P is written (AIRDUMP2's `pc` 0)
  and the smoke sphere's oracle comparison is unchanged (criterion v2: frame 0 byte-identical, frame 10 at 0.45 to 0.52 of the
  floor against `oracle_A`, and after the review's fix at 0.48 to 0.54 against `oracle_B`, the nearest of that run).

## The added-mass probe

S2 §4.8, P11; CM §7.6 (`AirSolver::probe(m_a)`, `robin.h`). Valid between `begin_step` (with a sheet) and the commit, at most once
per step; it throws `std::logic_error` naming the call before the first `begin_step`, after the commit ("committed already"),
after a failed `begin_step`, for a second probe in a step ("probed already") and on a solver without a sheet.

- **The three solves.** For d = x, y, z, ν^(d)_f = n_f · e_d with n_f the normal of the wall's triangle at xⁿ as the build took it
  (a rigid translation of the whole interface along e_d). The right-hand side b = C ν^(d), (C ν)_c = Σ_f s_{c,f} A_f τ_f ν_f, is
  built from the walls alone (`WallOnlyRhs`): b := 0 on every leaf cell, then each wall's term of its lower cell c⁻ (+A_f τ_f ν_f)
  and of its owner c⁺ (−A_f τ_f ν_f) added in six passes, per axis the owners and then the lower cells, each pass writing a cell at
  most once, so the additions come in a fixed order without atomics. It is not the divergence of the stored face velocities,
  which would add D_O u* and the solids' flux. The solve L q^(d) = −C ν^(d), Cirrus's A x = C ν (x = −q/ρ), is the projection's
  solver and settings (`GMGSolver::solve`, tolerance 1e-6, at most 1000 iterations) with no wall blocks, so that every wall-bit face
  is closed (the face rule's factor 0: CM §7.6's L, the walls closed), and without recentring (`SolveWallsClosed`); it prints no
  MGPCG line. The readout is (Cᵀq^(d))_f = ρ τ_f A_f (x⁺ − x⁻), J's formula and sign (S2 §4.3).
- **Pockets.** The probe solves on the open components (CM §7.6): a wall's side in a pocket gets no term (b = 0 on the pockets'
  cells), and after each solve x := 0 on them (`ZeroComponentCells`). A wall with a side in a pocket gets the value of that mask
  (its open side against x = 0; a wall between two pockets 0); CM §7.6 keeps such a wall's previous m_a, which is the caller's to
  carry (S3 carries m_a per triangle between probes, S3 §4.4): these are the walls whose `pocket_side` is 1 (see Components).
- **The result.** Per wall of `walls()`, m_{a,f} = max(0, −Σ_d ν^(d)_f (Cᵀq^(d))_f) (kg) into `m_a`; a `ProbeInfo` with the three
  solves, M_dd = ν^(d)ᵀ 𝔸 ν^(d) = −Σ_f ν^(d)_f (Cᵀq^(d))_f (M_zz, the heave's for a sheet normal to z, which V2 compares with the
  impulsive added mass), tr M_a = Σ_d M_dd and Σ_f m_{a,f} (equal to tr M_a when no wall's term is negative, as for any flat plate).
  The test hooks give the readouts (`LastProbe`).
- **What it leaves.** The face velocities (channels 6 to 8), the dye, the type bytes, the side table and the step's Robin state
  (the saved levels, Q, the components' table and recentring, which the next Robin solve and the commit set anew); channels 0 to 5
  of the new grid are the solves' scratch, as for any solve, and nothing reads them before the next solve. A commit after a probe
  equals one without it bit for bit (`test_air_probe` (b)).
- **Measured** (`test_air_probe`, the 10 cm plate in the open 1 m box at `fine_level` 5): tr M_a = 5.70e-4 kg for the plate normal
  to z, 1.044 times the square plate's 0.455 ρ c³ = 5.46e-4 kg (the exact comparison is V2's, S2 §7 test 11), the x and y probes
  without a term (no iteration); tilted to the normal (1, 2, 3)/√14, tr M_a = 5.69e-4 kg and M_dd / tr M_a = 0.071, 0.286, 0.643,
  n_d² to three digits (a flat plate's tensor is m_n n nᵀ). The probe of the plate normal to z took 9.0 to 10.9 ms (the z probe's solve of 15 iterations;
  the x and y probes have no term), the commit 10.3 to 12.0 ms (15 iterations), on 118,784 leaf cells (its ledger).
- **`air_run`** runs it every `probe_stride` steps from the first (`step_prescribed(t, h, &probe)`, between `begin_prescribed` and
  the commit) and prints `probe at step N: tr M_a ...`.

## The ledger

S2 §4.10, P14; CM §10 (`src/air/air_ledger.h`; `AirSolver::ledger_row(path)`, `ledger_values()`). `AirSolver` keeps the row of each
step: `begin_step` fills the step's counts (its `StepInfo`), the leaf tiles locked, the hash load, Cirrus's phase timers and the
walls' and the components' times; each `robin_solve` adds its solve and time; the probe sets its own columns; the commit adds its
solve, the leak, J_norm, mom_tan, the largest speed and its time. `ledger_row(path)` appends the row of the last committed step to a CSV file, its
header lines first when the file does not exist or is empty; it throws `std::logic_error` when no step is committed since the last
`begin_step` (during a step, after a restore or discard that dropped the step, before the first). The columns, the struct's fields,
the header line and the rows come from one table, `AIR_LEDGER_COLUMNS`, so they cannot drift apart:

| Column | Meaning |
| --- | --- |
| `step`, `t`, `h` | the step's number from 1, its start time and size (s) |
| `phase` | the step's flow-map phase, `time_step_counter % flowmap_stride` (0: the cycle's reinitialisation; see The gauge) |
| `n_leaf_cells`, `n_particles` | the new grid's leaf cells and the particles after the step's advection |
| `n_band_tiles`, `n_locked_tiles` | leaf tiles of `fine_level` with a triangle list (the band); leaf tiles locked (the band's and the solids', every level) |
| `n_walls`, `n_solid_faces` | the step's walls; the faces a solid prescribes next to the fluid |
| `n_components`, `n_pockets` | the components and those without a DIRICHLET cell (0 without a sheet: no labelling) |
| `poisson_iters`, `poisson_residual` | PCG iterations summed over the step's Robin solves and its commit, and the largest final relative residual among them (1e-6 is the tolerance) |
| `commit_iters` | the commit's solve alone |
| `probe`, `probe_iters` | 1 when the step ran the added-mass probe on its walls (else 0, and the probe's columns are 0); its three solves' iterations, summed |
| `m_a_trace`, `m_a_heave` | Σ_f m_{a,f}, the probe's per-wall added masses after the clamp at 0 (kg; CM §10's m_a, tr M_a when no wall's term is negative); M_zz = ν^(z)ᵀ 𝔸 ν^(z), the z probe's own (kg; V2 compares it with the impulsive added mass) |
| `leak_sum_m3`, `leak_max_m3` | h \|Q_P\| per pocket before the commit's correction: sum and maximum |
| `J_norm` | Σ_f \|J_c,f\| over the walls (kg m/s; CM §10), J_c the step's pressure impulse (see The gauge) |
| `mom_tan` | CM §10's tangential staircase mismatch \|Σ_f J_c,f n_f − Σ_f A_f (q(c⁻) − q(c⁺)) e_f\| = \|Σ_f ρ A_f D_f (τ_f n_f − e_f)\| with D_f = [x] − [xp] − h [k], the step's jump of the pressure impulse in x's units (kg m/s; see The gauge), 0 without walls and exactly 0 for a sheet whose walls are all faces along its normal |
| `trace_no_predecessor` | the step's walls without a predecessor in the gauge's material trace (see The gauge: no wall of the previous grid within a face whose material point lies within half a cell of the wall's triangle plane; such a wall takes v0.4's clamp); 0 when the step traces nothing (phase 0) |
| `trace_shared_face` | the step's cells whose two walls along an axis have one predecessor, a face of the previous grid (a layer thinner than half a cell, whose two sheets' crossings shared that face; see The gauge): their trace samples the mean of the previous commit's two one-sided values at that face; one per cell (a pair of walls); 0 when the step traces nothing (phase 0) |
| `max_speed` | the largest \|u\| on the faces of u^{n+1} (m/s), the speed of the next CFL step size |
| `hash_load_max` | the largest tiles / hash entries over the levels after the adaptation (the run stops above 3/4) |
| `snapshot_ms`, `restore_ms` | the snapshots' and restores' cost since the previous step |
| `labelling_passes` | the component labelling's passes |
| `particles_removed_at_walls`, `faces_replaced_sl`, `scatter_skips` | the advection at walls' counters |
| `reseeding_ms`, `particle_advection_ms`, `adaptive_ms`, `p2g_ms`, `nfm_ms` | Cirrus's phase timers (whole ms; `adaptive_ms` includes the wall build, which runs inside the adaptation) |
| `walls_ms`, `components_ms`, `robin_ms`, `probe_ms`, `commit_ms` | the wall build and upload and the walls' gauge terms; the labelling, the table and the solids' flux; the Robin solves; the probe; the commit with its per-cell P (wall clock after a device synchronisation) |
| `cg_graph` | 1 when the step's solves replayed the CG graph (S7 A4) |
| `particles_erased_level`, `particles_erased_outside` | the particles erased by a level mismatch of their stencil and outside the fluid region (S7 A15) |
| `nfm_samples`, `nfm_samples_unresolved`, `nfm_samples_coarser` | the NFM pass's velocity samples, those no level resolved and those resolved coarser than their face's tile (S7 A15) |
| `adapt_passes` | the step's refine and coarsen passes (S7 A8) |
| `growth_calls` | the allocation calls (cudaMalloc, cudaFree, cudaMallocHost, cudaFreeHost) of the air's noted high-water growths since the previous row (the process's tally, `air::Growths()`: S7 P1's allocation gate; S7 Task 9) |

The step limit's counters (S7 A15, the plan's Task 11; spec §5.4): the five A15 columns are device counters of the step's record
(`FluidEuler::mStepLimit`, `FlowMap.h`'s `StepLimitCounters`): `MarkParticlesOutsideFluidRegionAsInvalid` counts the particles
it erases, the particles' advection those its quadratic stencil cannot sample at their level (a missing tile of that level; the
block's level test too), and the NFM pass every velocity sample of its marches (`NfmTally`, a face's tally): the level-returning
sampler `KernelIntpVelocityAndJacobianMAC2Level` (a copy of the boolean sampler's loop, which is unchanged) gives the level that
resolved it, -1 for none (a zero velocity, taken silently), and a level below the face's tile counts as coarser; each RK4 stage's four
levels go into the tally after the stage's last update (tallied where each sample is taken, as the plan wrote it, the march's compiled
arithmetic changed: the coupled V4 scene's bits from its sixth step). One atomic a warp (`AddWarpCount`); the counters only count
(`test_air_advection_walls` (d): the counts equal a per-item recount, `air::TraceStepLimit`, and the marches with and without a
tally are bitwise, `air::CompareTalliedMarches`; the coupled V4 scene byte for byte the commit before the counters). `AirSolver::step_limit_counts()` (and the facade's) gives the last committed
step's counts with its `particles_removed_at_walls`; the coupled runner sums them (`AeroSimulator::StepMonitors`) and prints the
sums, the largest a step and the rates per simulated second beside the step policy's monitors. The Driver's runs (the smoke
sphere) count nothing.

The header lines before the column names: `# floor_z` (m; `nan` without a floor), `# fine_level` (L_b), `# dx_band`,
`# particles_per_cell`, `# particle_life`, `# flowmap_stride`, `# rho`. Integers are written as such, doubles with 10 significant
digits. Sums are in double in a fixed order (J_norm and mom_tan over the walls on the host), counts are integers. `air_run` writes
`ledger.csv` below `output_base_dir` when the scene's `ledger` is true; `python tool/air_ledger.py ledger.csv [--plot out.png]`
prints the header lines, the steps and per column its minimum, mean, maximum and last value (the probe's columns over the steps
that ran it), and plots chosen columns against t when matplotlib is installed.

## Boundaries: open sides, solids, the dryer, the floor

The box scene's boundaries (S2 P7, P8, §4.5; `boundaries.h`).

- **Open sides** (P7). An `open` side's layer is one cell of `coarse_level` thick (6.25 cm at `coarse_level` 1), its
  cells DIRICHLET (p = 0); the grading may refine its tiles (measurements §3.5 saw the `y+` layer at level 2). After the
  face clear and the boundary velocities, `FluidEuler::applyVelocityBC` gives every DIRICHLET leaf cell the lower faces
  of the air inward of it (`ApplyOpenSides`; box scenes with an open side only, so the smoke sphere is unchanged). The
  walk goes inward from the cell's `coarse_level` cell along its side's normal, one coarse cell at a time, to the first
  coarse cell in no open side's layer, turning along the next side's normal where two open sides meet (at most three
  steps); the cell of the layer cell's level in that coarse cell, next to the layer and at the layer cell's other
  coordinates, gives each lower face: a leaf of that level its own face, a coarser leaf its lower face (the parent's
  face), finer leaves the mean of the faces that tile its face, recursively. The one face left as it is: the layer
  cell's lower face along its side's normal when the cell below it is in no side's layer, on a + side the face between
  the layer and the interior, which the projection sets. Where the walk ends in a `neumann` side's layer (the edge of an
  open side on the floor), the layer cell copies that layer's faces, the inflow velocity, its face to that layer
  included (a first version left that face at the clear's 0, and the `x+` layer's cells along the floor were all 0).
  This is a zero gradient of every velocity component through the layer, TVORTEX's slip rule (deleted with TVORTEX) made
  general across tiles, levels, edges and a refined layer. It writes no face that an INTERIOR cell's divergence sums, so
  b is unchanged; what it removes is the stagnant slab (measurements §3.5) that the next step's advection read beside
  the stream.
- **Solids** (P8). `scene.box.solids` lists up to 8 solids (`ParseBoxSolids`, strict as the rest of the scene: an
  unknown key, a missing key, a wrong type or a value out of range is a `std::runtime_error` that names the key, as
  `box scene: solids[0].outlet.ramp must be >= 0, got -1`). A cell whose centre (exact, in double) lies in a solid is
  NEUMANN (`cellType`, after the sides' layers and the spheres). Every face with a solid's cell on a side gets the
  solid's velocity at the step's time in `setBoundaryCondition` (the PROP pattern of upstream `FluidParams.h:1144-1212`):
  a solid's cell's three lower faces and the lower face of a cell whose lower neighbour is a solid's cell; the face rule
  gives these faces no conductance (a NEUMANN side), the divergence sums them. The pose is fixed: `velocity` is the
  fluid velocity on the faces, a rigid translation's at an instant. Containment and the face classification use
  exactly rounded double operations (no fma), so every kernel and the host agree on every cell.

  | Key | Meaning |
  | --- | --- |
  | `shape` | Required: `box`, `cylinder` or `sphere`. |
  | `center` | Required: `[x, y, z]` (m). |
  | `radius` | A sphere's and a cylinder's, > 0 (m). |
  | `size` | A box's `[sx, sy, sz]`, each > 0 (m); a box is axis-aligned. |
  | `axis` | A cylinder's, not zero (normalised): from its intake disc (−) to its outlet disc (+). |
  | `length` | A cylinder's, > 0 (m). |
  | `velocity` | `[u, v, w]` (m/s): the fluid velocity on every face of the solid; without it (and without `outlet`) the solid is at rest. |
  | `outlet` | A cylinder's only, the dryer: `{"speed": U, "ramp": seconds}` (U in m/s; `ramp` ≥ 0, default 0, no ramp). Excludes `velocity`, requires `intake`. |
  | `intake` | `true`, required with `outlet`: the −axis disc is the intake, whose velocity balances the outlet's. |
  | `dye` | `true` or `false`, with `outlet`; default `true`: the dye source in front of the outlet. |

- **The dryer.** A face between the dryer's cell and a cell outside it gets, by where that cell's centre lies along
  the axis (s = (x − c) · a, L the length): s > L/2, the outlet disc, U(t) a; s < −L/2, the intake disc, U_in(t) a (the
  fluid moving into the body); else the mantle, 0 (each as the face's component along its axis). A face between two of
  its cells gets U(t) a, the duct's flow, so that the velocity is continuous through the outlet for the interpolation
  and the back-march. U(t) = U min(1, t / ramp), and U_in = U A_out / A_in with A_out and A_in the discs' discrete areas
  projected on the axis (Σ A_f (n_f · a) over the outlet's faces next to an INTERIOR cell, minus that sum over the
  intake's): integer face counts per level, axis and side (no float atomics), recomputed by `UpdateDryerAreas` in every
  `applyVelocityBC` before the boundary velocities, so that U A_out − U_in A_in = 0 by construction on every grid; the
  intake is the full end disc, so U_in ≈ U (exactly U for a dryer whose two discs are congruent, as in
  `dryer_alone.json`). The dryer seeds particles in its nozzle volume, the outlet disc extruded by 2 D along the axis
  (`isInParticleGenerationRegion`), when the scene has no `seed` key or its `seed` lists `"nozzle"`.
- **The lock** (S2 §4.6). A tile whose box meets a solid dilated by `band_cells` cells of `fine_level`, or a dryer's
  nozzle volume, is locked (`FluidParams::boxLocksTile`; conservative for a cylinder: its axis-aligned bounding box, its
  slab along the axis and the infinite cylinder widened by the tile's half-diagonal must all meet the tile): at
  `fine_level` from the initial grid on (`initialLevelTarget`) and at every step (`MarkLockedTiles` before every refine
  and coarsen pass, with the sheet's band when there is one). A solid's cells and their face neighbours are therefore
  leaves of `fine_level`, and its outlet and intake keep their discrete shape (at `coarse_level` a 4 cm nozzle would
  not exist).
- **The mass balance.** `AirSolver` checks every solid on the face velocities after the boundary velocities, at its
  construction and after every `begin_step`'s adaptation (`SolidBalances`): the net flux out of the solid through its
  faces next to INTERIOR cells, Σ A_f u_f (n_f · e_axis), in double (per tile by a block reduction in a fixed order,
  then over the tiles on the host), must be at most 1e-6 × U A_out for a dryer and 1e-6 × Σ |A_f u_f| for a rigid solid,
  else `std::runtime_error` naming the step, the solid and the numbers. A solid's cell with an INTERIOR neighbour of
  another level (the lock failed) is a `std::logic_error`. `StepInfo::n_solid_faces` counts the faces.
- **The dye source.** Every step, after the advection and before the boundary velocities (`FluidEuler::AdvanceBegin`,
  where upstream's `applyDyeDensityBC` ran: its only source was TVORTEX's, deleted), the INTERIOR cells whose face with
  a dryer carries the outlet's velocity get dye 1 (`ApplyDryerDye`), for every dryer with `dye`.
- **The floor.** A `neumann` side is a NEUMANN layer one `coarse_level` cell thick: the air's floor is the top of the
  `z-` layer, z = 0.0625 m at `coarse_level` 1, where S3 and S4 put the contact plane. `AirSolver::floor_z()` gives it
  (quiet NaN when `z-` is open); the ledger's header prints it (see The ledger). A sheet within a cell of the floor closes no face
  (see Walls).
- **Only `AirSolver`.** The lock and the mass balance run in `AirSolver`'s steps, so `FluidEuler::init` refuses a scene
  with solids unless `AirSolver` built it (`mSteppedByAirSolver`): `air_run` runs such a scene through `AirSolver` (see Run
  a scene), and `Run_FluidEuler` (the Driver) refuses it.

## Advection at walls

S2 P9 and §4.7, with a sheet (`begin_step(t, h, d_x, d_v, d_known)`, `step_prescribed`): a particle does not cross the
sheet, the grid's flow map does not carry a face's value across a wall, and the P2G does not scatter across one
(`wall_cross.cuh`, Cirrus's advection, NFM and P2G kernels, `src/cirrus/IMPORT.md`). `begin_step` gives the step the sheet at
xⁿ, its per-tile lists and the step's counters (`AdaptHooks::walls`, `SheetWalls::advection`). Each test names its grid
and time level (S2 §4.7 v0.2).

- **(a) The particles** (on `last`, moved with uⁿ from tⁿ to tⁿ⁺¹, S2 §3.2 step 3). In the advection kernel, after the
  RK4 step, a particle whose tile of `fine_level` has a list of the sheet's triangles at xⁿ (the lists `begin_step` builds
  before the step: keyed by tile coordinate, they serve `last`'s tiles; one binary search per tile) tests the segment from
  its start to its end position against the list's triangles with the wall build's predicate (`CrossTriangle`, shared with
  `walls.cu`), after a test of the two boxes in float (each triangle's box is computed with its normal at the upload). A
  crossing removes the particle (`pos` = NODATA, erased after the advection; the reseeding refills an empty cell at the next
  step). The test is against the triangles, not the wall bits: `last`'s bits are the sheet at xⁿ⁻¹, and the new grid has
  no walls yet. A step that ends exactly on a triangle's plane crosses it; one that starts on it and leaves does not.
- **(b) The grid's back-march** (on the new grid G, the faces on the NFM path, `uw` < 1 − 1e-3). A face of a band tile (its
  tile's lock, which after the adaptation is exactly a list at xⁿ or a solid's lock, S2 §4.6) that is not itself a wall of
  G marches through `NFMBackMarchPsiAndTAtWalls` (`FlowMap.cu`; the stages of `NFMBackMarchPsiAndT` in the same order):
  stage i, which lives on chain grid i, is walked from its start to its end point against grid i's wall bits
  (`FirstWallCrossing`: the cells of `fine_level` from the start's to the end's, the faces in the order the segment meets
  them; a face is crossed when its owner, the cell above it along its axis, is a leaf of `fine_level` with that face's bit).
  Grid i's bits are the walls of its own step: the masked type assignment keeps them while the grid is in the ring (the side
  tables hold the newest and the previous grid's slots only, two arrays swapped per step, so the walk reads the bits alone). A crossing stops the march, and the face takes
  `SemiLagrangianAtWalls`: u(x_f − h uⁿ(x_f)) on `last`, uⁿ(x_f) = `InterpolateFaceValue(last, x_f)` at the face centre x_f,
  the back-traced point clamped to x_f's side of the first wall of `last` that the segment from x_f crosses (projected onto
  that wall's plane, 1e-3 Δx toward x_f; the clamped segment is walked again, at most three times, after which a segment
  that still crosses ends at x_f). The clamp walks `last`'s bits, the walls of the field the value is read from, as the
  march's stage on `last`, which covers the same interval, does. `InterpolateFaceValue` reads node values that average both
  sides, so the value is not one-sided (S2 §4.7(d)). G's own wall faces are not tested: their velocity is the datum, written
  after `AdvanceBegin`. The initial grid has no walls (it is not built with them), so a stage on it crosses nothing: every
  march of the first `flowmap_stride` steps has its oldest stage on it (`nfm_start_idx` 0), so a crossing during [t⁰, t¹]
  goes undetected in all of those steps, and the first step replaces no face. From rest that is harmless; it matters for an
  initial flow through the sheet (see Not delivered). With a sheet every face on the NFM path marches through this
  function, a face off the band without the walk: a first version that marched the other faces through
  `NFMBackMarchPsiAndT` made the NFM pass 15 % slower, two functions of about 8,000 instructions each run side by side by
  the warps of one pass (the band faces' march 1.8 times as slow, also with the walk removed); with one function the pass
  takes what it took.
- **(c) The scatter** (on G, after its walls are built, S2 §3.2 step 6). In the P2G kernel, a tile with particles whose
  3 × 3 × 3 tiles of `fine_level` include a leaf with a wall (a block of the side table, `mWallBlock` ≥ 0) loads the wall
  bits of its shared box (the tile and the cells around it) and the box of the cells that have one. A particle walks from its
  cell to each of its 81 targets (27 per velocity component) along x, then y, then z, a face at a time (1, 2 or 3 faces for
  a face, edge or corner neighbour, 2 along the component's own axis to its far target), and a target whose walk crosses a
  face whose owner has that face's bit gets nothing from the particle, neither velocity nor weight: the normalization by
  `uw` renormalizes the others, and a face left without weight takes the NFM path. A particle farther from the box of walled
  cells than its walks reach walks nowhere: the targets lie within c − 1 … c + 2 per axis of the particle's cell c, and so
  do the faces its walks cross, the y and z legs running at the target's x and the z leg at its y (a z face above a sheet
  one column below the particle's is crossed at x = c − 1; a first bound of c … c + 2 let a particle beyond a sheet's +x or
  +y edge scatter over it, `test_air_advection_walls` (c2)). A wall face itself, the lower face of its owner, gets nothing
  from the particles below it and its weights from the particles above it (its velocity is the datum).
- **The counters** (`StepInfo`; integer atomics, no float atomic is added): `particles_removed_at_walls`,
  `faces_replaced_sl` and `scatter_skips` (a particle, a velocity component, a target face), 0 without a sheet.
- **Without a sheet** (the Driver's `Advance`, `begin_step(t, h)`) `AdaptHooks::walls` is null: the advection and P2G
  kernels are their `<false>` instantiations, upstream's code, and the NFM pass marches with `NFMBackMarchPsiAndT`. The smoke
  sphere's oracle (criterion v2): `fluid0000.airdump` byte-identical, frame 10 at 0.46 to 0.53 of the floor against
  `oracle_A` in three runs.
- **Cost** (`test_air_advection_walls`'s stream scene, 20 steps, two profiles with Nsight Systems, the advection at walls on
  against off): per step the advection kernel +0.12 to +0.15 ms (of 0.63 ms), the P2G kernel +0.22 to +0.23 ms (of
  1.75 ms), the NFM pass within its noise (−0.41 to −0.23 ms of 21.0 ms).
- **Test hooks** (`air_test_hooks.h`): `SetAdvectionAtWalls` turns the three tests off for a solver with a sheet (the
  counters 0); `RecordReplacedFaces` and `ReplacedFaces` keep and give the centres and axes of the replaced faces;
  `SetParticles` places a test's own particles.
- **Not delivered** (S2 §9): the interpolation stencils still read both sides of a sheet (S2 §4.7(d), measured on V3), and
  a cell that changes sides keeps its advected velocity (S2 §4.7(e)). The initial grid carries no wall bits, so the
  back-march of the first `flowmap_stride` steps, whose oldest stage lies on it, does not see a crossing during [t⁰, t¹]
  (harmless from rest; it matters for an initial flow through the sheet); building walls on the initial grid needs an
  initial refinement of the band and is left to S2's follow-ups.

## Snapshot, restore and discard

S2 P10, §4.9 and §8 (`snapshot.h`; `AirSolver::snapshot`, `restore`, `discard`): a step can be taken back and redone, with
the same h or another (S3's redo, S3 §4.6: `discard`, h/2, `begin_step` again). Nothing of a grid is saved: the grid a
step recycles is one its NFM chain does not read (see The ring), and a step writes no older grid's data but scratch
channels, so a restore is a rotation of the ring and an upload of the particles.

- **What a step changes**, besides the new grid: the ring's order (`FluidEuler::rotateRing` recycles the spare into the new
  grid); the particles (compacted in place by `EraseInvalidParticles`, appended to by the reseeding, their `pos`,
  `start_time`, `impulse` and `matT` rewritten); scratch channels of `last`, each recomputed from its leaf data before it is
  read (0 to 2 the node velocities, 3 the reseeding's count, 9 the dye's node values, the non-leaf and ghost tiles'
  velocities and the ghost tiles' dye); the host values (`time_steps`, `time_step_counter`, the NFM query grid, the reseeding
  RNG `mReseedRng` and particle counter `mGlobalParticleCounter`, the dryers' discrete areas, the time); and `AirSolver`'s
  own (its step count, the warm start's flags and the last J_c, the step's walls, side table, components and saved levels).
  `last`'s leaf velocities, dye, cell types (wall bits included), channel 4 (x_c, which the gauge's trace reads) and channel 5
  (P, which the warm start reads) are not written: of the step's calls on `last`, `InterpolateVelocitiesAtAllTiles` writes
  channels 0 to 2 and the non-leaf and ghost velocities, `CountParticleNumberInLeafCells` and the histogram sort channel 3 (and
  the fine level's `mSerialIdx`, the same values), `CalcLeafNodeValuesFromCellCenters` channel 9 and the ghost dye, the gauge
  (see The gauge) channel 3 again with the node values of x and the ghost x, and the rest read it; `test_air_snapshot` (d)
  compares every leaf cell. The side table: `AirSolver` keeps two arrays of blocks (S2 §4.3 v0.5, Task 17), and each `begin_step`
  with a sheet swaps them before its build, which rewrites the other one from block 0, so `last`'s slots stay as they were for
  the step's material trace (The gauge); the grid before `last` loses its slots (nothing reads them: the advection at walls reads
  the chain grids' bits).
- **`snapshot()`**, valid only before `begin_step`: the particles' persistent fields, 68 bytes each (`start_time` a double;
  `pos`, `impulse`, `matT` 15 floats), gathered by one kernel into a compact device buffer allocated for the call (the
  snapshot holds no GPU memory between calls) and copied with one `cudaMemcpyAsync` into a pinned host buffer, which is
  kept and grows by half when too small. `gradm` and the sort fields are rewritten by every step before they are read, and
  `global_idx` is a tag that only the compiled-out VTK writer reads: neither is saved. Then the host values: the ring's
  grids in order (pointers, no data) and its time steps, `time_step_counter` (the flow-map phase), the position of the NFM
  query grid in the ring, the RNG, the particle counter, the dryers' areas, the Driver's time, and the solver's step count,
  warm-start flags and last J_c. A second snapshot replaces the first. **The lazy ring:** during the first
  `flowmap_stride + 1` steps a step appends a copy of the newest grid instead of rotating the ring, which a rotation back
  cannot undo, so `snapshot()` throws `std::logic_error` ("AirSolver::snapshot: before step 6 the flow-map ring holds 6 of
  its 7 grids ...") until the ring is full, before step `flowmap_stride + 2` (7) or later; S3's redo needs snapshots only
  after the first steps.
- **`restore()`**: the ring, which is the snapshot's or, after a step, the snapshot's rotated by one, rotated back
  (`FluidEuler::rotateRingBack`) and checked against the snapshot's order and time steps; the spare it puts back at grid 0
  is re-adapted by the next step from whatever topology it holds (the redo's new grid has the first run's leaf tiles). The
  particles are uploaded into the existing vector in their saved order, its size set to the saved count within its
  capacity, which never shrinks (`SmartResizeParticlesForInsert` only grows it, and `EraseInvalidParticles`, `thrust::remove_if`
  and `erase`, an in-place stable compaction, keeps it), so the storage stays where it is (the test checks its address).
  Then the host values, the RNG, the particle counter and the solver's counters. When a step began since the snapshot, its
  state is dropped: `walls()` is empty, there are no components and no saved levels, and the two side tables are swapped back:
  the dropped step built into the other array, so the newest grid (the snapshot's again) has its own slots and block indices,
  which the next step's trace reads as the dropped step's did (before Task 17 the restore reset its block indices: nothing read
  them). The snapshot stays, so that a redo can be restored again (S3 halves h up to three times). A restore undoes one
  step, the ring rotated back by one: after a second `begin_step` since the snapshot (or the last restore) it throws
  `std::logic_error`; without a snapshot it throws "restore without snapshot". A step in progress, or a failed one, ends.
- **`discard()`**: the end of a step without its commit (S2 §8), or of a failed `begin_step`, `restore()` of the snapshot
  taken before the step's `begin_step`; outside a step it throws `std::logic_error`, and without a snapshot as `restore()`.
  `restore()` ends a failed step too.
- **Cost** (`StepInfo::snapshot_ms` and `restore_ms`: cudaEvents around each call, summed over the calls since the
  previous `begin_step` and reported by the next one, for the ledger). `test_air_snapshot`, 562 k particles (38.2 MB): the
  first snapshot 8.0 to 8.4 ms, which pins the host buffer, then 4.3 to 4.4 ms a snapshot (the gather 0.18 ms, the copy
  2.9 ms at 13 GB/s over this machine's PCIe link, the rest the buffer's allocation and the events) and 4.4 to 5.0 ms a
  restore, over ten runs. At S2's budget of 10 M particles (680 MB, S2 §6) that is about 60 ms each way, within S2 §4.9's 0.1 s.
- **A redone step** equals its first run up to the P2G's float atomics (`test_air_snapshot` (a), (b)): the walls, the
  warm start, the counts and the particles after the step bit for bit, whether the step reseeds them all (step 10) or
  carries them over (steps 11 and 12), the same leaf tiles and cell types, and u, v and w within a relative L2 of 9e-8 to
  1.6e-7, the noise of two runs of one step.

## Dumps: AIRDUMP1 and AIRDUMP2

A dump holds every leaf tile of the grid at the end of a frame: the cell types and five channels
per cell, no particles. Little-endian: the header is the magic `AIRDUMP1`, then `int32` dim (8),
`int32` channels (5), `int32` cells per tile (512), `float32` h0 (the level-0 cell size),
`int32` max level and `int64` tile count; then one record per leaf tile, level by level: `int32`
tile coordinates ×3, `int32` level, `uint8` cell type ×512, `float32` data 5 × 512 (the channels
are u, v, w, vorticity and dye; u, v and w are the velocity components on each cell's lower faces;
the cell offset is `i*64 + j*8 + k`), which is 10,768 bytes per tile. The writer
(`air::WriteDump`) writes `<name>.tmp` and renames it at the end, so a file under its final name is
complete; both readers (`air::ReadDump` and `tool/air_dump.py`) refuse a `.tmp` file, a file
shorter than its header, a wrong magic or layout, a negative tile count, and a tile count that does
not match the file size (a truncated or corrupted file), which they check before reading the tiles.
The smoke sphere and every scene the Driver runs write AIRDUMP1, whose writer is unchanged since S1 (the oracle's frame 0 is
compared byte for byte, `cmp`).

**AIRDUMP2** (S2 §4.10, P14; `air::WriteDump2`) is what `air::AirSolver` writes for a scene with `dump_format` 2 (the default of
a box scene with sheets or solids): the magic `AIRDUMP2`, `int32` dim (8), `int32` cells per tile (512), `float32` h0, `int32` max
level, `int64` tile count, `int32` n_channels and n_channels channel tags of 8 bytes (ASCII, zero-padded): `u`, `v`, `w`, `vor`,
`dye`, `xc` and `pc`; then per leaf tile, level by level, `int32` tile coordinates ×3, `int32` level, `uint8` cell type ×512 (the raw
byte, bits 4 to 6 the wall bits, as in AIRDUMP1) and `float32` data n_channels × 512: 92 header bytes and 14,864 per tile. `xc` is
the grid's committed x, channel 4 after a commit with or without a sheet: the flow map's gauge (−ρ xc / h is p − ρ|u|²/2 at a
flow-map phase 0, and at a later phase the gauge accumulated along the fluid paths since the cycle's reinitialisation, over h:
measurements §2.2); `pc` is the commit's pressure impulse per cell P, channel 5 after a commit with a sheet (S2 §4.3 v0.4; the
pressure is p = −ρ pc / h; see The gauge). Each is 0 on a grid that holds none (the initial grid, a grid during its step; `pc` also
after a commit without a sheet). The first five channels are the same floats as AIRDUMP1's.

**The reader** `src/air/air_dump_reader.h` (header-only, standard library only, no Cirrus header, so C++17 and C++20 code may
include it: `test_air_dump_reader_cxx20` compiles it as C++20) reads both formats: `air::ReadDumpFile(path, tiles)` returns a
`DumpHeader` (format, dim, cells, max level, h0, tile count, the channels' tags; AIRDUMP1's are u, v, w, vor, dye) and fills
`DumpTileData` per tile (coordinates, level, the raw type bytes, the values with channel c of cell i at `data[c * cells + i]`);
`ReadDumpHeader` reads the header alone and `DumpChannel(header, tag)` finds a channel. It refuses (std::runtime_error naming the
file) what `air::ReadDump` refuses, before reading any tile: a `.tmp` name, a file shorter than its header, a magic other than the
two, a layout other than the writers' (AIRDUMP1: 8³ cells and 5 channels; AIRDUMP2: dim³ cells, 1 to 64 channels with non-empty
printable tags), a negative tile count and a tile count that does not match the file size. `python tool/air_dump.py FILE` reads both
formats (its `read_dump` gives the channels' tags too) and prints the format, h0, the maximum level, the channels and the leaf tiles
per level; `tool/air_compare.py` compares the channels two files share (u, v, w, vor and dye between AIRDUMP1 and AIRDUMP2), and its
table for two AIRDUMP1 directories is the one it printed before.

## The facade: `air::Air`

S2 P15, §8 (`air_facade.h`, `air_facade.cu`): the API that S3 consumes, C++17. The header declares S2 §8's block, `SceneDesc` and
`class Air` (a private `Impl*`; not copyable) with the structs of `air_types.h` (`SheetMesh`, `SheetState`, `Wall`, `WallList`,
`Component`, `SolveInfo`, `StepInfo`, `CommitInfo`), and includes `air_types.h` alone: no Cirrus header and nothing of nlohmann
json, so that S3's C++20 translation units may include it (DS §7; `test_air_facade_cxx20` compiles it as C++20).

- **The target** `air_facade` (`src/air/CMakeLists.txt`): a static library of one translation unit, `air_facade.cu`, the only
  one that includes both `air_facade.h` and `air_solver.h`; C++17 and CUDA 17, `/utf-8` (it reaches no GBK file), the include
  directory `src/air` PUBLIC (the header's) and `air` linked PRIVATE: a consumer links `air.lib` and its link dependencies (fmt,
  cudart) but inherits none of `air`'s include directories (Cirrus's `src`, `common` and `ext`, whose generic `Common.h`,
  `Driver.h`, `Random.h` would meet the consumer's; json; Eigen) and none of its options. S3's `aero_couple` links it (S3 §3.6).
- **Forwarding.** `Air::Impl` holds one `AirSolver`, and every call forwards to it. The constructor parses
  `SceneDesc::json_text`, a scene file's JSON (`driver`, `scene` with `"test": "box"`, `simulator`; see Run a scene), and builds the
  `AirSolver` from it; `set_sheet(SheetMesh)` is `set_sheet(n_vertices, n_triangles, triangles)` without σ_s (the build's default
  γ is then 0, a closed wall, until a Robin solve or the commit writes its own: S3 gives β per wall); `begin_step(t, h,
  SheetState)` is `begin_step(t, h, d_x, d_v, d_known)`; `probe(m_a)` drops the `ProbeInfo` (S2 §8 returns nothing; its sums are
  in the step's ledger row, `m_a_trace` and `m_a_heave`); `dump(path)` writes the scene's `dump_format`; the other calls are
  `AirSolver`'s of the same names, `flowmap_phase()` among them (S2 P16: the flow-map phase of the step being built, which S3's
  ledger reads; see The gauge). J is the step's pressure impulse (see The gauge). The per-wall arrays are host doubles, one per wall
  in the order of `walls()`; the sheet's per-vertex arrays are device pointers, of which the solver makes its own float copies and
  normals; J accumulates in double.
  SI units on both sides.
- **The contract** (S2 §8): `begin_step`, then any number of `robin_solve` and at most one `probe`, then exactly one `commit`
  or `discard`; `walls()` and `components()` hold the step's between them (the last step's until the next `begin_step`; none
  after a discard, or after a restore that drops a step: a restore with no step begun since the snapshot keeps them);
  `warm_start_J` reads the previous commit, between `begin_step` and the step's `commit` or `discard` (outside a step it throws:
  after a commit it would read the P of the commit before last); `snapshot` only before `begin_step` and once the
  ring is full (after `flowmap_stride + 1` steps). The call order is `AirSolver`'s to check, and the facade keeps no state of
  its own (see The step in two halves, Snapshot, restore and discard): a call out of order throws `std::logic_error` naming the
  call ("AirSolver::commit: step 3 is committed already (a second commit)", "AirSolver::restore: restore without snapshot"),
  and after a failed `begin_step` every call but `discard` and `restore` does ("AirSolver::walls: step 8 failed in
  begin_step: discard() or restore() first"); a missing array or a bad value throws `std::invalid_argument`, and so does an
  unknown key of the box scene's `scene` or `driver` object (`air::CheckKnownKeys`, see The `box` scene). The facade adds
  the checks `AirSolver` leaves to it: a null pointer in the `SheetState` throws `std::invalid_argument` before the step begins
  (`AirSolver` checks the pointers once the step has begun, where a null one would leave a failed step); a scene with
  `scene.box.sheets` is refused (`std::invalid_argument`: S3's sheet comes through `set_sheet`, S2 §4.12), and so are a null
  `json_text`, a null path and a null `components` output with `max` > 0.
- **Every error a `std::exception`.** Cirrus throws its errors as a `std::string` (`Error()` and `Assert`: the box scene's
  unknown or missing key, its bad values, the tile-hash estimate), which a C++20 caller's `catch (const std::exception&)` would
  miss. Every call of the facade forwards through one helper (`Forward`) that rethrows a `std::string` as `std::runtime_error`
  with the same message, a brace in it included (`Error()` prints its message as fmt's argument since the S2 final review; as
  fmt's format string a brace threw `fmt::format_error` instead, `src/cirrus/IMPORT.md`); `std::logic_error`,
  `std::invalid_argument`, the solver's `std::runtime_error` and nlohmann's json
  exceptions (a text that is not JSON, a missing object, a value of the wrong type) pass unchanged.
- **`Wall::pocket_side`** (S2 §8, v0.3): 1 when a side of the wall lies in a pocket, from the component table at the labelling
  (see Components): the probe masks m_a there and S3 carries the wall's previous value (CM §7.6).
- **The device calls** (S7 §9.2, A11, A13, P-R19, P-R22; the plan's Task 10): `walls_device()` (`DeviceWallList`: the step's
  walls on the device, `walls()`'s bytes), `robin_solve_device(d_σ̃, d_β, d_J, d_ν, tol, warm)`, `warm_start_J_device(d_J0)`,
  `probe_device(d_m_a)` (see The Robin solve and the commit: On the device), `step_record_device()` and `step_record_bytes()`
  (the step's device record, `air_step_record.h`, which the driver reads once a step from Task 16 on), `robin_sweep_words_device()`
  (the record's `RobinSweepWords`, a pointer stable for the solver's life) and `record_solves(host_record, out, cap)` (the step's
  Robin solves in call order from a downloaded record); `begin_step(t, h, SheetState, h_band)` takes the band's motion horizon
  (unused in phase 1; the three-argument call passes h). S7 A15 (the plan's Task 11): `step_limit_counts()`, the last committed
  step's `StepLimitCounts` (see The ledger). The plain structs `DeviceWallList`, `SolveSlot`, `RobinSweepWords` and
  `StepLimitCounts` are mirrored in `src/couple/air_model.h`, their sizes and offsets asserted equal in `src/couple/facade_air.cu`.
- **The tests**: `test_air_facade` drives the facade through its header alone, `test_air_facade_cxx20` compiles the header as
  C++20 (see Tests).

## Tests

After the full build: `ctest --test-dir build/win-release-double -C Release -R test_air --output-on-failure -j 1`

- `test_air_dump_roundtrip`: write and read back a dump (in a directory with a space in its name),
  all five channels mapped to the tile's channels 6 to 10; refused: a complete dump under a `.tmp`
  name, a wrong magic, a file shorter than its header, a layout mismatch, a file cut inside a tile
  record, a tile count of 2^40 (without allocating) and a negative one.
- `test_air_box_scene`: a box scene runs 2 frames and its last dump reaches `fine_level`; a missing
  key and an unknown key fail with a message that names the key; a refinement that the estimate
  refuses, and one that passes the estimate but fills half of the level-5 hash once refined, fail
  with a message that names the level. S2 §4.12's keys: 15 bad values of `particles_per_cell`, `probe_stride`,
  `dump_format`, `ledger` and `seed` (not a list, an unknown region, an entry twice, `"nozzle"` without a dryer, a box missing
  `max`, with a short `max`, with min above max, with an unknown key; `ledger` true and `dump_format` 2 on a scene the Driver
  runs) and `seed` with `refine`, each refused with a message naming it; through `air::AirSolver` in a closed box at rest at
  `fine_level` 3, a seed box [0.25, 0.375]³ with `particles_per_cell` 3 holds 3 particles in each of its 512 cells after one
  step and none outside it, and `"band"` with `particles_per_cell` 2 and a static plate seeds nothing at the first step and, at
  the second, 2 particles in each cell of the first step's locked leaf tiles, all in [0.375, 0.625]³; the defaults of
  `run_settings()`. The strict top-level keys (8): an unknown key of `scene` or `driver` (a misspelled one, and a `_comment`) is
  refused with `std::invalid_argument` naming the key and the object's keys, by `air::CheckKnownKeys` and by `air::AirSolver`'s
  constructor; a smoke-sphere scene is not checked; every committed scene passes (the 20 of `app/config/air/`, and the air part
  of each scene of `app/config/aero/` once S3's scenes are there).
- `test_air_box_equals_smokesphere`: the box scene with the smoke sphere's parameters writes a
  byte-identical frame 0 to `"test": "smokesphere"` and, at frame 3, the same tiles and u, v and w
  within a relative L2 of 1e-4 (float-atomic noise of 7.6e-7 to 8.6e-7 measured, measurements §2).
  The two scenes run in child processes, which the process-wide reseeding RNG required until S2 P12
  (a second run in one process drew other random particles). Each test deletes its output directory
  first, so no dump of an earlier run can stand in for a new one.
- `test_air_fixes` (S2 P12): (a) after the init of a closed 1 m box with a sphere at `fine_level` 3,
  the count by which the global pure-Neumann recentring divides equals the INTERIOR leaf cells of a dump of
  the same grid (upstream's count was twice that); (b) a cell whose
  six face neighbours are solid (six spheres of radius h/2 at `fine_level` 2), a zero row of the
  Laplacian, leaves x finite after a projection whose solve converges (without the zero-diagonal
  guard: 5139 non-finite values and a NaN residual after 1000 iterations); (c) on the scene of
  `test_air_box_scene`, a projection's `SolveResult` is finite and converged. It reaches its
  `FluidEuler` through `air::EulerHandle`: a translation unit outside `air` cannot include
  `FluidEuler.h`, whose kernels call `__device__` functions that `air.lib` (device-linked by
  `CUDA_RESOLVE_DEVICE_SYMBOLS`) does not resolve for another device link, and in which `/utf-8`
  would meet the GBK comments of `PoissonIOFunc.h`.
- `test_air_solver_split` (S2 §3.2, §4.9): `box_smokesphere.json` to frame 3 through `Run_FluidEuler` and
  through `AirSolver` stepped by the Driver's step-size rule, each in a child process whose Cirrus log goes to a file:
  the same steps (as many in each frame, sizes within 1e-5 relative; the Driver's are read from its log), a
  byte-identical frame 0, and at frame 3 the same leaf tiles with byte-identical cell types and every channel within a
  relative L2 of 1e-5. The velocities cannot be compared byte for byte: two runs of the Driver already differ from the
  first step on (the P2G's float atomics; about 5e-7 at frame 3, and step sizes by about 3e-7 from frame 2 on), and the
  bounds are more than 10 times that. Also the ring (1 grid after construction, one more per step,
  `flowmap_stride + 2` from step `flowmap_stride + 1` on; steps 7 to 11 recycle) and the values of `StepInfo` and
  `CommitInfo`.
- `test_air_face_rule` (S2 P3, P4, §4.2): synthetic walls, set through `air_test_hooks.h` (no sheet), on a closed
  1 m box whose central 0.5 m cube is at level 3: a 32 × 32 patch of lower z faces with factor g, on a tile boundary
  (the + halo) and inside the tiles. (a) the operator is symmetric with the walls: ⟨Au, v⟩ − ⟨u, Av⟩ within 1e-5 of
  the dots' absolute terms (5e-9 measured; a halo that reads the wrong block gives 3e-3) for random vectors over the
  whole grid and around the patch; (b) with g = 0.5 the walled face's coefficient, the diagonals of the 2048 cells
  next to the patch and the gradient on the walled face are half the open ones, everything else unchanged; (c) with
  g = 0 a vector below the patch gives exactly 0 above it; (f) the projection's solver (operator, smoother,
  restriction) solves a dipole across the patch to 1e-6 of the walled operator; (d) one `begin_step` keeps every wall
  bit and reseeds the walled cells as without walls (8 particles each); (e) `box_smokesphere.json` to frame 3 through
  `AirSolver`, with every level-6 tile pointing at a block of closed slots but no bit set, equals the Driver's run
  (test_air_solver_split's procedure: same steps, frame 0 byte-identical, frame 3 same tiles and types, no wall bit,
  every channel within 1e-5); (g) a wall face next to a sphere cell keeps its velocity through `applyVelocityBC`, which
  clears it without the bit. Each of the masked type assignment, the masked reseeding test, the + halo's block index,
  the gradient's rule and the clear's skip, undone, fails one of these checks.
- `test_air_walls` (S2 P2, §4.1, §4.6, §7 tests 1 and 4): the plate meshes moved by the test and given to `AirSolver`
  as the scene's `sheets` in a closed 1 m box without flow, one step through `step_prescribed`. (0) the assets (800
  triangles, 0.01 m² to 1e-9), the motions, the strict keys (an unknown key, a missing `sigma_s`, a bad motion type,
  `band_cells` 1, `rho` −1, each named) and `Run_FluidEuler` refusing a scene with sheets; (a) the staircase identities
  (CM App. C) at normals (0,0,1), (1,1,1)/√3, (1,2,3)/√14, `fine_level` 5 and 6: Σ A_f|τ_f|/A_t in [0.98, 1.02] and
  Σ A_f τ_f²/(A_t Σ|n_a|³) in [0.95, 1.05] at level 6 (0.9922 to 1.0003), the level-5 error larger at every normal,
  and every wall's τ, weights, area, the list's order and the bits; (b) the two triangulations give the same wall
  count, axis-aligned (exact zeros on a shared diagonal) and at (1,2,3); (c) the floor: no wall from the plate at
  z = 0.0630 m, walls at 0.0644 and 0.0655 m, none with a NEUMANN side; (d) a known plate makes solid faces only;
  (e) a plate 3 cm from an open side is refused, "open" in the message; (f) the plate scaled to 20 × 20 cm moving one
  cell per step for 50 steps, in its plane and along its normal: every wall between two leaf cells of `fine_level`,
  the dilation K = 3, the locked leaf tiles the band tiles and within 1/2 to 3/2 of N_band (327.68 tiles; 196 to 210 in
  the plane, 196 to 392 along the normal), and in the plane the reseeding filling the walled cells of step 1 at step 2
  (the 10 cm plate reaches 1.5625 N_band along its normal: its dilated width of 7.15 tiles always takes 8); (g) the
  init estimate refusing a sheet's band (a 1.2 m plate at `fine_level` 7) and the run-time load check throwing at a
  test-only capacity of the tiles reached (warning at 1.9 times it); (h) a plate and the plate with every triangle's
  corners in the other order give the same walls with τ negated, at (1,2,3) and on a plate exactly at a row of cell
  centres (one wall per column, the face below the centre); (i) a triangle of no area is refused at the upload.
- `test_air_components` (S2 P6, §4.4, §7 test 5): a closed 1 m box without flow, `fine_level` 5, interface plates at
  z = 0.2 and 0.3 m as the scene's `sheets`, one step through `step_prescribed` (the plan's 0.5 m box: a box scene is
  whole metres, so the box is 1 m and the plate that spans it 0.9 m). (a) two 20 × 20 cm plates: one component, a
  pocket holding every INTERIOR leaf cell, A_W 0 and `area_internal` the walls' area (every wall has both sides in it),
  no shared area; (b) two `plate_90x90.obj`, which
  reach into the NEUMANN layers: three components, every INTERIOR leaf cell labelled by its height, each plate's 224²
  walls between the components below (c⁻) and above (c⁺), the shared areas (bottom, middle) and (middle, top) each
  0.875² m² (the plate within the fluid; an axis-aligned plate's staircase is the plate), A_W those areas and twice
  it for the middle, `area_internal` 0, and labelling again gives the same labels in as many passes; (c) (b) with z+ open: the top
  component is open and comes first, the others pockets; and a box with z+ open whose top 10 cm reach `fine_level` 3
  at init (no sheet): every cell next to the open layer is of level 3, so the cells of levels 1 and 2 get the open key
  only from finer neighbours: one open component (with those links disabled, only this check fails, and with the links
  to coarser cells disabled (a) fails); (d) `test_air_fixes` (b)'s sealed cell (no sheet,
  `label_components` on the initial grid): two components, the cell alone in one (A_W 0); on a random right-hand
  side the projection's solver does not converge in 1000 iterations with the global recentring and converges (19
  iterations) with the components; (e) `RecentrePerComponent` on (b)'s grid: with all three flagged each component's
  mean of a random field is 0 to 1e-6 of its mean magnitude, with one flagged the other cells are unchanged bit for bit,
  and the labelling and the recentring repeated five times from the same channel give the same per-component sums and
  the same channel, bit for bit (with the device-wide reduce-by-key it replaced, the sums differed in 8 of 10 such
  repeats over two runs).
  The summary line gives the pass counts (14, 45, 45) and (b)'s labelling time.
- `test_air_robin` (S2 §4.3, §4.4, §7 tests 2 and 6): 1 m boxes without flow with an interface plate (σ_s 0.08), the
  main scene at `fine_level` 5 with the 10 cm plate at the centre. (a) b = D of the datum-only field (every face
  velocity 0, the walls' τ ν) equals C ν cell by cell, and Σ_c b_c x_c = −Σ_f ν_f J_f / ρ (⟨Cν, q⟩ = ⟨ν, Cᵀq⟩ at
  q = −ρx) for random ν and x within 1e-5 of the absolute terms (4.4e-10 measured); (b) at `fine_level` 3 with a
  4 × 4 cell plate (22,016 leaf cells) the device operator after `robin_solve` equals ρL + ρCβ⁻¹Cᵀ assembled in double
  from the leaf cells and the face rule (a face across levels dx / 1.5 of the fine cell) on 10 random vectors, within
  1e-5 (1.0e-7 measured); (c) σ̃ = 1 m/s at 10⁴ times the default β: Σ_f J_f n_f · n < 0 (the sign; −5.70e-4 kg m/s,
  1.045 times the added mass); (d) two `robin_solve` calls give the same x, J and ν bit for bit, and with z+ open the
  commit after three sweeps equals the commit after none (u^{n+1}, J_c); (e) the 90 cm plate sealing the air below it
  (z+ open: a pocket under the open component; closed: a sealed group of two pockets): `commit` before `robin_solve`
  throws, `robin_solve` saves the means of x, and the commit leaves Q_P at 0, the leak h |Q_P| per pocket, and each
  pocket's mean of the committed x at the saved one (to 1e-7); rising uniformly the corrected datum is exactly 0 and
  the commit's solve takes no iteration, hinged (a normal speed linear across the plate) 85, and the level shift sets
  the pocket's mean (without it this check fails); a known plate rising under the interface plate (z− and z+ open)
  pumps A v into the pocket between them, Q's solids' term, which the correction passes through the interface's walls
  (the leak h A v), and alone in a closed box it seals the air below it, a pocket without a wall: the scene error;
  (f) a sheet without `sigma_s` is refused when the scene loads;
  (g) zeros from `warm_start_J` at the first step, and after one `step_prescribed` the next step's warm start equals
  J_c on all 676 walls to 1e-6 of max |J_c| (8.4e-9; the warm start reads the float P since Task 16, bit for bit before);
  (h) the float floor: J of the float solve against A x = Cσ̃ solved in double on
  (b)'s scene, max |ΔJ| / max |J| = 1.2e-7 (reported in the summary line, not asserted); (i) a near-zero right-hand
  side: with z+ open and the plate at rest, `robin_solve` at σ̃ = 1e-17 m/s (uniform and with random signs) and
  `commit` at w_c = 1e-17 τ take the iterations of their 1 m/s counterparts (19, 19, 20) and give J 1e-17 times theirs
  (to 3e-7), where upstream's PCG stopped at a residual of 0 after 2 to 4 iterations with J off by 1.4e-2 to 8e-2; and
  `GMGSolver::solve` gives upstream's x bit for bit on a b of order 1e-3 and 1e3. (e) also checks the recentring groups:
  closed, the group's mean of x over both pockets is 0 (1.2e-9 of max |x|) with two different levels; open, the group is
  not recentred and the rising pocket's level is the sheet's inertia σ_s v / ρ.
- `test_air_boundaries` (S2 P7, P8, §4.5, §7 test 15; see Boundaries); `test_air_boundaries a1|b|c|d` runs one part.
  (a1) The open-side rule on a 1 m box with x+, y−, y+ and z+ open and refine boxes that put the y+ layer at level 4
  above an interior of level 5, at level 5 above an interior of level 4, and refine the y+/z+ edge (`fine_level` 5):
  random face velocities through `applyVelocityBC`, then every DIRICHLET leaf cell against the rule recomputed on the
  host from the leaf cells (163,433 layer cells: 98,304 whose inward cell a coarser leaf covers, 53,895 whose inward
  cell is a leaf of their level, 10,240 whose inward cell is refined; 20,150 walks turn at an edge of two open sides).
  (b) S2 §7 test 15, `dryer_alone.json` through `AirSolver` with the Driver's step rule for 20 frames (356 steps, 27 s,
  72 k particles): the mass balance after every adaptation (the solver throws otherwise; here also its last check every
  step: the net flux is exactly 0, A_out = A_in = 80 cells of `fine_level` = 1.221e-3 m² against π R² = 1.257e-3, two
  congruent discs, so U_in = U); from the frame-20 dump the jet visible: the largest axial speed of the four cells
  around the axis at 5 D at least 0.7 U (S2 §7 test 15 v0.3; 9.9 to 11.6 m/s over seven runs: 5 D lies near the starting
  jet's head); dye 1 in front of the outlet (0.21 on the axis at 5 D, reported); and every leaf tile meeting the dryer
  dilated by `band_cells` cells or its nozzle volume of `fine_level` (32 tiles). The centreline speed at x − x_out ∈ [10
  D, 20 D] fitted to U_c / U = B D / (x − x₀), over the points where it is above 0 (B undefined with fewer than two), is
  reported, not asserted (S2 §7 test 15 v0.3): at frame 20 (t = 0.105 s, the end of the ramp) the jet's front is at
  about 6 D, so the window lies ahead of it (B = 0.005 over its 401 points); a 100-frame run gives, over frames 60 to
  100, a mean centreline of 9.1, 6.1 and 5.3 m/s at 10, 15 and 20 D and B = 11.9 (x₀ = −0.28 m), the slower decay of an
  inviscid jet at 10 cells per diameter against the 5.8 to 6.1 measured. (c) The solids in a 1 m box without flow
  (`fine_level` 4): a sphere at rest in the closed box, whose cells are NEUMANN and of `fine_level` and whose faces are
  exactly 0 in u* and u^{n+1}, every other cell outside the layers INTERIOR; a box translating at 1 m/s along x (z−
  open), whose faces carry exactly 1 m/s along x and 0 along y and z in u* and u^{n+1}, its 6 × 26² faces next to the
  air and a net flux of exactly 0; `floor_z` 0.0625 m, NaN with z− open; ten parse errors, each naming its key;
  `Run_FluidEuler` (the Driver) refusing a scene with solids. (d) A static 90 cm sheet sealing the air below it in a
  closed box (one sealed group of two pockets): with a sphere at rest below it and with a dryer pumping below it (12
  m/s, an axis and a centre that make its two discs differ: U_in = 0.98476 U) the step commits; with Task 7's threshold
  (no solids' term, 0 for a sheet at rest) the dryer's case threw "scene error: sealed group with net inflow" at a net
  flux of 1.4e-10 m³/s (its float rounding).
- `test_air_open_sides` (S2 P7, §4.5, §7 test 13; ctest label `heavy`): the acceptance of the open-side rule on
  `teaser_box_open_sides.json`, the configuration that diverged in S1, 5 frames through `air_run`. Per frame, the
  largest speed cfl dx / dt over the steps the CFL number set (the last two of a frame are shortened, as
  `tool/air_stats.py` takes them) must be at most 1.15 × 21.1 m/s (the closed-sided run's frame-1 maximum, measurements
  §3.4); and in the frame-5 dump no layer cell may have its three faces exactly 0 while the cell one cell inward has a
  face that is not. The run takes about 7.5 minutes (509 steps, 439.8 s) and 21.9 GiB of the GPU and must run with
  nothing else on the GPU, too much for every ctest run, so the test has three behaviours: (i) with the environment
  variable `AERO_RUN_HEAVY=1` it makes its own run, the build's `air_run` (`AIR_RUN_EXE`, `$<TARGET_FILE:air_run>` from
  `test/CMakeLists.txt`, on which the test depends) in a child process on a copy of the scene whose output and stdout go
  to `output/test/air_open_sides/`, and checks it; (ii) otherwise, when the kept run exists,
  `output/s2/teaser_box_open_sides.log` (air_run's stdout) and `output/s2/teaser_box_open_sides/fluid0005.airdump`, and
  both files are newer than that `air_run.exe`, it checks the kept run; (iii) otherwise it prints why (the kept run
  missing, or older than the binary and so made by other code) and the command that makes it, from the repository root
  `build/win-release-double/Release/air_run.exe app/config/air/teaser_box_open_sides.json >
  output/s2/teaser_box_open_sides.log`, and exits with 77, which ctest reports as skipped (`SKIP_RETURN_CODE 77` on the
  air tests); `ctest -LE heavy` leaves it out. The kept run (mode (ii), 466 s after the binary): 21.10, 20.72, 20.50,
  20.25 and 20.20 m/s in frames 1 to 5, the closed-sided run's 21.1, 20.6, 20.4, 20.1 and 20.0 (S1 without the rule:
  21.1, 28.3, 64.0 and 805.9 m/s in frames 1 to 4; the build of the commit before the rule, rerun: 21.1, 28.3 and 31.3
  in frames 1, 2 and the start of 3); none of its 17,604 layer cells is all 0 (a first version of the rule, which left
  the face between the `x+` layer and the floor at the clear's 0, had 30 such cells along that edge).
- `test_air_advection_walls` (S2 P9, §4.7, §7 test 8; see Advection at walls): a 1 m box (S2's 0.5 m box: a box scene is
  whole metres), `fine_level` 5, the static 20 × 20 cm plate `plate_20x20_x.obj` normal to x at the centre, whose walls are the
  lower x faces of the cells i = 128 (2704 of them); every step through `begin_prescribed` and `commit`. (a) A stream of
  2 m/s along x (x− `neumann` with `inflow_velocity` [2, 0, 0], x+ `open`, the other sides `neumann`), particles seeded only
  upstream of the plate (the refine box [0.47, 0.4999] × [0.46, 0.54]² m with `initial`; a `seed` box does the same), 20 steps
  of the CFL step size: no particle lies downstream within 2 cells of the plate's projection, and 1662 were removed at the
  plate (1579 at step 1, which moves the particles with the initial 2 m/s); with the advection at walls off 1661 lie there
  and every counter is 0. (b) Faces replaced per step: 0 0 0 0 156 0 0 0 0 212 0 0 200 200 200 0 0 0 8 236 (none at step 1,
  whose chain is the initial grid, without walls), every one 0.5 to 1.5 cells behind the plate just behind its edges, where
  the flow wraps around them, in the steps whose chain is long enough for a back-march to reach around an edge (checked:
  on or behind the plate's plane, at most 8 cells, within 3 cells of its projection); none without the plate (no sheet),
  and none, with no particle removed, with the plate parallel to the stream (normal z), whose 2.3 million scatter skips show
  its walls at work. (c) In a closed box at rest, after one step, one particle placed by the test (`SetParticles`), and
  `uw` after the next step's P2G (channels 0 to 2 of the new grid until the commit): (c1) a quarter cell upstream of the
  plate, every face of every leaf cell downstream of the plate has `uw` exactly 0 and the particle's cell 0.336, with 36
  skips; with the advection at walls off the cell downstream of the particle has a weight on its three faces (0.081 at the
  least). (c2) The plate normal to z and the particle in the column beyond its +x edge, a quarter cell below its plane (the
  cell (154, 128, 127)): `uw` exactly 0 on every face of every leaf cell above the plate in its columns, among them the z
  face of (153, 128, 129), which the particle's walks reach by a z leg at x = 153, with 12 skips, and 0.347 in the
  particle's column past the edge; with the advection at walls off that z face has 0.0054, and so had it with the reach
  bound c … c + 2 of the first version (0.12 at most above the plate). About 11 s.
- `test_air_snapshot` (S2 P10, §4.9, §8, §7 test 7; see Snapshot, restore and discard): a closed 1 m box without flow (S2's
  0.5 m box: a box scene is whole metres), `fine_level` 5, the 10 cm plate at its centre as an interface sheet oscillating
  along its normal (2 mm at 2 Hz), particles seeded in a 20 × 20 × 10 cm box around it and replaced every third step
  (`particle_life` 0.012 s, so that step 10 reseeds), steps of 5 ms run as `step_prescribed` runs them, in pieces. (a) A
  snapshot before step 10 (flow-map phase 4), step 10, restore, step 10 again: the ring rotated by the step and back;
  after the restore the particles are the snapshot's bit for bit in the same storage (no reallocation), and `walls()` and
  `components()` are empty; the redo's walls (every field, `pocket_side` 1 on every wall of the closed box, a pocket), warm
  start J0 and particles after the step equal the first run's bit for bit,
  and so do its counts (`faces_replaced_sl` among them); its dump has the first run's leaf tiles and cell types, and u, v
  and w within a relative L2 of 1e-5 (the plan's 1e-3 tightened; measured 1.0e-7 to 1.6e-7 over seventeen runs, no tile
  bit for bit). Step 10 replaces every particle (the 562 k of step 7 expire before anything reads them), so its redo tests
  the RNG, the particle counter, the ring and the phase; (b) redoes steps that carry particles over. (b) A second restore;
  step 10 begun (its walls and J0 again the first run's) and discarded; step 10 at h/2 committed, with a warm start; then
  step 11 (flow-map phase 0, which moves the NFM query grid: the restore puts it back) and step 12 (phase 1) each run twice
  around a snapshot and compared as step 10, with the 562 k particles of step 10 alive in them: step 11's redo starts from
  restored positions and start times (phase 0 resets impulse and matT from the grid), step 12's also from restored impulses
  and matT, which its advection and P2G read (u within a relative L2 of 9.2e-8 to 9.7e-8 and of 1.2e-7 to 1.3e-7 over seven
  runs). (c) 32 misuses, each a `std::logic_error` naming the call: `restore()` and `discard()` without a snapshot,
  `commit` and `robin_solve` without `begin_step`, `snapshot()` before steps 1 and 6 (the lazy ring), `begin_step` and
  `snapshot()` during a step, a second `commit`, `robin_solve` after the commit, `discard()` after a commit and after a
  discard, `restore()` two steps after the restore; a `begin_step` that throws midway (the tile-hash load check at a
  test-only capacity, after the ring's rotation and the particles' advection) leaves a failed step, after which
  `snapshot()`, `begin_prescribed`, `begin_step`, `commit`, `robin_solve`, `warm_start_J`, `walls()`, `components()` and
  `initial_dt_cfl()` throw "failed in begin_step" until `restore()` takes the run back to the snapshot before it, and a fresh
  `begin_step` runs; and on a scene without a
  sheet (`fine_level` 4) the same checks of `begin_step(t, h)` and `commit()`, a snapshot, a discard and the redo, and a
  failed `begin_step` that `discard()` ends. (d) The previous grid after
  each restore and after the discard: every leaf cell's type (wall bits included) and channels 4 (x_c, up to 6e-5), 5 (P, not all
  0), 6 to 8 and 10 bit for bit, and its side table: the slots of step 9's walls hold their triangles and barycentric weights bit
  for bit, in the array that grid had before step 10 (`air::SideTableIdentity`: every begin_step builds into the other one; the
  plate's crossings keep their weights from step to step, so the slots alone would not show a missing swap back), and every run of
  step 10 (phase 4) finds every wall's predecessor (`trace_no_predecessor` 0). Without the RNG's restore (a)'s particles after the redo differ, without the warm start's flag (b)'s
  h/2 step has a zero warm start, and without the failed state the commit after a failed `begin_step` reports none begun.
  The summary line gives the times: the first snapshot 8.0 to 8.4 ms (it pins the host buffer), then 4.3 to 4.4 ms a
  snapshot and 4.4 to 5.0 ms a restore, for 562 k particles. About 5 s. Its scenes set `dump_format` 1 (its dumps are compared
  through `air::ReadDump`; a scene with a sheet writes AIRDUMP2 by default), as does `test_air_boundaries` (b) for the dryer.
- `test_air_probe` (S2 §4.8, §4.10, P11, P14; see The added-mass probe, The ledger): V2's set-up at `fine_level` 5, the 10 cm
  plate oscillating along its normal (2 mm, 2 Hz) in the 1 m box with all sides open, no particles (so that two runs of a step
  agree bit for bit). (a) Normal to z: every wall's `pocket_side` 0, m_a ≥ 0 and finite on every wall, Σ_f m_{a,f} equal to
  tr M_a recomputed on the host from the three solves' readouts to 1e-6, tr M_a = 5.70e-4 kg within a factor 3 of 0.455 ρ c³ = 5.46e-4 kg (1.044 times it),
  the x and y probes without a term (no iteration, M_xx = M_yy = 0), the face velocities, the dye and the type bytes unchanged
  bit for bit; (b) the commit after the probe equals a second solver's commit of the same step without it (u^{n+1}, x_c, J_c)
  bit for bit; (c) tilted to the normal (1, 2, 3)/√14: tr M_a = 5.69e-4 kg (within 25 % of (a)'s, asserted), M_dd / tr M_a =
  0.071, 0.286, 0.643 against n_d² (reported), mom_tan > 0 (8.1e-8 kg m/s); (d) the 90 cm plate at z = 0.3 m with z+ open
  (`fine_level` 4): x exactly 0 on the 112,896 cells of the pocket below it, m_a finite and ≥ 0, every wall's `pocket_side` 1
  (its lower side in the pocket, as its two components say); (e) a probe before
  `begin_step`, a second one, one after the commit, one after a failed `begin_step` and one without a sheet throw
  `std::logic_error`, and after the failed `begin_step` `dump` and `ledger_row` throw too; (f) the ledger: `ledger_row` before a
  commit and during a step throws; a step's row holds its StepInfo and CommitInfo, `poisson_iters` = the commit's (no Robin solve),
  the probe's own columns (`probe` 1, `probe_iters`, `m_a_trace` = Σ m_a, `m_a_heave` = M_zz, `probe_ms` > 0, `robin_ms` 0) and,
  on the twin's step without a probe, `probe` 0 and the probe's columns 0; J_norm = Σ_f |J_c,f| (to 1e-12), mom_tan exactly 0
  normal to z, the timers > 0; two rows read back with the header lines and the 51 columns of `air::LedgerColumns()`;
  `python tool/air_ledger.py` on it (a child process). About 2 s.
- `test_air_dump_v2` (S2 §4.10, §7 test 9; the plan's Review Focus item 3; see Dumps): (a) a synthetic grid (two leaf tiles,
  every channel and type byte known, wall bits among the types) as AIRDUMP1 and AIRDUMP2 read back by `air_dump_reader.h`: the
  headers and tags, the raw type bytes, u, v, w, vor and dye bit for bit between the formats and against `air::ReadDump`, xc the
  tile's channel 4 and pc its channel 5 (each 0 without), the AIRDUMP1 file byte for byte against its layout built in the test, the
  AIRDUMP2 size 92 + 14,864 per tile; (b) 13 files the reader refuses (a `.tmp` name, two short headers, a wrong magic, a cut
  record, tile counts of 2^40 and −1, 500 cells, 0 and 65 channels, an empty and an unprintable tag, an AIRDUMP1 of dim 4), and
  `air::ReadDump` refusing an AIRDUMP2; (c) an `AirSolver` with the 10 cm plate rising at `fine_level` 4, two steps: its AIRDUMP1
  and AIRDUMP2 dumps agree on the shared channels bit for bit, carry wall bits, xc is the leaf cells' channel 4 and pc their
  channel 5 (both nonzero); `dump` during the next step writes xc and pc 0; (d) `python tool/air_dump.py` on both (each naming its
  format and channels) and on a
  truncated AIRDUMP2 (refused), and `python tool/air_compare.py` on two directories holding the two formats of one grid: symdiff
  0, type% 0.00 and 0.00e+00/0.00e+00 on all five shared channels. About 1 s.
- `test_air_dump_reader_cxx20.cpp`: `air_dump_reader.h` in a C++20 translation unit that links nothing of `air` (the
  `test_air_*_cxx20` branch of `test/CMakeLists.txt`): an AIRDUMP1 and an AIRDUMP2 file of one tile written byte by byte, read
  back, and a `.tmp` name refused.
- `test_air_facade` (S2 §8, P15; see The facade): C++17 against `air_facade` alone (the `test_air_facade*` branch of
  `test/CMakeLists.txt`; its include path is `src`, `src/air` and CUDA's), it includes `air_facade.h` and nothing of Cirrus,
  json or `air`'s other headers. The scene is JSON text: the 1 m box (the plan's 0.5 m box; a box scene is whole metres) with all
  six sides open, `fine_level` 5, ρ 1.2, a uniform stream of 0.2 m/s along z (so that J is not 0), particles around the centre,
  `dump_format` 2; the 10 cm plate, read by the test's own OBJ parser into a `SheetMesh`, held at rest (v = 0, known = 0) in three
  `cudaMalloc` arrays; each step's h = min(5 ms, the last commit's `dt_cfl`). (a0) The scene text with an unknown key in
  `scene.box` throws `std::runtime_error` "box scene: unknown key bogus_key" (Cirrus's `std::string`, rethrown by the facade),
  and with the side z+ `"{open}"` "box scene: boundary z+ must be neumann or open, got {open}", the brace as it is.
  (a) On the fresh solver `restore()` without a
  snapshot, `snapshot()` before the ring is full, `begin_step` before `set_sheet`, `set_sheet` twice, `discard`, `commit`,
  `robin_solve` and `probe` without `begin_step` and `ledger_row` before a commit throw `std::logic_error`; a null `d_x`, `d_v` or
  `d_known` throws `std::invalid_argument` and leaves no failed step. (b) Six steps (`flowmap_stride` + 1, the ring's filling; a
  snapshot before step 6 throws), each: `walls()` holds `StepInfo::n_walls` walls (676) with A > 0, |τ| ≤ 1 and `pocket_side` 0;
  one component, open; `warm_start_J` finite (0 at step 1, not all 0 after it); two `robin_solve` with σ̃ = 0 and β = σ_s A|τ|
  (σ_s 0.08): converged, J finite and not all 0, ν = σ̃ + J/β to 1e-12, the second bit for bit the first; `probe`: m_a finite
  and ≥ 0, Σ m_a =
  5.70e-4 kg (`test_air_probe`'s plate); `commit(w_c = 0)`: J_c finite, `dt_cfl` finite and > 0 (2.5 to 3 ms after the first
  step: the flow around the plate's edges reaches about 0.8 m/s). Every output is filled with NaN before its call. At step 1 a
  second `probe`, `begin_step` and `snapshot()` during the step, and a second `commit`, `robin_solve`, `probe` and
  `warm_start_J` after it throw.
  The gauge through the facade (S2 P16): `flowmap_phase()` is (n − 1) mod 5 before and during step n and n mod 5 after its commit;
  from step 2 on `warm_start_J` equals the previous step's J_c on the same walls (the held plate's, matched by triangle, axis and
  barycentric weights) to 1e-5 of max |J_c| (3e-7 to 4.3e-7: P is a float channel), the step's pressure impulse read back.
  (c) A snapshot, `begin_step`, `discard()`: no walls, no components, `commit` throws; the step again, with a warm start. (d) A
  `begin_step` with every vertex at one point (no triangle has an area: `std::invalid_argument` from the upload, after the step
  began) leaves a failed step: `walls()`, `components()`, `initial_dt_cfl()`, `begin_step`, `commit`, `robin_solve`, `probe`,
  `warm_start_J`, `flowmap_phase()`, `snapshot()`, `dump` and `ledger_row` throw "step 8 failed in begin_step" (the solver's checks)
  until `restore()`, and the next step runs. (e) `ledger_row` writes the header lines and one row, `dump` an AIRDUMP2. 36 misuses
  (the two scene errors among them). About 3 s.
- `test_air_facade_cxx20.cpp`: `air_facade.h` in a C++20 translation unit built against `air_facade`, whose include path (`src`,
  `src/air` and CUDA's) holds neither Cirrus's nor json's directories, so that the header would not compile if it reached one of
  their headers: the declarations of `air::Air` checked against S2 §8 in unevaluated contexts (no symbol referenced), the nine
  structs plain (aggregates, trivially copyable) with zero defaults, and C++20 designated initializers on them. It calls nothing.
- `test_air_v2_beta` (S2 §7 test 11's β tests; CM §5.2, §8.1, §8.2): `v2_plate_impulsive.json` as committed (its mesh path made
  absolute), the first step by `begin_prescribed` (2704 walls) with its probe, then `robin_solve` with σ̃ = N v (0.2 m/s on every
  wall) at β = k m, m_f = σ_s A_f |τ_f|, k = 1, 10, 100 and 10⁶, each converged: r(k) = max_f |ν_f − σ̃_f| falls with β; r(1) / r(10)
  = 5.63 within 10 % of the per-wall model's (10 + b/m) / (1 + b/m) = 5.39, b/m = m_a,f / m_f = 1.05 the largest per-wall added mass
  over the sheet's mass (the plate's centre), and r(1), r(10) each within 10 % of that model's; r(10) / r(100) = 9.25 between 8 and 12
  (the plan's 8 to 12 between m and 10 m needs m_a,f ≪ m_f); reported: r(10⁶) = 2.10e-7 m/s, which is the model's σ̃ (m_a,f / m_f) / 10⁶
  to 8e-7 (1/β; ν = σ̃ + J/β is formed in double, so this check cannot see a float floor, which lives in J: `test_air_robin` (h)).
  Under 3 s.
- `test_air_gauge` (S2 §4.3 v0.4, P16; CM §7.7; see The gauge): (a) `v2_plate_impulsive.json` as committed, six steps (the
  Driver's first of 5 ms, then five of 1 ms, so that the plate keeps its face layer through step 6): step 1 commits Task 13's
  Σ_f J_f n_f · e_z = −1.140144968e-4 kg m/s to 1e-9 relative, with J_prev,mat and K exactly 0 and J_c the readout J_x bit for bit;
  steps 2 to 4 within 2 % of |J_1| of 0 (0.16 %); the ledger's `phase` 0, 1, 2, 3, 4, 0 and `flowmap_phase()` the step's during it
  and the next's after the commit; `last_commit_J()` the commit's J_c bit for bit; `warm_start_J` at step 2 equals step 1's J_c on
  the same walls to 1e-6 of max |J_c| (1.7e-8) and at step 6 (phase 0) step 5's (1.1e-7), not the cycle's J_1; a `robin_solve` at
  step 3 (phase 2) with ν = σ̃ + J/β to 1e-12; and a layer change at a phase above 0: the first two steps of
  `v2_plate_impulsive_l5.json` (the Driver's, 5 ms and 2.5 ms), whose walls move one face layer up at step 2 (phase 1, no wall in
  common): |J_2| ≤ 0.10 m_a v₀ (0.052; the gauge's increment was 0.064, the trace one-sided to the previous grid's walls alone gave
  1.043). (b) the kinetic term on a lifting plate: V3's geometry (the 20 × 20 cm plate at 10°
  in a 6 m/s stream in the 2 × 1 × 1 m box, the inflow side `neumann`, the others `open`) at `fine_level` 5 for 0.3 s (1237 steps,
  no particles): C_L(J) over the last 0.1 s in [0.15, 0.55] (0.286); the kinetic term's C_L > 0 (0.030) and within a factor 2 of
  the committed flow's kinetic jump at the walls' cells (0.051); each flow-map cycle's J sums to its phase-4 J_x less its K's within
  5 % (0.9 %). Reported, not asserted: the plan's C_L(J) / C_L(J + K) in [0.35, 0.7] (Bernoulli would give ½; measured 0.904, the
  slow layer of The gauge), the phase-0 ratio with J_x (0.908), C_L(J) per phase, the gauge's cost. About 100 s, (b) all but 2 s of it.
- `test_air_folded` (S2 §7 test 3; Tasks 14 and 17; see Walls, Components, The gauge): (a), (b1) and (d) on the committed
  folded scenes (`folded_layers_1cells.json`, `_2cells`, `_4cells`, `folded_v60.json`, `folded_v20.json`), the first step as `air_run`
  takes it (`begin_prescribed` at t = h = 5 ms), and the same step with each sheet alone. (a) The walls per layer (by their triangle's
  sheet) and the faces both layers cross alone (shared): the pair's walls are the union of the two single layers' (pair = A + B −
  shared), and every shared face goes to the layer whose crossing (its barycentric point at the step's time) is nearer the face's
  centre; the parallel plates 1, 2 and 4 cells apart share no face and keep 2704 walls each (the brief's 2 % of the single plate's at 4
  cells, asserted, as an exact count); the V's share 52 (60°) and 156 (20°) faces along the fold, all to the folded plate's nearer
  crossing. (b1) The air between the 10 cm plates connects to the box around their edges: one component, a pocket (the closed box), A_W
  0 and `area_internal` the walls' area. (b2) A pocket between two layers needs layers that seal it: two 90 cm plates (`plate_90x90.obj`
  and the same plate written 1, 2, 4 cells of level 5 above it) moving together at 0.2 m/s in the closed box at `fine_level` 5: three
  pockets, the middle one 224 × 224 × n cells with A_W 2 × 0.875² m² to 1e-9. (d) The iterations of the first step's `robin_solve` (σ̃ =
  N v, β = σ_s A |τ|) and commit, the pair against the first plate alone (reported: 36, 37, 34, 37 and 40 against 30 for the 10 cm
  plates 1, 2, 4 cells apart and the V's at 60° and 20°; 35, 27, 25 against 20 for the sealing plates). (c) The material trace's
  side at a layer change (S2 §4.3 v0.5, Task 17), on 10 × 10 cm interface plates one cell apart (`plate_10x10.obj` at z = 0.5 m =
  256 dx and the same plate written one cell above it; two cells in (c4), a third one at 258 dx in (c6)) in a closed 1 m box at rest, `fine_level` 6, two steps through `step_prescribed`, the first from t = 0 (h = 5 ms, phase 0), the
  second from t = 5 ms (phase 1), where a plate moving at 0.2 m/s has passed a row of cell centres (its walls one face further,
  asserted). Over the 400 columns under the centre, the ratio of two cells' P at step 2 to their x_1 difference (0: each takes its own
  region's x; 1: one takes the other region's), and each sheet's Σ_f J_f (and Σ_f |J_f|) at step 2 over |J_1|, printed for every
  case. Where the sheets move together, asserted: each sheet's |Σ_f J_f| and the pair's at most 0.10 |J_1| and |ratio| at most 0.10:
  (c3) both up (the cell the layer left, k = 256, against k = 255 below it: 0.0377; each sheet +0.0468 and −0.0239, before Task 17
  +0.5529 and −0.5300, the cell the pair moves into sampling the outside's x), (c5) both down (−0.0209; +0.0265 and −0.0148, before
  +0.5327 and −0.5210), (c4) two cells apart, both up (k = 257 against 258: 0.0330, before 1.0535; +0.0307 and +0.0133, the pair +0.0440,
  before +0.5422, +0.0133 and +0.5555). Where one sheet departs (each sheet carries the widening layer's suction, about ±4, printed),
  asserted: the cell still in the layer against the cell that joined it, Σ |ΔP| over Σ |Δx_1| at most 0.10: (c1) the upper plate up
  (0.0047; 1.0045 before Task 14's guard), (c2) the lower plate down (0.0011; 0.9998), (c6) three plates one cell apart, the top one up
  (k = 257 against 258: 0.0047; 1.0045 with Task 14's exception, which took the layer below the middle plate for a pair that moved past
  the cell). Every wall of step 2 has a predecessor (`trace_no_predecessor` 0, asserted). (c7) the edge of a shorter layer: the pair
  moving up together in a 0.5 m/s stream along +x, the upper plate starting 2 cm further downstream (its walls from the column
  i_e = 241), the second step 0.75 Δx / 0.5 m/s (outside the CFL on purpose): the cells between the plates at the edge trace into
  the column upstream, where only the lower plate's old wall is; their P against their neighbours' inside at most 0.10 of the jump
  across the lower plate there (0.011; 1.012 before the fix), each sheet at most 0.10 |J₁|. (c8) the fallback: one plate moved 1.64
  Δx in its first step (16 ms), so that its walls lie two faces up at step 2 (10 ms): `trace_no_predecessor` positive (2704), and
  the cell under the new wall, whose point lies just above the old wall, takes the fallback's crossing: P(257) − P(255) at most 0.10
  of the jump across the old wall (0.018; −0.997 with the crossing taken out). (c9) a layer thinner than half a cell: two plates
  0.3 Δx apart moving up together, whose crossings share the faces at step 1 (the nearer, the lower plate's, kept) and lie on two
  faces at step 2: the cells between them sample the mean of both sides of the shared face (`trace_shared_face` 2704,
  `trace_no_predecessor` 0); their P against the cell above's at most 0.10 of the first commit's jump across the face (−0.033;
  either side alone +0.48 and −0.54), each sheet and the pair at most 0.10 |J₁| (−0.028 and −0.045, the pair −0.073; either side
  alone about ±0.5).
  "test_air_folded a|b|c|d" runs one part;
  "test_air_folded replay SCENE J_PER_STEP_CSV [STRIDE]", which ctest does not run, steps a committed folded scene at the (t, h) of an
  `air_run` run's `J_per_step.csv` and prints each sheet's impulse per step (STRIDE: another `flowmap_stride`; measurements §4.6).
  Under 2 minutes.

## The oracle comparison (V1)

The test of the port is a comparison with pristine Cirrus built by its own xmake script, with the
dump added to the solver sources and one build-configuration line changed (`xmake.lua`: the VTK
requirement without `cuda = true`, step 1). The result and the three tables are in measurements §2.
To repeat it:

1. Clone <https://github.com/wang-mengdi/Cirrus.git>, check out 4f5331e (the commit `src/cirrus`
   was copied from) and build it from PowerShell (from Git Bash, xmake picks the `mingw` platform,
   on which the `vtk` package is unsupported): `xmake f -m release -y; xmake -v -y`. If the xmake
   package cache holds VTK 9.3.1 built without CUDA, change the requirement in `xmake.lua` (it asks
   for `{configs = {cuda = true}}`) to `add_requires("vtk =9.3.1")`, or xmake rebuilds VTK from
   source.
2. Add the dump to the clone, with the same edits as in this tree: copy `src/air/air_dump.h` to the
   clone's `src/`; in `src/FluidEuler.h` include it after `PoissonIOFunc.h` and add the dump block
   of `Output()`; in `src/FluidParams.h` add `mDumpStride` and the `dump_stride` key. Rebuild with
   `xmake -y`. The `.vti` output stays, so each oracle run writes 101 files and 12 GB.
3. Two oracle runs, A and B, in the clone: copies `scenes/smokesphere_dump_A.json` and `_B.json` of
   `scenes/smokesphere.json` with `"dump_stride": 10` added under `"scene"` and `output_base_dir`
   set to `<this repository>/output/s1/oracle_A` (and `_B`), run with
   `xmake r cirrus scenes/smokesphere_dump_A.json` (and `_B`).
4. Two port runs, from this repository's root: copies `output/s1/port_A.json` and `_B.json` of
   `app/config/air/smokesphere.json` with `output_base_dir` set to `output/s1/port_A` (and `_B`),
   run with `build/win-release-double/Release/air_run.exe output/s1/port_A.json` (and `_B`).
5. Compare (numpy needed; `symdiff` is the number of leaf tiles in only one of the two dumps,
   `type%` the share of common cells whose type differs):

```
python tool/air_compare.py output/s1/oracle_A output/s1/oracle_B --frames 10 50 100   # the oracle's own floor
python tool/air_compare.py output/s1/port_A   output/s1/port_B   --frames 10 50 100   # the port's own floor
python tool/air_compare.py output/s1/oracle_A output/s1/port_A   --frames 10 50 100   # the test
```

Cirrus scatters particles to the grid with float `atomicAdd`, so two runs of the same build differ:
by about 3e-6 at frame 10, growing to about 0.06 at frame 50 and 0.2 at frame 100. The test is
therefore against that floor, not against zero: for `u, v, w, vor` at each listed frame the
oracle-vs-port relative L2 must be at most 3 times the oracle-vs-oracle value of the same frame and
channel (`dye` is left out because the smoke sphere seeds none: the channel is zero in every run,
so it cannot fail and proves nothing; measurements §2), `symdiff` and `type%` must be within 3
times as well (they are 0 in the S1 runs), and `fluid0000.airdump` must be byte-identical (`cmp`):
frame 0 is the initial condition, which has no atomics. The measured ratios are 0.47 to 0.97
(measurements §2).

## Costs

`python tool/air_stats.py <output_dir> <stdout log>` prints the per-frame table and the per-step
means. The stat files hold the milliseconds of each frame's last step, not a frame sum, so the
means over all steps come from the run's stdout (`air_run.exe <scene> 2>&1 | tee <log>`); measurements
§3 describes the tool and the numbers. A run through `AirSolver` prints the same lines (a step's MGPCG lines, its Robin solves' and
its commit's, are summed).

**The cost benchmark** (S2 §6, §7 test 16; S2 measurements §6). `app/config/air/teaser_sheet.json` is its committed case (L_b 6, 8
particles per cell, `flowmap_stride` 5); `python tool/gen_air_assets.py --benchmark` writes it at `fine_level` 5 and 6,
`particles_per_cell` 8, 4 and 2 and `flowmap_stride` 5, 3 and 1 into `output/s2/bench/teaser_sheet_L<L>_p<n>_s<k>.json` (18 files, not
committed; `reserve_particles_m` the budget's particles at L_b, 10 M at 6 and 2 M at 5, scaled by n / 8; `--last-frame N` for longer
runs, `--bench-dir` for another directory). Run each with nothing else on the GPU, its stdout and stderr into `<output_base_dir>.log`
and `nvidia-smi --query-gpu=timestamp,memory.used,memory.total,utilization.gpu --format=csv -lms 200` beside it into
`<output_base_dir>_gpu.csv`; then `python tool/air_stats.py --bench <output_base_dir> ... [--last N] [--csv OUT]` prints per run the
frames' per-step means of the ledger's timers (advect: Cirrus's five phases; walls; components; Robin; probe, amortized; commit) and of
the step's wall time from the log, their median over the frames with the spread, the solves (the commit's MGPCG, a probe solve), the
step's impulse on the sheet per flow-map phase, the steps and hours per simulated second, the GPU memory and the verdict against S2 §6's
budget, then the matrix, one line per run. `python tool/air_stats.py --jet <dump> ... [--planes X ...]` gives the jet's vortices per dump
(the largest vorticity within 0.15 m of the dryer's axis and where, the enstrophy, the kinetic energy and the dye's front) and, with
`--planes`, the jet's momentum flux ρ Σ u_x² A through the planes x = X within 0.25 m of the axis (`--flux-radius`): the flow-map
stride's effect on them. `--bench` and `--jet` may stand anywhere among the arguments.

## Known limitations

What S2 leaves as it is, one item each with the place that holds its numbers ("S2 measurements" is
[`doc/aero-s2-measurements.md`](../../doc/aero-s2-measurements.md)):

- **Masked probe values on pocket walls.** A wall with a side in a pocket gets the probe's mask (its open side against x = 0; 0
  between two pockets), not its own m_a; CM §7.6 keeps such a wall's previous m_a, which the caller carries: the walls whose
  `Wall::pocket_side` is 1 (see The added-mass probe, The facade).
- **No wall bits on the initial grid.** The back-march of the first `flowmap_stride` steps, whose oldest stage lies on the initial
  grid, does not see a crossing during [t⁰, t¹]: harmless from rest, not for an initial flow through the sheet; walls there need an
  initial refinement of the band (see Advection at walls, Not delivered).
- **A close pair's layer change.** Two sheets moving together one or two cells apart take about ±0.3 and ±0.2 |J₁| each, with
  opposite signs, at the layer change of `folded_layers_1cells` and `_2cells`, at `flowmap_stride` 1 too: the discrete layer
  jumping a face, S2 §4.7(e)'s staircase artifact; up to ±0.095 |J₁| more per sheet in a one-cell layer at the steps where many band
  faces take the semi-Lagrangian fallback (see The gauge, Not covered; S2 measurements §4.6).
- **V3's momentum deficit.** The air's z-momentum accounts for 0.665, 0.927 and 0.965 of the plate's impulse at 5°, 10° and 15°,
  and for 0.922 at 10° with `flowmap_stride` 1, whose deficit is about 3 points the staircase's and about 5 % the flow map's
  transport, which does not conserve momentum; `mom_tan` fails its 5 % at 5° and 10° (0.139 and 0.084: the staircase's x-walls
  sample the jump unevenly) (S2 measurements §3.3, §3.4, §6.6).
- **S2 §6's budget, missed at both levels.** In the 5 frames L_b 6 misses the leaf cells only (2.1 M against 1.5 M) and L_b 5 the
  cells and the step's time (0.89 M against 0.3 M; 95 to 138 ms against 80); once the jet blows on the sheet (frame 30) L_b 6 holds
  3.8 times its cells and takes 2.1 times its ms, L_b 5 4.7 and 2.5 times. The recommendation is L_b 5 with `flowmap_stride` 1 (S2
  measurements §6.3, §6.4, §6.7).
- **The stride-1 force on the V.** With the jet on the sheet the force at `flowmap_stride` 1 is 36 to 44 % below stride 5's (0.076
  against 0.118 N at L_b 6, 0.094 against 0.147 N at L_b 5), and no reference says which is right; S3's V4 and S4's cost run
  measure it (S2 measurements §6.4).
- **The 2-s cost extrapolations are lower bounds.** They start from frames 26 to 30, whose leaf cells still rise at both levels
  (1.48 h for the teaser's 2 s at L_b 5 and h0, 3.96 h at L_b 6; S2 measurements §6.4, §6.7).
- **The commit's solve near the floor.** At a one-cell gap under a landing sheet the commit's PCG takes 3.1 times its wide-gap
  iterations (66 against 21 to 26) and 4.7 times the wall-free steps'; not a trigger of S2 P5's stage 2, whose wording names the
  Robin solve (1.6 times there) (S2 measurements §5.4).
- **Both sides of a sheet in the interpolation.** The same-side interpolation of DS §3 item 7 is not delivered (S2 §9): the
  stencils still average both sides of a sheet (S2 §4.7(d)), and a cell that changes sides keeps its advected velocity (§4.7(e));
  on V3 the tangential jump one cell off the plate has the wrong sign over most of the chord, −0.55, −0.77 and −1.64 m/s at 5°,
  10° and 15° (S2 measurements §3.6; see Advection at walls, Not delivered).
- **The flow-map phase sawtooth.** At `flowmap_stride` > 1 the step's impulse follows the phase: the lifting plate's C_L 0.40 at
  phase 0 and 0.21 to 0.30 at phases 1 to 4, V3's phase-0 lift 1.5 to 1.6 times the others'; stride 1 removes it (see The gauge,
  What it does not do; S2 measurements §3.2, §6.6).
- **`dump()` right after a restore.** After a restore or a discard that dropped a step, channel 9 of the newest grid holds the
  dropped step's node values of the dye (its advection's scratch), and a `dump()` before the next commit writes them as `vor`
  (see Snapshot, restore and discard).
- **A failed step without its snapshot is terminal.** A `begin_step` that throws after its checks is undone only by `discard()` or
  `restore()` to a snapshot taken right before it; without one, every call but those two throws for the rest of the run (S2 §8;
  see The facade).
- **The trace inside a layer.** A wall without a predecessor takes the fallback, which inside a layer can cross another sheet's old
  face (unless it is the predecessor of the cell's other wall); and the two samples at the shared face of a layer thinner than half
  a cell lie in ψ's column, without the clamp's column check, which ψ leaves when the air moves more than half a cell per step
  across the axis: above about 40 m/s at L_b 5 and h0 = 4.9e-5 s (see The gauge, Not covered).
- **P2G's float atomics.** Cirrus's P2G scatters with float `atomicAdd`, so two runs of one build differ (the smoke sphere by
  about 3e-6 at frame 10, 0.2 at frame 100), and a redone step equals its first run up to that noise (see The oracle comparison,
  Snapshot, restore and discard).

## What S2 added and what remains

The list below is S2's (design spec §3 items 2 to 8; the full interface that the coupling needs is
[`doc/aero-coupling-math-spec.md`](../../doc/aero-coupling-math-spec.md) §13.2). **What S2 added:** `open` sides with the
zero-gradient rule of their layers, the solids with prescribed faces and the dryer, the face rule, the storage of walls, their build
from a sheet each step, the band's refinement, the components with their recentring, the Robin solve, the commit with its pocket
correction and the warm start, the step's pressure impulse through the flow-map gauge, the particles removed at the sheet, the
back-march tested at walls, the scatter that stops at them, the snapshot, restore and discard of a step, the added-mass probe, the
per-step ledger, AIRDUMP2 with the committed pressure and its Cirrus-free reader, the scene keys of the particles and the run and
the box scene's strict top-level keys, `air_run` for scenes with sheets or solids, and the facade `air::Air` that S3 includes (see
Boundaries, Walls, Sheets, Components, The Robin solve and the commit, The gauge, The added-mass probe, The ledger, Advection at
walls, Snapshot, restore and discard, Dumps, Run a scene, The facade); each item below says what of it exists. **What remains:** the
preconditioner's coarse levels do not see the walls (S2 P5's stage 2, which the iteration gate of S2 §7 test 3 did not trigger), the
interpolation still reads both sides of a sheet and a cell that changes sides keeps its advected velocity (S2 §9), and what Known
limitations (above) lists.

- closed-face flags and face coefficients: the Laplacian, divergence and gradient skip closed faces
  (the wall bits, the side table, the face rule, the wall build and the datum write exist, see Walls and The
  Robin solve and the commit);
- Galerkin coarse operators that see the walls: S2 P5's staged coarse operators (stage 1 only, the exact fine operator over
  wall-blind coarse levels: the iteration gate of S2 §7 test 3 did not call for stage 2; Cirrus's uncalled `AMGSolver` path is
  deleted, S2 P12);
- the Robin solve: the face coefficients κ added to the Poisson operator, a projection that can be
  repeated from a stored u* without side effects (both exist, see The Robin solve and the commit), and a
  preconditioner that is nonsingular on pockets (its coarse levels do not see walls yet, S2 P5);
- pockets (sealed cells) and their component labels (the labels, the table, the recentring per component, Q, the
  commit's correction and level and the recentring criterion exist, see Components and The Robin solve and the commit);
- walls from a moving triangle mesh (built, their datum written into the face velocity, see Walls), prescribed face
  velocities for solids (the scene's `solids` and the dryer, see Boundaries), and open boundaries with p = 0 on chosen
  sides that hold for any placement (the zero-gradient rule of their layers, see Boundaries; the plan's open-sided variant
  of the cost scene, which diverged in S1, measurements §3.5, runs: `teaser_box_open_sides.json`);
- the refinement band around the sheet (built, see Walls) and advection that does not carry impulse across a wall (S2 P9:
  the particles, the back-march and the scatter, see Advection at walls; the interpolation still reads both sides of a
  sheet, S2 §4.7(d));
- pressure and force readout and the per-step ledger (both exist: J and J_c per wall, the step's pressure impulse, the committed x
  as AIRDUMP2's xc and the step's pressure impulse per cell as its pc, p = −ρ pc / h, and the ledger, see The Robin solve and the
  commit, The gauge, Dumps, The ledger);
- `commit` and `discard` of the air state (math spec §13.2 item 4): commit applies the commit's
  pressure impulse to u* and writes the step's u (it exists, see The Robin solve and the commit); discard restores u,
  the flow-map particles and the grid as they were before advection (it exists without grid data: the particles and the
  ring's position are restored, and the next step re-adapts the recycled grid, S2 §9; see Snapshot, restore and discard);
- the added-mass probe solves, three Poisson solves per grid adaptation, and the commit's pressure
  impulse carried across adaptation for the warm start (math spec §13.2 item 5, §7.6, §5.6; both exist: the probe on request
  or every `probe_stride` steps rather than per adaptation, S2 §9, see The added-mass probe; the warm start, the previous step's
  pressure impulse P sampled on the previous grid, see The Robin solve and the commit, The gauge).

Also left for later: a Linux build of `air` (the presets exist, untested) and the viewer `cs_view`
(planned with S3's driver). Cirrus's other test cases and their asset loaders are deleted (S2 P12,
`src/cirrus/IMPORT.md`): a scene names `smokesphere` or `box`.

### Notes for S2

- **The open layer was held at zero** (until S2 P7). After each projection, `applyVelocityBC` first zeroes every
  face that touches a `NEUMANN` cell and every face between two `DIRICHLET` cells
  (`ClearAllNeumannNeighborFaces`, `src/cirrus/src/FluidEuler.cu:43-60`); the BOX branch of
  `FluidParams::setBoundaryCondition` then restored the `NEUMANN` cells only, so an `open` side's
  layer (one cell of `coarse_level`) was a stagnant p = 0 slab whose only nonzero faces
  were those to the interior (measurements §3.5). S2 P7 writes the layer's velocity after the clear, a zero gradient
  from the air inward of it (TVORTEX's `setSlipBoundary` made general, see Boundaries); the free stream, the other
  candidate, stays the fallback.
- **Random state.** Cirrus reseeds particles from a `RandomGenerator` and numbers them with a
  particle counter, which are `FluidEuler`'s members `mReseedRng` (seeded 5489 when the object is
  built) and `mGlobalParticleCounter` since S2 P12; they were function statics of `ReseedParticles`,
  shared by every run of the process. The snapshot saves them with the particles and the restore puts them
  back (S2 P10, see Snapshot, restore and discard), so a redone step draws the same particles.
- **Generic header names.** `air` exports its include directories publicly, among them
  `Common.h`, `Driver.h`, `Random.h` and `Simulator.h` (`src/cirrus/common`). The C++17 facade
  `air_facade` links `air` PRIVATE and exposes only `src/air`, its header's directory, to the C++20 side (see The facade).
- **Edge cells.** A cell where a `neumann` side and an `open` side meet takes the type of the first
  axis found: x, then y, then z. So every cell of `x+` in `teaser_box.json`, its edges included,
  is open, and in the plan's open-sided scene the floor's edge cells along the open sides were
  open (measurements §3, Scene).
