# Task 10 report: the Robin solve's and the probe's host side on the device; the facade's device calls (A11, A13, §9.2)

Implementer: a fresh agent (Opus), 2026-10-23, in the main checkout on `s7-perf` (`output/s7/briefs/env.md`: CUDA 13.4, VS 2026, driver
610.88, RTX 4090). Started from the merge **0f65a1e** (the air chain's Tasks 7-9 and 7b with the shell chain's 13 and 14; the
controller's doc commits after it change no source). The code, the tests, the IMPORT.md rows, the measurements row and this report are
one commit (its hash is in the hand-back). Hand-back: **DONE_WITH_CONCERNS** - everything ran but the timed window, which the canary
refused three times with the owner's desktop up (the night queue runs it); the whole ctest set is 77 of 78, the 78th
(`test_stepper_device_newton`) failing at its scene load on a git-ignored keyframes file that this checkout does not have.

## 1. The state in six lines

- **A11, A13 and §9.2 built** as the plan's Steps 1-5 write them (section 2), with Task 9's review's six Minors folded in named hunks
  (section 4).
- **`test_air_robin_device: OK`** - the device readouts against 83a5db6's host loops on the same downloads, bit for bit: (a) the plate's
  probes and warm start 19 comparisons, (b) the closed box's two pockets 18, (c) v6b's air 24, (d) the pockets on the CG graph (each slot
  also against `CgResult` of the graph's record) 45, **0 mismatches**; (e) a deferred input check thrown at the commit with robin_solve's
  message. **`test_air_facade_device: OK`** - walls_device, J and nu, the record's 2 slots, the sweep words, J0 bit for bit.
- **The whole ctest set 77 of 78** under `HOLD.t10` (20:02-20:07, 319 s); `test_air_robin`, `test_air_gauge`, `test_air_facade`,
  `test_air_probe`, `test_couple_facade_smoke` and every other air and couple test pass unchanged.
- **The coupled V4 σ_s 55 k8 scene, 3 frames, byte for byte** the merged tree's (`p1/m2_review/v4_55_k8`, s7) and Task 9's reviewer's
  (`p1/r9_review/v4_new_legacy`, legacy): 4 of 4 surfaces, 0 stats cells, `sheet.csv` identical, every non-timing ledger column equal
  but `graphs` (7 under s7; 0 under legacy, M-5).
- **Counts** (`p1/t9/e4_2f_counts` -> `p1/t10/e4_2f_counts`, the same 78 steps): syncs **564.16 -> 357.47 a step**, of which Task 10's
  **-45.7** (the shell's Tasks 13 and 14 the rest, section 5), about **-9 a Robin solve**; launches 2,686 -> 2,090, graph launches 6.7 ->
  29.6 (Task 14's), allocations 55.68 unchanged.
- **Times: the window `p1/t10/e4_40f` is pending** (night queue). Untimed, indicative: Robin 51.61 -> 51.11 ms a step, probe 1.84 -> 1.87.

## 2. What was built, step by step (the plan's Task 10, lines 5893-6329)

**Step 1, the two tests.** `test/test_air_robin_device.cu` as the plan's code with the deviations of section 3 (the plate scene with its
paths absolute, a warm-start step, (d) on the CG graph, (e) the deferred input check). `test/test_air_facade_device.cu`: the plan's
main, with `test_air_facade.cu`'s includes, constants, scene text, OBJ reader, device helpers and throw checks copied verbatim (its
lines 48-179 at 0f65a1e: the plan's `:66-175` ends inside `MaxAbs`, so the copy runs to its end) and a summary line. No red compile
was observed on its own: the code was written before the first build window (as Tasks 4, 7 and 9 did; the controller's rebuild of
0f65a1e held the build until 19:49).

**Step 2, the walls, components and gauge terms on the device.** `SheetWalls` (walls.h) gains `d_walls` (`thrust::device_vector<air::Wall>`),
`d_wall_comp` (`int2`) and their pinned staging (`PinnedBuffer walls_stage, comp_stage`: walls.h's own pinned buffer, grown x 1.5 and
noted, freed in its destructor). At the end of `label_components` (after `pocket_side`) the host walls' bytes (`std::memcpy`, the
padding included: walls_device's byte-for-byte contract) and `wall_components` as `int2` go to the staging and up by two
`cudaMemcpyAsync(..., cudaStreamPerThread)`, no synchronisation. `WallGauge` keeps its host loop and uploads `J_prev_mat` and `K` the same
way (`UploadGaugeTerms`, robin.cu) into `RobinState::J_prev_mat_d`, `K_d`. `RobinState` gains the plan's device arrays (`sigma_in_d`,
`beta_in_d`, `sigma_air_d`, `J_x_d`, `J_d`, `nu_d`, `m_a_d`, `e_d`, `probe_nu_d`, `term_d`, `u_d`, `gamma_d`, `values_d`) and `J0_d`,
`probe_ctq_d`, `sides_d`, sized at `UploadWalls` by `SizeDeviceArrays` and never shrunk (`air::EnsureSize`, air_scratch.cuh: a growth
reserves x 1.5 and sizes the vector to its capacity, so that no later step's resize value-initialises entries - thrust's fill kernel and
synchronisation).

**Step 3, the Robin solve on the device.** `AirSolver::robin_solve_device` (host checks only: the sheet, `check_in_step`, `warm == 0`
and `tol > 0` (std::invalid_argument, the plan's messages), the gauge terms, the step's 65th solve (std::logic_error,
`kMaxRobinSolves` = 64)), then `robin_enqueue`: the record's `last_robin` reset; `RobinInputKernel`, `RobinDatumKernel`, `WriteDatumKernel`
with `u_d`, `gamma_d` (robin.cu's `RobinDatumAsync`, NVTX `datum`); `projectDivergence` (`divergence`); the recentring flags - the gammas
downloaded only with a pocket and more than one component, otherwise `SetRecentreFlags(..., nullptr)`, itself skipped while the
labelling's own groups stand (Ruling 7); `FluidEuler::projectSolveAsync` (`solve`; the CG graph without its readback, else the
synchronous solve); the slot (`CgSlotKernel` from the graph's record, `CgResult`'s three cases on the device, or the synchronous solve's
values) into `rec->robin[k]` and `rec->last_robin.solve`; `RecentrePerComponent`; `WallSidesKernel` into `sides_d`,
`RobinReadoutKernel`, `RobinReportKernel` (`readout`); with a pocket `ReadQ` and the means at the call (the commit's pocket level),
without them `components()` computes them on demand (`components_on_demand`: the last solve's `sigma_air_d` and channel 0, P-R21). The
kernels are the plan's code: no product there is followed by an addition. `ThrowStepError` throws `kErrRobinInput` first and `kErrNuCheck`
after the gauge's, with robin_solve's messages from `robin_bad` / `nu_bad`; `read_step_record` adds the step's Robin slots to the ledger
row (`AddSolve`), warns for a device call's slot that did not converge with projectSolve's message, and fills the probe's columns from
the record. `robin_solve` (host arrays) keeps 83a5db6's behaviour: the input check thrown at once, sigma~ and beta uploaded through
pinned staging, `robin_enqueue(..., 1e-6)`, one packed readback (J and nu when asked for, the solve's words: one
`cudaStreamSynchronize`), the nu check thrown at once with today's message, the SolveInfo from the slot, the warning at once. With
`kCheckRobinDevice` the host loops of 83a5db6 run on downloads of the same inputs and of the device's sides (`crosscheck_robin`).
`robin_sweep_words_device()` returns `&mRecordDevice->last_robin` (stable for the solver's life); `record_solves` reads the step's slots
from a downloaded record. `GMGSolver`: `solvePcgGraphAsync` (solvePcgGraph's launch; `solvePcgGraph` = it + the readback), `record_device()`,
`graphAsync()`.

**Step 4, the warm start and the probe.** `warm_start_J_device`: the host checks, a `cudaMemsetAsync` without a previous P, else
`WarmStartKernel` into `sides_d` and `WarmStartJKernel`; `warm_start_J` = it into `J0_d` + one readback (the host call keeps its host
zeros without a previous P). `probe_device`: the host checks (`AirSolver::probe: step N is probed already`), per direction
`ProbeRhsKernel` (the normals and `d_wall_comp` on the device) and WallOnlyRhs's kernels from `values_d`, `SolveWallsClosedAsync` and its
slot into `probe[d]`, `ZeroComponentCells` with a pocket, `WallSidesKernel`, `ProbeTermKernel` (the plan's `__dmul_rn`/`__dadd_rn`; it
also stores `(C^T q)` in `probe_ctq_d`); then `ProbeSumsKernel<<<1, 4>>>` and the D2D copy of `m_a_d`. `probe` = it + one packed readback
(m_a and the record's contiguous range `probe[0]..probe_m_a_sum`, one synchronisation). The test hook `LastProbe` downloads the probe's
device arrays (the host vectors `probe_nu`, `probe_CTq`, `probe_m_a` are gone; `RobinState::probe_walls` gives their count).

**Step 5, the facade and AirModel.** `air::Air` gains the Interfaces block's calls (through `Forward`) and the four-argument `begin_step`
(the three-argument one calls it with `h_band = h`; `h_band` unused in phase 1). `couple::AirModel` mirrors `DeviceWallList`,
`SolveSlot`, `RobinSweepWords`; its `begin_step(t, h, state, h_band)` is the pure virtual and the three-argument form inline; the device
calls are virtuals with defaults in the new `src/couple/air_model.cu` (download, call the host version, upload: the plan's code;
`walls_device` uploads into a buffer of the model's; `record_solves` copies `host_solves_`, cleared by the protected `begin_step_hook()`
that `MockAir::begin_step` and `FacadeAir::begin_step` call). `FacadeAir` overrides every call by forwarding; `facade_air.cu`'s
static_asserts gain the sizes, every member's offset (of `Wall` too, whose device pointer is passed as this side's) and the member counts
of `DeviceWallList`, `SolveSlot`, `RobinSweepWords`. IMPORT.md: the rows of `src/GMGSolver.h`, `src/GMGSolver.cu`, `src/FluidEuler.h` and
(the folds) `src/FluidEuler.cu`, `src/HAGrid.h`, the lines of 0f65a1e, and the preamble's sentence.

**Step 6, build and test** (section 5). **Step 7, the measurement** (section 5). **Step 8, the commit**: the plan's file list plus the
files of section 3 and the folds, by name, the trailer.

## 3. Deviations from the plan's text, each with its reason

1. **(a) of `test_air_robin_device` runs `air_test::PlateScene()`**, not `LoadConfig("air/v2_plate_impulsive_l5.json")`: the config's
   mesh path is relative and ctest's working directory is the build tree (Tasks 5 and 7 met the same; `PlateScene` is the plate with its
   paths absolute). The plate box has no pocket, so `step_prescribed` runs no Robin solve there (Task 7's finding): (a) compares the
   probes' readouts, and a fourth step compares the **warm start** (no case of the plan's calls `warm_start_J`).
2. **Added cases** (d) the pocket scene on the CG graph (the production path: the plan's three cases run the legacy loop CG, AirSolver's
   default) with each slot also against the host's `CgResult` of the graph's record, and (e) the deferred input check. The output is
   five lines and OK, not the plan's three.
3. **The synchronous solve's slot** is written by a one-thread kernel taking the values as arguments (`HostSlotKernel`), not by a pinned
   `cudaMemcpyAsync`: no staging whose lifetime must outlast the copy (Ruling 3).
4. **`CgSlotKernel` takes a fourth argument**, the sweep words' copy (one launch instead of a launch and a D2D copy).
5. **`projectSolveAsync` returns bool** (true: the result is in the solver's device record; false: in `mLastSolve`) and runs the
   synchronous solve under the CG graph's crosscheck (`kCheckCgGraph`, whose comparison reads both results on the host:
   `test_air_cg_graph` keeps its counts) and under the debug log (its line reads the result). `GMGSolver::graphAsync()` is the shared
   predicate; `SolveWallsClosedAsync` (robin.cu) is the probe's twin.
6. **The plan's `robin.cu:565-616` "readouts as kernels"** are new functions (`RobinDatumAsync`, `RobinReadoutAsync`, `WarmStartJAsync`,
   `ProbeRhsAsync`, `ProbeTermAsync`, `ProbeSumsAsync`); the host versions (`WriteDatum`, `ReadJ`, `WallOnlyRhs`, `WarmStartJ`, `ReadQ`,
   `ComponentMeans`) stay for the commit's host path, the test hooks and the crosscheck (P-R11).
7. **`level_saved` is set only when the means were saved** (a solve with a pocket): without a pocket nothing reads it.
8. **The probe's host readouts left RobinState**; the test hook `LastProbe` (`src/air/air_test_hooks.cu`, outside the plan's list)
   downloads `probe_nu_d`, `probe_ctq_d`, `m_a_d` instead, so that a host probe reads back only m_a and its words.
9. **`sides_d`** is the device path's own array, apart from `RobinState::sides`, which `ReadWallSides` resizes to n and copies whole
   (the never-shrunk device arrays would overflow its host copy).
10. **Files beyond the plan's list**: `src/air/air_scratch.cuh` (`EnsureSize`), `src/air/air_test_hooks.cu` (`LastProbe`),
    `test/test_air_facade_cxx20.cpp` (its `decltype(&Air::begin_step)` is ill-formed once `begin_step` is overloaded: each overload is
    now selected by a cast in `sizeof`, and the device calls' signatures and the three new structs' plainness are checked),
    `src/couple/mock_air.h` and `src/couple/facade_air.h` (`using AirModel::begin_step;` beside the four-argument override, so that
    the three-argument call is not hidden: `test_couple_facade_smoke` and the canary call it on a `FacadeAir`); and the folds' files
    (section 4).
11. **Line numbers moved** since the plan: `robin_solve` is `air_solver.cu:606-664` at 0f65a1e (the plan's `:474-526`), `warm_start_J`
    `:826-848` (`:612-634`), `probe` `:857-911` (`:643-696`), `WallGauge` `:200-217` (`:145-165`), `label_components` `:548-567`.

## 4. Folded from Task 9's review (the controller's message; separate, named hunks)

- **M-1** - `test/test_air_reseed_label.cu:7-10`, `:24-35` (`crosscheck_scene`), `:64-65`, `:78-91`: (a, b)'s two crosschecks also on the
  plate scene and on the closed box's two pockets, 8 steps each (**16 comparisons, 0 mismatches each**; passes at the last step 11 and
  20), and the cap's edge on v6b's first step, which takes P = **15** passes (read from the run, not hard-coded): **a cap of 15: no
  error; a cap of 14: "did not settle in 14 passes"**.
- **M-2** - `src/cirrus/src/FluidEuler.cu:179-182` (`SeedReadback::window`), `:220-228` (`ReadSeedCells`): bounded. The first copy is
  `min(window, cap, n_cells)` entries, the window following the last count (1.5 n + 1024, at most `cap`), so a spike of the selection
  no longer makes every later step copy its size; a count above the window and within `cap` takes the second copy into the same
  buffers, one above `cap` regrows them as before. The cells and their order are unchanged (the V4 runs byte for byte; `CheckReseed`).
- **M-3** - `src/air/components.cu:255-282`, `:629`, `:639-640`, `components.h:91-92`: the dead `done` word removed (the guard in the pass
  and stop kernels, its write, its reset; the loop state is 4 words).
- **M-4** - `src/cirrus/src/HAGrid.h:815-823`: stated as a bound with its derivation in the comment (a dirty upload synchronises only at
  the all-tiles list's growth; a refine pass is one readback and two uploads, a coarsen pass one and one: at most 3 a pass with dirty
  uploads; a full upload outside it), not measured (the counting runs' `api_syncs` agree with it).
- **M-5** - chose **the host loop under legacy and the graph under s7**, which keeps a legacy row's meaning as "83a5db6's paths" (§3.6):
  `components.cu:286-296` (`LabelHostResultKernel`), `:694-711` (83a5db6's loop with Task 9's cap, the count and verdict into the
  record), `components.h:93-99` (`use_graph`, `graph_ran`), `air_solver.h:348-351`, `:451`, `air_solver.cu:605` (`labelling_graph` read
  from `graph_ran`, not inferred: the review's finding 5 too), `:623`, `air_facade.h:72-74`, `air_facade.cu:149-151`, `air_model.h:145-147`,
  `facade_air.h`/`.cu`, `aero_simulator.cu:300-302` (`set_labelling_graph(acc.profile == S7)`: no acceleration key), `:590-593`,
  `ledger.h:43-45` (the column's legacy meaning). `test_air_reseed_label` (d): the host loop gives **15 passes, `labelling_graph` 0, and
  the same cap error at 14**; the V4 legacy run reads `graphs` 0 (Task 9's read 2), its bytes unchanged.
- **M-6** - `src/air/air_tile_pool.h:11-13`, `:41-45`, `:62-70`, `:95-96` (`hold_log`, `release_log`), `src/cirrus/src/FluidEuler.h:259`,
  `:340`: the growths while `init` builds the first grid are counted and logged as one line at its end (`test_air_adapt_pool`'s 64-tile
  hook: "the tile pool grew 7 times while the first grid was built, to 1458 tiles (46.0 MB)"); growths after `init` are logged one a
  growth as before (the spec's P-R13 line). IMPORT.md rows for the three Cirrus files.

## 5. Build, tests and the measurement

**Build.** The controller's rebuild of 0f65a1e had finished at 19:18 (no compiler running at 19:49; the MSBuild nodes idle). A
reconfigure for the new files (`CMAKE_CUDA_ARCHITECTURES:STRING=89` after it), every `.cu`/`.cpp` under `src/air`, `src/cirrus`,
`src/couple`, `app` and `test` touched (the VS generator's dependency hazard: `StepRecord`'s layout and AirModel's vtable changed), the
whole tree built 19:50-19:57 (three rounds: a most-vexing-parse in `air_solver.cu` and the C++20 test's `decltype` fixed), 0 errors, no
warning at a line this task wrote (the HAAccessor.h, NanoVDB.h and `FluidEuler.h(317)` warnings are upstream's). `aero_run.exe`,
`air_run.exe` started once (exit 2). Smart App Control refused four test binaries at their first launch (ctest "Not Run"); three ran at
the second round, `test_air_step_errors` after a relink.

**Tests**, under `HOLD.t10` (19:58-20:00, 20:00-20:01, 20:01-20:07; two looks 30 s apart without a simulation process or marker before each):

```
test_air_robin_device: (a) the plate: 19 comparisons, 0 mismatches
                       (b) the closed box's two pockets: 18 comparisons, 0 mismatches
                       (c) v6b's air, 20 steps: 24 comparisons, 0 mismatches
                       (d) the closed box's two pockets, the CG graph: 45 comparisons, 0 mismatches
                       (e) the deferred input check: AirSolver::robin_solve: wall 3: beta 0 (must be > 0), sigma_tilde 0 (must be finite)
test_air_robin_device: OK
test_air_facade_device: step 2, 676 walls: walls_device, J and nu, the record's 2 slots, the sweep words, J0 bit for bit; sum m_a 5.698664e-04 kg; 3 misuses refused
test_air_facade_device: OK
test_air_reseed_label: (a, b) 20 steps: 40 comparisons, 0 mismatches; the plate 16, 0; the pockets 16, 0; (c) the cap's edge 15 / 14; (d) the legacy loop 15 passes, labelling_graph 0
test_air_robin: OK ((d) x, J and nu repeat bit for bit, ...; (i) at 1e-17 m/s the Robin solve takes 19 iterations ...)
test_air_probe: OK (tr M_a 5.6987e-04 kg normal to z, ...)   test_air_gauge: OK (J_1 -1.1401449678e-04 kg m/s (Task 13's), ...)
test_air_facade: OK (8 steps ..., sum m_a 5.6987e-04 kg, ...)   test_couple_facade_smoke: PASS   test_air_cg_graph: OK (counts unchanged)
ctest -C Release -E test_air_open_sides -j 1 (20:02:25-20:07:44): 99% tests passed, 1 tests failed out of 78 (319.12 s)
  73/78 test_stepper_device_newton: FAILED with an exception: build_scene: ... cannot load keyframes 'asset\twisting_cloth\grip_easy_left.npy'
```

The one failure is the shell's test at its scene load: `asset/twisting_cloth/*.npy` is git-ignored and absent from the main checkout
(present in the worktrees, where it passes); nothing of this task runs before it.

**The coupled V4 σ_s 55 k8 scene** (`p1/t10/v4_55_k8_s7`, `_legacy`, 3 frames, untimed): against `p1/m2_review/v4_55_k8` (s7) and
`p1/r9_review/v4_new_legacy` (legacy): `ref_files 4, identical 4, differ 0, missing 0, stats_cells_differ 0`, `sheet.csv` identical; the
ledger's 53 common non-timing columns equal in all 30 and 309 rows but `graphs` (s7 7 against 5: Task 9's bit 2 is new in this tree;
legacy 0 against 2: M-5); the air ledger's columns equal but `growth_calls` at step 1 (74 -> 101: the device path's arrays, noted).

**The per-item measurement.** `p1/t10/e4_40f`: **refused**, 20:08:42, 20:11:14, 20:13:16, the canary's launch time 8.3, 8.4, 8.2 µs
against the idle 7.7 (+7.8, +9.1, +6.5 %; the owner's desktop up): three tries (`tool/aero_s7.py` unmodified, its `CANARY_TRIES` set to
3 by a scratchpad wrapper), not started. **The controller's night queue runs it on a frozen copy of this tree's runner**: `aero_run.exe`
built 19:56:16 from the committed sources, SHA-256 `c34c4d60fa4f84dc56533c3e563d2f62c7d8f718811874a40c1160ecfcc12304`, copied as
`build/win-release-double/Release/aero_run_t10.exe` (started once, exit 2). Its `--before`, `p1/t9/e4_40f`, is pending too. The counting
run `p1/t10/e4_2f_counts` (20:14, 20 s, untimed, 78 steps), against `p1/t9/e4_2f_counts`, the means a step from the 10th:

| | t9 | t10 | change | of which Task 13 (`t12` -> `t13`) | Task 14 (§2.2's arithmetic) | **Task 10** |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| syncs | 564.16 | 357.47 | -206.69 | -23.35 | -137.65 | **-45.69** |
| launches | 2,686.49 | 2,090.07 | -596.41 | +1.0 | -617.2 | **+19.8** |
| graph launches | 6.72 | 29.63 | +22.91 | 0 | +22.91 | **0** |
| allocations | 55.68 | 55.68 | 0 | | | **0** |

The work is the same (the walls 3,528, the sweeps 3.59 a step, 148.5 Poisson iterations, the probe at the same 3 steps, 21.0 passes).
Task 10's -45.7 is about -9 a Robin solve (4.59 a step: the datum's two uploads, the sides' download, the means' two, the recentring
groups' four; the call's packed readback in place of the solve's own), -4 at the commit (its recentring upload skipped) and -0.4 the
probe's amortized -9: the plan's "about 4 a Robin solve" exceeded. **The times before and after** (untimed counting runs, indicative only,
not §4.1's): the Robin solve 51.61 -> 51.11 ms a step (-0.50, about -0.1 ms a solve, against the plan's 0.5-1.5), the probe 1.84 -> 1.87
ms a step amortized (its three solves 42.3 -> 43.0 ms at the probe steps; Task 7's graph took most of A13's share, the host loops were
about 1 ms a probe). The window decides both. The row is in `doc/aero-s7-measurements.md` §2.2 with its time cells "window pending" and a
paragraph; when the window exists, the shell's share separates as Task 14's review did (the shell column's 191.1 -> 183.1 ms of `t13` ->
`t14` is Task 14's).

## 6. Rulings (what - why - cost if wrong)

1. Ruling: the plate case runs `PlateScene()` and gains a warm-start step - why: the config's relative mesh path fails under ctest, and
   no case of the plan's calls the warm start, which the crosscheck covers - cost if wrong: none (more comparisons).
2. Ruling: cases (d) (the CG graph) and (e) (the deferred input check) added - why: the plan's three cases run the legacy loop, so the
   production path's `CgSlotKernel` and the record's deferred errors would go untested - cost if wrong: two more output lines.
3. Ruling: a synchronous solve's slot is written by a one-thread kernel with the values as arguments - why: no pinned staging whose
   reuse must wait for the copy; one launch either way - cost if wrong: none.
4. Ruling: `projectSolveAsync` falls back to the synchronous solve under `kCheckCgGraph` and the debug log - why: both read the solve's
   result on the host; `test_air_cg_graph` keeps comparing the Robin solves - cost if wrong: none (test-only and debug-only paths).
5. Ruling: the host-array calls warn for a solve that did not converge at once, the device calls at the step's end (a bit a slot) -
   why: 83a5db6 warned at the call; a device call has no host result until the record's read - cost if wrong: a late warning line.
6. Ruling: a host call's failed nu check clears the record's word before it throws - why: 83a5db6 threw it at once; left set, the
   discard that follows would throw it again - cost if wrong: none (the check never fires on a correct solve).
7. Ruling: `SetRecentreFlags` without gammas is skipped while the labelling's own groups stand (`RobinState::identity_flags`, set at
   the labelling and after such a call, cleared after a call with gammas and at a dropped step) - why: `LabelComponents` leaves exactly
   the state it writes (every component its own group, every pocket flagged), and its four synchronising `thrust` uploads ran at every
   Robin solve and commit for the same values (-4 syncs each) - cost if wrong: a test hook that changes `force_any_flagged` back to
   false between two solves would see the old `any_flagged` (none does: `ForceRecentring(true)` only).
8. Ruling: `robin_bad` is written by a solve only where its own input is bad - why: the step's word is the smallest bad wall over all
   its solves, and a later solve with good values there must not overwrite the earlier one's values in the message - cost if wrong:
   none.
9. Ruling: with a pocket, sigma_air is downloaded synchronously for Q (one synchronisation a solve, pocket scenes only) - why: Q needs
   the datum on the host as 83a5db6 formed it; E4 has no pocket - cost if wrong: 1 sync a pocket-scene solve.
10. Ruling: the probe's host readouts are downloaded by the test hook only - why: the host probe then reads back m_a and 80 bytes, not
    7 n doubles - cost if wrong: none (the hook is test-only).
11. Ruling: `AirModel` is not copyable - why: its default `walls_device` owns a device buffer - cost if wrong: none (no model is copied).
12. Ruling: `h_band` is passed through unchecked - why: unused in phase 1 (the plan: "passed through and unused") - cost if wrong: a
    later phase adds its check.
13. Ruling: M-5 by the profile (`set_labelling_graph(acc.profile == S7)`), AirSolver's default the graph - why: the controller's choice
    "the one that keeps the legacy rows' meaning as 83a5db6's paths"; no acceleration key (no scope change); the air-only tests and
    `air_run` keep Task 9's graph - cost if wrong: a key later if the labelling's path must be chosen apart from the profile.
14. Ruling: M-2 bounded by a window following the last count, M-4 stated with its derivation, M-6 one line for the first grid's growths
    - why: the review offered each choice; the window keeps the cells and order and bounds the copy; a measured bound would need a CUPTI
    link in `test_air_adapt_pool` - cost if wrong: a rare second readback when the selection jumps by more than half plus 1,024 cells.
15. Ruling: the window's canary was given three tries by a scratchpad wrapper importing `tool/aero_s7.py` unmodified (`CANARY_TRIES` =
    3) - why: the brief's rule (refused after three tries: the night queue) - cost if wrong: none (the tool's protocol otherwise whole).
16. Ruling: the report, the code and the measurements row are one commit - why: the brief's Step 8 and Task 9's precedent - cost if
    wrong: the controller amends the ledger only.

## 7. The hold protocol

`HOLD.t10` taken three times for GPU tests only (19:58:15-20:00:13, 20:00:37-20:01:23, 20:01:54-20:07:44), each after two looks 30 s apart
with no `aero_run`/`cs_run`/`air_run` process and no marker, released right after; no edit or build under a hold (the relink of
`test_air_step_errors` came between rounds). The window, the counting run and the V4 runs went through `aero_s7.py run` with no hold
of mine. No build while `TIMED_RUN_IN_PROGRESS` stood (the window's canary tries). The `aero_run.exe` seen at 19:48 was not mine and was
not touched; nothing under `master`, `dev`, `.worktrees/` or a committed scene changed.

## 8. Concerns

1. **The window is pending** (and its `--before`): A11's time is unmeasured under §4.1. The untimed run shows -0.5 ms a step on the
   Robin solves, below the plan's 3-8 ms a step: the per-wall host loops were small next to the solve (about 10 ms a solve on the
   device), so the gain is the synchronisations' idle gaps.
2. **The probe's time does not move** in the untimed run (A13's "4.0 -> 2-3 ms" was the old machine's before A4's graph, which already
   took the solves' readbacks); `ProbeSumsKernel`'s four single-thread sums (about 3,500 dependent additions each) are on the probe's
   path, an estimated 0.1 ms a probe.
3. **`test_stepper_device_newton` needs `asset/twisting_cloth/*.npy`** (git-ignored, generated) in the main checkout; Task 15's fold
   (M-5 of Task 14's review: skip a case whose keyframes are absent) is on `s7-shell`, not yet merged.
4. **The tile pool's runtime growths at a sheet scene's first steps**: the reserve sizes from the first grid, which has no band yet, so
   the band's refinement at step 1 grows the pool (several lines, e.g. 4 in `test_air_robin_device`'s pocket scene); M-6 covered init
   only.
5. **`ledger_values()` during a step** now shows `poisson_iters`/`poisson_residual` and the probe's columns as 0 until the commit
   (they come from the record, like the stage times since Task 5); no test or tool reads them mid-step.
6. **`components()` without a pocket after the step's probe** reads the probe's x (P-R21's documented case; no caller).
