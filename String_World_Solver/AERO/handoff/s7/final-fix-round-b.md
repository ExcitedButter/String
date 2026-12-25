# The final review's fix round B (S7 phase 1): report

Worktree `.worktrees/s7-fixb`, branch `s7-fixb` from `8fa06b8`. The code is **a33cf69** (one commit, 14 files); this report is the
commit after it. The build: a fresh configure of the worktree (`win-release-double`, sm_89; the dependencies fetched at their pinned
tags, `ext/CMakeLists.txt`), 0 error lines. First launches: `aero_run` 2, `cs_run` 2. An incremental build afterwards compiled nothing
(the binaries' times unchanged: `aero_run` 04:01:40, `cs_run` 04:01:30). Every GPU check below ran under `HOLD.fixb`. Each started only
after two looks 30 s apart showed no `aero_run`/`cs_run`/`air_run`/ctest/`test_*` process, no marker and no other hold, and the hold
was released after each round (04:19-04:24, 04:25-04:27, 04:27-05:27, 05:27-05:34). The logs are in `output/s7/p1/fixb/`. No TU gained
an include across the C++17/C++20 boundary: the only new includes are `<cooperative_groups.h>` and `<cooperative_groups/reduce.h>` in
`FlowMap.h`, and `<stdexcept>` in `air_tile_pool.h`.

## The items

**B1. `AddWarpCount`'s mask.**
- The changes are in `src/cirrus/src/FlowMap.h`:
  - `:5-6`: the includes.
  - `:57-62`: the comment that says why.
  - `:63-71`: the function. On sm_80 and later it is now `coalesced_group g = coalesced_threads()`, then
    `sum = cooperative_groups::reduce(g, v, cooperative_groups::plus<unsigned int>())`, then the `atomicAdd` by
    `g.thread_rank() == 0` when `sum != 0`.
  - The fallback below sm_80 is unchanged.
- `cg::reduce` compiles under the Cirrus flags. For `plus` of `unsigned int` over a coalesced group, CUDA 13.4's
  `cooperative_groups/details/reduce.h` uses the group's own `__reduce_add_sync`.
- IMPORT.md: the row `src/FlowMap.h`, second to last, and the preamble's new clause ("the two rows of S7 phase 1's final review, fix
  round B ... the lines of commit `8fa06b8`"; Task 11's clause now says "the five after Task 10's").

**B2. The tile pool's reservation.**
- The changes:
  - `src/cirrus/src/FluidEuler.h:344-351`: the reservation.
  - `src/air/air_tile_pool.h:30-36`: `kReserveFreeFraction = 0.5` with its reason.
  - `:79-92`: `reserve_within_free`.
  - `:96-108`: `release_log`.
- I read the pool's growth code first, and growth past any reservation works and is noted:
  - `acquire()` (`:51`) adds a slab of half the capacity (at least 64 tiles) whenever the free list is empty.
  - Each slab is one `cudaMalloc`, noted by `NoteGrowth` (the allocation gate's tally) and logged ("[air] the tile pool grew to N
    tiles"). No tile moves.
  - In this build's run, `test_air_adapt_pool` (b) takes a pool of 64 tiles through "11 growths, 2797 comparisons, 0 mismatches".
- The reservation is now min(4 x ring x tiles, max(ring x tiles, 0.5 x free / sizeof(Tile))). `free` comes from `cudaMemGetInfo`
  after the first grid is built.
- The growth note's site names the bound (at `AIR_DEBUG_LOG=1`): "the tile pool (reserved: 4 x the ring's first grid)", "... half
  the free device memory)" or "... the ring's first grids)".
- When the bound is not 4 x, `release_log` prints on stderr the reservation, its bound, the free memory and the 4 x it replaced.
- IMPORT.md: the row `src/FluidEuler.h`, the last one.

**B3. The friction snapshot's two buffers.**
- `src/contact/contact_system.cu:1670-1673`: `fr_h2.loose_resize(3 n_fr)` and `fr_scalar.loose_resize(n_fr)`, with a comment.
- Both are written in full before any read: `fr_h2` by `k_friction_hessian`, `fr_scalar` by `k_friction_grad_scalar` and
  `k_friction_spmv_scalar`. The contents a growth keeps are therefore never read.
- A graph that holds their pointers is still covered by the allocation epoch, as before.
- Task 16b's change next to them (the snapshot's four arrays, in `.worktrees/s7-t16b`) is not duplicated.

**B4. Small items of the shell reader.**
- **(a) The exit-6 message** (`src/couple/aero_simulator.cu:790-796`):
  - It now reads "...; rerun with --set acceleration.step_policy=legacy, or with a C below this run's %g
    (--set acceleration.cfl=<C>)", with the run's C printed.
  - `test/test_couple_step_policy.cu:351-353` asserts the new text. Its settings' C is 1.
  - `app/aero_run/main.cpp:12-14`'s comment follows the new text.
  - `doc/aero-s7-performance-spec.md:714-715` and the plan quote the old text as written at the time. I left them unchanged.
- **(b) The 1.0 defaults.** I checked every construction:
  - **`StepPolicyInputs`** is built only by `couple::policy_inputs`:
    - In production: `src/couple/step_policy.cu:93`, which sets `in.C = acc.cfl`.
    - In the tests: through `test_couple_step_policy.cu`'s `inputs_of`, and at `:77`, which sets `in.C` itself.
    - No path reads the initializer. `src/couple/step_policy.h:35` is now `0.5`, with a comment naming the resolved profile as the
      source of truth.
  - **`AccelerationSettings`**:
    - Production builds it only by `cs::resolve_acceleration` (`src/scene/acceleration.cpp:33`, `value_or(0.5)`). The two-argument
      `AeroSimulator` resolves the legacy profile.
    - **But `test_couple_step_policy.cu:249` default-builds `s7` and reads the initializer.** Its (b) expects 20 steps of 2.5e-4 s a
      frame "at C = 1.0". Its (c) puts the corner's release at steps 39/40 of 20-step frames. Its (d) expects h = 2.5e-4 s and the
      stop message's C. The `h0` and `c75` settings copy it.
    - So `src/scene/acceleration.h:44` stays at 1.0, with a comment naming that reader.
- **(c) The step record's leak** (`src/air/air_solver.cu:359-400`):
  - A local `RecordGuard` (`:363-373`) owns the record and its pinned copy from before the `cudaMalloc` to the constructor's last line
    (`:400`, `record_guard.armed = false`).
  - If anything in between throws (`cudaMallocHost`, the interval events, `CheckSolids`), it frees both.
  - Each failed allocation leaves its pointer null.
- **(d) The cleared nu error word:**
  - The changes are in `src/air/robin.cu`: `:579-597` (`RobinReadoutKernel`), `:604-620` (`RobinReportKernel`) and `:1075-1084`
    (`RobinReadoutAsync`). Also `src/air/robin.h:125-138`, `src/air/air_solver.h:436-438` and `src/air/air_solver.cu:820-835`,
    `:854`, `:874`, `:917`.
  - The readout now takes `defer_nu`:
    - The device call (`robin_solve_device`) passes true. It writes the step's `error[kErrNuCheck]` and `nu_bad` as before.
    - The host call (`robin_solve`) passes false. It writes only the solve's own sweep words, which it reads back and throws at
      once, unchanged. It no longer clears anything.
  - `ClearErrorWord` and its kernel are gone. An earlier device call's deferred error now stays pending.

## Verification

- **B1, the counting tests**:
  - `ctest_touched.log` (-V): 8 of 8 passed: `test_air_adapt_pool`, `test_air_advection_walls`, `test_air_facade_cxx20`,
    `test_air_facade_device`, `test_air_growth_tally`, `test_air_step_errors`, `test_contact_integration` and
    `test_couple_step_policy`.
  - `test/` has one test with the counters (`grep -l "erased_\|nfm_samples"`): `test_air_advection_walls`. In its A15 cases every
    count equals the host recount:
    - "(d1) outside: counted 2, recount 2"
    - "(d2) level: counted 10, recount 10"
    - "(d4) step 1: nfm samples 3790744, unresolved 199146, coarser 3003500 (recount 3790744, 199146, 3003500)" and steps 2 to 6
      the same way
    - "(d5) step 3 / step 6: 4096 marches with and without the tally, 0 words differ"
  - `test_air_facade_cxx20` reads the counters through the facade and passes.
- **ctest whole** (`ctest_all.log`, `-LE heavy`): "100% tests passed, 0 tests failed out of 79", 264 s. That is the gate's 80 minus
  the heavy test, which runs separately below. `test_couple_step_policy`, the one test file I changed, is among the 79, as are the
  contact tests (B3) and `test_air_robin_device`, `test_air_facade_device` and `test_air_step_errors` (B4 (d)).
- **The 485-file uncoupled baseline** (`uncoupled.txt`): "TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing;
  stats.csv: 0 cells differ".
- **The six demos** (`demos.txt`, `--tag p1/fixb`, against `output/s7/baseline/demos`, about an hour):
  - teaser_shell_only: 801 of 801
  - teaser_glide_shell_only: 2001 of 2001
  - teaser_glide2_shell_only: 2001 of 2001
  - teaser_glide3_shell_only: 2001 of 2001
  - plane_freefall: 101 of 101
  - plane_freefall_clip: 101 of 101
  - In total: "TOTAL 7006 reference bgeo files: 7006 identical, 0 differ, 0 missing; stats.csv: 0 cells differ".
- **The coupled V4 sigma_s 55 k8 scene, 3 frames, s7** (`v4_55_k8_s7`, head a33cf69, status clean). Compared with
  `output/s7/scripts/t16b/t16b_v4_compare.py` (`v4_compare_s7.txt`):
  - "(A) against p1/t16/v4_55_k8_s7: identical 4 of 4, stats_cells_differ 0". Its sheet.csv differs, as noted for that reference:
    d2ed736 changed its last bits.
  - "(B) against p1/t17f1/v4_55_k8_s7: identical 4 of 4, stats_cells_differ 0; sheet.csv identical: True".
  - The ledgers: 30 and 30 rows, no non-clock column differs.
  - Verdict: "V4 VERDICT: IDENTICAL".
- **The same scene under `--profile legacy`** (`v4_55_k8_legacy`, `v4_compare_legacy.txt`):
  - The lineage: `p1/t16/v4_55_k8_legacy/run.txt` names Task 16's worktree at 0143277 with its uncommitted changes. That tree is an
    ancestor of this one, but it predates d2ed736.
  - Against t16: surfaces 4 of 4 identical, 0 stats cells. Ledgers 309 and 309 rows, no non-clock column differs. sheet.csv is
    not byte-identical: its largest difference is 2.55e-15, in `x_c`. Task 17's report gives this d2ed736 difference as 5.1e-15.
  - Against Task 17's own legacy run (`p1/t17/v4_55_k8_legacy`, d2ed736's form of sheet.csv): surfaces 4 of 4, 0 stats cells and
    sheet.csv **byte-identical**.
  - Verdict: "V4 LEGACY VERDICT: IDENTICAL (surfaces and stats)".
- **B2, the heavy test** (`heavy/`; `AERO_RUN_HEAVY=1 ctest -R test_air_open_sides`, under the hold, nothing else of the stream on
  the GPU, 1,167 MiB in use before it):
  - The result: "1/1 Test #25: test_air_open_sides .............. Passed 400.40 sec". The gate's run of the 4 x pool paged and
    failed after 1,407 s. The test header's 83a5db6 figure is about 7.5 minutes.
  - The pool lines:
    - "[air growth] the tile pool (reserved: half the free device memory): 8989457408 bytes, 1 allocation calls (growth 15)"
    - "[air] the tile pool reserved 302656 tiles (9555.0 MB), bounded by half the free device memory (19110.0 MB free at the
      reservation; 4 x the ring's first grid would be 727776 tiles, 22976.2 MB); the pool holds 302656 tiles and grows at its high
      water past them"
  - Memory at the first iteration: "total 23.988G, free 7.857G, used 16.130G". The gate's run had free 0.000G. The lowest free over
    the run was 4.979 GB.
  - 508 iterations, median 0.72 s and mean 0.78 s. The gate's run took 25.9 to 73.7 s an iteration.
  - The watcher's verdict at ten iterations: "the median cost of iterations 3-10 0.70 s: not paging; the test runs to its end".
  - The ring never needed more than the reservation: there is no "grew to" line during the run.

## Rulings

- Ruling: the reservation compares the capacity target in tiles with 0.5 x the free bytes / sizeof(Tile). The free memory is measured
  after the first grid, so the first grid's own slabs are not counted as free. — Why: this is the ruling's formula read literally (the
  reservation is `reserve()`'s capacity). — Cost if wrong: on a capped scene the reservation is at most one first grid's tiles lower,
  which means more growths at its high water. The heavy scene needed none.
- Ruling: `release_log`'s stderr line is printed only when a bound below 4 x chose the reservation. The debug-level growth note
  names the bound in every case. — Why: Task 9's review (M-6) removed a stderr line printed at every init, including `--quiet` runs.
  E4, v6b, the glide and the demos reserve 4 x and print nothing new: there is no "reserved" line in the 79 tests' log. — Cost if
  wrong: a default-level log of an uncapped scene does not name the bound. It is in the `AIR_DEBUG_LOG=1` note.
- Ruling: B4 (d) keeps a pending deferred error by not letting the host call write the step's word (`defer_nu`), rather than
  documenting that mixing is test-only. — Why:
  - The documented option's "the tests check it" is not true. No test makes the nu check fail, so a mixed step with a failure is
    untested.
  - Mixing is test-only in production: `run_step_reference` uses host calls, the device algebra uses device calls, and the pocket's
    host solve sits inside AirSolver's own prescribed step. So documenting would leave a latent defect, while the change cannot
    regress:
    - On every run whose nu check passes, the kernels' writes are unchanged. The byte checks above prove it.
    - On a failing host call, the throw and its message are unchanged.
    - After that throw, the step's word is what the old clear left when no earlier device error existed, and it keeps the earlier
      device error when one did.
  - Cost if wrong: a host call's nu failure is no longer recorded in the step's error word. Before, it was recorded and then cleared
    at once.
- Ruling: B4 (b) treats the two fields separately. `StepPolicyInputs::C` changes to 0.5 because no construction reads it.
  `AccelerationSettings::cfl` stays at 1.0 because `test_couple_step_policy` reads it. — Why: this is the brief's rule applied to each
  field. — Cost if wrong: none at runtime. Changing the test's settings to an explicit C = 1.0 would let the initializer become 0.5;
  that is not done here.
- Ruling: the spec's and plan's quotations of the old message are left as written. — Why: they record the text at the time; the
  code, its test and `aero_run`'s comment carry the new one. — Cost if wrong: a reader of spec §5.4 sees the old advice.
- Ruling: the legacy V4 reference `p1/t16/v4_55_k8_legacy` counts as this tree's lineage for the surfaces and stats. Its sheet.csv
  is judged against Task 17's `p1/t17/v4_55_k8_legacy`. — Why: t16's run predates d2ed736, which changed sheet.csv's last bits on
  both profiles; against t17 it is byte-identical. — Cost if wrong: none for the physics. The bgeo and stats files match t16 byte for
  byte.
- Note: the harness reported my first background build as finished while it was still running, so for about 40 s two builds of the
  same tree overlapped (04:01:23-04:02:01). Both exited 0 with 0 error lines. The incremental build afterwards compiled nothing, and
  every test and byte check above ran on those binaries (sha256: `aero_run` 9944e9c1..., `cs_run` 135d0a43...).
