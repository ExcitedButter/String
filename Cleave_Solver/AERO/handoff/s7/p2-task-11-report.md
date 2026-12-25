# S7 phase 2, Task 11: the shell's remaining host round trips (with the folds of Tasks 2 and 9) — report

Status: DONE_WITH_CONCERNS. Every change bitwise-neutral as designed (the 485 files, the 7,006 demo files and the three V4 checks identical); the counts fell as the plan expected; the concerns at the end are the gate's expected miss on round trips (phase 3a's), ctest's writes to the main checkout's `output/test/` (as every ctest run), and one permission refusal.

- **What it is.** The host round trips of the shell's step that no decision needs, removed bitwise-neutrally in both profiles (spec
  §6.0's decision points, P2-RA20): the CCD's three start words by one kernel; the query tree's and the root trees' scene boxes on the
  device; the outer loop's RMS sum ridden on the CCD's status copy; the counted calls that never wait made asynchronous on their own
  stream. Plus the folds (`output/s7/briefs/p2/folds-t11.md`): Task 2's M1 (a bit-pinning test of the Anderson Gram), M3 (the Newton-rise
  sentence, now a hypothesis with its numbers), M4 (a phase-3 pointer), and Task 9's T9-M1 to T9-M5.
- **The counts, E4's counting run a step (from the 10th step):** counted synchronising calls **217.63 → 122.15**, host round trips
  **178.85 → 121.15** (−57.70; the plan's 6 K + 6 = 57.71), blocking ≥ 50 µs **37.21 → 36.43** (unchanged by design); the shell's solves
  115.12 → 21.63 counted, 77.34 → 21.63 round trips (the CCD's status 8.62, the Newton records 12.01, μ 1.00), the shell's commit 2 → 0.
- **The byte checks:** the 485 files identical (0 cells); the demos 7,006 identical (0 cells); the V4 scene under s7 against `p2/t9/v4_55_k8_s7`,
  under legacy against `p2/ref/v4_55_k8_legacy` and with the debug sweep against Step 0's `p2/t11/v4_55_k8_s7dcd_before`: **IDENTICAL**,
  the air ledgers **EQUAL**.
- **The windows** (all idle at the first attempt, `--repeats 2 --guard`): the step 111.30 → 109.54 ms on E4 (1.016×), 93.77 → 92.45 on
  the glide window (1.014×), 84.14 → 83.36 on the teaser (1.009×); the shell −1.36, −1.32, −1.19 ms a step.
- **The gate (≤ 70 a step, read on phase 2's tree):** missed on the counted calls (122.15) and the round trips (121.15), met on the
  blocking calls (36.43); the shell's round trips 21.63 against the rest's 99.52 (the air's begin_step 93.21) — phase 3a's.
- Branch `s7-p2-t11` from `s7-perf` 556c0b7 (Task 10b's merge). Commits: **82206dc** (the code, the tests and the folds' code and
  tests), and the second (`doc/aero-s7-measurements.md` §3.2, §3.3, §3.6 and this report).

## What changed (file:line at 82206dc)

### The plan's Steps 2–6
- **Step 2, the CCD's start words.** `src/contact/contact_system.cu:383` `k_ccd_start` (cand_count 0, alpha_bits the cap's bits,
  pres_count 0 on an unfiltered pass); `:1458` `candidates_and_hits` opens with it instead of `cand_count.set(0)`, `alpha_bits.set(...)`,
  `pres_count.set(0)`; `:1295` `linearize`'s `n_degenerate.set(0)` → `n_degenerate.zero()` (the constructor's sets stay).
- **Step 3, the rider.** `contact_system.cu:356-362` `k_pack_status` gains `const double* rider` and `out[9]`; `:980` `kStatusWords` 10,
  `rider_` and `rider_bits_` beside it; `:1261` `read_status` passes `rider_` and keeps `st[9]`; `:1565-1568` `ccd_and_update` sets
  `rider_` before its loop, `r.rider` after, `rider_ = nullptr`; `:1855` the public wrapper; `src/contact/contact_system.cuh:57`
  `CcdResult::rider`, `:123` `ccd_and_update(..., const double* d_rider = nullptr)`.
  The status lives in two places only (the review of Task 11, Minor 4): the device array `status` (`kStatusWords` words, `:983`) and
  `candidates_and_hits`' local `unsigned long long st[kStatusWords]` (`:1512`) that `read_status` downloads into with a synchronous
  `cudaMemcpy`; there is no pinned host copy of it. `kStatusWords` (10) sizes both.
- **Step 4, the outer loop's RMS sum.** `src/solver/stepper.cu:316`, `:440` `d_outer_rms_`; `:1359-1386` the displacement formed before
  the CCD, `reduce_sum_sq_to` into `d_outer_rms_` on the legacy stream, ridden on the CCD's status (`rms_wanted`, `rms_ridden`,
  `rms_sum`); the old post-CCD `k_displacement` removed; `:1442-1445` the moving test reads the ridden sum (the elastic-only path keeps
  `reduce_sum_sq`). **A deviation (ruling 2):** the inversion guard's `k_displacement` is launched only when `vtol` is 0 (with `vtol > 0`
  `dx` already holds the same displacement; the plan's code launched it twice).
- **Step 5, the scene boxes on the device.** `src/libculbvh/stacklessbvh_lite.cu:142-143` the impl's `d_query_box`, `d_root_box`;
  `:162` `mortonOf` (mortonKernel's statements), `:178` `mortonKernel` through it, `:187` `mortonKernelDeviceBox`, `:198`
  `sceneBoxKernel` (one block of 256: Bound's exact absorb fold from `aabb()`); `:744` `bounds()` (the device box after a
  `refit_structure()`), `:751` `debug_scene_box`, `:756` `debug_morton_codes`; `:832-839` `refit_structure` (the box and the Morton codes
  on the device, `root_box_on_device = true`); `:954` `compute()` sets it false (its reduce stays, once a run); `:1104-1116`
  `prepare_other` (the box on the device; the unused `device_ptr` local removed); `:1417` `bvhSelfCheck` compares with `bounds()`
  (ruling 3); `query()` keeps its reduce. `stacklessbvh_lite.cuh:50-54` `bounds()`'s comment, `:153-157` the two test-only entry points,
  `:163` `root_box_on_device`. `contact_system.cu:1728-1730` the debug sweep's comment updated (no host read in `prepare_other` now).
- **Step 6, the counted calls that never wait.** `src/core/device_buffer.cuh:168-174` `DeviceArray::zero()` → `cudaMemsetAsync(..., 0)`,
  `:211-218` `copy_from` → `cudaMemcpyAsync(..., cudaMemcpyDeviceToDevice, 0)`, `:321` `DeviceVar::zero()` → `cudaMemsetAsync(..., 0)`;
  `contact_system.cu:1612-1614` `copy_first` → `cudaMemcpyAsync(..., 0)` (stream 0: the legacy stream in the solver's units and the
  per-thread one where a unit is compiled for it — the synchronous calls' own streams; `reallocate`'s copy stays).
- **The tests (Step 1).** `test/test_lbvh_device_box.cu` (new, the plan's text with its two vexing parses written `static_cast<size_t>(n)`,
  ruling 1); `test/test_debug_sweep_async.cu:173-182` case (f).

### The folds
- **Task 2's M1 (the Gram's summation order pinned).** `test/test_couple_anderson.cu:111` `host_gram` (k_aa_solve's fixed order:
  each of 256 threads folds i = t, t + 256, … with single roundings — `volatile` products and sums keep MSVC from contracting —
  then the tree s = 128 … 1); `:294-304` every kept sweep's nine sums compared with it by `memcmp`; `:330-333` the count and
  `assert(gram_bits3 >= 1)`; the header's lines. Result: 7 sweeps bit for bit, 5 with a history of three. **The review's mutation**
  (the per-thread loop reversed, `src/couple/anderson_device.cu:81`, by `mutate_m1.py`) **fails it at `test_couple_anderson.cu:301`
  (`assert(bits)`)**; the file restored byte for byte (SHA-256 `51d0af42b10ec18a…`), rebuilt, passing (`tests/m1_mutated.log`, the
  ctest run after).
- **Task 2's M3 (the Newton rise):** rewritten as a hypothesis with its numbers, `doc/aero-s7-measurements.md` §3.2 (Task 2's reading);
  below, "M3".
- **Task 2's M4 (|θ| unbounded):** a phase-3 pointer, no code (the controller's ruling of 2026-10-28); below, "M4".
- **Task 2's M2, M5:** no action (the folds file).
- **T9-M1 (dead field).** `src/linsys/supernodal_solve.cu:73-74` `SnView::m_max` removed (and its assignment); `n_max` stays (read by
  `backward_node`).
- **T9-M2 (stale comment).** `src/linsys/supernodal_solve.cuh:107-115` the comment above `supernodal_forward` states the as-built
  triangle (32-column tiles by their inverses staged in shared memory, the off-diagonal rows from global memory for every n_s).
- **T9-M3 (over-broad fallback).** `supernodal_solve.cuh:24-30` `SupernodalUnsupported` (a `std::runtime_error`); `supernodal_solve.cu:
  720-732` `cudaDevAttrCooperativeLaunch` queried, the shared-memory refusal and the no-cooperative-launch refusal throw it, `:750` the
  co-residency refusal too; `src/linsys/shell_factor.cpp:629-635` catches `SupernodalUnsupported` only (a `cuda_error` propagates); the
  test hook `SupernodalDevice::debug_fail_next(kind)` (`supernodal_solve.cuh:97-99`, `supernodal_solve.cu:566-581`: the next
  construction throws `SupernodalUnsupported` (1) or a `cuda_error` (2) before any allocation).
- **T9-M4 (untested paths).** (i) `test/test_shell_factor.cu:854` case (i): the three fallbacks and T9-M3's two paths from the
  symbolic report's fields and the logged warnings (the header's lines 58-62); (ii) `test/test_supernodal_solve.cu:762` case (f): the
  cooperative grid capped through the test hook `SupernodalDevice::debug_cap_grid` (`supernodal_solve.cuh:94-96`,
  `supernodal_solve.cu:769`) below the widest level, bit for bit the per-level form; `:840` its `run("f", ...)`.
- **T9-M5 (one-stream requirement).** `supernodal_solve.cuh:83-87` `use_values`'s comment and `src/linsys/factor_device.h:22-23`: the
  tiles' inverses are one buffer for both panel buffers, so `use_values` (the swap) and every solve must be ordered on one stream.

## The tests' result lines
- **Failing first** (`output/s7/scripts/p2/t11/tests/step1_fail_to_compile.txt`): `test_lbvh_device_box.cu(46)`: class
  "culbvh::LBVHStacklessLite" has no member "debug_scene_box"; `(50)`, `(51)`: no member "debug_morton_codes";
  `test_debug_sweep_async.cu(178)`: too many arguments in function call; `(179)`, `(181)`: class "cs::CcdResult" has no member "rider".
  (The plan's test text first failed at `(27)`, `(84)`: its `std::vector<aabb> v(size_t(n))` and `std::vector<int2> hr(size_t(n))`
  declare functions — fixed, ruling 1.)
- `test_lbvh_device_box: OK` — "(a) 100000 boxes: the box equal, the Morton codes bit for bit", "(b) refit_structure: the root box the
  host fold's", "(c) 765 pairs, the brute force's".
- `test_debug_sweep_async: OK` — (a)–(e) as before, "(f) the CCD's status rider: 3.25".
- `test_supernodal_solve` (f): "the cooperative grid capped at 1 / 2 / 3 / 7 / 61 blocks (of 128): 6 / 5 / 5 / 4 / 1 of 7 levels wider
  than the grid; the forward and the backward bit for bit the per-level form's, twice"; "the widest level 62 nodes".
- `test_couple_anderson: OK` — "(b) Task 2's review M1: the device's Gram and dG^T g bit for bit k_aa_solve's fixed order (single
  roundings) on 7 sweeps, 5 of them with a history of three".
- `test_shell_factor: OK` — (i)(1) "Config::ordering AMD, trsv -1: supernodal 0, used AMD, usable 1, the device (b1)"; (i)(2) "refused:
  ShellFactor: (b2) runs on the nested dissection (P2-RA22): Config::ordering AMD with Config::trsv 1"; (i)(3) "nnz_cap 94122 (AMD's
  nnz(L); ND's 117621 over it): supernodal 0, used AMD, over_cap 0, usable 1, the device (b1); warned: … ND's nnz(L) 117621 over the cap
  94122: (b2) not built, (b1) on the rule's choice"; (i)(4) "SupernodalUnsupported at the device's construction: supernodal 0, used ND,
  usable 1, the device (b1); warned: … (b2) not built (SupernodalDevice: refused by the test hook (debug_fail_next(1))): (b1) SpSV on
  ND"; (i)(5) "a cuda_error at the device's construction: propagated: CUDA error cudaErrorMemoryAllocation …"; (i)(6) "the control:
  supernodal 1, the device (b2)".
- **ctest** `-E test_air_open_sides -j 1`: **100 % tests passed, 0 tests failed out of 91** (Task 9's 90 + `test_lbvh_device_box`;
  `test_air_nfm_trace` skipped, 77), 402.15 s (`tests/ctest1.log`).

## The byte checks (`output/s7/scripts/p2/t11/checks*`)
- **The 485 files** (`aero_s7.py uncoupled --tag p2/t11`): `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing;
  stats.csv: 0 cells differ`.
- **The demos** (`aero_s7.py demos --tag p2/t11 --ref output/s7/baseline/demos`): `TOTAL 7006 reference bgeo files: 7006 identical, 0 differ, 0 missing; stats.csv: 0 cells differ`
  (`checks_demos.log`, 15:57:54–16:57:36: 801, 2,001, 2,001, 2,001, 101 and 101 files).
- **V4 σ_s 55 k8, 3 frames, untimed, on the frozen runner** (`checks_v4.log`, `checks/`): s7 `p2/t11/v4_55_k8_s7` against
  `p2/t9/v4_55_k8_s7`: `V4 VERDICT: IDENTICAL` (4 of 4 bgeo, stats.csv 0 cells, sheet.csv identical, the coupled ledger's non-clock
  columns none differing, 30 rows), `AIR LEDGER VERDICT: EQUAL` (38 columns, 30 rows); legacy `p2/t11/v4_55_k8_legacy` against
  `p2/ref/v4_55_k8_legacy`: IDENTICAL, EQUAL (309 rows); the debug sweep `p2/t11/v4_55_k8_s7dcd` against `p2/t11/v4_55_k8_s7dcd_before`:
  IDENTICAL, EQUAL; `max_penetration` −3.3355e-3 m in every row.
- **Step 0's debug-sweep reference** `p2/t11/v4_55_k8_s7dcd_before` (15:12, after the post-merge queue's "POST-MERGE CHECKS OF TASK 10B
  DONE" at 15:06:09): the main checkout's `aero_run.exe` of 556c0b7, SHA-256
  **`1610732fe94cbe94c6911caf356a0479331da90e27c5237b5fab5b3ded2918e5`** (built by the queue 14:46–14:55), run from this worktree's tool
  (its `run.json` names that binary, the head 556c0b7 and this worktree's then uncommitted files: ruling 8).

## The counts (Step 8)
The counting runs (`p2/t11/<scene>_2f_counts`, `--api-counts --untimed`, the frozen runner) against Task 9's (`p2/t9/<scene>_2f_counts`),
a step from the 10th (`items/counts_compare.txt`):

| a step | E4 | the glide window | the teaser |
| --- | --- | --- | --- |
| `api_syncs` (counted) | 217.65 → **122.16** (−95.49) | 189.37 → 117.35 (−72.02) | 176.17 → 115.87 (−60.30) |
| `api_launches` | 2,249.04 → 2,246.04 (−3.00) | 1,909.03 → 1,906.03 (−3.00) | 1,644.23 → 1,641.23 (−3.00) |
| graph launches, allocations | unchanged | unchanged | unchanged |
| outer iterations (the CCD calls), solves, Newton steps | 8.618, 4.309, 11.926 (both) | 6.382, 3.191, 9.235 | 5.267, 2.633, 8.267 |

The classes (E4's first 2 frames under nsys's graph-level trace; before: the main checkout's build of 556c0b7, `prof/p2/t11/
sync_before_e4_graph`; after: the frozen runner, `prof/p2/t11/sync_e4_graph`; `items/classes.txt`):

| a step | counted | not waits | host round trips | blocking ≥ 50 µs |
| --- | ---: | ---: | ---: | ---: |
| the shell's solves | 115.12 → 21.63 | 37.78 → 0 | 77.34 → 21.63 | 22.40 → 21.57 |
| — the CCD | 60.32 → 8.62 | 8.62 → 0 | 51.71 → 8.62 | 8.81 → 8.59 |
| — the Newton steps | 12.01 → 12.01 | 0 | 12.01 → 12.01 | 12.00 → 11.99 |
| — the rest of the solve | 42.78 → 1.00 | 29.16 → 0 | 13.62 → 1.00 | 1.59 → 1.00 |
| the shell's commit | 2.00 → 0 | 0 | 2.00 → 0 | 0 |
| the air's begin_step | 94.21 | 1.00 | 93.21 | 10.49 → 10.54 |
| the air's commit, the sheet state, the driver | 6.31 | 0 | 6.31 | 4.32 → 4.31 |
| **total** | **217.63 → 122.15** | **38.78 → 1.00** | **178.85 → 121.15** | **37.21 → 36.43** |

**In one line: counted 217.6 → 122.2, round trips 178.9 → 121.2, blocking 37.2 → 36.4 a step on E4 (the shell's solves 115.1 →
21.6 counted, 77.3 → 21.6 round trips).** Against the plan's [E]: 6 K + 6 = 57.71 round trips at K = 8.618, 57.70 measured; the counted
calls −95.48 = the round trips and M = 37.78 not-waits (the memsets 34.47 and the later solves' `x_start.copy_from` 3.31); the CCD's
round trips 1.0 a call, the rest of the solve 1.0 a step (μ), the shell's commit 0, the shell's not-waits 0; the blocking calls
unchanged. **Launches −3 a step, not the plan's +K** (ruling 6): `k_ccd_start` adds one a CCD call and the scene box is one kernel
where thrust's `reduce` launched two, so the CCD call is even; the two trees' `refit_structure` and the debug sweep's `prepare_other`
save one each a step.

## The windows (Step 9)
`aero_s7.py run p2/t11/<scene>_40f --scene ... --frames 40 --binary aero_run_p2t11.exe --repeats 2 --guard` (`windows/*.log`), each
idle at its first attempt; `items --task 11 --run p2/t11/<scene>_40f --counts p2/t11/<scene>_2f_counts --before p2/t9/<scene>_40f`
(`items/items_*.txt`), the rows in §3.2:

| window | ms a step (Task 9 → Task 11) | the shell | the frames' wall clock | the run | canary before / after (launch µs, PCG µs, air ms) |
| --- | --- | --- | --- | --- | --- |
| E4 | 111.296 → **109.535** (1.016×) | 26.791 → 25.433 | 111.33 → 109.57 | 15:36:25–15:39:18 | 5.7, 21.80, 59.28 / 5.5, 21.67, 57.66 (the fast mode both sides, ruled) |
| the glide window | 93.769 → **92.446** (1.014×) | 24.007 → 22.685 | 93.80 → 92.48 | 15:43:41–15:46:07 | 8.2, 21.74, 56.26 / 5.6, 21.73, 55.25 (the fast mode after) |
| the teaser | 84.142 → **83.357** (1.009×) | 29.576 → 28.384 | 84.18 → 83.39 | 15:50:38–15:51:46 | 8.4, 21.77, 57.04 / 8.4, 21.90, 58.52 |

Verdicts: **idle, idle, idle** (no shared verdict, no repeat; the fast launch mode named in E4's and the glide's verdict notes, passed
by the ruling of 2026-10-27). The counts in the windows (E4): K 4.0545 → 4.0513, Newton steps a shell solve 3.1670 → 3.1684, PCG
iterations a Newton step 2.861 → 2.857: E4's run-to-run spread (particles); the air's columns within ±0.3 ms. The invariants on E4's
window hold. Against the plan's [E] ("within the windows' ≈ 1 % resolution; ≈ 0.6–1.8 ms"): the shell's 1.2–1.4 ms a step are inside
the [E] band, and the step's 1.6 % on E4 is just above the 1 % (the direction the same on all three).

## The gate (≤ 70 a step, §4.6 phase 1's, read on phase 2's tree; Q4) — §3.6
On E4's counting run: **counted 122.15, host round trips 121.15, blocking 36.43** (Task 9's tree: 217.63, 178.85, 37.21): **missed on
the counted calls and on the round trips, met on the blocking calls.** The shell's round trips **21.63** (the CCD's status 8.62, the
Newton records 12.01, μ 1.00) and its commit 0 — the decisions §6.0 keeps; the rest of the step **99.52** (the air's begin_step 93.21:
the labelling 33.71, the walls 13.44, the reseeding, particles, P2G, gauge and adaptation 24.06, the rest 22.00; the driver 4.31; the
air's commit 1.00; the sheet state 1.00) is above 70 by itself: the gate on round trips is phase 3a's (§8.2, R7). The plan's [E] (the
shell ≈ 24 with the sheet state, the step ≈ 130): 22.63 and 121.15.

## M3 (Task 2's review: the Newton rise) — the numbers
`output/s7/scripts/p2/t11/m3_newton.py` over the windows' ledgers (`m3_newton.txt`, `m3_newton_t1_t2.txt`) and the matrix cell's
`sweeps.csv` (`CS_SWEEP_LOG`, `p2/t2/matrix/e4_a1.0_m3`):
- Every sweep that can mix does: in the matrix cell on all 1,560 steps every sweep but the last failed its stop test, and the 3,216
  candidate mixes (sweeps 2 to K − 1) equal the 3,216 accepted; Task 2's window and Task 11's: `anderson_accepted` = K − 2 on every step
  of 3 sweeps or more (1,556 of 1,560). So within a window a solve's start (mixed from sweep 3, plain before) is its sweep index, and no
  log records each solve's Newton steps: the windows hold no control.
- Against the plain window (`p2/t1/e4_40f`, Task 1) at equal K, Task 2's window's mixed solves took **+0.18** (K = 3: 12.777 against 12.592
  Newton steps a step, 179 and 130 steps), **+0.86** (K = 4: 17.617 against 15.895, 1,098 and 389) and **−0.10** (K = 5: 20.570 against
  20.859, 279 and 832) Newton steps each, **+0.42** weighted — biased upward, as Anderson moves the harder steps to fewer sweeps.
- The solves' mix alone (Task 1's per-step fit N = 1.359 + 3.783 (S − 1) at Task 2's solves) would give 3.304 Newton steps a solve,
  lower than Task 1's 3.3588: the rise (to 3.4730) lies in the later solves, not in the mix.
- **Task 11's own window shows no rise** (the review of Task 11, Minor 1): `p2/t11/e4_40f`, the same Anderson configuration on the
  current tree, reads 3.1684 Newton steps a shell solve, below the plain window's 3.3588; at equal K its mixed solves took −0.74 (K = 3:
  11.855 against 12.592, 179 and 130 steps), +0.08 (K = 4: 16.051 against 15.895, 1,110 and 389) and −0.72 (K = 5: 18.712 against
  20.859, 267 and 832), −0.33 weighted (`m3_newton.txt`; the reviewer recomputed both sets). The rise the paragraph explains (3.3588 →
  3.4730) belongs to Task 2's tree and is absent after Task 9, whose factor path is the likelier cause of the change; "biased upward"
  is Task 2's tree's reading.
- **The sentence rewritten as a hypothesis** (§3.2, Task 2's reading): "probably" with these numbers and what would decide it (a
  record of each solve's Newton steps). Not measured further: it would need that per-solve record (a code change outside this task's
  bitwise scope, or a debug log the coupled runner does not keep).

## M4 (Task 2's review: no bound on |θ|) — a phase-3 pointer
**The pointer:** an option for phase 3 — a bound on the Anderson coefficients, |θ_i| ≤ 10 (the history restarted and the plain step taken
beyond it, as the drop rule does), against the residual risk that a large |θ| amplifies the Robin solves' inexactness through the
affine mix (`aa_solve_small` accepts any finite θ whose pivots pass d_i > 10⁻¹² H_ii; every matrix cell and window showed 0 momentum
violations). Not measured here (the controller's ruling of 2026-10-28). Its measurement would need: the distribution of max |θ_i| over
the mixed sweeps of E4's window and of a V4 `tol` cell (a per-sweep record of `AndersonState::theta`, which no log keeps today), the
matrix's E4 cell (1.0, 3) and the V4 `tol` cell re-run with the bound (K, the capped steps, the momentum violations against the
unbounded runs), and — since the bits move wherever the bound clips — its own V4 byte check, a new s7 reference and the ledger's
ruling before adoption.

## The rulings
1. Ruling: the plan's test text's two most vexing parses (`std::vector<aabb> v(size_t(n))`, `std::vector<int2> hr(size_t(n))`) written
   `static_cast<size_t>(n)` — why: they declare functions and the file did not compile before the expected errors; the test's
   statements unchanged — cost if wrong: none.
2. Ruling: the inversion guard's `k_displacement` launched only when `vtol` is 0 (the plan's code launched it twice when both the guard
   and `vtol > 0` are on) — why: `dx` already holds the same kernel's output on the same inputs (the CCD and the guard write neither
   anchor nor x̂) — cost if wrong: none to the bits (the V4 checks); one launch an outer iteration on scenes with the guard.
3. Ruling: `bvhSelfCheck` compares the merged root with `bounds()` (the device box after a `refit_structure()`), not `rootBounds`
   (now compute()'s value), and the debug sweep's comment says its `prepare_other` reads nothing back — why: keep the debug check true
   and the comment current — cost if wrong: a debug-only check's reference.
4. Ruling: the whole tree built `--clean-first` (the brief: not needed) and a second pass — why: `device_buffer.cuh`'s inline bodies
   are in nearly every translation unit and env.md's dependency hazard; a stale object would keep a synchronous memset — cost if wrong:
   6 minutes of build.
5. Ruling: the first commit made after ctest, the V4 checks and the 485 files, before the windows and the demos — why: the windows
   ran on a clean committed tree while the owner's desktop was quiet; the commit's message names the checks done then (485, V4 s7,
   legacy, the debug sweep), the demos are this report's — cost if wrong: a demo difference would have needed a fix commit (none did).
6. Ruling: the launches' −3 a step read as the plan's "+K" corrected, not a defect — why: thrust's `reduce` under `par` launched two
   kernels where `sceneBoxKernel` is one (the CCD call even with `k_ccd_start`), the refits and the debug sweep −1 each — cost if wrong:
   none (a counter's attribution).
7. Ruling: the classes' "before" re-traced on the main checkout's build of 556c0b7 (Task 9's production code; Task 10b's change is
   compiled out) rather than read from an older trace — why: Task 10's `prof/p2/t10` traces predate the factor path; the same
   tool, scene and frames on both sides — cost if wrong: none (the same production code, the s7 V4 identical to Task 9's).
8. Ruling: Step 0's reference run started from this worktree's tool with `--binary` the main checkout's `aero_run.exe`, after the
   post-merge queue's DONE line — why: the brief's binary; its `run.json` names the SHA-256, and the head/status lines are this
   worktree's (556c0b7 with the then uncommitted edits, as Task 10b's ruling (6) accepted) — cost if wrong: none (the hash binds it).
9. Ruling: T9-M3's test hook is a static `SupernodalDevice::debug_fail_next(kind)` (a process-wide atomic consumed by the next
   construction, before any allocation) — why: `ShellFactor` builds the device inside its constructor, no seam for a fault injection
   otherwise; production never sets it (one atomic exchange a construction) — cost if wrong: a test-only global.
10. Ruling: T9-M4 (ii)'s "occupancy cap lowered through a test hook" is `SupernodalDevice::debug_cap_grid(blocks)` on a built device
   (the grid = min(grid, blocks), the grid being min(…, the co-resident blocks)) — why: the same grid the cap would give, without a
   global; the per-level form is the reference (Task 9's (d): bit for bit the cooperative form) — cost if wrong: none.
11. Ruling: M3 rewritten as a hypothesis (the logs cannot isolate the mechanism) with the numbers above — why: the folds file's
   alternative; a per-solve record would be a change outside the task's bitwise scope — cost if wrong: the explanation stays unproven.
12. Ruling: the timed windows run one at a time by hand (no OS-level queue), the owner's state read through the PowerShell tool before
   and after each — why: `powershell` from a script was refused (below); each window idle at its first attempt, the owner's last input
   before 05:00 at every reading — cost if wrong: none (no window needed a repeat).
13. Ruling: §3.3's Task 11 block under a `####` heading after Task 10b's `####` section — why: a bold paragraph there would read as part
   of Task 10b's section — cost if wrong: layout only.

## Concerns
1. **The gate on round trips stays missed** (121.15 > 70): by design, the rest of the step (99.52, the air's begin_step 93.21) is phase
   3a's; the shell's part is down to its decisions (21.63).
2. **ctest rewrites shared files in the main checkout's `output/test/`** that do not honour `CS_TEST_OUTPUT_DIR` (the compile-time path,
   the worktree's `output/` junction): `s7_graph_feasibility.json` (`test_air_graph_feasibility.cu:75`), `s7_pcg_capture.json`
   (`test_pcg_fused_capture.cu:259`), `s7_ledger_*.csv`, the `couple_*` and quad fixtures and the `air_*` directories — as every ctest
   run does (the reviews of Tasks 9 and 10b noted the same); the shell's s7 JSONs of the shell factor and the supernodal solve went to
   `output/s7/p2/t11/test_out/`.
3. **One permission refusal:** a Bash call to `powershell -NoProfile -Command …` / `-ExecutionPolicy Bypass -File owner_state.ps1`
   (to read the owner's state from a script) was refused by the auto mode classifier ("Security Weaken"); not routed elsewhere — the
   owner's state was read through the PowerShell tool before every GPU step and after every window, as the brief says.

## GPU time, the holds and the marker
- **Before the post-merge queue's DONE line** (15:06:09): no GPU work of mine (the configure and the builds only: 14:49–15:03).
- **`HOLD.p2t11`** (`output/s7/waits.log` lines 1793–1825): 15:11:47–15:12:26 (Step 0's reference), 15:20:01–15:20:45 (the tests,
  round 1), 15:21:29–15:22:00 (the mutation's run), 15:22:46–15:29:59 (ctest), 15:30:26–15:32:16 (the V4 checks), 15:32:37–15:33:12 (the
  485 files), 15:54:06–15:54:59 (the counting runs), 15:55:35–15:56:47 (the two profiles), 15:57:23–16:57:37 (the demos). Each released right
  after its step; no hold across an edit or a build.
- **The marker** `TIMED_RUN_IN_PROGRESS` (raised by `aero_s7.py run` for each window, from the launch to the canary after): E4
  ≈15:36–15:41:23, the glide ≈15:43–15:48:12, the teaser ≈15:50–15:53:51; no build and no heavy CPU work of mine while it stood (file
  reads and greps only). The builds: 14:53–15:02 (the base tree), 15:02–15:04 (Step 1's failing builds), 15:11–15:20 (`--clean-first`
  and the second pass), 15:21–15:22 (the mutation's and the restore's), none during a timed run.
- **The owner:** idle at every reading (the last input 36,843 s before 15:11, 39,590 s before 15:57; Style3D.exe absent); `nvidia-smi`
  showed the desktop's processes only.
- **The GPU time:** the tests and ctest about 10 min, the V4 checks and the 485 files 3 min, the three windows with their canaries 19
  min (15:34–15:53), the counting runs and the profiles 3 min, the demos 60 min (15:57:54–16:57:36): about 1 h 33 min in all (the holds 74 min, the windows 20 min).
