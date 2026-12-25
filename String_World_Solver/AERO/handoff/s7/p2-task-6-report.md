# S7 phase 2, Task 6: the factor's host side (the P pattern, the orderings, the worker, the upload) and the `SpSV` probe — report

Status: DONE_WITH_CONCERNS (the concerns are at the end: one test bound held with a thin margin, CUDA's lazy module loading found
serializing a kernel's first launch, the upload-ordering check's 64 MB pad is short).

- **The probe's four answers** (Task 7's constants): `while_body` **true**, `update_without_recapture` **true**, `deterministic`
  **true**, `ms_solve` AMD L 1.032 + U 0.912 ms, ND L 0.626 + U 0.535 ms (the 9,000-row grid system, the median of 200).
- **The plane's symbolic phase:** AMD nnz(L) 1,369,569 (3.4e8 flops, etree height 1,353), ND 1,571,061 (4.4e8, height 999); **AMD
  chosen** (the smaller fill); 17 % of the 8 M cap.
- **The worker on the plane:** factorize 68.97 / 70.25 / 72.36 ms (min / median / max of 5), assemble ≈ 1.95 ms, upload ≈ 0.67 ms;
  the D2H snapshot 3,038,200 B (2,907,160 B with the coupled run's 4,158 air triangles).
- No runtime effect: nothing calls the factor (P2-RA23); the checks below show the s7 and legacy bits unmoved.
- Branch `s7-p2-t6` from `s7-perf` 29424e8 (Task 4's merge). One commit holds the code, the tests, the tool, the folds, the
  measurements' §3 and this report (its hash is in the hand-back). The runner of the checks: the worktree's
  `build/win-release-double/Release/aero_run.exe` `31d6fb22c4d89d72ac8895a1042ec9fa4eb339e44e7c548bb6b0deded006db9c`, `cs_run.exe`
  `0f84f3facbe3a6963e446d7ea8c91e3d7e1448d37e5f1cd9d9bb18631dcb9724` (the whole tree `--clean-first`, then a second pass; first
  launches exit 2).

## What changed

### The factor (new files)

- `src/linsys/shell_factor.h` (C++20, host only: `<cuda_runtime_api.h>` for the stream and event types; no contact_solver device
  header, no Cirrus header): the plan's contract verbatim — `VertexPattern`, `build_p_pattern`, `amd_ordering`, `DissectionTree`,
  `nested_dissection`, `FactorOrdering`, `SymbolicReport`, `symbolic_text`, `FactorSources`, `FactorJob`, `ShellFactor` with its
  `Config`, `Stats` and the six test-only accessors — plus two test-only accessors (`debug_factor_buffer`, `debug_factor_values`,
  `:112-115`) and the deleted copy operations (`:80-81`).
- `src/linsys/shell_factor.cpp` (compiled into `cs_device` through the new `linsys/*.cpp` glob):
  - `SymbolicLLT` (`:39-49`): Eigen's `SimplicialLLT<SpMat, Upper, NaturalOrdering<int>>` with `m_matrix` and `m_parent` read, and
    `factorize_in_place` (the `factorize_preordered` call that `factorize` makes for NaturalOrdering/Upper, without its temporary).
  - `scalar_pattern`, `permuted_upper` (`:52-107`): the 3 × 3-dense scalar pattern; the permuted upper triangle in CSC, each unordered
    pair once at (min(p_i, p_j), max(p_i, p_j)).
  - `Dissector` (`:130-227`): George–Liu as the contract: per connected component the pseudo-peripheral start (from the lowest id,
    then the last level's lowest id while the eccentricity grows, at most 5 BFS), the level structure, the separator the first level
    whose cumulative count reaches half the component, the levels below and above dissected first, the separator by id; a part of
    ≤ leaf vertices one node ordered by id; the `DissectionTree` in postorder.
  - `build_p_pattern` (`:232-268`), `amd_ordering` (`:270-278`), `nested_dissection` (`:280-292`), `symbolic_text` (`:294-306`);
    `ShellFactor::Impl` (`:309-402`).
  - `ShellFactor::Impl::init` (`:404-564`): the pattern; both orderings and both analyses (nnz(L), flops Σ count², the etree height by
    the parent chain, both times); the choice by the smaller nnz, ties AMD; over the cap the report only; the static maps (`bsr_pos`
    9 a BSR slot, `pair_pos` 9 a pattern entry, `diag_pos`, `hinge_pos` 16 × 9 a hinge; −1 for the dropped half); the placeholder
    factorization (diagonal 1 + the row's scalar count, off-diagonals −1e-3) and its time; U's layout checked (each column's diagonal
    first, rows ascending); `tmap` by counting sort; every allocation (the device factor, one pinned snapshot block sized for
    `max_wall_triangles`, the pinned staging, the non-blocking upload stream, the snapshot, ready and retired events); the worker last.
  - `~Impl` (`:566-588`): stop, notify, join (never throws), the upload stream synchronised (error ignored), events, stream and pinned
    memory freed.
  - `assemble` (`:593-646`): BSR (a held vertex's off-diagonal blocks skipped), the extra diagonal, the hinges' h² c g_k g_lᵀ (k ≠ l,
    free, not held), the walls' (K_t)_jl n nᵀ (j ≠ l, free, not held; a pair outside the pattern a `std::logic_error` naming the
    triangle and the vertices).
  - `worker_loop` (`:654-718`): the plan's code, with the numerical test widened to a non-finite diagonal of L, the debug hooks, and the
    `Job` hoisted with its held mask's capacity reserved.
  - `sample` (`:732-792`), `swap` (`:794-852`), the accessors and the debug hooks (`:854-933`).
- `src/linsys/factor_device.h`, `factor_device.cu`: `FactorDevice` behind a pimpl: perm, iperm, U's CSR, L's CSR (its row pointer
  and columns derived from U and `tmap`, the map checked), `tmap`, two value buffers each, all in the constructor; `k_gather_l`
  (the plan's kernel) preloaded with `cudaFuncGetAttributes` (CUDA's lazy loading, below); `upload` as the contract
  (`cudaStreamWaitEvent(upload, retired)`, the H2D from pinned memory, the gather, `cudaEventRecord(ready, upload)`; a launch error
  checked without a device synchronisation); `debug_download` (a device synchronisation: the upload stream is non-blocking), `nnz`,
  `rows`, and the test-only `debug_u_values`, `debug_l_values`.

### The build, the stepper and the terms

- `src/CMakeLists.txt:47` `linsys/*.cpp` in `cs_device`'s glob; `:78` `CUDA::cusparse` in its `target_link_libraries` (P2-RA11;
  `cusparse64_12.dll` in the toolkit's `bin/x64`, on PATH).
- `src/fem/bending.cuh:25-27` `const std::vector<int>& hinge_vertices_host() const`; `bending.cu:175` the host copy `hverts`,
  `:221-222` filled from the constructor's ids, `:263` the accessor.
- `src/fem/wall_term.cuh:68` `bool enabled() const`; `wall_term.cu:304`.
- `src/solver/stepper.h:58` `struct FactorSources;` (forward), `:137-143` `debug_factor_sources()`, `debug_hinge_vertices()`.
- `src/solver/stepper.cu:19` `#include "linsys/shell_factor.h"`, `:31` `<type_traits>`, `:1425-1469` `Impl::debug_factor_sources`
  (newton_step_host's statements to `assemble_matrix` on the legacy stream, then the sources; `static_assert(real == double)` beside
  the casts; a float build compiles a `std::logic_error` instead), `:1504-1507` the public wrappers.

### The tests

- `test/test_spsv_capture.cu` (Step 1, P2-RA4): (a)–(f) as the plan's comment, on both orderings; beyond it: AMD's fill asserted equal
  to Eigen's own `SimplicialLLT<AMDOrdering>`, the direct solve after `updateMatrix` checked against y/2 (to show it used the new
  values), the graph's time and the transposed solve's difference recorded.
- `test/test_shell_factor.cu` (Step 2): (a)–(g) as the plan's comment; the choices beyond its lines are in its header comment
  (`:23-38`) and in the rulings below.

### The folds from Task 4's review (`folds-t6.md`)

- **M2** `test/test_air_multigrid.cu:20-22` (the header), `:237-296` (`DefaultBeta` copied from `test_air_probe.cu`, `ToDevice`,
  `TestSolverSettings`), `:357-364` (the case on a fresh `V6bAirMoving` after 2 steps): per setting (1, V, 10) then (2, V, 10), on
  the same step (a snapshot, `begin_prescribed`, `discard`), `robin_solve_device` (cold, 1e-6) and `probe_device`; the step record's
  `robin[0].iters` and `probe[0..2].iters`. **Result: the Robin solve 30 → 16 iterations, the probe 58 / 48 / 58 → 30 / 23 / 30
  (164 → 83), all converged.** The mutations, each built and run, each failing (f), each reverted (the files restored byte for byte
  from copies):
  - `src/air/air_solver.cu:1727` (`probe_enqueue`'s `SolveWallsClosedAsync`): `mFluid->mMgLevelIters` → `1`: the probe 164 → 164,
    "NOT FEWER", the assertion failed (`tests/mutA_test_air_multigrid.log`);
  - `src/cirrus/src/FluidEuler.h:536` (`projectSolveAsync`'s graph path, the Robin solve's): `mMgLevelIters` → `1`: the Robin solve
    30 → 30, the assertion failed (`tests/mutB_test_air_multigrid.log`; the `air` target built `--clean-first` for the header).
- **M3** `tool/aero_s7.py:1252-1260` (`lstsq_fit` returns the centred and the uncentred R²), `:1283-1297` (`mg_row`'s `r2u_robin`,
  `r2u_commit`), `:1402-1407` (the fit line: "R^2 uncentred … (centred …)" for robin_ms, "R^2 centred … (uncentred …)" for the commit,
  which has an intercept), `:43-44` (the usage); `tool/plane/test_aero_s7.py:1713`, `:1719-1723`, `:1751` (both forms at 1 on the
  exact data, the uncentred above the centred on the noisy data, a hand example y = (1, 1) on x = (1, 2): β 0.6, uncentred 0.9,
  centred nan; the line's text); `doc/aero-s7-measurements.md` §3.1.3's two fit lines and one sentence naming the definitions.
  Recomputed on Task 4's windows (`output/s7/scripts/p2/t6/mg_table_m3.txt`): (1, V, 10) uncentred 0.9969 (centred 0.8766), (2, V, 10)
  0.9973 (0.8886); the coefficients and the adoption (39.011 → 33.548 ms, 14.00 % below) unchanged.
- M1, M4: noted, nothing to do.

## The probe (Step 1; `output/test/s7_spsv_capture.json`)

Built and run first, under the hold (18:32:22–18:33:56), before the host side existed; repeated on the final build
(`tests/final_test_spsv_capture.log`, the JSON of 19:19:26). The system: a 60 × 50 grid, the 9-point stencil, 3 unknowns a vertex,
9,000 rows, nnz(A) 237,096; L by `SimplicialLLT<Upper, NaturalOrdering>` after AMD (nnz(L) 698,823, Eigen's own
`SimplicialLLT<AMDOrdering>` 698,823) and after the test's own nested dissection (655,155). The five lines (the final run):

- `(a) y = U^-1 L^-1 b against Eigen's host solve: amd nnz(L) 698823, max|dy|/max|y| 1.548e-15 (bound 1e-12); nd nnz(L) 655155,
  max|dy|/max|y| 1.720e-15 (bound 1e-12)`
- `(b) the two solves in a graph: amd 3 launches bit for bit; nd 3 launches bit for bit`
- `(c) the WHILE body: amd supported, 5 passes bit for bit; nd supported, 5 passes bit for bit`
- `(d) cusparseSpSV_updateMatrix: amd the replay without a re-capture: the new values bit for bit, re-captured: equal; nd ...` (the same)
- `(e) the bits: amd 100 solves bit for bit, an independent analysis bit for bit; nd 100 solves bit for bit, an independent analysis bit
  for bit`
- `(f) the times (median of 200): amd L 1.0322, U 0.9120, U^T 1.0372 ms (the graph 2.0664 ms); analysis 31.87 / 1.90 ms, buffers
  8926118 / 8926118 B; nd L 0.6256, U 0.5345, U^T 0.6615 ms (the graph 1.2615 ms); analysis 1.40 / 1.15 ms, buffers 8402102 / 8402102 B`
- `answers: while_body true, update_without_recapture true, deterministic true` / `test_spsv_capture: OK`

**The JSON's four answers:** `"while_body": true`, `"update_without_recapture": true`, `"deterministic": true`, `"ms_solve"`: AMD
`L 1.0322, U 0.9120, Ut 1.0372, pair 1.9442`, ND `L 0.6256, U 0.5345, Ut 0.6615, pair 1.1602` (ms; with the graph's pair and the
transposed pair beside). In (d) the new values (L × √2) live in a second value buffer, so a replay could only see them through the
descriptors' update; the direct solve after the update was asserted against the old y / 2 (5.2e-16): `updateMatrix` takes effect in the
direct path and in an already instantiated graph. The bits are reproducible (e): Task 7's run-to-run tests need no tolerance on that
account. The first run's times (18:33) agree within 6 % (AMD L 1.060, U 0.968; ND L 0.627, U 0.517 ms).

## Tests

- **Step 2, the failing test** (`output/s7/scripts/p2/t6/step2_fail.log`, the header moved aside for the build):
  `test\test_shell_factor.cu(38): fatal error C1083: Cannot open include file: 'linsys/shell_factor.h': No such file or directory`.
- **`test_shell_factor`** (`tests/final_test_shell_factor.log`, the final build), its result lines:
  - (a) the V4 sheet: P pattern 441 vertices, 2,400 pairs (1,240 membrane, 1,160 hinge only), 1,160 hinges; the plane: 2,963
    vertices, 17,148 pairs (8,680 membrane, 8,468 hinge only), 8,474 hinges = `BendingSystem`'s `n_hinges`; symmetric, sorted, every
    BSR pair and every hinge's 16 pairs present; the orderings permutations; the dissection trees 39 and 255 nodes in postorder, one
    root each; AMD's nnz(L) equal to Eigen's own `SimplicialLLT<AMDOrdering>` on the same pattern (94,122; 1,369,569).
  - (b) the V4 sheet: 24,246 upper entries within 8.7e-19 of the test's assembly (bound 1e-13 × max|entry| = 1.2e-15), the same set;
    45 held, 1,160 hinges, 800 walls with K_t's off-diagonals m_t / 4, the extra diagonal present. The plane: 172,110 entries within
    1.7e-18 (bound 1.5e-15), the same set; 0 held, 8,474 hinges, 5,718 walls (K_t = m_t I).
  - (c) the V4 sheet: max|dz|/max|z| 4.0e-17 against Eigen's `SimplicialLLT<Lower, AMDOrdering>` (bound 1e-10), max|A_P z − r|/max|r|
    8.6e-15 (bound 1e-12); **the plane: 4.0e-14 and 9.252e-13 (bound 1e-12: held, 0.93 of the bound; a concern below)**.
  - (d) the upload stream's flags 1 (`cudaStreamNonBlocking`): the spin on it saw the legacy stream's flag (0.02 ms); the control (the
    spin on a blocking stream) timed out at 0.5 s, the baseline (two non-blocking streams) saw the flag (0.04 ms). See the concern on
    CUDA's lazy loading: before the kernels were preloaded, the first setter waited for the spinner whatever its stream.
  - (e) behind a 64 MB pad: the checksum on the PCG's (blocking) stream after `swap()` U `0eca373a4074a73d` = L = the worker's
    (the buffer's previous factor `fea4673db5851bd5`); `debug_download`: U the worker's values bit for bit, L the same values transposed.
  - (f)(i) destroyed with its worker held mid-job: 0.92 ms (bound 2 s); a second sample in flight refused (`std::logic_error`).
    (ii) `debug_fail_next(2)`: `swap()` threw "ShellFactor: the factorization sampled at step 3 failed: bad allocation"; the next sample
    swapped (serial 3 → 4). (iii) `debug_fail_next(1)`: `swap()` false, serial 4 → 4, failures 0 → 1, the factor in use still step 4's
    in buffer 1. (iv) (beyond the plan's list) a wall triangle (0, 2, 4) outside the P pattern: `std::logic_error` "ShellFactor: the
    factorization sampled at step 6 failed: ShellFactor: wall triangle 0 pairs vertices 2, 4 outside the P pattern", serial unchanged
    (vertex 0 is held in the V4 job's synthetic mask, so its pairs are skipped and the pair (2, 4) is the one refused).
  - (g) the plane: `shell factor: symbolic: AMD nnz(L) 1,369,569 (3.4e+08 flops, height 1,353; 4.4 + 6.6 ms); ND nnz(L) 1,571,061
    (4.4e+08 flops, height 999; 3.2 + 6.6 ms); chosen AMD; cap 8,000,000`; the constructor 120.8 ms (the placeholder factorization
    71.5 ms); 5 samples at steps 1–5 (min / median / max ms): assemble 1.90 / 1.95 / 1.99, **factorize 68.97 / 70.25 / 72.36**, upload
    0.66 / 0.67 / 0.78, the worker 71.60 / 72.84 / 75.04; waits 6 (435.9 ms: every swap right after its sample); the D2H snapshot
    3,038,200 bytes. [E] checked: nnz(L) 1–4 M — 1.37 M, inside; the factorize 100–500 ms — 70 ms, below it (faster).
  - `test_shell_factor: OK`.
- **`test_air_multigrid` (f)** (M2): above; `test_air_multigrid: OK` (`tests/final_test_air_multigrid.log`).
- **ctest** `-E test_air_open_sides -j 1` on the final build: **87 of 87** (Task 4's 85 + `test_spsv_capture` + `test_shell_factor`),
  320.96 s (`tests/ctest.log`); the first launches of `aero_run` and `cs_run` exit 2.
- **The tool's tests** (`test_aero_s7.py`, `test_aero_v7.py`, `test_compare_glide.py`): 138 passed (`tests/pytest.txt`).

## Checks

`output/s7/scripts/p2/t6/checks.sh` under the hold (19:20:00–20:21:34; log `checks.log`, outputs `checks/`), on the final build's
`aero_run` `31d6fb22…db9c` and `cs_run` `0f84f3fa…9724`, after the post-merge queue of Task 4 logged its DONE line (18:43:19):

- **The 485 files** (`aero_s7.py uncoupled --tag p2/t6 --cs-run …`): `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0
  missing; stats.csv: 0 cells differ`.
- **The demos** (`aero_s7.py demos --tag p2/t6 --ref output/s7/baseline/demos`): `TOTAL 7006 reference bgeo files: 7006 identical, 0
  differ, 0 missing; stats.csv: 0 cells differ` (teaser_shell_only 801, the three glide demos 2,001 each, the two free falls 101 each;
  59.75 min).
- **The V4 σ_s 55 k8 scene** (3 frames, untimed): `p2/t6/v4_55_k8_s7` against Task 4's `p2/t4/v4_55_k8_s7_adopted`: **V4 VERDICT:
  IDENTICAL** (4 of 4 bgeo, `stats.csv` 0 cells, `sheet.csv` identical, the coupled ledger 30 and 30 rows with no differing non-clock
  column), the air ledger **EQUAL**; `p2/t6/v4_55_k8_legacy` against `p2/ref/v4_55_k8_legacy`: **IDENTICAL** (309 rows), the air
  ledger **EQUAL**. P2-RA23: the s7 and the legacy bits are Task 4's.
- **The record** in `doc/aero-s7-measurements.md`: §3.1.4 (the probe's four answers and times, the plane's symbolic numbers for both
  orderings and the choice, the worker's times, the D2H snapshot's bytes), §3.3's Task 6 entry, §3.1.3's fit lines (M3).

## Hold periods

From `output/s7/waits.log` (every one `HOLD.p2t6`, released by `held.sh`'s trap): 18:32:22–18:33:56 (the probe; the post-merge
queue's `p2/t4merge/v4_55_k8_s7` waited on it from 18:33:00, about a minute, my own test before the queue's DONE line as the brief
allows); 18:46:14–18:46:48 (the probe and the first `test_shell_factor`: (d) failed); 18:48:28–18:49:02, 18:49:55–18:50:27,
18:51:39–18:52:12 ((d)'s diagnosis); 18:53:30–18:54:03; 18:57:53–18:58:50 (M2's (f)); 18:59:44–19:00:39 and 19:02:49–19:03:44 (M2's
two mutations); 19:13:31–19:19:52 (ctest whole and the three tests on the final build); 19:20:00–20:21:34 (the checks). The post-merge queue
of Task 4 logged its DONE line at 18:43:19; every GPU run beyond my own tests (the 485 files, the demos, the V4 runs) came after it. No
timed run was in progress at any of them; no build ran while the marker stood (it never did).

## Rulings

- Ruling: `amd_ordering`'s perm is `AMDOrdering`'s `indices()` as returned, not their inverse — why: Eigen's orderings return
  CSparse's P (P[k] the original index at position k; Eigen stores it as `m_Pinv` and twists by its inverse), which is the contract's
  perm; the plan's "P's inverse's indices" reads Eigen's naming — cost if wrong: none: both tests assert the fill equals Eigen's own
  `SimplicialLLT<AMDOrdering>`'s (the probe's grid, the V4 sheet, the plane).
- Ruling: the worker factorizes through `factorize_preordered` (`SymbolicLLT::factorize_in_place`) instead of `llt_.factorize(A_)` —
  why: for NaturalOrdering and Upper `factorize` takes the input as it is and calls the same function, after constructing an (n + 1)-int
  temporary; without it the worker loop allocates nothing — cost if wrong: none for the arithmetic; a protected Eigen member (a later
  Eigen could rename it: a compile error, not a silent change).
- Ruling: a numerical failure is Eigen's `NumericalIssue` or a non-finite diagonal of L — why: Eigen refuses a pivot d ≤ 0, which a NaN
  passes (`debug_fail_next(1)`'s NaN gave `Success` and NaN values); a non-finite entry of A_P reaches a diagonal of L — cost if wrong:
  none (an n-long scan of L's diagonal).
- Ruling: `hinge_vertices_host()` returns the host copy kept at construction rather than a download of `idx` — why: the constructor
  builds the ids on the host before uploading them; the same ids without a device read or a synchronisation — cost if wrong: 136 KB of
  host memory on the plane.
- Ruling: the worker's `Job` is hoisted out of the loop with its held mask's capacity reserved — why: the plan's `Job job = job_` inside
  the loop allocates a vector each job; "it allocates nothing" — cost if wrong: none.
- Ruling: a stored `std::logic_error` (the assembly's wall pair outside the P pattern) is rethrown at the swap as a `std::logic_error`,
  every other stored exception as the contract's `std::runtime_error`, both "ShellFactor: the factorization sampled at step S failed:
  …" — why: the contract's `build_p_pattern` says a sample with such a pair throws `std::logic_error`, but the snapshot reaches the host
  only in the worker (a check at `sample` would need a synchronisation); the type is kept, the place is the swap — cost if wrong: the
  refusal arrives L steps after the sample.
- Ruling: `swap()` without a job in flight throws `std::logic_error`; `stats().jobs` counts samples, `failures` numerical failures
  only (a stored error is rethrown, not counted), the worker's times are summed for every job that reached them — why: the contract
  leaves them open; (f)(iii) expects failures 1 after (ii)'s `bad_alloc` — cost if wrong: a counter's meaning.
- Ruling: the nested dissection's "at most 5 rounds" is at most 5 BFS in all (the first from the lowest id, then up to 4 more); "half
  the part" is half the connected component being bisected; the separator ordered by id; an empty part orders nothing — why: the
  contract's words read per component — cost if wrong: a different (still valid, deterministic) ND ordering; AMD is chosen on the plane
  anyway.
- Ruling: `FactorDevice`'s constructor preloads `k_gather_l` (`cudaFuncGetAttributes`) — why: under CUDA's lazy module loading a
  kernel's first launch waited for the running kernels here (the (d) diagnosis), and the worker's first upload would wait for the step's
  kernels — cost if wrong: none.
- Ruling: `Stepper::debug_factor_sources()` holds the plan's `static_assert(real == double)` beside the casts in the double build and
  compiles a `std::logic_error` in a float build — why: a `static_assert` in a non-template member would break the whole stepper in the
  float preset (`release-float`), which the plan does not intend — cost if wrong: none (`test_shell_factor` keeps its own
  `static_assert`: the factor's test is double-only).
- Ruling: four test-only accessors beyond the contract (`ShellFactor::debug_factor_buffer`, `debug_factor_values`;
  `FactorDevice::debug_u_values`, `debug_l_values`) — why: (e)'s checksum kernel runs on the PCG's stream after the swap and needs the
  in-use buffer's device values and the worker's — cost if wrong: none.
- Ruling: `test_shell_factor`'s cases beyond the plan's lines — (a)–(c) on both scenes, (d)–(f) on the V4 sheet, (g) on the plane; on
  the V4 sheet K_t's off-diagonals m_t / 4 and a synthetic held mask (every tenth free vertex), so that the walls' j ≠ l blocks and the
  dropped held blocks carry values (the plan's K_t = m_t I has zero off-diagonals and the plane holds no vertex); m_t the mean of the
  triangle's lumped vertex masses; (d) bounded by `%globaltimer` instead of `clock64` (an idle SM clock could stretch 0.5 s of cycles
  past the 2 s TDR), with its control and baseline asserted and both kernels preloaded; (e) on the third job (both buffers filled first,
  the padded job into the buffer of the first, whose checksum must differ); (f)(iv) added — cost if wrong: none.
- Ruling: M2's (f) solves both settings on the same step (a snapshot after the 2 steps, `begin_prescribed`, `discard`) with
  `robin_solve_device` cold at 1e-6 and the walls' N v and default β (sigma_s 0.08, `test_air_probe`'s `DefaultBeta` copied), the probe's
  three solves summed — why: the same problem under both settings, and one probe a step — cost if wrong: none.
- Ruling: M3 keeps the commit fit's R² centred (it has an intercept) with the uncentred beside, and the robin_ms fit's uncentred with
  the centred beside — why: the fold names the uncentred form for the no-intercept fit — cost if wrong: a label.

## Concerns

1. **(c)'s residual bound on the plane held with a thin margin:** max|A_P z − r|/max|r| = 9.252e-13 against 1e-12 (0.93 of it; the
   seed is fixed, so the value is stable run to run; on the V4 sheet 8.6e-15). Not missed, not widened — reported with its value; the
   residual is computed in plain double over A_P's entries (up to 15 in size), so a tighter bound would want a compensated sum.
2. **CUDA's lazy module loading serializes a kernel's first launch.** (d) first failed: with the spinner running on the (non-blocking)
   upload stream, the setter on the legacy stream did not run until the spinner timed out. The diagnosis (`tests/diag_d*.log`): the
   *first* setter launch on any stream (a fresh non-blocking stream too) waited for the spinner; every later launch ran beside it
   (CUDA_DEVICE_MAX_CONNECTIONS made no difference). Preloading both kernels (`cudaFuncGetAttributes`) fixed (d); the control (the
   spin on a blocking stream: timed out) and the baseline are now asserted beside it. For Task 7: a kernel launched for the first time
   while the Newton step's work runs (the factor path's kernels, the upload's gather — preloaded here) can wait for that work: P3's
   no-stall property of the upload holds only once each kernel is loaded. Preload the factor path's kernels at construction.
3. **(e)'s 64 MB pad is about 0.1 ms of copy engine:** the ordering check passes (the in-use buffer's checksum is the new factor's, not
   the buffer's previous one), but the pad alone does not guarantee the wait mattered: (e) runs on the V4 sheet, whose factor (nnz 94,122,
   0.75 MB) uploads in well under a millisecond too. The plan's number kept.
4. **For Task 7 / open question 2 (not decided here):** on the probe's grid ND's factor solves in 1.160 ms a pair against AMD's 1.944
   (fewer levels), and the transposed `SpSV` on U is not faster than the explicit L. On the plane AMD has the smaller fill (1.37 M
   against 1.57 M) and the deeper tree (1,353 against 999): by §7.2's rule AMD is chosen; Task 7 times both. At ≈ 1–2 ms a pair on a
   9 k-row factor, the absolute reading beside the paired gate (0.67 × E4's 5.72 ms = 3.83 ms a Newton step) leaves room
   for only one or two iterations a Newton step with (b1).
