# S7 phase 2, Task 9: the supernodal triangular solve (b2) and the gate re-measured — report

Status: DONE_WITH_CONCERNS. The gate passed with (b2) and the factor path is the s7 default; the whole glide does not call for co-rotation (9b not run). The concerns are at the end: (b2)'s solve is 4× above §7.2's [E] and departs from the contract's letter in three measured ways; the Newton-steps item gate is missed on E4's window.

- **What it is.** Spec §7.2's (b2): a supernodal triangular solve over the nested dissection's tree, built as the factor path's device
  solve and chosen at construction (`ShellFactor::Config::trsv`; `CS_FACTOR_TRSV=spsv` keeps (b1) for comparisons), on ND whatever the
  ordering rule chooses (P2-RA22). Through the 9a commit (ada265e) the factor path stayed off by default: the s7 and legacy runs were Task
  8's bits (the checks below).
- **Step 1, the probe:** the cooperative kernel is accepted inside a conditional WHILE node's body on 610.88 and gives the direct
  launch's bits; so do a plain graph and the per-level form. `kSupernodalCoopInWhileBody` is true.
- **Step 3, the solve:** on the plane, z within 1.3e-15 of (b1)'s on the same L and 4.0e-15 of Eigen's; bit for bit run to run, between
  two devices, in a graph, in a WHILE body and between the two forms. **The pair of triangular solves 248.8 µs** (forward 121.6, backward
  129.0) against (b1)'s 3,285 µs, 13.2× faster, though 4× above §7.2's [E] of 20–60 µs a solve. The contract's design first measured
  580 µs; the kernels depart from its letter in three measured ways (the rulings).
- **Step 4, the gate: passed.** E4's first 0.2 s, paired in process under the protocol: **R = 0.3415 and 0.3410** against 0.67 (T_r
  0.9006, 0.8977 ms a Newton step: 2.86 iterations at 315 µs; T_j 2.6374, 2.6328 ms: 109.7 at 24.0 µs), both idle at the first attempt.
  T_r against 3.42 and 3.83 ms: pass, pass. The window's T_j (R2's context): 0.193, 0.192. No straddle, no third run, no cold run.
- **The decision:** `kShellFactorAdopted` true: under s7 "auto" is the factor path with (b2). E4's window: the shell 27.0 ms a step
  against block-Jacobi's 95.0 (−72 %), the step 111.2 against 179.0 ms, 14.45 against 23.27 min per simulated second.
- **The lag:** 0 waits at 16 swaps a run, both factors counted (folds-t9.md R8); L = 3 stays.
- **The pass branch:** Task 8's Step 6 rows on the decision's build (E4 1.61×, the glide window 1.49×, the teaser 2.30× against Task
  4's windows; the shell −72 %, −65 %, −79 %); the next tasks' s7 V4 reference `p2/t9/v4_55_k8_s7` (bitwise run to run); Task 5b's
  re-read not adopted (0.830 > 0.5); the whole glide's mean interval between swaps in flight 197.73 steps: **co-rotation (9b) not built**.
- Branch `s7-p2-t9` from `s7-perf` 7053a2a (Task 8's merge). Commits: ada265e (9a: the code and the tests), a5f4166 (the decision: the
  constant, the options test, §3's gate table, this report), and the third (the rows, the V4 reference, 5b's re-read, the glide's
  reading; §3 and this report).

## What changed (file:line at ada265e unless named)

### (b2): `src/linsys/supernodal_solve.cuh`, `supernodal_solve.cu` (new)
- `supernodal_solve.cuh:23` `SupernodalLayout` (the plan's contract, exact); `:40` `build_supernodal_layout`; `sn_column_start`,
  `supernodal_text`, `scatter_panels`; `:57` `SupernodalDevice` (the device form: the layout's arrays, two value buffers of panels, the
  update buffer, the split levels' item tables and partials, the diagonal tiles' inverses, the cell naming the buffer in use;
  `use_values`, the test-only `debug_level_times`); `:99` `supernodal_forward`, `supernodal_backward`; `:106`
  `kSupernodalCoopInWhileBody` (the probe's answer, true).
- `supernodal_solve.cu:401` the layout: the nodes' contiguous columns (3 × the tree's vertices), R_s ascending and checked to lie in the
  ancestors' columns (the postorder's subtree intervals), the levels, the panels (column-major, each column's triangle part above its
  rectangle part), the scatter, the gathers in runs by descendant in postorder.
- `:166` `k_sn_invert_tiles` (each 32-column diagonal tile's inverse by forward substitution, a warp a tile, at `use_values`); `:205`
  `forward_node`, `:257` `forward_item`, `:266` `backward_item`, `:280` `backward_node`; `:346` `k_sn_forward<kCoop>`, `:367`
  `k_sn_backward<kCoop>` (the cooperative kernels with grid barriers; `kCoop` false: the per-level form's launches); `:564` the device
  form's constructor (the item tables, the gathers per column, the shared memory, the kernels loaded and their co-residency checked,
  the grid); `:750` `use_values`; `:766`, `:786` the launches; `:806` `debug_level_times`.

### The device factor: `src/linsys/factor_device.h/.cu`
- `factor_device.h:16-21` the (b2) mode described; the second constructor, `supernodal()`, `upload_count()`, `supernodal_device()`.
- `factor_device.cu:188` the (b2) constructor (the placeholder's panels into buffer 0, `use_values(0)`, a solve pair on zeros: F1);
  `:240` the upload of the panels (no gather); `:275` `swap_in` by `use_values`; `:290` `solve_permuted` by the two supernodal solves;
  `:311` `debug_solve_times`' (b2) branch; `debug_download`, `debug_u_values`/`debug_l_values`, `debug_u_pattern` for (b2).

### The host factor: `src/linsys/shell_factor.h/.cpp`
- `shell_factor.h:104` `Config::trsv` (−1 the run's: (b2) unless `CS_FACTOR_TRSV=spsv` or an AMD override; 0 (b1); 1 (b2)); `:61`
  `SymbolicReport`'s (b2) fields; `:138` `supernodal_layout()`; `:186-190` **folds-t9.md M4**: why `first_solve_of_step` stays in the
  swap's condition (dead at lag ≥ 1, it keeps the swap at a step's first solve at lag 0; (h)'s script unchanged).
- `shell_factor.cpp:521` the solve's choice (read once), ND forced, an over-the-cap ND falling back to (b1) on the rule's choice; `:363`
  the symbolic line's (b2) part; `:627` the layout and the (b2) device built at the symbolic phase (a device that cannot run it: (b1) on
  ND, warned); `:665` the staging sized to the panels and zeroed once; `:828` the worker scatters L's values into the panels; `:1007`
  `supernodal_layout()`.

### The stepper and the PCG (the folds and the hooks)
- `src/solver/stepper.cu:1736` the factors' `trsv` from `debug_factor_trsv` (−1 by default); **folds-t9.md M6** `:1743-1746` the
  operator's apply kernels preloaded where the factor's are (`bsr_preload_spmv_kernels`, `ContactSystem::`, `BendingSystem::`,
  `WallTerm::preload_spmv_kernels`: `src/linsys/bsr.cu:349`, `bsr.cuh:67`; `src/contact/contact_system.cu:1811`, `.cuh:106`;
  `src/fem/bending.cu:317`, `.cuh:43`; `src/fem/wall_term.cu:329`, `.cuh:82`); **M3 (iv)** `:1672`, `:1714` the crosscheck row's `order`
  from the events (`stepper.h:185`); `:1959-1972` the test-only hooks `debug_factor_trsv`, `debug_factor_fail_next`, `sweep0_factor`,
  `debug_last_solve_factor`, `debug_pcg_vectors` (`stepper.h:197-203`).
- `src/linsys/pcg.cu:939` `Pcg::debug_vectors` (`pcg.cuh:225`; **M2**'s hook).

### The tests
- `test/test_supernodal_solve.cu` (new): (a) `:262` the probe; (b) `:504` the plane's layout; (c) `:581` against (b1) and Eigen; (d)
  `:606` the bits and the per-level profile; (e) `:683` the PCG on the plane's systems with (b2) and (b1) and the µs a solve.
- `test/test_shell_factor_pcg.cu`: every case on (b2) by default; **M1** `:690` and **M2** `:714` in (e) (`case_e_one` `:567`, run for
  (b2) and (b1)); **M2** `:326` in (c); **M3 (iv)** `:181` in (a); **M3 (i)** `:790`, `:815` in (g); **M3 (ii), (iii), (v)** the new case
  (j) `:840`; the header's paragraph.
- `test/test_shell_factor.cu:532`, `:866` `Config::trsv` 0: its cases test (b1)'s storage, upload and gather.

### The decision (the second commit)
- `src/scene/acceleration.h:74-86` `kShellFactorAdopted = true` (`:86`), its comment with Task 9's numbers (`:81-85`); **T8-M4**: Task
  8's sweep-0 line (T_r 8.860 / 8.855 ms, R 3.365 / 3.358) and the stop added (`:78-80`).
- `test/test_aero_run_options.cpp:279-280`, `:287-288` s7's "auto" expected to resolve to the factor.
- `doc/aero-s7-measurements.md` §3.1.4 (Task 9's block), §3.3 (Task 9's checks); **T8-M5**: §3.1.4's "04:25 to 05:51" corrected to
  "04:25:16 to 05:53:02 (the end of `e4_40f_jacobi`'s canary after it)".

## The steps, the deviations and the rulings
- **Step 1** ran first, on the real forward and backward kernels over a synthetic layout (the plan's "the forward solve on a synthetic
  layout"; the backward added): accepted in a WHILE body, bit for bit. Its record `output/s7/p2/t9/test_out/s7_supernodal_capture.json`
  (07:35, again 08:43); the shared `output/test/` untouched.
- **Step 2's failing compile:** `test_supernodal_solve.cu(670): error : class "cs::Stepper" has no member "debug_factor_trsv"`
  (`output/s7/scripts/p2/t9/s2_fail.log`). The layout, the device form and the forward kernel existed by then: the probe needs the real
  kernel. The rest of Step 3 (the stepper's hook, the folds) did not.
- **Step 3's measured revision** (the per-level profile in §3.1.4): the contract's design (a block a node, one barrier a level, the dense
  triangle tile by tile) measured 580 µs a pair; three changes took it to 249 µs, each re-measured on the plane, each deterministic.

Ruling: a level with fewer than 64 nodes runs in two phases with a grid barrier between them, its rectangles' products spread over every
block's warps (forward 32 rows a warp; backward 32 columns × 128 rows a warp into partials summed in chunk order); 15 barriers a solve on
the plane instead of the contract's one a level (8) — why: the upper levels' few large nodes did their rectangles at one SM's
double-precision rate (2 multiply-adds a clock on the RTX 4090), which the profile showed on the critical path (580 → 409 µs) — cost if
wrong: about 7 extra barriers a solve on a layout where they do not pay; the threshold is a constant (`kSplitNodes`).

Ruling: the dense triangle by 32-column tiles, each by its inverse computed once a factor on the device at the swap
(`k_sn_invert_tiles` in `use_values`), staged one tile ahead by asynchronous copies, for every n_s; the contract's "the panel's triangle
in shared memory when n_s ≤ 96, else tiled from global memory" not followed literally (the off-diagonal parts of the triangle are read
from global memory for every n_s) — why: a tile's 32-step chain of shuffles and double-precision multiply-adds, and its pivots'
divisions, were the large nodes' critical path (376 → 249 µs); each value is read once a solve, so staging the whole triangle buys no
reuse — cost if wrong: a 32 × 32 inverse instead of a substitution (z within 1.3e-15 of (b1)'s, 4.0e-15 of Eigen's, against the 1e-11
and 1e-10 bounds), and a kernel of a few tens of µs at each swap.

Ruling: the long sums load eight terms at once into four accumulators in a fixed order — why: each dependent batch of loads costs an L2
round trip (409 → 376 µs) — cost if wrong: none (a fixed order, the same bits every run).

Ruling: (b2) is the factor path's default (`Config::trsv` −1) and `test_shell_factor` pins (b1) (`Config::trsv` 0) — why: the brief's
"chosen at construction; `CS_FACTOR_TRSV=spsv` keeps (b1)"; `test_shell_factor`'s cases test (b1)'s CSR storage, upload, gather and
`SpSV` timings — cost if wrong: (b1)'s storage tested only there and (b2)'s upload ordering only through the shared `upload` path.

Ruling: an explicit AMD override (`Config::ordering` 0) resolves the run's solve to (b1); `trsv` 1 with AMD is refused; ND over the
cap with AMD under it falls back to (b1) on the rule's choice; a layout the device cannot run (its shared memory a block over the
device's limit, or no co-resident block) falls back to (b1) on ND, warned — why: P2-RA22 ties (b2) to ND, and a scene should not lose the
factor path to (b2)'s own limits — cost if wrong: none on the plane or the V4 sheet (ND chosen by the rule).

Ruling: `use_values` (the swap) both points the solves at the new panels (a stream-ordered cell, so that a captured graph needs no
re-capture, as `cusparseSpSV_updateMatrix` gives (b1)) and inverts their diagonal tiles on the same stream — why: the swap is already
the factor's stream-ordered hand-over — cost if wrong: none (the Newton generation still mixes the factor's serial).

Ruling: folds-t9.md M4 kept with its reason in the header (`shell_factor.h:186-190`) rather than removed — why: the condition is dead
at the stepper's lag 3 but keeps the swap at a step's first solve at lag 0, which the Config admits — cost if wrong: one boolean.

Ruling: folds-t9.md M6 by four `preload_spmv_kernels` functions in the operator's files, called where the factor's kernels are loaded —
why: the kernels are file-static; `cudaFuncGetAttributes` needs their symbols — cost if wrong: four additions to shared files, none
called outside the factor path (the s7 and legacy bits unmoved: the checks).

Ruling: folds-t9.md M2 added in (e) as well as in (c) (a factor sampled without the held rows, so that P⁻¹ couples them, and b's held
rows ignored bit for bit) — why: in (c) the factor's mask holds the still-held vertex, so the two mutations leave r, z, p zero there
anyway; (e)'s form catches both (the mutation round) — cost if wrong: none.

Ruling: the probe's per-level form is built, tested bit for bit against the cooperative form and kept as a profiling tool, though the
probe accepted the cooperative kernel — why: it is the plan's refused form, cheap once the per-node code exists — cost if wrong: none.

Ruling: the pre-gate check's s7 V4 run is named `p2/t9/v4_55_k8_s7_9a`, the plain name kept for the pass branch's reference on the
decision's build (the brief: "the next tasks' s7 V4 reference `p2/t9/v4_55_k8_s7`") — why: the two are different bits (the factor off,
then on) — cost if wrong: none.

Ruling: the glide's "flight" for P2-RA21 ends at the first floor pair (`stats.csv`'s `pairs_ph` > 0, step 18,003), as Task 7's (b) reads a
floor pair; the plan names "to the touchdown" without a column — why: the ledger has no touchdown column, and the first floor contact is
the touchdown of a glide — cost if wrong: none for the decision (the flight's mean 197.73 against the whole run's 163.83, both far above
50).

Ruling: the decision's commit (a5f4166) came before the pass branch's runs, and their record with the glide's reading is the third
commit — why: the rows, the V4 reference and 5b's re-read run on the decision's build, which must be committed for their `run.json` to
name a clean head; the brief's "the record and the decision in a second commit" then holds the gate's record, and the third holds the
rest — cost if wrong: one commit more.

## The tests' result lines
- `test_supernodal_solve: OK` (the final build, `checks/t_supernodal.log`): (a) the cooperative and the per-level form each 1.79e-15 /
  1.61e-15 against Eigen, captured in a plain graph and in a WHILE body (5 passes) bit for bit; (b) 255 nodes, 9 levels, the largest node
  258 columns, the most rows 528, 1,711,857 panel values for nnz(L) 1,571,061 (padding 1.090), every L entry scattered once, the uploaded
  panels the worker's L bit for bit, Σ|R_s| 32,391 gathered once; (c) 1.324e-15 against (b1), 4.042e-15 against Eigen; (d) 100 repeats,
  a second device, a graph, a WHILE body and the per-level form all bit for bit; (e) 96 Newton steps each, 450 and 450 iterations on the
  factor (2 rows differing by one), every solve converged on the criterion; (b2) 121.6 + 129.0 = 248.8 µs a pair, (b1) 1,919.0 + 1,380.0
  = 3,285.0 µs.
- `test_shell_factor_pcg: OK` (`checks/t_factor_pcg.log`, 2 min against Task 7's 9.6 on (b1)): (a) 450 against 5,061, the alternation
  from the events on all 96 rows; (b) 0.601 of the bound, triggers(Iterations) 4 → 364; (c) the held row's r, z, p exactly 0 (both runs);
  (d) cloth_hang strict (no cap, 5.0 → 29.3), the twist's first Iterations request at step 24, its factor in use by 27, the frozen
  factor's cap at 66; (e) on (b2) and (b1): 50 / 0 / 0 iterations as expected, the direct loop bit for bit, M1's breakdown after 0
  iterations and 1 pass on both paths, M2's held rows zero and b's held rows ignored bit for bit; (f) bit for bit; (g) the swaps at steps
  3 and 11, captures 2 over 2 and 3 over 3 outer iterations; (j) `pcg_unfused_solves` 5 at the failed swap, 6 fused of 6 under the
  superseded selectors, the sweep-0 factor's use from step 3.
- `test_shell_factor: OK`; `test_aero_run_options` exit 0 and `test_scene_config: OK` (on the 9a build, and on the decision's build
  with s7's "auto" the factor: `tests/s5_options.log`).
- **The mutation round** (`t9_mutations.log`): A and B fail (e)'s M2 assertions (x differs; 172 held entries non-zero); C hangs (e) in the
  WHILE node until the 240 s limit; `pcg.cu` restored byte for byte (SHA-256 `b46ac063…`) and the unmutated build passes (e). The first
  "unmutated" run after the round still timed out: the restore's `cp -p` kept the file's old time, so MSBuild did not recompile `pcg.cu`;
  touched and rebuilt, (e) passed (`tests/mut_unmutated2.log`), and every check after it ran on that build.

## The checks
`output/s7/scripts/p2/t9/t9_checks.sh` (an OS-level queue, 08:42–10:15:42), on `aero_run` `b5e9e643…bc5c32` and `cs_run`
`c04e9ecf…7a604806`, the factor path off by default; each GPU step under `HOLD.p2t9` after the owner check, the owner watched.
- The first launches exit 2 (`aero_run`, `cs_run`; the frozen `aero_run_p2t9.exe` exit 2 at 10:17:24).
- **ctest** `-E test_air_open_sides -j 1`: **89 of 89** (Task 8's 88 + 1), 437.7 s.
- **The whole `tool/plane` pytest:** 585 passed, 32 skipped, the six ruled failures only.
- **The 485 files:** 485 identical, 0 cells differ.
- **The demos:** 7,006 identical, 0 cells differ (09:15:52–10:15:39).
- **V4 σ_s 55 k8**, each IDENTICAL with the air ledger EQUAL: s7 (`p2/t9/v4_55_k8_s7_9a`) against `p2/t8/v4_55_k8_s7`; legacy against
  `p2/ref/v4_55_k8_legacy`; `probe_stream` true against this s7 run; the factor path on (b2) twice (run to run); (b1) by
  `CS_FACTOR_TRSV=spsv` against Task 8's `p2/t8/v4_factor_a`.

## The gate (Step 4)
The numbers and the decision's table are in the measurements' §3.1.4, "Task 9" (`t9_gate.log`, `t9_analyse.py`'s output in it).
- The paired runs: `p2/t9/e4_xcheck_1` (10:20:20–10:24:35, idle, attempt 1) R = **0.3415**; `_2` (10:29:23–10:33:37, idle, attempt 1;
  the launch canary in the fast mode on both sides, passed by the ruling of 2026-10-27) R = **0.3410**. T_r 0.9006 / 0.8977 ms (I_r 2.859
  / 2.860 at μ_r 315.0 / 313.9 µs); T_j 2.6374 / 2.6328 ms (I_j 109.78 / 109.67 at 24.03 / 24.01 µs). The budget μ_r ≤ 618.1 / 616.7 µs:
  met at half. The canaries: 8.7, 21.96, 58.2 / 8.5, 21.85, 54.9 and 5.6, 21.88, 58.6 / 5.5, 21.85, 57.4 (launch µs, PCG µs, air ms,
  before / after).
- The decision's arithmetic: pass in both (R ≤ 0.67); not within ±10 % of 0.67 (no cold run); R2's window reading 0.193 / 0.192 (T_j
  4.67 ms: 194.48 iterations × μ_j) also passes — no straddle.
- **[E] against measured:** T_r 0.90 ms inside [E]'s 0.3–1.6; μ_r 315 µs above [E]'s 90–200 (the pair 249 µs against 2 × 20–60); R
  0.341 above [E]'s 0.05–0.3.
- The windows (`p2/t9/e4_40f_factor` 10:38:27–10:41:22, `_jacobi` 10:46:14–10:50:55, both idle): the shell 27.0 against 95.0 ms a step,
  the step 111.2 against 179.0; 16.00 against 17.55 Newton steps a step; the invariants hold on the factor run.
- The lag: 0 waits at 16 swaps a run (8 of each factor; folds-t9.md R8), 0 % of `total_ms`; the workers 94.9–110.6 ms against L × the
  median step 339–495 ms. L = 3 stays.
- The ledger entry in its form: "Ruling: the factor path adopted with (b2) — R = 0.3415, 0.3410 on E4's first 0.2 s, paired in process
  under the protocol (T_r 0.901 / 0.898 ms: 2.86 iterations at 315 / 314 µs, the pair of supernodal solves 249 µs, against T_j 2.637 /
  2.633 ms: 109.7 at 24.0 µs); T_r against 3.42 and 3.83 ms both passed; the window's reading 0.193 / 0.192 — cost if wrong: the s7 shell
  on the factor path (27.0 ms a step on E4's window against block-Jacobi's 95.0), its staleness costing iterations, never accuracy (the
  criterion in the block-Jacobi norm, R5)."

## The pass branch: Task 8's Step 6 rows, the s7 V4 reference, Task 5b's re-read, the glide (Step 7), 9b
On the decision's build (a5f4166; the frozen runner `aero_run_p2t9b.exe` `85e10eb6…80fa43`, its first launch exit 2), the queue
`output/s7/scripts/p2/t9/t9_pass.sh` (10:59:22–11:55:37, its log and `pass/` beside it):
- **The checks again:** `test_aero_run_options` and `test_scene_config` pass with s7's "auto" the factor; ctest 89 of 89 (the test file
  changed); the 485 files identical.
- **The next tasks' s7 V4 reference: `p2/t9/v4_55_k8_s7`** (3 frames, untimed, "auto" the factor with (b2)); its twin `_b` IDENTICAL
  with the air ledger EQUAL (the factor path bitwise run to run); legacy (`p2/t9/v4_55_k8_legacy_adopted`) IDENTICAL to `p2/ref`.
- **Task 8's Step 6 rows** (§3.2, each window idle at its first attempt; `--before` Task 4's windows): E4 111.3 ms a step (1.61×), the
  shell 26.8 (95.0); the glide window 93.8 (1.49×), the shell 24.0 (69.5); the teaser 84.1 (2.30×), the shell 29.6 (139.0). PCG
  iterations a Newton step 2.86, 2.91, 4.13; Newton steps a shell solve 3.1670, 3.1425, 3.4624 (0.89–0.93× before). The phase's Newton
  gate (≤ 3.000 on E4's window) is missed by 5.6 % (neither reading holds the merge, §4.6 (3)). The invariants hold on E4.
- **Task 5b's re-read:** Δ_inplace 27.721, Δ_stream 22.997 ms a probed step, the ratio 0.830 > 0.5: **not adopted, `probe_stream` stays
  false** (no code change). Both windows idle at the first attempt.
- **The whole glide** (Task 8's Step 7, untimed, the OS-level queue `t9_glide.sh`, 11:57:01–12:44:02, 2,821 s, exit 0; `p2/t9/glide3_factor_whole`; `t9_glide_analyse.py`): 18,720 steps, the first floor pair at step 18,003; **over the flight 91 intervals between swaps, mean 197.73 steps (median 200, one under 50)**; over the whole run 114, mean 163.83 (18 under 50, 17 of them after the touchdown). In flight the age rule governs (every 200 steps), with the release's held request (step 8,190) and one iterations request after it (8,193); the other 23 iterations samples come after the touchdown. 0 waits in 229 swaps. PCG iterations a Newton step on the factor 2.586 in flight, 8.145 over the run.
- **9b, co-rotation: not built.** The mean interval over the flight (197.73) is not under 50 steps (P2-RA21); recorded in §3.1.4 with the numbers.

## GPU time, the holds and the marker
- **The post-merge queue of Task 8** logged "POST-MERGE CHECKS OF TASK 8 DONE" at 07:32:59. My first GPU process (the probe) started at
  07:35:05, under `HOLD.p2t9`; a first attempt at 07:33:20–07:33:51 ran nothing (my script's argument bug, exit 127).
- **`HOLD.p2t9`** (`output/s7/waits.log`), every period with no timed run in progress: 07:33:20–07:33:51, 07:35:05–07:35:36 (Step 1);
  07:51:35–07:52:24, 07:54:50–07:55:23, 08:00:46–08:01:34, 08:03:40–08:04:12, 08:06:52–08:07:41, 08:10:29–08:11:18, 08:16:26–08:17:14
  (`test_supernodal_solve` and the profile rounds); 08:22:14–08:24:18 (`test_shell_factor_pcg`); 08:26:06–08:26:38, 08:27:45–08:28:16,
  08:29:23–08:34:04, 08:34:42–08:39:22, 08:41:14–08:41:47 (the mutation round); the checks queue's steps 08:42:38–10:15:40 (19 periods,
  the demos 09:15:22–10:15:40); the runner's first launch 10:16:53–10:17:25; the decision's options tests 10:56:00–10:56:32; the pass
  queue's untimed steps 10:59:54–11:14:54 and its counting runs 11:36:41–11:39:50 (9 periods). No hold across an edit or a build.
  The whole glide ran without a hold (untimed, an OS-level queue: the tool's own waits for the holds and a free GPU), the owner watched.
- **The marker** `TIMED_RUN_IN_PROGRESS` was raised by `aero_s7.py` for each timed run (the gate's 4 between 10:18 and 10:53, the
  pass queue's 5 between 11:15 and 11:55); no build and no heavy CPU work of mine while it stood (the record's writing only). The builds:
  07:16–07:24 (the worktree's first), 07:30–08:20 (Step 3's rounds), 08:25–08:41 (the mutation round's and its rebuild), 10:53–10:55 (the decision's).
- **The owner:** no input from about 04:57 to the end of this task's GPU work (the owner check's last input 25,142 s ago at 11:56); no
  Style3D.exe; no step stopped by the watcher.
- **The GPU time:** the tests and the probe about 25 min (07:35–08:41, the mutation round's 10 of it); the checks queue 93 min (the
  demos 60); the gate 35 min (4 timed runs with their canaries); the pass queue 56 min (5 timed runs, 3 V4 runs, ctest, the counting
  runs); the whole glide 47 min (untimed). About 4.3 h in all.

## Consequences for Tasks 12 and 13
- **The s7 default is the factor path with (b2)** (`kShellFactorAdopted` true). Task 12's gate glides and E4 run on it; Task 13's cost
  table takes the factor column (§2.7's 13.0–21.5 min per simulated second; E4's window here 14.47, the glide window 12.19, the teaser
  5.61 min per simulated second).
- **The next tasks' s7 V4 reference is `p2/t9/v4_55_k8_s7`** (bitwise run to run on the factor path, its twin `_b`); the legacy
  reference stays `p2/ref/v4_55_k8_legacy`.
- **Every later task's "before" windows** are Task 9's (`p2/t9/e4_40f`, `glide3_40f`, `teaser_40f`).
- **`probe_stream`** stays false (re-read on this tree).
- **The Newton-steps item gate** (≤ 3.000 on E4's window) reads 3.1670 on the adopted path (missed by 5.6 %); Task 12 reports it.
- **Co-rotation (9b): not built** (the glide's mean interval in flight 197.73 steps, not under 50): no 9b commit; Tasks 12 and 13 run the factor path without it.

## Concerns
1. **(b2)'s solve is 4× above §7.2's [E]** (249 µs a pair against 2 × 20–60 µs), and the kernels depart from the contract's letter in
   three measured ways (the rulings): two barriers on the few-node levels, the tile inverses made at the swap, the triangle's
   off-diagonal parts read from global memory for every n_s. The gate passes at half the budget (R 0.341; μ_r 315 µs against 617).
   A further factor of about 2 may be available (the per-level profile: the B items' long column walks and the root's 9 tiles), not
   pursued once the gate's margin was clear.
2. **The Newton-steps item gate is missed** on E4's window (3.1670 against 3.000).
3. **The probe for M6** (the apply kernels' preload) cannot be observed under the crosscheck (Task 8's review M2): the swap steps' first
   factor Newton steps read 0.42–0.66 ms (one iteration), not a test of the preload.
4. **The mutation round's restore** kept `pcg.cu`'s old time, so the first "unmutated" rebuild was empty and its run timed out; found
   and rebuilt before any check, and every check ran on the rebuilt binary (the SHA-256 of `pcg.cu` restored).
