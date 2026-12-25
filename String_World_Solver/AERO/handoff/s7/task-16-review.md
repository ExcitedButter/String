# Task 16 review: the coupled step's algebra on the device; one packed readback a sweep and one a step; the allocation gate

Reviewer: a fresh agent, 2026-10-24 (02:30-03:15), on the branch `s7-t16` (code 53af117, report a23848f, on the merge 0143277), in the
worktree `.worktrees/s7-r16` (detached at a23848f; configured, `CMAKE_CUDA_ARCHITECTURES:STRING=89` checked; built by me). I did not write
the code; I did not fix or commit anything. The task's timed windows (`p1/t16/e4_40f_base`, `p1/t16/e4_40f`) have not run: **the time row is
pending**; everything below is the counts and the tests.

**Spec: ✅**
**Quality: Approved** (the one Important finding, I-1, is the controller's to route, not a change to this code)

C/I/M = 0/1/7

Short form. The device algebra is the host's bit for bit where the spec says bitwise, and the fixed-order sums are inside the row. The D5
question (the first one) is answered: **the row is met**; the "7e-12 of J_norm" is `m_a_trace` divided by `J_norm`, which is not a bound
the row states (finding M-1). The allocation gate is met under the ledger's ruling. The synchronisation gate (<= 70) is not met and Task 16
cannot meet it (finding I-1, for the controller): 243.0 as counted, about 205 host round trips without the memsets and device copies, and the
air's `begin_step` (94) and the shell's solves (129) hold the rest.

## 1. The D5 bound (the first question)

**Not missed.** I re-ran the V4 sigma_s 55 k8 scene (3 frames, `aero_run` of the worktree, both profiles, untimed, under my hold) and compared
`ledger.csv` column by column against `p1/m3_review/v4_55_k8` (the merged tree, s7) and against Task 10's `p1/t10/v4_55_k8_{s7,legacy}`
(script in my scratchpad, `r16/cmp_ledger.py`). Every non-timing column is equal as a string except `J_norm`, `mom_tan` and `m_a_trace`
(`growth_calls` is the new column). The largest differences, as the review brief asks, divided by `J_norm` of the reference row, and in the
last column divided by the quantity itself:

| column | s7 vs m3_review: / J_norm | legacy vs t10: / J_norm | / its own value (legacy) | in the row (§3.4 D5)? |
| --- | ---: | ---: | ---: | --- |
| `J_norm` | 1.747e-15 | 2.018e-15 | 2.018e-15 | yes |
| `mom_err` | 0 (bitwise) | 0 (bitwise) | 0 | yes |
| `mom_err_bound` | 0 | 0 | 0 | yes (but the bound is 0 in this scene: eps_a = eps_r = 0, so "equal" is vacuous here; see M-2) |
| `mom_tan` | 2.323e-18 | 4.309e-18 | 4.2e-12 (a difference of nearly equal impulses; its magnitude is 1e-12 against J_norm of 1e-7) | no (the plan's test (o) checks it anyway) |
| `m_a_trace` | 5.427e-13 | **7.330e-12** | **1.712e-15** | no |

- Row D5 as written: `mom_err`, `mom_err_bound` and `J_norm` within 1e-12 relative to `J_norm`. The three named quantities are at 0, 0 and
  2.0e-15 on the scene, 500 times inside the row. **7.3e-12 is the `m_a_trace` column over `J_norm`**: a mass sum (kg, 5.7e-4) over an
  impulse sum (7e-8 to 1.4e-7); the ratio of the two scales is about 4,300, and 1.7e-15 x 4,300 = 7.3e-12. Taken against its own value the
  `m_a_trace` difference is 1.7e-15, a few ulps of a 676-term sum in another order (V4 has 676 walls; n eps is 7e-14). The unit-mixed
  denominator is the report's and the brief's, not the row's.
- **Nature of the difference:** the summation order only. `k_ledger_sums` (admm_device.cu:147-197) adds each wall's term with `__dadd_rn`/
  `__dmul_rn`/`__ddiv_rn` in the host's operand order, per thread in a stride of 256 walls, then a fixed tree; the host adds sequentially.
  No term and no factor differs (the per-wall statements are line for line the host's, aero_simulator.cu:994-1004, the reference's ledger loop; `mom_err` and the
  state are bitwise). The device sum is, if anything, the more accurate of the two. Four runs of the same binary (the first and three
  repeats, s7) agree on every non-timing cell including these three sums, so the tree is deterministic.
- **Can it reach a decision?** No. `J_norm`, `mom_tan`, `m_a_trace` and `bound_mass` (-> `mom_err_bound`) are written to the row and read
  by nothing in the step: the stop test reads r_p, r_d, dv (bitwise: the atomicMax on the bits of non-negative doubles, order-free), the
  wall check and the redo read `move` (bitwise), the snapshot decision and h read `v_max` (bit for bit), the air gets `w_c` and returns
  `J_c` (bitwise). `mom_err_bound` is compared with `mom_err` only by the tools (`aero_s7.py:498`, `aero_v4.py`, `check_teaser.py`: ratio
  <= 1), which a 1e-15 relative change flips only for a ratio within 1e-15 of 1.
- **What would meet a tighter row** if the controller wants `m_a_trace` and `mom_tan` listed: state the row's denominator per quantity
  (m_a_trace over itself, mom_tan over J_norm, as measured above); no compensated sum or other tree is needed. It would not change a bit
  that matters.

## 2. Spec compliance (item by item)

- ✅ **D1 kernels** `admm_device.cu:21-80`: `k_sigma`, `k_nu_hat`, `k_commit_inputs`, `k_scale`, `k_residual_maxima` in the host's order with
  `__dsub_rn`/`__ddiv_rn`/`__dmul_rn`/`__dadd_rn` wherever a product or quotient meets a sum; the subtraction in the maxima is `__dsub_rn`
  too; NaN differences skipped as `std::max(r, NaN)` keeps r; `k_dv_final:82` is `std::max`'s pick. I read each against `run_step_reference`
  (aero_simulator.cu:784-1066): same statements, same order (`J_felt = K == 0 ? J0 : J_in - beta (Nv - nu_in)`; the three pointer swaps
  `:1249-1252` reproduce the three `swap`s of the reference).
- ✅ **beta, m_f, the carry** `beta.cu:104-249`: `wall_sheet_mass_device` (refusal by atomicMin into the step readback, the host's test:
  `!(m > 0) || !isfinite(m)`), `wall_beta_device` (`std::max` written `(a < b) ? b : a`, `alpha m_f` as `__dmul_rn`), `carry_spread_device`
  and `carry_fold_device` one thread a triangle over `WallOps::triangle_csr()` whose rows are in increasing wall index: the host's sums
  term for term (`m_a_tri_[t] += m_a[f]` from 0.0; the fold resets all triangles, as the empty-row triangles here).
- ✅ **D2 `WallOps::build_device`** `wall_ops.cu:417-500`: one gather kernel (`k_gather_walls:53`) in place of the host loop and its uploads;
  the counts in `d_counts()`, the pinned mirror behind an event (`counts_host:503`: an event query, a `cudaEventSynchronize` only if not
  passed); a refused wall -1 and skipped by every kernel (`k_tri_count`, `k_tri_fill`, `k_vw_*`, `k_N`, `k_wall_normals`), its index in
  `counts[2]`; the arrays sized to `min(n_walls, n_tri)`, `k_K`/`k_g` guard on the device count; the scans on the driver's arena. The
  three downloads are gone. One host read remains by design (the wall-triangle count for `WallTerm::set_walls` at k == 1,
  aero_simulator.cu:1238-1239; deviation 6 of the report, sound: the shell's solve lies between the copy and the read).
- ✅ **D3** `launch_known` (admm_device.cu:112 and :253, aero_simulator.cu:1108) from the stepper's device held mask; same values as the host's flags.
- ✅ **D4** `step_size` (aero_simulator.cu:680-688) takes `v_max` from the previous step's readback when the device algebra committed it
  (`v_max_next_valid`, cleared at the start of each attempt, aero_simulator.cu:1096, and in the step's catch, :644); the value is
  `k_speed` + `k_reduce` over the committed step's interface at v^{n+1} (:1299-1304), i.e. what `step_size` would reduce, the same kernels.
  The first step, a step after a throw and the reference algebra reduce as before. `h`, `sheet_cells` and the snapshot decisions are
  equal in the V4 ledgers (309 legacy rows, 30 s7 rows).
- ✅ **D5** `k_ledger_sums` (admm_device.cu:147-197): one block of 256 threads, the six sums in one pass, then a fixed tree, counts copied
  by thread 0; `mom_err`/`|N^T J_c|` through the reference's own `k_NT`/`k_norm2`/`k_reduce` on device inputs (aero_simulator.cu:1285-1297):
  bitwise (measured above).
- ✅ **D7** `StageEvents` (aero_simulator.cu:200-256): event pairs on the legacy stream at the host clocks' boundaries (begin_step with its
  walls, probe, warm start, commit, one pair per Robin solve), read after the step's synchronisation (:1380-1385); `shell_ms` Task 12's,
  `total_ms` the host clock. On the counting run the four columns are 99.51 % of `total_ms` (base 99.30 %), worst step 0.70 %, the
  remainder 1.183 ms a step (base 1.718). The window's figure is pending.
- ✅ **The device path of `run_step`** (aero_simulator.cu:1080-1407): one pinned copy and one synchronisation a regular sweep (`read_sweep:1070`,
  called at :1254), sweep 0's copy only when no regular sweep follows or with `record_sweeps` (:1225), the nu check thrown at the sweep
  with 83a5db6's message (`throw_nu_check:282`), the step's one synchronisation after the commits (:1306-1309) carrying the ledger's words,
  the air's record (`step_record_bytes()`) and the shell's step-end copy (`Stepper::commit_enqueue/commit_finish`, stepper.cu:948-1015). The
  driver's own synchronisations are 4.6 a step on the counting run (3.59 sweeps + 1; nsys, `step > sweep k` and `step` rows).
- ✅ **P-R11** the host algebra kept as `run_step_reference` behind `set_reference_algebra(true)` (aero_simulator.cu:1460-1464; refused once a
  step has been taken). Intended duplication, not flagged.
- ✅ **P-R23** the wall check reads `move` from the last sweep's copy before the commit (aero_simulator.cu:1265-1270); a failing check with
  `may_redo` returns before `commit_enqueue`; the discard/redo path is `step()` (:593-615). `test_couple_redo (j)`: step 0 four attempts
  (redo 3), step 1 one attempt, J^0, mu, wall measure and sweeps bit for bit the reference's.
- ✅ **`SheetRecordDevice` zero** (`k_step_reset`, admm_device.cu:105-109, `*d = StepReadback{}`); Task 17's.
- ✅ **An air without device words** (`robin_sweep_words_device() == nullptr`): `k_take_robin` not launched (aero_simulator.cu:1216), the
  iterations from the default `record_solves` (air_model.cu:47 and :68-80); `test_couple_sweeps (o)` and `(j)` run on the mock and the decisions are
  the reference's.
- ✅ **The allocation gate**: the driver's scans on its `cs::DeviceArena` (:1095, :1141); the CCD trees' thrust temporaries from
  `cs::temp_cache()` (libculbvh/stacklessbvh_lite.cu:57-59 and every `thrust::fill/reduce/stable_sort_by_key/sort_by_key` of the trees);
  `cs::note_growth` at every `DeviceArray` growth, the arena's overflow blocks, the cache (device_buffer.cuh:63-84, device_arena.cu:36-100);
  the coupled ledger's `growth_calls` (ledger.h:117, aero_simulator.cu:1388-1389). See section 5 for the numbers.
- ⚠ (**M-5**) **`commit_device` does not write the `CommitInfo` into the record** (plan Interfaces comment, spec §9.2 "dt_cfl, the leak and
  the solve into the same record"): `AirSolver::commit_device` (air_solver.cu:718-748) downloads `w_c` (one copy, one synchronisation of the
  air's stream), runs the commit's host statements and keeps the `CommitInfo` on the solver (`mPendingCommit`); `finish_step`
  (:750-759) reads the record (dt_cfl from its largest speed). The values reach the ledger and the redo as the reference's. Report rulings
  2 and 3; the reason (Task 11 edits `src/air` and `StepRecord` in parallel) is sound. It leaves the air's commit at 10.3 synchronising
  calls a step; carry it (M-5).

## 3. The acceptance (run by me, under HOLD.r16 02:48:26-03:04:41 and a second hold 03:09:33-03:11:44 for the extra targets)

- `ctest -R "test_couple_sweeps|test_couple_redo|test_couple_oracles|test_couple_facade_smoke|test_couple_sheet_record|test_stepper_device_newton|test_device_arena|test_wall_term" -j 1`:
  **100% tests passed, 0 tests failed out of 7** (facade_smoke 5.90 s, oracles 1.25, redo 4.06, sweeps 3.48, device_arena 0.74,
  stepper_device_newton 10.19, wall_term 0.87). `test_couple_sheet_record` does not exist at this commit (it is Task 17's; the build of
  the brief's target list stops at it with MSB1009; I built the rest separately).
- The direct runs: `(o) sheet_mass: 20 steps (1 probe steps), the device algebra bit for bit the reference's (sums within 1e-12 of J_norm)`,
  `(o) contact_aware: 20 steps (2 probe steps), ...`, `test_couple_sweeps: PASS`; `(j) step 0: 4 attempts (redo 3), ...`, `(j) step 1: 1
  attempts (redo 0), ...`, `test_couple_redo: PASS`. Both under `compute-sanitizer --tool memcheck` (API errors off): 0 errors each. (With
  API errors on, the sanitizer reports the toolkit's own "Duplicate entry kernels" for CUB's empty kernel and others: not this change's.)
- `aero_s7.py uncoupled --tag p1/t16_review --cs-run <my cs_run>`: **TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing;
  stats.csv: 0 cells differ.**
- The V4 sigma_s 55 k8 scene, 3 frames: s7 against `p1/m3_review/v4_55_k8` and against `p1/t10/v4_55_k8_s7`, legacy against
  `p1/t10/v4_55_k8_legacy`: `{'ref_files': 4, 'identical': 4, 'differ': 0, 'missing': 0, 'stats_cells_differ': 0}`, `sheet.csv` identical,
  all three; the air ledgers equal in every non-timing column (one `growth_calls` cell, the setup step's: 97 against 74 in s7, 98 against 102 in legacy, an allocation tally of the first step, not a value any decision reads). Three
  repeats of the s7 run: identical to the first in all four surfaces, `sheet.csv`, and every non-timing ledger cell (the sums included).
- The brief's "whole ctest 78 of 78": **not re-run in full** by me (the brief's build list builds eight targets; the other tests'
  executables do not exist in the worktree). I built and ran the air and stepper tests that touch the changed commit and stepper code (second hold):
  `ctest -R "test_air_probe|test_air_solver_split|test_air_facade|test_air_robin|test_air_advection_walls|test_air_boundaries|test_couple|test_stepper_elastic|test_stepper_impulse|test_stepper_solve_commit|test_stepper_device_newton|test_device_arena|test_wall_term|test_aero_run_options" -j 1`:
  **100% tests passed, 0 tests failed out of 23** (88.9 s). That is 23 of the report's 78. The other 55 (the contact, CCD, linear-algebra, scene
  and io tests and the rest of the air's) I did not run. What in this commit they could feel: `libculbvh`'s allocator and policy swap
  (the CCD under 485 of 485 and the V4 runs), `device_buffer.cuh`'s inline tally and `device_arena`'s cache (`test_device_arena`),
  `wall_term.cu`'s asynchronous copies (`test_wall_term`), the stepper's commit split (`test_stepper_*`, `test_stepper_device_newton`).
  The controller's merge run carries the full 78.

## 4. Correctness

- **P3, the ordering between the air's commit stream and the shell's.** The air's work is on the per-thread default stream, the driver's
  and the shell's on the legacy one, the PCG's own stream is blocking; the legacy stream orders with every blocking stream, so
  `launch_take_robin`, `launch_residual_maxima`, `launch_commit_inputs` (legacy) after the air's Robin solve (per-thread) and the air's
  `cudaMemcpyAsync` of `w_c` (per-thread) after the driver's kernel are ordered without events. The records the readback copies
  (`step_record_device()`, the Robin words) are read by a legacy-stream copy after the air's kernels. I traced each copy against the last
  kernel that writes its words: the sweep's `SweepReadback` (zeroed by `launch_sweep_reset`; r_p/r_d by the maxima kernel after the Robin
  solve; dv and move by `sweep_velocity_device_impl` before it; the Robin words by `k_take_robin` after the solve) is copied after the
  sweep's last kernel on the same stream; the step's copy follows `k_ledger_sums`, the two `k_reduce` of the momentum norms and `k_speed`.
  The evidence that it holds on the real air: the V4 runs (a real air with the device Robin words) equal Task 10's and equal each other
  four times, and `memcheck` finds nothing on the mock path.
- **Redo path.** `put_back` (aero_simulator.cu:582-590) restores the probe schedule and the device carry from the copy taken before the
  first attempt; it runs whether the air's `discard` throws or not, in the loop (:606-612) and in the step's catch (:637-642) (Task 5 N2);
  `launch_sweep_reset`/`launch_step_reset` reset the words at each attempt's start; `v_max_next_valid` is cleared at each attempt and in the
  catch; the kept arrays are two sets by step parity so that a throwing step cannot overwrite what `last_step()` reads (`adm.kept[step_index
  & 1]`), a redo reuses its own set. One nit: `put_back()` inside `catch (...)` at :609 may itself throw and replace the original exception
  (a failed `cudaMemcpyAsync`), after which the outer catch runs the original's work anyway; harmless.
- **The air's deferred error.** `finish_step` copies the driver's record, sets `mRecordRead`, throws the record's error (`ThrowStepError`)
  with the step still open, fills the row, then `commit_end` (dt_cfl from the record's speed, step committed). `mCommitPending` is cleared
  in `start_step` and `restore_snapshot`. `commit()` and `commit(w_c, J_c)` are `commit_body` + `read_step_record` + `commit_end`: the
  same statements in the same order (the air's host tests that call them pass: `test_air_probe`, `test_air_solver_split`, `test_air_robin_device`, `test_air_facade_device`, section 3).
- **The arena and the cache.** The driver's `cs::DeviceArena` is reset at each attempt's start; every consumer of its blocks is a kernel on
  the legacy stream queued before the reset, and `reset` frees an overflow with `cudaFree` (a device synchronisation) and grows the pool
  to the high water: safe. `DeviceCache` (device_arena.cu:52-100) hands a block given back to the next request of its size class; all
  users enqueue on the legacy stream (blocking streams order with it), so a block given back while a kernel using it is queued is reused
  only by later work on the same stream. Its growth path frees the cached blocks of the outgrown size class with `cudaFree` (synchronising)
  and notes the growth. Single host thread; the process cache is never destroyed (as `air::Arena()`). No slot or epoch is involved on the
  shell side (those are the air's arena's). No hazard found.
- **`libculbvh`** (stacklessbvh_lite.cu:57-59 and the call sites): the same thrust algorithms with the temporaries from the cache
  (`par(temp_cache())` for the reductions, whose values are read back; `par_nosync(temp_cache())` for the fills and sorts; four counter
  memsets asynchronous). The algorithms and inputs are unchanged and the sort is a radix sort: bitwise by construction; the 485 and the V4
  runs confirm. Not under `src/cirrus`, so no IMPORT.md row; the vendored file already carries local commits.
- **Exceptions on the hot path:** none new; `CS_CUDA_CHECK` and the deferred refusals only. The deferred refusals
  (aero_simulator.cu:1317-1328) run after the shell's commit (Ruling 7, A2's rule) with 83a5db6's messages, the build's before the sheet
  mass's as in the reference; no test drives them (M-3).
- **The legacy profile's arithmetic:** unchanged for everything that decides (485 of 485; the V4 legacy run byte for byte); the legacy
  ledger's three fixed-order sums and the bound are now the device's (Ruling 4), within the D5 row.
- **D5's tree at scale:** `test_couple_sweeps (o)` has 10 walls, so each of the 256 threads holds at most one term and the strided partials
  never form; the multi-term path is exercised by the V4 run (676 walls), where the bound is 0 (M-2).

## 5. The numbers (recomputed from the ledgers and the traces)

From `output/s7/p1/t16/e4_2f_counts_base` (0143277's frozen runner) and `e4_2f_counts` (53af117), the mean a step over the 68 steps from the
10th (script `r16/counts.py`):

| | base | t16 | report |
| --- | ---: | ---: | --- |
| api_syncs | 357.47 | 243.01 | 357.47 -> 243.01 ✓ |
| api_launches | 2,090.07 | 2,128.69 | ✓ |
| api_graph_launches | 29.63 | 29.63 | ✓ |
| api_allocs | 55.68 | 0.09 | ✓ |
| `driver_ms` (total_ms less the four event columns, untimed) | 1.718 | 1.183 | 1.72 -> 1.18 ✓ |
| the four event columns / total_ms | 99.30 % | 99.51 % | 99.5 % ✓ |

The work is the same (3,528.28 walls, 3.588 sweeps, 22.941 Newton steps a step in both). The 6 remaining allocation calls are at steps 10
(4) and 11 (2), all in the air's `growth_calls` (the coupled ledger's is 0 there); `api_allocs` equals the coupled plus the air's
`growth_calls` at every step from step 2 on (steps 0 and 1 hold the setup: 469 against 235 + 103 and 127 against 82 + 15).

**The synchronisation gate (<= 70) is missed as counted: 243.** Recomputed from the nsys trace of the implementer's two frames (the
runtime-API rows with their durations; `output/s7/p1/t16/nsys/t16.sqlite`, steps 10-77, `r16/syncdur2.py`; the count 242.99 equals the
counter's 243.01), with the counter's own definition (`app/aero_run/api_counts.cpp:24-31`: `cudaDeviceSynchronize`, `cudaStreamSynchronize`
including the per-thread variant, `cudaEventSynchronize`, `cudaMemcpy`, `cudaMemset`):

| a step | calls | of which waited >= 50 us | time inside (ms) |
| --- | ---: | ---: | ---: |
| `cudaStreamSynchronize`, driver/shell (legacy stream) | 64.37 | 29.06 | 180.89 |
| `cudaStreamSynchronize`, the air (per-thread stream) | 91.04 | 11.28 | 23.49 |
| `cudaMemcpy` D2H | 21.34 | 10.79 | 4.04 |
| `cudaMemcpy` H2D | 28.53 | 0.16 | 0.43 |
| `cudaMemset` (device memory) | 36.71 | 0.06 | 0.27 |
| `cudaMemcpy` D2D | 1.00 | 0.00 | 0.01 |
| **total** | **242.99** | **51.35** | **209.13** |

(base: 357.44 calls, 53.81 of them >= 50 us, 210.67 ms of 245.5.) Three readings:

1. **Host round trips** (stream/event/device synchronisations and blocking D2H/H2D copies): 155.4 + 21.3 + 28.5 = **205.3**; the memsets and the
   D2D copy (37.7) never wait for the device (a `cudaMemset` or D2D `cudaMemcpy` on device memory returns after the enqueue) but the
   counter counts them, as spec §4.5 defines it. So 243 overstates the host round trips by 15 %; 205 is still three times the gate.
   Task 16 removed about 69 host round trips (357.4 - 74.2 - 8.6 = 274.6 -> 205.3) and about 45 memsets/D2D copies it made asynchronous
   (the report's attribution holds: -69.4 and -45.1).
2. **Calls that actually block** (>= 50 us): 51.4 a step, base 53.8. The number of real waits did not move, and the host is inside the
   counted calls 209 of 243 ms a step in both trees: the step is GPU-bound, a synchronisation costs the pipeline bubble behind it, not
   the host time in front of it. The saving of Task 16 is bubbles and driver CPU time (driver_ms -0.54 ms), which the window will show;
   the plan's "driver_ms down 2-3 ms" had no 2-3 ms to remove on this machine (the host loops cost 1.7 ms a step before).
3. **Where the 243 lies** (the implementer's NVTX attribution, which the trace reproduces): the air's `begin_step` 94.2, the shell's solves
   128.9 (CCD 64.2, Newton 22.9, other 41.7), the air's commit 10.3, the driver 4.6, the shell's commit 2.0, the sheet state 1.0. The
   driver is done; the remainder is the air's and the shell's. Spec P2's own list is about 60 decision points a step (about 30 with the
   Newton graph), not API calls; the air's adaptation passes were to be about 5.

**What the gate should be measured on:** the host round trips (reading 1: all synchronisations and blocking copies, without the memsets
and device-to-device copies), to be read with the share of the GPU timeline idle behind them (nsys: the gap from a wait's return to the next
kernel start) which is the cost the count stands for; the 243 as counted is the §4.5 definition and stays as the tool's column, and the
nsys durations are the cheap way to separate waits (>= 50 us) from enqueues.

## 6. The boundaries and quality

- ✅ No translation unit mixes a contact_solver and a Cirrus header: `step_readback.h` includes `couple/air_model.h` only (the mirror of the
  air's `RobinSweepWords`); the `src/air` edits add no include; `facade_air.cu` unchanged in its includes.
- ✅ No committed scene or parameter changed; nothing under `output/` or `build/` in the commits (`git show --stat`); the trailer
  `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` on both commits; files added by name.
- ✅ The commit's file list is the plan's Step 9 plus the report's deviations (libculbvh, `core`'s arena and buffer, `wall_term.cu`,
  `ledger.h`, `pcg_fused.cu`, `test_stepper_device_newton.cu`, `test/CMakeLists.txt`): each is justified (the allocation gate's sites,
  the new column, Task 15's folded items); `mock_air.*` untouched (AirModel's defaults serve it). The report's three deviations of the
  plan's text (case (k) named (o): the letter is taken, I checked; `LedgerSums` carries two error words; the `CommitInfo` host-side) are
  accepted, the last one as M-5.
- Style: matches the file's; comments name the plan item. The duplication of `run_step_reference` is intended (P-R11). Dead code:
  `WallOps::wall_triangle_bound()` and `d_wall_triangle_index()` (wall_ops.h:82-83, wall_ops.cu:513-514) and `DeviceCache::cached_bytes()`
  (device_arena.cuh:63) have no caller; `SweepReadback::robin.solve` is copied every sweep and read by nobody (the iterations come from
  the record; aero_simulator.cu:1073 reads `nu_bad` only) (M-4).

## 7. Findings

**Critical: none.**

**Important**

1. **I-1. The §4.6 synchronisation gate (<= 70) is not met and cannot be by this task** (plan Step 8 expected it: "the air's and the
   shell's remaining decision points"). 243.0 as counted, 205.3 host round trips, 51.4 real waits; the driver's share is 4.6. The remainder is
   the air's `begin_step` (94.2: the adaptation, labelling, reseeding, particle, P2G, wall and gauge thrust calls, each with the closing
   synchronisation of a default-policy thrust call or an `uninitialized_fill_n`; t16.syncs.txt) and the shell's solves (128.9: the CCD's 8
   `cudaMemcpy` + 2 `cudaMemset` per solve, one `thrust::reduce` per tree call, the solve's memsets, the Newton steps). Not a code defect
   of Task 16; a plan-level gap. The controller should either schedule the air's `begin_step` thrust calls on `par_nosync` with the
   arena and the CCD's counter reads into a packed word (the S/A items that own them), or restate the gate on the host-round-trip measure
   of reading 1 and the idle-bubble share, with a target the remaining items can meet. Without that, Task 19's gate fails on a number no
   later task is assigned to move.

**Minor**

1. **M-1. The report states the D5 result with a unit-mixed denominator.** Report section 5 and Ruling 4, doc/aero-s7-measurements.md
   (Task 16's paragraph): "m_a_trace 7.3e-12 relative" and "J_norm, mom_tan, m_a_trace, mom_err_bound ... <= 7.3e-12 relative to J_norm".
   The J_norm difference is 2.0e-15; the 7.3e-12 is `m_a_trace` / `J_norm`. Fix: state m_a_trace against itself (1.7e-15), mom_tan against
   J_norm (4.3e-18), and name the three quantities the row lists (§1 above).
2. **M-2. No check pins `bound_mass`'s tree at scale.** `test_couple_sweeps (o)` has 10 walls (one term a thread; the strided partials never
   form), the V4 scene's bound is 0 (eps_a = eps_r = 0), and E4 is not bitwise reproducible (float atomics in the air). `mom_err_bound`
   at n > 256 is therefore checked by nothing (the row allows 1e-12; the tree's error is about 1e-16 relative, so the risk is small).
   Fix: one case of `test_couple_sweeps` with a few hundred walls (or a direct test of `launch_ledger_sums` on random terms against a
   long-double sequential sum).
3. **M-3. The new deferred-refusal paths are untested.** `WallOps::build_device`'s `counts[2]` (wall_ops.cu:53-63, :445), `k_wall_sheet_mass`'s
   error word (beta.cu:118-131) and the driver's two throws (aero_simulator.cu:1317-1328) have no test (no test mentions "crosses triangle"
   or "has m_f"); Task 5's N2 (a throwing `discard`) is addressed in code and not exercised either (the mock cannot throw from `discard()`).
   Fix: a mock option that puts a wall outside the sheet or an m_f of 0, and one that throws from `discard()`.
4. **M-4. Dead code.** `WallOps::wall_triangle_bound`, `d_wall_triangle_index` (wall_ops.h:82-83), `DeviceCache::cached_bytes`
   (device_arena.cuh:63), and the `robin.solve` words of `SweepReadback` (copied by `k_take_robin` every sweep, never read on the host).
   Remove, or note them as Task 17's/19's inputs.
5. **M-5. `commit_device` keeps the commit's host statements and its CommitInfo on the host** (spec §9.2 / plan: into the record). Ruling 2/3
   of the report; 10.3 synchronising calls a step stay in the air's commit (w_c download and sync, the pocket correction, the datum's
   values, the readouts and the means). The Robin path's kernels (Task 10) serve most of a device commit for the step without a pocket.
   Carry as an item with an owner (it lies in `src/air`, which Task 11 edits now), so that it is not lost between Tasks 11 and 19.
6. **M-6. `doc/aero-s7-performance-spec.md` §9.4 does not list `growth_calls`** (the paragraph at :1574-1581 names the `api_*` columns; the
   report's Ruling 11 anticipates "§9.4's list gains one"). Controller's doc.
7. **M-7. The report's wording on the count of the allocation gate:** "`api_allocs` equals their sum at every one of the 68 steps" is
   right for steps 10-77 (and from step 2); the gate's 0.09 is the mean of six calls at steps 10 and 11, both the air's high-water
   growths (logged, `growth_calls` 4 and 2). The reading is the ledger's ruling of 2026-10-22 23:35; note for Task 19 that a longer run
   may see further growths of the air after step 11 (the gate is then "logged growths only", not zero calls).

## 8. The two gates

- **Allocations a step 0 after step 10 (read as logged growths only): ✅ met.** 0.09 a step over steps 10-77, 6 calls, all in the air's
  noted growths at steps 10-11 (the air ledger's `growth_calls` 4 and 2, the coupled ledger's 0); `api_allocs` equals the sum of the
  two ledgers' `growth_calls` from step 2 on; `AIR_DEBUG_LOG`/`CS_GROWTH_LOG` log every growth. The base was 55.68 a step (the CCD's
  sorts and reductions, the shell solve's and commit's scans, the per-wall arrays). The caching allocator instead of the plan's bump arena
  for the CCD (Ruling 9) is the better choice for trees rebuilt many times a step; its size classes are bounded (a block serves a request
  of its size or up to twice that plus 1 MB). Coverage: E4 only; scenes with other contact mixes may grow the cache once, noted.
- **Synchronisations a step <= 70: ❌ not met (243 as counted).** See section 5 and I-1. The counter's definition matches spec §4.5 and
  overcounts host waits by the memsets and D2D copies (37.7 of 243); the gate's intent (host round trips at decision points; P2 lists about
  60) is missed at 205 even so; the real waits did not shrink (53.8 -> 51.4 of >= 50 us) because they are the decision points the air and
  the shell still have. The driver's own part (50.4 -> 4.6) is the task's, and it is done.

## 9. What I ran, and the hold protocol

- Configure: `cmake --preset win-release-double` in `.worktrees/s7-r16`; `CMAKE_CUDA_ARCHITECTURES:STRING=89` in the cache. Build (no hold,
  no marker): the brief's targets (it stops at the missing `test_couple_sheet_record`; then `test_stepper_device_newton test_device_arena
  test_wall_term aero_run` separately), and later 16 air/stepper/couple test targets (`test_air_probe`, `test_air_solver_split`, `test_air_facade*`, `test_air_robin*`, `test_air_advection_walls`, `test_air_boundaries`, `test_couple_operators/scalar/step_policy`, `test_stepper_elastic/impulse/solve_commit`, `test_aero_run_options`). `aero_run.exe` without arguments: exit 2.
- **HOLD.r16 02:48:26-03:04:41** (taken after Task 11's hold went; two polls 30 s apart with no `aero_run`/`cs_run`/`air_run` process and
  no marker; released right after): the 7-test ctest; `test_couple_sweeps` and `test_couple_redo` directly; `test_stepper_device_newton`
  with the twisting cloth's easy keyframes moved aside inside my worktree (see the folded items); `uncoupled` (485 of 485); the V4 pair
  and three repeats; `compute-sanitizer --tool memcheck` on `test_couple_redo` and `test_couple_sweeps` (0 errors).
- **HOLD.r16 again 03:09:33-03:11:44** (two polls 30 s apart, no process, no marker; released right after): the 23-test ctest of section 3.
- Analysis without a marker standing: ledger and nsys-database comparisons by small Python scripts in my scratchpad (`r16/`).
- Not run: the timed windows (the night queue's); the whole 78-test ctest (23 of the 78 run, section 3); `test_couple_sheet_record` (not in this tree).

## 10. The folded items: 3 of 3 addressed

- **Task 15 review M-3 (the keyframes' skip): addressed**, `test/test_stepper_device_newton.cu:95-113` (`generate_keyframes`: runs `python
  tool/gen_twisting_cloth.py` once, checks the committed `sheet_50x50.obj` is byte for byte the one before, `exit(1)` otherwise), `:121`
  (called when a scene's keyframes are missing), `:222-224` (exit 77 when the generator could not run), `test/CMakeLists.txt:85-88`
  (`SKIP_RETURN_CODE 77` for this test). **Run by me:** `grip_easy_{left,right}.npy` moved out of my worktree, the test printed "the twisting
  cloth's keyframes are absent: python ...", generated them (the hard ones too), ran cases (a) to (g) and exited 0; `sha256sum -c` of the
  regenerated easy keyframes and of `sheet_50x50.obj` against the copies before: OK, OK, OK. The exit-77 path (generator cannot run) read,
  not run.
- **Task 15 review M-7 (two comments): addressed**, `src/linsys/pcg_fused.cu:10-12` (the sentence now in two lines, "so no barrier waits
  ... (the cooperative launch has already guaranteed the grid co-resident, fused_blocks' occupancy test)") and `src/solver/stepper.h:216-218`
  (the `S7 S3` comment re-wrapped at its sentence). Read.
- **Task 5 re-review N2 (the redo's put-back unconditional): addressed**, `src/couple/aero_simulator.cu:604-612` (the redo loop: the discard
  in a try whose catch calls `put_back()` and rethrows, and `put_back()` after it) and `:637-642` (the step's catch: the discard and the put
  back each in a try of their own, so a throwing discard leaves no attempt's probe schedule or carry behind). Read; no test throws from
  `discard()` (M-3), so it is not exercised.

C/I/M = 0/1/7
