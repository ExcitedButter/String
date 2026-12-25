# S7 phase 2, Task 7: the device triangular solve (b1), the PCG with P, the refactor rule, the key — report

Status: DONE_WITH_CONCERNS (the concerns are at the end: the (b1) gate looks hard, a frozen factor under rotation, one action the permission classifier refused, R3's path untested).

- **What it is.** The factor path is built end to end (spec §7.2: cuSPARSE `SpSV` on the uploaded L and Lᵀ, the PCG with z = P_F (L Lᵀ)⁻¹ P_F r
  in a WHILE node of the Newton graph with the block-Jacobi-weighted stop, the deterministic refactor rule, `acceleration.shell_preconditioner`,
  `factor_age`). It is **off by default** (`kShellFactorAdopted` false): under s7, "auto" resolves to block-Jacobi, and the s7 and legacy runs
  are Task 6's bit for bit (P2-RA23; the checks below).
- **Step 1 (Q2, F3), reported at once:**
  - On the plane ND's triangular pair is 3.28 ms against AMD's 3.93 ms (0.835–0.836×, 16 % faster).
  - AMD's pair alone exceeds the gate's 3.83 ms budget a Newton step; ND's is within it.
  - The transposed `SpSV` is not faster than the explicit L.
  - The controller ruled the ordering rule (by height among the fills within 25 %: ND on the plane and on the V4 sheet) and the rotated
    iteration (one pair an iteration); both are built.
- **The first look (untimed):** `factor_age` −1 on steps 0–2, then 3, 4, …, 202, and back to 3 at every swap (every 200 steps, rule (3)). 2.996 PCG iterations a Newton step on the factor, the same number of pairs, inside [E] 1–8. `pcg_unfused_solves` 0 at every step; the invariants pass; V4's two factor runs identical.
- Branch `s7-p2-t7` from `s7-perf` e87d865 (Task 6's merge). One commit holds the code, the tests, the tool, the folds, §3 of the measurements and this report; its hash is in the hand-back.

## The controller's rulings during the task (acknowledged)

1. **Q2, the ordering:** the rule in `ShellFactor`'s symbolic phase, `choose_ordering`.
   - Among the orderings under the cap, those whose fill is within 25 % of the smallest are eligible; among the eligible, the shorter
     elimination tree wins; ties and the rest go to the smaller fill, then AMD.
   - The symbolic line names the rule's reading, e.g. "chosen ND by height 999 against 1,353 (fill 1.15x, within 25 %)".
   - The plane gets ND. So does the V4 sheet: ND's fill 117,621 / 94,122 = 1.2497×, within 25 %, height 327 against 498.
   - The measured ratios: the pair 0.835, the height 0.74, the fill 1.15. The cost of the choice is 15 % more fill on the worker and the
     upload: the factorize took 92–108 ms on E4's first look (ND), against Task 6's 69–72 ms on AMD.
   - `Config::ordering` stays the test-only override.
   - `test_shell_factor`'s expectations were updated: (a) prints and asserts the V4 sheet's choice, (g) asserts the plane's ND, (h) reads
     Q2 against the rule's choice.
2. **F3, the iteration's body:** one pass is one iteration with one pair of triangular solves, the solve first and the tests last.
   - The prologue sets x = 0, r = b, r₀'(D r₀), r₀·r₀ and the scatter, with no solve.
   - A pass: `solve_permuted`, z and r·z, β (0 on the first pass), p, A p and α, the x / r update with r'(D r), r·r and the scatter, then
     the tests.
   - The pairs a Newton step equal its iterations, counted in `PcgDeviceState::passes`. A Newton step that converges after one
     iteration pays one pair.
3. **The heads-up stands, acknowledged:** with ND's pair at 3.28 ms the gate (T_r ≤ 3.83 ms a Newton step) is reachable only where the
   solve converges in about one pass. Task 8 measures it.
4. **`test_shell_factor` (c):** the factor's residual must be ≤ 3× the reference solve's (Eigen's `SimplicialLLT<Lower,
   AMDOrdering>`), the same compensated, exact-product residual, under a ceiling of 1e-10. The plan's 1e-12 was a guess that two correct
   solves straddle (AMD 0.93e-12, ND 1.44e-12).
5. **`test_shell_factor_pcg` (a):** `iters_run` ≤ `iters_bj` must hold on every factor row whose `iters_bj` ≥ 20, and Σ`iters_run` ≤
   0.5 Σ`iters_bj` over the factor's rows. The criterion half is unchanged.

## What changed (file:line at the commit)

### The device factor's solve (Step 3), `src/linsys/factor_device.h/.cu`
- `factor_device.h:48` `swap_in(b, s)`: `cusparseSpSV_updateMatrix` (`CUSPARSE_SPSV_UPDATE_GENERAL`) on both descriptors, on s, after the
  swap's ready wait.
- `:54` `solve_permuted(s) const`: y_mid = L⁻¹ y_in, y_out = U⁻¹ y_mid. `y_in()`, `y_out()`, `d_iperm()`, `buffer()`.
- `:63` `debug_solve_times` (test-only: L, U, Uᵀ, the two pairs, interleaved). `:66` `debug_spin`, `debug_u_pattern` (test-only).
- The header (`:7-17`) states P3's no-stall property with its condition (R6, F1).
- `factor_device.cu:77` the constructor takes the placeholder factor's values and fills buffer 0 (L gathered). It creates the handle, the
  CSR descriptors over buffer 0, the three permuted vectors and their descriptors, the two `SpSV` buffers and analyses (one analysis a
  pattern), then runs one solve pair on zeros (`:180`, F1: cuSPARSE's solve kernels loaded at construction).
- `:212` `swap_in`, `:226` `solve_permuted`, `:241` `debug_solve_times`, `:310` `debug_spin`.

### The factor's host side, `src/linsys/shell_factor.h/.cpp`
- **The ordering rule** (the controller's ruling on Q2): `shell_factor.h:67` `choose_ordering`, `SymbolicReport::chosen`'s rule, and
  `SymbolicReport::used`. `shell_factor.cpp:298` the rule, `:324` the symbolic line's reading, `:499` the choice.
- `Config::ordering` (`shell_factor.h:91`, the test-only override, also the sweep-0 factor's). `job_h()`, `job_held()`.
- `Stats::factorize_ms_each` (`:127`).
- `swap()` gives the device factor its buffer (`shell_factor.cpp:915`, `swap_in` after the ready wait).
- **R2** (`:634`): `cudaEventSynchronize(ev_snapshot)` before the pinned block is freed.
- **R3** (`:719`): the worker's `cudaSetDevice` failure is stored into its first job's result and rethrown at the swap naming the step.
- **F2** `debug_spin_upload` (`shell_factor.h:142`; the worker's spin `shell_factor.cpp:770`), `debug_worker_started`.
- **`RefactorRule`** (`shell_factor.h:158`, `shell_factor.cpp:1025-1111`), the plan's contract plus three members:
  - `request` (the test-only `debug_factor_request`);
  - `pending()`, `threshold()`, `config()`.
- The headers' P3 sentence with its condition (R6, F1; `shell_factor.h:9-14`).

### The PCG with P (Steps 4–5), `src/linsys/pcg.cuh/.cu`, `pcg_fused.cu`
- `pcg.cuh:29` `kSpsvInWhileBody`, `kSpsvUpdateKeepsGraph`, `kSpsvDeterministic` (the probe's answers from §3's record),
  `kFactorUnrolledPasses = 12`. `:38` `GraphWhileHost`. `:113` `PcgOptions::factor`.
- `:135` `PcgStats::factor`, `factor_pairs`. `:153` `PcgDeviceState`'s `rd, rd0, rd_tol, use_rd, passes`.
- `:207` `prepare_factor_async`, `solve_factor_async`, `solve_factor`, `:222` `preload_factor_kernels`, `factor_unrolled()`.
- `pcg.cu:333-530` the kernels, with the rotated pass (the controller's ruling on F3):
  - `k_factor_start` (r = b, r'(D r), r·r, the scatter: the prologue, no solve) and `k_init_factor` (rd0, rd_tol, the trivial exits);
  - `k_factor_cond_start`, and `k_gather_z` (z = Pᵀ y_out, r·z, the pass counted);
  - `k_finish_rz` (the breakdown and zero tests, β = 0 on the first pass), `k_update_p_factor` (p = z on the first pass);
  - `k_update_xr_factor` (k_update_xrz_g's expressions, r'(D r), r·r, the scatter for the next pass);
  - `k_finish_factor` (converged when rd ≤ rd_tol, done at `max_iters`, a non-finite rd stopped, the condition written on every pass).
- `:689` `solve_dispatch` sends `opt.factor` to `solve_factor`. `:940-1176` the members:
  - `preload_factor_kernels`;
  - `prepare_factor_async`, which sizes every array outside any capture and keeps A's views for the generation's counts;
  - `factor_prologue` and `factor_pass`, the latter capturing its launch parameters by value (a WHILE body is captured after the caller
    returns);
  - `solve_factor_async`: a WHILE node through `GraphWhileHost`, else K_f = 12 passes unrolled, else the direct loop with one readback
    after the prologue and after each pass;
  - `solve_factor`: its own WHILE graph, re-captured each call and refreshed by `cudaGraphExecUpdate` or re-instantiated.
- `pcg_fused.cu:686`: `prepare_async` refuses `opt.factor`.

### The Newton graph, `src/solver/newton_device.cuh/.cu`
- `NewtonRecord::pcg_factor` (`newton_device.cuh:31`).
- `k_newton_pcg_outcome(S, rec, fused, factor)`: with factor, the ratio is sqrt(rd / rd0) (`newton_device.cu:114`).
- `NewtonSequence : GraphWhileHost` (`newton_device.cuh:89`); `run(..., force_direct)` (`:104`; `newton_device.cu:149`).

### The stepper (Step 6), `src/solver/stepper.h/.cu`
- `stepper.h:34` `StepStats::pcg_factor_solves`, `:66` `ShellPreconditioner`, `:162-195` the interface: `set_shell_preconditioner`,
  `set_solver_selectors_superseded`, `factor_age`, `shell_factor`, `refactor_rule`, the test-only switches, `FactorCrosscheckRow`,
  `take_factor_crosscheck_rows`, `debug_factor_crosscheck`, `factor_crosscheck_text`, and one extra, `factor_stats_text` (the end-of-run
  line).
- `stepper.cu:447-473` the Impl's members. `:342` `CS_FACTOR_CROSSCHECK` read once. `:590` the superseded selectors in `pcg_options`
  (and `opt.factor`). `:656` the generation mixes the factor in use and its serial.
- `:699` the host path's sample after `assemble_matrix`, and the crosscheck; `:823` the device path's `prepare_factor_async`. The
  sample's direct run and the refused WHILE's direct run (`force_direct`), and the factor PCG's recorder.
- `:947` the counts (P2-RA16). `:989` rule (2)'s Newton steps and the attempt's use. `:1079` `factor_age` (P2-RA17). `:1315` the plan at
  each solve's start.
- `:1517-1777`: `factor_sources` (shared with Task 6's `debug_factor_sources`), `begin_factor_solve` (the held test, the rule's plan, the
  swap at a step's first solve, the factor this solve uses, the samples, P2-RA24's owed sample), `take_samples`, `crosschecked_solve`,
  `set_shell_preconditioner`, the texts.

### The key and the driver (Step 7)
- `src/scene/scene_desc.h:298` and `scene_desc.cpp:884, :908, :1351`: the key parsed, checked and written. `"jacobi"` and `true` are
  refused with "expected "auto", "block_jacobi" or "factor"".
- `src/scene/acceleration.h:76` `kShellFactorAdopted = false`, `:116` `shell_factor`, `shell_preconditioner_given`, and the table row.
- `acceleration.cpp:93-116` the resolution and the five superseded selectors under s7, `:134` `resolved_config.json`'s resolved value,
  `:179` the banner's ", shell_preconditioner factor|block_jacobi" with " (auto)".
- `src/couple/aero_simulator.cu:152` the sum of `pcg_factor_solves`, `:435` the driver's two calls, `:1227` and the device algebra's
  twin: the row's `factor_age` and the crosscheck's rows. `:673` `factor_crosscheck.csv` (`factor_crosscheck_columns`, `:1742`; declared
  in `aero_simulator.h`).
- `src/couple/coupled_run.cu:103` `log_shell_factor`: the factor's statistics line and the crosscheck's summary, at the run's end and
  in the fatal handler.
- `tool/aero_s7.py` `factorcheck` (the summary, the gate's verdict at 0.67, exit 0/1/2) and its usage line.
- `tool/plane/test_aero_s7.py` `test_factorcheck_reads_the_gate_at_067` (a pass at 0.6, a miss at 0.7, a missing CSV).

### The tests
- `test/test_shell_factor_pcg.cu` (new): (a)–(h) as the plan's comment with the controller's amendments to (a) and (d). The beyond-
  the-plan choices are in its header: the walls on, (e)'s pairs and F1 timing, (f)'s refused-branch stepper, and (d)'s block-Jacobi twin
  and the keyframe generator call.
- `test/test_shell_factor.cu`: (h) (Step 1); (c) R4 with the amended criterion; (e) F2 and R1's three orderings; (f)(v) R2; (f)(vi) and
  (a) R5; the ordering rule's assertions.
- `test/test_scene_config.cpp`, `test/test_aero_run_options.cpp`: the key's cases. `test/test_spsv_capture.cu`: `$CS_TEST_OUTPUT_DIR`
  honoured (folds-t7.md M10).

### The documents
- `doc/aero-s7-measurements.md` §3.1.4: Task 7's block, plus R6's phrase ("consistent with the shallower elimination tree"). §3.3:
  Task 7's entry.
- This report.

## The deviations, with their reasons
- **The ordering and the iteration** are the controller's rulings on Q2 and F3, above, not the plan's text. The plan's Step 4 put the scatter
  inside `k_update_xr_factor` and the solve before the tests; the ruling's pass starts with the solve and ends with the tests. The scatter
  stays fused into the update kernel (and into the prologue's start kernel), so a pass begins with `solve_permuted`. That is the same pass
  in one kernel fewer.
- **P2-RA13's refused branch.** `solve_factor_async` inside a capture without a WHILE node unrolls K_f = 12 passes as the plan says, and the
  count is logged once. The stepper never relies on it: a factor Newton step that would capture without a WHILE node
  (`kSpsvInWhileBody` false, or `NewtonSequence::while_in_graph` off) runs directly (`force_direct`). That is the direct loop, one readback
  a pass, so no solve is left unfinished for a host continuation to redo after the graph's line search. `test_shell_factor_pcg` (f)'s third
  stepper forces it and matches the host path bit for bit. Why: the plan's continuation would have to undo the in-graph line search that
  ran on an unconverged p. Cost if wrong: a refused node costs one readback a pass (the constant is true, so the branch is not taken).
- **The held test** (`prepare_targets`' `held_changed_` in the plan) is computed at each solve's start in `begin_factor_solve`, against
  the newest sample's mask. It is the same comparison: `prepare_targets` returns early on its key, while a sample changes the newest
  mask between solves.
- **The end-of-run lines** (the plan's `main.cpp:211-216`) are in `coupled_run.cu`'s `log_monitors` and fatal handler, beside Task 1's
  sweep crosscheck summary, because aero_run's `main` holds no simulator. `app/aero_run/main.cpp` is unchanged.
- **`kShellFactorAdopted`** is in `acceleration.h`, not `.cpp` (an `inline constexpr`): the tests assert against it, and Task 8's commit
  flips one line there.
- **(g)'s "the captures at the swap step exceed the outer iterations'"** reads as ≥: every outer iteration is a new generation, and the
  factor's serial is mixed in besides. The swap step captured 2 graphs over 2 outer iterations.
- **Extras beyond the contract:** `Stepper::factor_stats_text`; `RefactorRule::request/pending/threshold/config`; `PcgStats::factor_pairs`
  and `PcgDeviceState::passes` (the pairs a Newton step, the ruling on F3); `FactorDevice::buffer/debug_solve_times/debug_spin/
  debug_u_pattern`; `ShellFactor::job_h/job_held/debug_spin_upload/debug_worker_started`; `Stats::factorize_ms_each`; and
  `kSpsvDeterministic` beside the plan's two constants.
- **A bug in P2-RA24's option, found by its exercise run and fixed:** the sweep-0 factor was re-sampled one cycle late (a request seen
  at two solves owed it twice). It now owes one sample a new request. Because of the fix, the checks ran twice: the first round on the
  binary before it, the second on the final one.

## The triangular solve's times by ordering, and Q2
`test_shell_factor` (h) on the plane: three runs under `HOLD.p2t7` (21:03:56–21:04:22), each 200 interleaved rounds after 20 warm-up
rounds, the median (`output/s7/scripts/p2/t7/tests/s1r{1,2,3}_test_shell_factor.log`). ms, the range of the three runs:

| ordering | nnz(L) | height | L | U | Uᵀ in L's place | pair (L, U) | pair (Uᵀ, U) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| AMD | 1,369,569 | 1,353 | 2.173–2.182 | 1.749–1.763 | 2.178–2.184 | 3.923–3.933 | 3.917–3.935 |
| ND | 1,571,061 | 999 | 1.914–1.918 | 1.377–1.384 | 1.922–1.923 | 3.280–3.285 | 3.294–3.299 |

- **Q2:** ND's pair is 0.835–0.836 of AMD's, 16 % faster. The 10 % rule held and went to the controller at once (21:05); the controller
  ruled the rule by height.
- **F3:** AMD's pair alone (3.93 ms) exceeds the gate's 3.83 ms; ND's (3.28 ms) does not.
- **P2-RA10:** the transposed `SpSV` is 0.997–1.005 of the explicit L's pair (0.990–0.997 on the final binary's record run at 01:12,
  which wrote `output/test/s7_shell_factor_times.json`: AMD 3.928, ND 3.281). That is the runs' spread, so the explicit L stays.
- **The device solve against Eigen's host solve:** 1.3e-15 (AMD) and 2.4e-15 (ND).
- **A first, non-interleaved run** (one block of 200 a form, L first: AMD pair 3.671, ND 3.287, Uᵀ 1.848 against L 2.122) was a GPU
  clock ramp under the first block. The interleaved form replaced it before anything was reported.

## The first look
`p2/t7/e4_40f_factor`: E4's 40 frames with `--set acceleration.shell_preconditioner=factor`, untimed, on the final `aero_run`
`446bf64b…2183`; 1,560 steps in 410 s (`checks/e4_40f_factor_look.txt`; the invariants `checks/e4_40f_factor_invariants.txt`).

- **The symbolic line:** "… chosen ND by height 999 against 1,353 (fill 1.15x, within 25 %); cap 8,000,000".
- **Samples and swaps:**
  - 8 samples: 1 for "first" at step 0 (sweep 1, the wall term on) and 7 for "age" at steps 200–1,400.
  - 8 swaps, at steps 3, 203, …, 1,403. No wait and no failure. The factorize took 89.9 / 94.5 / 95.3 ms.
  - No request for "iterations" or "held".
- **`factor_age`:** −1 on steps 0–2, then 3, 4, …, 202, and back to 3 at each swap.
- **The PCG iterations a Newton step on the factor: 2.996** (median 2.94, p10 2.33, p90 3.75, max 4.35), inside [E] 1–8. The pairs a Newton
  step are the same. The prologue runs no solve: x = 0, r = b, r'(D r), r·r and the scatter, in one kernel and a one-block fold.
- **Beside it:** 149.1 on steps 0–2 (block-Jacobi), and 194.45 on Task 4's E4 window (block-Jacobi).
- **Newton steps a step:** 16.25 (Task 4's window: 17.57).
- **`pcg_unfused_solves`:** 0 at every step.
- **The invariants:** every row holds (0 capped steps; the largest CFL 0.464; `wall_move_cells` ≤ 0.0916). No "PCG hit the cap".
- **The Newton graph:** 14 direct runs, 15,752 captures (15,750 refreshed by update), 25,334 replays.
- **The shell's event time:** 177.0 ms a step on the factor's steps (untimed, the desktop active: not a measurement).
- **V4's two factor runs:** IDENTICAL to each other, the air ledger EQUAL. On V4 the factor takes 6.28 iterations a Newton step;
  block-Jacobi took 39.6 on steps 0–2.
- **`CS_FACTOR_SWEEP0=1` on V4:** the sweep-0 factor sampled at steps 0, 24 and 26 and swapped with the first at steps 3, 26 and 29.
- **`CS_FACTOR_CROSSCHECK=1` on V4** (untimed, test-only), `factorcheck`: 1,700 Newton steps, 89.9 % on the factor; 9.64 iterations at 437
  µs against 40.94 at 20.7 µs; T_run / T_bj 4.98. That exercises the tool and is not a gate reading.
- **The first round** (the binary before the sweep-0 fix, `run1/`) read 2.994 iterations, the same samples and swaps, and the same
  `factor_age`.

**A frozen factor under translation and rotation** (`test_shell_factor_pcg` (d); PCG iterations a Newton step, block-Jacobi's twin
beside):
- cloth_hang's corners translating: 5.0 (step 5) → 12.0 (20) → 18.2 (40) → 29.2 (100), against block-Jacobi's 9–10; no cap.
- `twisting_cloth_easy.json`:
  - the frozen factor took 84.5 / 193.5 / 1,228.5 / 1,809.0 / 1,608.0 at steps 10 / 20 / 40 / 70 / 100, against block-Jacobi's 42.0 /
    40.0 / 109.0 / 104.0 / 76.5;
  - it hit the PCG cap (2,000) at step 76.
- Rule (2) fires where its definition says: at step 23 on the twist (T = 133.5) and at step 21 on cloth_hang (T = 12.0). The twist's
  requested factor would be in use from step 26, before the cap at step 76.
- Whether the glide's refactor intervals under rotation call for co-rotation (Task 9's second half, P2-RA21) is Task 8's Step 7.

## The tests' result lines
- **Step 2, the failing tests** (`output/s7/scripts/p2/t7/step2_fail*.log`): `test_shell_factor_pcg.cu(153): error : class "cs::Stepper" has
  no member "set_shell_preconditioner"` (69 errors); `test_scene_config.cpp(584,13): error C2039: 'shell_preconditioner': is not a
  member of 'cs::AccelerationDesc'`; `test_aero_run_options.cpp(277,9): error C2039: 'kShellFactorAdopted': is not a member of 'cs'`.
- **`test_shell_factor_pcg`** (the final binary, `tests/final_test_shell_factor_pcg.log`):
  - **(a)** 96 Newton steps under the crosscheck (79 on the factor, from step 3); the largest rd/rd0 over `rel_tol` 0.999008 on both
    sides; the factor's rows 450 iterations against block-Jacobi's 5,038 (0.089, bound 0.5); 0 rows with more among those where
    block-Jacobi took ≥ 20 (33 exempted); the summary T_r / T_j = 7.28 (the uncoupled plane, test-only).
  - **(b)** the first floor pair at step 1,574 on the step-1,400 factor, frozen. Over 20 steps the largest |x_f − x_j| / max(4 h vtol,
    3 |x_j − x_p|) is 0.606: |x_f − x_j| up to 9.3e-10 m against 4 h vtol = 1.5e-9 m. A second factor solve gives the first's bits.
    triggers(Iterations) rose 4 → 364. At step 1,575 the stale factor took 2,742 iterations and converged.
  - **(c)** run 0 (frozen) and run 1: step 10 converged on the step-2 factor, whose mask differs from the step's; the still-held vertex's
    solved position equals its target bit for bit; triggers(HeldChanged) 1. In run 1 the step-10 sample swaps in at step 13 with the
    released mask, and `factor_age` is 3 there.
  - **(d)** cloth_hang: strict, no cap, 5.00 → 29.17 iterations, 240 requests, the first at step 21 (T = 12.0, as defined). The twist
    (reported): the cap at step 76 and the first request at step 23 (T = 133.5, as defined); its factor would be in use from step 26,
    before the cap.
  - **(e)** host path and WHILE graph: rel_tol 0 → 50 iterations, not converged; a NaN in b → 0, not converged (breakdown); b = 0 → 0,
    converged. rel_tol 1e-10: 9 iterations, the direct loop's x bit for bit, pairs 9 = iterations. F1: the first `solve_permuted` after
    the construction took 3.440 ms, the second 3.447 ms.
  - **(f)** 20 steps on the plane: the states bit for bit (max |dx| / max |x| 0); `inner_newton`, `pcg_iters_total` and
    `pcg_factor_solves` equal (127 Newton steps on the factor). The refused-branch stepper (128 direct runs) matches bit for bit.
  - **(g)** the swap at step 3: 2 captures over 2 outer iterations, the states equal to the host path's.
  - **(h)** the scripted rule passes.
  - `test_shell_factor_pcg: OK`.
- **`test_shell_factor`** (`tests/final_test_shell_factor.log`):
  - (a) `nested_dissection` twice gives the same permutation and tree. The V4 sheet: ND's fill 1.2497× AMD's (within 25 %), ND chosen.
  - (c) the V4 sheet 1.009e-14 against the reference's 7.917e-15 (ratio 1.275); the plane 1.442e-12 against 8.910e-13 (ratio 1.618);
    bound 3, ceiling 1e-10.
  - (e) the three orderings (below); (f)(v) 3.49 ms; (f)(vi) refused over the cap.
  - (g) the plane's symbolic line, "chosen ND by height 999 against 1,353 (fill 1.15x, within 25 %)".
  - (h) as Step 1.
  - `test_shell_factor: OK`.
- **The three upload-ordering mutations** (F2, R1). Each was built into a copy of `test_shell_factor` (`mut_build.sh`), run under the
  hold (21:39:57–21:40:40, `tests/mut2_*.log`), and failed (e); the sources were restored byte for byte (`sha256sum -c mut_before.sha`).
  - **A:** `swap`'s `cudaStreamWaitEvent(stream, ready)` dropped. The checksum on the PCG's stream read `4bdb1b9e…`, the buffer's
    previous factor, against the worker's `97cd7ccf…`. The assertion failed at `test_shell_factor.cu:694`.
  - **B:** `upload`'s `cudaStreamWaitEvent(upload, retired)` dropped. The 100 ms reader saw the new factor, "NOT THE OLD VALUES". The
    assertion failed at `:657`.
  - **C:** the gather `l[j] = u[tmap[(j + 1) % nnz]]`. "L DIFFERS from U's transpose". The assertion failed at `:714`.
  - The unmutated binary passes.
  - A first round's (e2) did not catch A: it sat behind the step's commit with a 50 ms spin. It was restructured (the readers right after
    the swap, a 200 ms spin), and A then failed.
- **`test_scene_config`, `test_aero_run_options`:** the key's three values round trip, and `"jacobi"` and `true` are refused naming the
  three. The defaults: s7 "auto" resolving to block_jacobi (`kShellFactorAdopted` false); legacy block_jacobi. The superseded list: under
  s7 the five selectors, under legacy none. The banner reads ", shell_preconditioner block_jacobi (auto)". A 0-frame run with `--set
  acceleration.shell_preconditioner=factor` writes "factor" to `resolved_config.json`, which re-parses. Both print OK.
- **`tool/plane`:** `test_factorcheck_reads_the_gate_at_067` passes.

## The checks
On the final build: `aero_run` `446bf64beb9baee0db0b536b6cecc010bdb2e080f62df0d6dbe8c753c3c92183`, `cs_run`
`32b4de4e33f7aa49006a7555fbe3763e1be82119e51dd5703bab1a24c2bf4e41`. The whole tree was built `--clean-first` with a second pass, then
`stepper.cu` and the tests were rebuilt incrementally with a second pass. `output/s7/scripts/p2/t7/checks.log` and `checks/`.

- **ctest** `-E test_air_open_sides -j 1`: **88 of 88** (Task 6's 87 + 1), 917.5 s (`tests/ctest_final2.log`); the first launches exit 2.
  `CS_TEST_OUTPUT_DIR` was set to `output/s7/p2/t7/test_out`: `test_spsv_capture` and `test_shell_factor` honour it now, and the shared
  records were left alone.
- **The whole `tool/plane` pytest:** 585 passed, 32 skipped. The six ruled asset-regeneration tests failed: `test_bake_hand` ×3,
  `test_dryer`, `test_relax_plane`, `test_throw_glide` (`tests/pytest.txt`).
- **The 485 files:** `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells differ`.
- **The demos:** `TOTAL 7006 reference bgeo files: 7006 identical, 0 differ, 0 missing; stats.csv: 0 cells differ` (59.3 min).
- **V4 σ_s 55 k8**, 3 frames, untimed, each **IDENTICAL** with the air ledger **EQUAL**:
  - `p2/t7/v4_55_k8_s7` against Task 6's `p2/t6/v4_55_k8_s7`;
  - `p2/t7/v4_55_k8_legacy` against `p2/ref/v4_55_k8_legacy`;
  - `p2/t7/v4_55_k8_s7_stream` (`--set acceleration.probe_stream=true`) against this task's s7 run.
- **The first look** (Step 9): above. The invariants pass. V4's two factor runs are IDENTICAL, the air ledger EQUAL.
- **The first round** of the same checks ran on the binary before the sweep-0 fix (`aero_run` `7ed800dc…`, `cs_run` `35560f85…`;
  `checks_run1.log`, `output/s7/p2/t7/run1/`): ctest 88 of 88 (434.6 s, before the twist's keyframes existed), 485 identical, the
  demos 7,006 identical, the same three V4 identities, and V4's factor runs identical.
- **GPU work and the queue:** all GPU work beyond my own tests came after the post-merge queue of Task 6 logged "POST-MERGE CHECKS OF
  TASK 6 DONE" (20:58:55). My first GPU process started at 21:01. No timed run was in progress at any of them.

## The hold periods
Every period is a `HOLD.p2t7`, released by `held.sh`'s trap; the times are from `output/s7/waits.log`. No timed run was in progress at any
of them, and no build ran while the marker stood (it never did).

| period | what ran |
| --- | --- |
| 2026-10-27 21:01:09–21:01:46 | Step 1, the first run (after the queue's DONE line at 20:58:55) |
| 21:03:26–21:04:22 | Step 1's three interleaved runs |
| 21:28:56–21:29:48 | the cases (h), (e), (a), (c), (d), (f) and the two key tests |
| 21:31:22–21:31:57 | (a) |
| 21:32:17–21:33:56 | (b) |
| 21:35:08–21:35:50 | (a) and `test_shell_factor` |
| 21:36:55–21:37:42 | the mutations, first round |
| 21:39:57–21:40:40 | the mutations, second round |
| 21:48:16–21:56:02 | ctest, first |
| 21:56:10–23:09:41 | the checks' first round, demos included |
| 23:10:56–23:22:16 | ctest; it caught (d) on the twist |
| 23:23:20–23:29:10 and 23:30:19–23:39:26 | (d)'s diagnosis |
| 23:39:44–2026-10-28 00:48:35 | the checks on the final binary |
| 00:48:51–01:12:08 | ctest (the twist's step-20 bound) and the record `test_shell_factor` |
| 01:13:50–01:22:55 | (d) amended |
| 01:23:02–01:48:55 | ctest on the final build and the record runs |

The checks' first round held the GPU 73 minutes (its demos ran on a binary that the sweep-0 fix replaced). I could not stop that round
early: the permission classifier refused it.

## Rulings
- Ruling: a request held while a job was in flight becomes eligible at the swap. Its wall test (sampled at a solve with the wall term
  on, or a step later) counts from the swap's step — why: P2-RA9's "served at the first eligible Newton step after the swap". Read
  literally, "the request a step old" would sample at the swap's own sweep 0 (wall off, no K_wall) a factor then used by every sweep —
  cost if wrong: a sample one sweep later than the earliest.
- Ruling: rule (1)'s held change is one request until a sample takes the new mask, and rule (3)'s age is one request a factor — why:
  the stepper's held test stays true on every solve until the sample, and the age on every step past 200. "Counted when made" would
  otherwise count every solve — cost if wrong: a trigger count, not a behaviour.
- Ruling: `stale` in `factor_crosscheck.csv` is 1 on a factor Newton step while the rule has a request pending or a job is in flight —
  why: the plan names the share without defining it, and §7.2's "stale" is a factor the rule has asked to replace — cost if wrong: a
  column's meaning; the gate does not read it.
- Ruling: the crosscheck's rd / rd0 is computed on the host from downloads: r = b − A x by the operator on the legacy stream, D the
  block-Jacobi inverse, the held rows excluded — why: test-only and untimed; outside the two timed solves — cost if wrong: none.
- Ruling: the crosscheck's events are created at its first Newton step, not with the stepper — why: a run without the crosscheck
  creates no event (the s7 and legacy runs' API counts unmoved) — cost if wrong: none.
- Ruling: `debug_factor_request()` counts under `RefactorRule::First` — why: the contract gives the reasons no test-only member — cost
  if wrong: a test's trigger count.
- Ruling: the factor PCG's kernels are preloaded at `set_shell_preconditioner(Factor)` (`Pcg::preload_factor_kernels`), and cuSPARSE's
  solve kernels by one solve pair on zeros in `FactorDevice`'s constructor; the operator's own apply kernels load at their first launch
  — why: F1 names the kernels this task adds; the apply kernels belong to the BSR, contact, bending and wall code, and preloading them
  would touch those files — cost if wrong: a one-time load stall at the first factor Newton step, if one occurs.
- Ruling: `test_shell_factor_pcg` uses walls on the plane, (c) and (d) (K_t = m_t I, as `test_shell_factor`), and none on v6a (b) —
  why: a sample waits for a solve with the wall term on or for the next step (P2-RA7); with walls, (c)'s swap lands at step 13 as the
  plan says. v6a's fall would be slowed by the term's normal inertia — cost if wrong: (c)'s and (d)'s matrices carry K_wall.
- Ruling: `test_shell_factor_pcg` (e) builds its factor from another SPD matrix on the same pattern than the one it solves, so the PCG
  takes iterations (the exact factor converges in one) — why: rel_tol 0's 50 iterations need a non-exact preconditioner — cost if wrong:
  none.
- Ruling: `test_shell_factor` (e2) samples, swaps and launches the readers with nothing between the swap and the readers (the step's
  commit after them) and spins 200 ms — why: with Task 6's `sample_and_swap` the commit sat between the swap and the readers, and the
  dropped-wait mutation passed (the commit outlasted the 50 ms spin). The form here makes the mutation fail — cost if wrong: none.
- Ruling: `CS_TEST_OUTPUT_DIR` is an environment variable that `test_spsv_capture` and `test_shell_factor` honour (otherwise the
  compile-time `output/test/`); the ctest runs set it to `output/s7/p2/t7/test_out` — why: the ledger's rule of 2026-10-27 (the shared
  probe JSON) and folds-t7.md M10 — cost if wrong: none.
- Ruling: the records `output/test/s7_shell_factor_times.json` and §3.1.4's Step 1 table are from the Step 1 runs (21:03–21:04). The
  table's numbers are the interleaved timings; the final binary's `test_shell_factor` rewrote the JSON in the final key format —
  AMD 3.928, ND 3.281 ms a pair, inside the Step 1 ranges.

## Concerns
1. **The gate looks hard for (b1).**
   - E4's first look takes 3.0 iterations a Newton step on the factor, and ND's pair costs 3.28 ms. One pair alone is 86 % of the
     3.83 ms absolute reading, so the paired gate needs about one pass a Newton step.
   - The uncoupled plane's crosscheck read T_run / T_bj = 7.2: 5.7 iterations at about 3.4 ms, against block-Jacobi's 82 at 27 µs.
   - Task 8 decides. If the gate is missed, the conditional (b2) (Task 9) is the plan's answer.
2. **A frozen factor under rotation** degrades below block-Jacobi and can hit the PCG cap (the twist; §3.1.4). Production detects it
   through rule (2): on E4, ages of 200 and no Iterations request. On the twist, the first request comes at step 23. Whether the
   glide refactors too often is Task 8's Step 7 (P2-RA21's co-rotation).
3. **Stopping my own demos check was refused** by the permission classifier ("Interfere With Workloads") when I tried to stop it before
   rebuilding with the sweep-0 fix. It ran to its end (23:09, 7,006 identical, on the binary before the fix). I rebuilt after it and
   reran every check on the final binary, so the GPU was held about an hour longer than needed.
4. **R3's path (a `cudaSetDevice` failure in the worker) is untested.** It cannot be forced without a device switch, so it was checked
   by reading only.
5. **The operator's apply kernels are not preloaded** (F1 covers the kernels this task adds). A first factor Newton step could see a
   one-time module-load wait. The first look shows no symptom (no swap waited), but it was not measured.

