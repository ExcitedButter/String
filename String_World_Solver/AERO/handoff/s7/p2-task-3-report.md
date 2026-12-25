# S7 phase 2, Task 3: the Robin solve warm-started and at an inexact tolerance; its calibration — report

Status: DONE_WITH_CONCERNS (the concerns are at the end). The fix round on the controller's rulings is at the end; its changes are
also folded into the sections below: test (b), robin-calib's J_norm floor rule, and the amended §3.4 row.
- **The calibration's decision: C = {1e-6}, so `robin_tol` stays 1e-6 under s7.** This replaces the code's interim "adaptive".
  `robin_warm` stays true.
- **The gate is met.** Poisson iterations a Robin solve on E4: 23.17 → 11.07, against ≤ 13.91 (0.477× phase 1's 23.185).
- `robin_ms` on E4: 58.15 → 30.79 ms a step. The step: 223.96 → 185.10 ms (1.21×).

- Branch `s7-p2-t3` from `s7-perf` 7a2343a. The code is 58ef07e. The second commit holds the decision: the s7 default and the options
  test, the measurements' §3 and this report.
- Calibration runner: `.worktrees/s7-p2-t3/build/win-release-double/Release/aero_run_p2t3cal.exe`, SHA-256
  `a28974d7241b3aa6f0c456a40f16b5020498190a3656cd7e7e32efd99f23d6cd`. It is a copy of the 58ef07e build (`--clean-first`, then a
  second pass), and its first launch exited 2. The V4 checks ran on the same build (`aero_run.exe`, the same hash).
- Windows runner (the decision's build: 58ef07e plus the s7 default `robin_tol` 1e-6, built incrementally):
  `.worktrees/s7-p2-t3/build/win-release-double/Release/aero_run_p2t3.exe`, SHA-256
  `52ffff604e21ef69689cd476000a2fc14f6acb7f61a6cf62cad11544883b1921`. Its first launch exited 2 (`tests/first_launch_p2t3.txt`). The
  windows' `run.json` name this hash; their head reads 58ef07e with the decision's files modified, which the second commit holds.

## What changed (58ef07e)

### Cirrus (three IMPORT.md rows "S7 phase 2 Task 3", numbering 7a2343a's lines)

- `src/cirrus/src/GMGSolver.h`:
  - `:50` `CgRecord` gains `rel` (the tolerance the start read) and `warm`;
  - `:83-84` `warm_start`, `rel_device`;
  - `:91-104` `d_tmp(12)`, with `rel_own_d` = slot 10 and `rr0_d` = slot 11;
  - `:163` `warmStart(grid, recentre, rhs2_d, rr0_d)`;
  - `:201-214` `Variant` keyed on `rel_ptr` and `warm`, 12 entries;
  - `:221` the crosscheck's `saved_x0_`.
- `src/cirrus/src/GMGSolver.cu`:
  - `:525-548` four kernels: `WarmScaleXKernel` (x0 := 2^k x0 with b's exponent k; 0 at b = 0 or when not finite),
    `WarmResidualKernel` (r -= A x0), `SetScalarKernel`, `CopyScalarKernel`.
  - `:550` `warmStart`: the scaling, `ReCenterLeafVoxels` of x when recentring, `FullNegativeLaplacian(x, Ap)`, r -= Ap, and (r, r)
    into `rr0_d`.
  - `solvePcg` `:618`: x := 0 only for a cold start or at b = 0. `:629`: the warm start, which returns 0 iterations when (r0, r0) is below
    the threshold (P-RB5).
  - `:781` `CgStartKernel(rhs2_d, rr0_d, rec, rel_d, …)` reads the tolerance from device memory (P-RB2) and stops a warm start below the
    threshold before the first iteration. `:802` `CgResult`'s warm case. `:841` the graph's result reads `rec->rel`.
  - `:866-919` the graph variant: the warm prologue calls `warmStart` inside the capture. Before every launch the tolerance is written
    into `rel_own_d` on `launch_stream` (`SetScalarKernel(rel)` or `CopyScalarKernel(*rel_device)`), so a change of tolerance does not
    rebuild the graph.
  - `:1013-1017` the crosscheck saves and restores x0 beside b.
- `src/cirrus/src/FluidEuler.h:477` `projectSolve(…, bool warm = false)`; `:519` `projectSolveAsync(…, rel, rel_device = nullptr, warm =
  false)`. The loop path downloads `*rel_device` (`:532`). Both reset `warm_start` and `rel_device` after the solve.

### The air

- `src/air/robin.h:73-76` `RobinState`: `x_is_robin`, `committed_h`, `last_commit_h`, `x_save_d`, `ref_error_d`. `:186-214` the new
  declarations:
  - `WriteSolveSlot(…, tol_out, rel_d, warm, warm_count)` and `CountWarmSolve`;
  - `WarmSampleStartAsync` and `WarmSampleScale` (P-RB6);
  - for the reference solve: `SaveLeafX`, `RestoreLeafX`, `RobinReferenceDatumAsync`, `RobinReferenceNuAsync`, `WriteIterationsAsync`.
- `src/air/robin.cu`:
  - the kernels at `:676-735`, the host functions at `:1234-1296`, `CgSlotKernel` (the slot, `robin_tol[k]`, `warm_solves`) at
    `:1400`;
  - `SolveWallsClosed` and `SolveWallsClosedAsync` reset `warm_start` and `rel_device`, so the probe stays cold;
  - `:1380` 5b's M2 comment.
- `src/air/air_step_record.h:64-65` `robin_tol[kMaxRobinSolves]` and `warm_solves` (appended). `src/air/snapshot.h:93` `committed_h`.
- `src/air/air_solver.h`:
  - `:206-224` `robin_solve_device(…, tol, warm)` (warm 0 or 1), `robin_solve_device_at(…, d_tol, warm)`, `set_robin_warm`,
    `robin_reference_device`, `record_warm_solves`;
  - `:320-323` the join contract (5b's M3);
  - `:501` `commit_body(w, J, warm)`;
  - `:510-519` `check_robin_call`, `robin_enqueue`, `robin_device`, `sample_warm_start`;
  - `:577` `mCommitWarm`.
- `src/air/air_solver.cu`:
  - `:246-248` begin_step moves `committed_h` into `last_commit_h`;
  - `:1030-1114` the device Robin solve. At `:1078` `mRobinTol[k]` is NaN for a device tolerance. At `:1110` the slot is written into
    `robin_tol[k]` and `warm_solves`. At `:1114` `x_is_robin` is set;
  - `:1140` `sample_warm_start`; `:1148` `robin_reference_device`; `:1263` `commit_body(w_c, J_c, warm)`;
  - `:1419` the per-solve warning reads `robin_tol[k]`;
  - `:1475` `set_robin_warm`; `:1480` `record_warm_solves`;
  - `:1719` the probe and `:1892` `drop_step` clear `x_is_robin`;
  - `:1820`, `:1855` the snapshot carries `committed_h`.
- `src/air/air_facade.h:89-97`, `air_facade.cu:172-183`: the forwarding.
- `src/air/air_test_hooks.h:195-207`, `air_test_hooks.cu:873-901`: `SetSolveStart`; `SampledStart` and `SampledStartCheck` (the
  sampling replicated on the host).

### The driver

- `src/couple/admm_device.cuh`:
  - `:42-46` `DeviceAdmm::tol`, `tol_scratch`, `nu_ref`;
  - `:88-107` `RobinTolRule`, `robin_tol_host`, `launch_robin_tol`, `launch_calib_dnu`.
- `src/couple/admm_device.cu`: `:120` `k_abs_max`, `:138` `k_robin_tol`, `:254` `robin_tol_host`, `:264` `launch_robin_tol`, `:275`
  `launch_calib_dnu`.
- `src/couple/step_readback.h:20-24`: `SweepReadback` gains `tol`, `S_sigma`, `calib_dnu`, `tol_ok`, `calib_ref_iters`.
- `src/couple/aero_simulator.h`: `:115-123` `SweepRecord`'s `tol`, `tol_ok`, `S_sigma`; `:235` `set_robin_calibration`.
- `src/couple/aero_simulator.cu`:
  - `:511-515` the constructor validates `robin_tol` in (0, 1e-2] and calls `set_robin_warm`;
  - `:1395-1405` the Robin call:
    - warm under `robin_warm`;
    - sweep 0 at 1e-4 under "adaptive", otherwise at `robin_tol`;
    - a regular sweep at the device word `adm.tol`.
  - `:1450` `launch_robin_tol`, between `launch_sigma` and the solve;
  - `:1453-1455` the calibration's reference solve and `calib_dnu`;
  - `:1465-1489` the stop guard (P-RB3): a step converges only on a `tol_ok` sweep, and `refused_prev` is set for the next sweep;
  - `:1614-1615` `robin_tol_max` and `poisson_warm`;
  - `:1616-1633` the calibration's step rows and `robin_calibration_jc.bin`;
  - `:1757-1760` `set_reference_algebra(true)` refuses `robin_warm`, "adaptive" or a `robin_tol` other than 1e-6 (P-RB20);
  - `:1774` `set_robin_calibration`.
- `src/couple/coupled_run.cu:179-188`: `AERO_ROBIN_CALIBRATE` (0, 1 or 2; read once, with a warning).
- `src/couple/air_model.h:181-190`, `air_model.cu:56-63`: the default `robin_solve_device_at` downloads `*d_tol`, and the default
  `robin_reference_device` throws.
- `src/couple/facade_air.h:72-75`, `facade_air.cu:276`: the forwarding. `src/couple/ledger.h:41-43`: the columns' description.

### The keys

- `src/scene/scene_desc.h:285`, `scene_desc.cpp:871-883`: `robin_tol` ("adaptive" or a number in (0, 1e-2]) and `robin_warm`.
- `src/scene/acceleration.h:39-44,84-89`; `acceleration.cpp:65-71` (resolve), `:99-104` (JSON), `:133-138` (banner).
- **The decision (second commit).** The s7 default `robin_tol` is 1e-6 (`acceleration.cpp:65-71`): `robin_tol_adaptive =
  a.robin_tol_rule.has_value()`, so the rule runs only on the key's word "adaptive". The comment names the calibration. The table is
  updated in `acceleration.h:39-43`. `test_aero_run_options.cpp:161-167,295-296` expects s7 1e-6 and warm, the banner `robin_tol 1e-06,
  robin_warm true`, and `resolved_config.json` writing 1e-6. `robin_warm` stays true under s7.

### The tool

- `tool/aero_s7.py:1250-1252`: the invariants check `poisson_resid_max ≤ max(robin_tol_max, 1e-6)(1 + 1e-9)`.
- `tool/aero_s7.py:949-1249`: `robin-calib`, which consists of `read_jc_bin`, `robin_calib_row`, `robin_jc_measures` (P-RB8),
  `robin_calib_decision` (C, the pick, P-RB9) and the table. `:2976` is the subparser.
- `tool/plane/test_aero_s7.py`: `:112` `test_invariants_read_the_robin_tolerance`, `:1565` `test_robin_calib_decides_by_the_rule`,
  `:1612` `test_read_jc_bin_drops_a_record_cut_short`.

### Folds from Task 5b's review

- M2: `robin.cu:1380`, one comment line above `SolveWallsClosedAsync`'s two refusals.
- M3: `air_solver.h:320-323` names the two pointer getters as the contract's exceptions; the new calls are in its list.
- M4: noted.
- M1: the V4 `probe_stream=true` check (below).

None of them moves a bit.

## IMPORT.md rows

Three rows at the table's end, each "S7 phase 2 Task 3": `src/GMGSolver.h`, `src/GMGSolver.cu` and `src/FluidEuler.h`. They number
7a2343a's lines:
- `GMGSolver.h:47-54,73,77-90,127-129,140,162,174-186,192`;
- `GMGSolver.cu:519-520,558-634,727-736,788-851` and the crosscheck;
- `FluidEuler.h:474-476,491-492,505-512,522`.

The preamble names "the rows of S7 phase 2 Task 3 … the lines of commit `7a2343a`".

## Tests

**Failing first** (`output/s7/scripts/p2/t3/tests/step1_fail_to_compile.txt`: 7a2343a plus the test files only):
- `test_air_robin_warm.cu(226): class "air::StepRecord" has no member "robin_tol"`; also missing: `(239)` `robin_solve_device_at`,
  `(316)` `SetSolveStart`, `(337)` `set_robin_warm`, `(405)` `SampledStart`, `(673)` `robin_reference_device`.
- `test_couple_robin_tol.cu(149): namespace "couple" has no member "RobinTolRule"`; `(175)` `SweepReadback` has no `S_sigma`, `tol` or
  `tol_ok`; `(180)` no `launch_robin_tol`.
- `test_air_cg_graph` and `test_air_facade_device` (`robin_solve_device_at`); `test_scene_config` and `test_aero_run_options` (the
  `AccelerationDesc` and `AccelerationSettings` members).
- `test_invariants_read_the_robin_tolerance` failed against 7a2343a's tool at its first assertion (`test_aero_s7.py:128`: 5e-5 read
  against 1e-6). It passes with the rule.

**ctest** `-E test_air_open_sides -j 1`: **84 of 84**, 286.7 s (`tests/ctest2.log`). That is Task 5b's 82 + `test_air_robin_warm` +
`test_couple_robin_tol`. The first full run (`tests/ctest.log`) failed only `test_air_cg_graph`: my (h) asserted iterations > 0 on a
solve that started warm from a 1e-6 solution. I corrected the test to a cold solve followed by its warm repeat, then reran the whole
suite.

**`test_air_robin_warm`** (`tests/test_air_robin_warm.log`):
- (a) Warm from x0 = 0 is the cold solve bit for bit (J, ν, the slot), on the loop and on the graph: PocketScene (34 iterations),
  PlateScene (13), V6bAirMoving (32) and the plate's commit_device (15).
- (b), as amended at the fix round: the bound is asserted where e_cold ≤ 0.1 max|ν*|, and a miss fails the test.
  - V6bAirMoving's three cells are asserted and all within.
  - PocketScene's three cells (max|ν*| 6.0e-8) are "ν* unresolved: reported". At 1e-6 one of them reads e_warm 1.2049e-07 against
    1.1001e-07.
  - The lines are in the fix round below.
  - The warm solve always takes fewer iterations, warm/cold: 8/22, 15/28 and 22/34 on the pocket; 7/22, 13/26 and 17/32 on V6b.
  - The warm repeat takes 0 iterations at 1e-4 (bit for bit) and 1–2 at 1e-5 and 1e-6.
- (c) The sampled start:
  - stride 1 at s = 1 and at s = 0.5: 107,968 of 107,968 cells equal the sampling bit for bit;
  - stride 2, phase 1, at h and at h/2: the same; phase 0: all zero;
  - a probe between two warm solves leaves the second's start unchanged (9 and 9 iterations, J and ν bit for bit).
- (d) V6b, 4 solves with σ̃ perturbed by 1 %: warm 71 against cold 128 iterations, **ratio 0.555 ≤ 0.7**; max|ν_warm − ν_cold| /
  max|ν_cold| 1.136e-06.
- (e) Closed: the group's mean of x over max|x| is at most 1.067e-08 (≤ 1e-6), and the level is within 4.553e-08. Open: the level
  against (phase + 1) σ_s v / ρ is 9.651e-08 (≤ 1e-3).
- (f) The crosscheck: 6 + 9 warm solves and commits, 0 mismatches. Graph against loop: 15 solves bit for bit.
- (g) `*d_tol` 1e-4 against the host's 1e-4: 22 and 22 iterations, bit for bit. Each of 1e-4, 3e-5, 1e-5, 1e-3 and 1e-6 converges and
  is recorded. The graph's builds: 1 after the first call, 1 after the fifth.
- (h) The reference solve leaves the record byte for byte and channel 0 bit for bit. ν_ref is bit for bit the cold 1e-6 solve's (32
  iterations).
- The test prints `test_air_robin_warm: OK`. The (b) miss is tallied and printed, not aborted, so that it reaches the controller.

**`test_couple_robin_tol`** (`tests/test_couple_robin_tol.log`):
- (a) 2,000 cases bit for bit (tol, S_σ, tol_ok, *d_tol): 421 at the floor, 618 at the ceiling, 961 between; 1,027 after a refusal; 20
  with a NaN σ̃, 29 with σ̃ 0.
- (b) The patch falling in the mock air: 30 steps, 33 regular sweeps, 30 converged, 1 refusal. After the refusal, tol / max(1e-6, its
  own bound) is 0.577, and 0.575 against the refusing sweep's bound. The floor run (500 m/s, S_σ 1.07e4 times the plain run's): all 30
  sweeps at 1e-6, all converged.
- (c) sheet_in_box on the real air: `robin_tol_max` is the step's largest tolerance; `poisson_warm` is K + 2 when warm and 0 when cold;
  the same with 1e-5 fixed.
- The test prints `test_couple_robin_tol: OK`.

**`test_air_cg_graph` (h):** device-tolerance solves (1e-4, 1e-5, 1e-6), cold and warm: 8 solves, 0 mismatches. The builds are
unchanged, and the warm repeat takes 0 iterations (the solve before it took 11).

**In the suite:** `test_air_facade_device` (v) (warm 2, tol 0 and a null `d_tol` refused), `test_scene_config` and
`test_aero_run_options` pass.

**pytest `tool/plane`** (`tests/pytest.txt`): `6 failed, 582 passed, 32 skipped`. The six are the ruled asset tests (`test_bake_hand`
×3, `test_dryer`, `test_relax_plane`, `test_throw_glide`). The three new tests pass.

## Checks (58ef07e's build; `output/s7/scripts/p2/t3/checks/`)

- **The 485 files** (`tests/uncoupled.txt`): `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells
  differ`.
- **V4 legacy**, `p2/t3/v4_55_k8_legacy` against `p2/ref/v4_55_k8_legacy`: **`V4 VERDICT: IDENTICAL`**. The legacy bits are unmoved:
  - 4 of 4 bgeo identical, stats.csv 0 cells, sheet.csv identical;
  - no differing non-clock column in the coupled ledger over 309 rows;
  - `AIR LEDGER VERDICT: EQUAL` (38 columns).
- **V4 s7**, `p2/t3/v4_55_k8_s7` (adaptive, warm, `AERO_ROBIN_CALIBRATE=2`) against `p2/t5/v4_55_k8_s7`: `NOT IDENTICAL`, as expected.
  - The bgeo are 4 of 4 identical; stats.csv differs in 117 cells; sheet.csv differs.
  - The differing ledger columns: J_norm, anderson_accepted, cfl, commit_iters, mom_err, mom_err_rel, mom_tan, poisson_iters_*,
    poisson_resid_max, poisson_warm, r_d, r_p, robin_tol_max, sheet_cells, shell_pcg_iters, wall_move_cells.
  - The air ledger is `DIFFERENT` (poisson_iters, poisson_residual).
- **The decision's runner** (`aero_run_p2t3.exe`, `52ffff60…1921`):
  - `p2/t3/v4_55_k8_s7_adopted` is **the next task's s7 reference** (untimed, no calibration variable; the banner reads `robin_tol
    1e-06, robin_warm true`).
  - M1: `p2/t3/v4_55_k8_s7_stream` (`--set acceleration.probe_stream=true`) against `_adopted` is **`V4 VERDICT: IDENTICAL`**: 4 of 4
    bgeo, stats.csv 0 cells, sheet.csv identical, no differing non-clock column over 30 rows. `AIR LEDGER VERDICT: EQUAL`
    (`checks/v4_stream_compare.txt`, `v4_stream_air_ledger.txt`).
  - `p2/t3/v4_55_k8_s7_adopted_cal` (the same run under `AERO_ROBIN_CALIBRATE=2`) against `_adopted` is **IDENTICAL**, with the air
    ledgers `EQUAL` (`checks/v4_cal_hook_*.txt`). The calibration's reference solves move no bit.
- **Re-runs on the decision's build:** ctest 84 of 84 again, 291.3 s (`tests/ctest3.log`), after the options test changed. The invariants
  hold on the three windows (`checks/invariants_windows.txt`).

### §3.4's §7.3 row on V4 σ_s 55 k8, with δ_cold (`checks/v4_jc.txt`, `output/s7/scripts/p2/t3/v4_jc.py`)

The three runs, all in mode 2: the warm adaptive run `p2/t3/v4_55_k8_s7`, the cold run at 1e-6 (`_ref`) and the cold run at 1e-7
(`_ref7`). The measure per step is max_f |J_c,f − J_c,f^ref| / (J_norm^ref / n_walls). The wall lists are equal at all 30 steps (676
walls).

- The largest deviation is **9.5261e-06 (step 26), against the row's 1e-6**. 26 of the 30 steps are over 1e-6.
- δ_cold, the cold pair's own spread (1e-7 against 1e-6), is at most 6.2930e-06 (step 24) and between 0.54e-6 and 2.6e-6 on the other
  steps.
- So the deviation is of δ_cold's size. Over the run it is within max(1e-6, 3 δ_cold) = 1.8879e-05: `V4 J_c ROW VERDICT: OVER 1e-6,
  WITHIN max(1e-6, 3 delta_cold)`.
- Per step, 5 steps exceed 3 × their own δ_cold: 16, 17, 25, 26 and 27 (1.31×, 1.26×, 1.60×, 4.20×, 1.48×).
- At the adopted setting (1e-6, warm; `p2/t3/v4_55_k8_s7_adopted_cal`, `checks/v4_jc_adopted.txt`) the reading is nearly the same:
  - the largest deviation is 9.4452e-06 (step 26); 24 of 30 steps are over 1e-6;
  - it is within 1.8879e-05 over the run;
  - steps 25, 26 and 27 exceed their own 3 δ_cold (1.62×, 4.16×, 1.49×).

  So the deviation comes from the warm start at 1e-6, not from the tolerance.
- **Within the amended row.** The controller amended spec §3.4's §7.3 row on 2026-10-27, on this reading. The row now reads max(1e-6,
  3 δ_cold) over the run, with δ_cold the cold solve's own 1e-6-against-1e-7 spread. The measured 9.53e-6 (9.45e-6 at the adopted
  setting) lies within 1.89e-5.
- The per-step exceedances of their own 3 δ_cold (5 steps; 3 at the adopted setting) are reported as the per-step noise.

## The calibration (Step 9)

**How it ran.**
- Queue: `output/s7/scripts/p2/t3/cal_queue.sh` (log `cal_queue.log`), 2026-10-27 13:06:37–14:08:07, untimed, one run at a time under
  `HOLD.p2t3`. It started after `p2_merge_t5b.log` logged "POST-MERGE CHECKS OF TASK 5b DONE" (12:02:02).
- Runner: `aero_run_p2t3cal.exe` (`a28974d7…f6cd`).
- 22 runs, each exit 0: five variants × {E4's first 0.2 s at the s7 step; V4 σ_s 10, 55, 300 `tol` at the legacy step}, plus
  `cal_e4_1e-6b` and `cal_e4_cold`.
- All runs were `AERO_ROBIN_CALIBRATE=2`, except the cold run, which was 1.
- `aero_s7.py robin-calib --tag p2/t3` exited 0; its output is `output/s7/p2/t3/calibration.md` and `robin_calib.txt`.

| variant | scene | sweeps (Δ vs 1e-6) | capped | Poisson a step | a Robin solve | sweep 0's | J_c dev. (noise) | ratio max (> η) | refusals (tol_ok 0) | in C |
| --- | --- | --- | ---: | ---: | ---: | ---: | --- | --- | --- | --- |
| 1e-6 | e4 | 4.0526 (+0.0000) | 0 | 60.041 | 11.103 | 18.962 | – | 0.02 (0.00 %) | 0 (0) | yes |
| 1e-6 | v4_10 | 1.4534 (+0.0000) | 0 | 25.207 | 7.094 | 10.306 | – | 0.00263 (0.00 %) | 0 (0) | yes |
| 1e-6 | v4_55 | 1.1806 (+0.0000) | 0 | 27.292 | 10.165 | 15.548 | – | 0.00301 (0.00 %) | 0 (0) | yes |
| 1e-6 | v4_300 | 1.0282 (+0.0000) | 0 | 23.855 | 10.686 | 17.452 | – | 0.00603 (0.00 %) | 0 (0) | yes |
| 1e-5 | e4 | 4.0603 (+0.0077) | 0 | 42.462 | 6.996 | 14.481 | 0.000106 / 0.181 (0.000197 / 0.178) | 0.398 (3.27 %) | 0 (0) | no |
| 1e-5 | v4_10 | 1.4534 (+0.0000) | 0 | 20.967 | 5.344 | 8.529 | 1.26e-06 / 0.000123 | 0.0423 (0.00 %) | 0 (0) | no |
| 1e-5 | v4_55 | 1.1806 (+0.0000) | 0 | 22.654 | 7.666 | 13.186 | 6.35e-07 / 3.85e-05 | 0.0177 (0.00 %) | 0 (0) | no |
| 1e-5 | v4_300 | 1.0282 (+0.0000) | 0 | 20.480 | 8.005 | 14.642 | 3.9e-07 / 6.76e-05 | 0.0234 (0.00 %) | 0 (0) | no |
| 1e-4 | e4 | 4.3442 (+0.2917) | 0 | 31.601 | 3.480 | 10.013 | 0.000348 / 0.237 (0.000197 / 0.178) | 2.87 (27.68 %) | 0 (0) | no |
| 1e-4 | v4_10 | 1.4563 (+0.0029) | 0 | 17.490 | 3.811 | 6.831 | 8.38e-06 / 0.00136 | 0.0996 (0.00 %) | 0 (0) | no |
| 1e-4 | v4_55 | 1.1806 (+0.0000) | 0 | 19.916 | 5.568 | 10.729 | 0.037 / 0.111 | 0.135 (0.33 %) | 0 (0) | no |
| 1e-4 | v4_300 | 1.0282 (+0.0000) | 0 | 19.257 | 6.150 | 12.232 | 2.77e-06 / 0.000934 | 0.221 (3.78 %) | 0 (0) | no |
| 1e-3 | e4 | 4.2083 (+0.1558) | 0 | 26.851 | 1.470 | 5.740 | 0.000163 / 0.455 (0.000197 / 0.178) | 29.5 (48.94 %) | 0 (0) | no |
| 1e-3 | v4_10 | 1.4874 (+0.0340) | 0 | 15.582 | 2.593 | 5.229 | 0.0679 / 0.422 | 2.15 (7.25 %) | 0 (0) | no |
| 1e-3 | v4_55 | 1.1825 (+0.0019) | 0 | 20.157 | 4.178 | 8.499 | 0.0276 / 0.177 | 1.95 (43.60 %) | 0 (0) | no |
| 1e-3 | v4_300 | 1.0282 (+0.0000) | 0 | 19.350 | 4.972 | 9.975 | 4.01e-05 / 0.0158 | 1.25 (57.70 %) | 0 (0) | no |
| adaptive | e4 | 6.9051 (+2.8526) | 181 | 30.237 | 2.996 | 10.041 | 0.000354 / 0.315 (0.000197 / 0.178) | 0.227 (8.86 %) | 1408 (9363) | no |
| adaptive | v4_10 | 2.1379 (+0.6845) | 0 | 19.429 | 4.136 | 6.830 | 0.048 / 0.12 | 0.0295 (0.00 %) | 695 (1170) | no |
| adaptive | v4_55 | 1.2786 (+0.0981) | 0 | 22.475 | 7.736 | 10.729 | 0.037 / 0.111 | 0.011 (0.00 %) | 101 (285) | no |
| adaptive | v4_300 | 1.0427 (+0.0146) | 0 | 21.374 | 9.193 | 12.233 | 3.96e-06 / 0.000498 | 0.00569 (0.00 %) | 14 (43) | no |
| 1e-6b | e4 | 4.0532 (+0.0006) | 0 | 59.925 | 11.084 | 18.947 | 0.000197 / 0.178 | 0.0234 (0.00 %) | 0 (0) | – |
| cold | e4 | 4.0590 (+0.0064) | 0 | 147.495 | 23.188 | 23.189 | – (no J_c file) / 0.134 (0.000197 / 0.178) | 0 (0.00 %) | 0 (0) | – |

(This is `calibration.md` as regenerated at the fix round from the same runs. Only the cold row's J_c cell changed.)

**The decision's arithmetic** (the rule with the controller's amendment of 2026-10-27 on the J_c clause):
- C requires, on every scene:
  - mean sweeps ≤ 1e-6's + 0.05: E4 4.1026; V4 1.5034 / 1.2306 / 1.0782;
  - capped steps ≤ 1e-6's;
  - on V4, §3.5's `tol` row: ≤ 1.606 / 1.235 / 1.063, capped ≤ 2 / 0 / 3;
  - the per-wall J_c measure < 0.01;
  - the per-step J_norm measure < 0.01 where the scene's repeat at 1e-6 has a floor below 0.01. On E4 the floor is 0.178, so there the
    measure is reported, not a criterion;
  - the ratio ≤ η = 0.1 on every calibrated sweep.
- 1e-6 meets all of them, with the ratio at most 0.020 on E4 and 0.006 on V4.
- **1e-5 is excluded by the ratio clause alone**: on E4 the ratio reaches 0.398 (3.27 % of its 6,334 sweeps). The tool prints:
  "1e-5: not in C: e4: the ratio up to 0.398 > eta = 0.1 (3.27 % of its sweeps); reported: e4: J_norm deviation 0.181 per step (the
  repeat's floor 0.178 >= 0.01: not a criterion)". Its sweeps are 4.0603 ≤ 4.1026.
- 1e-4 fails on E4's sweeps (4.3442) and its ratio (2.87), on V4's ratio (0.135, 0.221) and on V4 σ_s 55's J_c (0.037 per wall).
- 1e-3 fails on E4's sweeps (4.2083) and the ratio everywhere (up to 29.5).
- "adaptive" fails on E4's sweeps (6.9051) and its 181 capped steps, and on V4 σ_s 10 and 55's sweeps: 2.1379 > 1.606 and 1.2786 >
  1.235.
- **C = {1e-6}, so robin_tol stays 1e-6.** The pick by the fewest Poisson iterations is moot, and P-RB9's clause is not reached
  ("adaptive" ∉ C). δ_P = |60.041 − 59.925| / 60.041 = 0.00193.
- `robin_warm` stays true, because the cold row has more Poisson iterations, not fewer. At 1e-6 the cold run reads 23.188 a Robin
  solve, 30.33 a commit and 147.50 a step, against the warm run's 11.103, 4.12 and 60.04 (0.479×, 0.136×, 0.407×). Its sweeps are
  4.0590 against 4.0526.

**Why "adaptive" lost (a finding, not tuned).**
- The stop guard refused the stop on 1,408 of E4's 1,560 steps:
  - each sweep's tolerance is set from the previous sweep's residual;
  - at the stopping sweep that residual still lies above the stop threshold, so q = η r^{k−1}/S_σ is larger than b = η(ε_a + ε_r
    dv)/S_σ;
  - `tol_ok` is 0 there (9,363 of the 10,772 calibrated sweeps), and one more sweep follows.
- The inexact sweeps also contract less. A warm start often meets the loose tolerance at 0 iterations (2,872 of 10,772 sweeps): step 400's sweeps 1 and 2 at
  1e-3, 4 and 5 at 6.7e-5. ν then stays the previous solve's, and the residual can grow: step 400 went from 8.5e-5 to 2.07e-4 between
  sweeps 3 and 4.
- The result is 6.91 sweeps a step and 181 steps at the cap of 8.
- The plan's [E] for the rule (8–13 iterations a Robin solve at unchanged sweeps) assumed the guard costs no sweep. On E4 it costs one
  sweep a step or more.

## Windows (Step 10)

**How they ran.**
- Queue: `output/s7/scripts/p2/t3/t3_windows.sh` (log `t3_windows.log`), 2026-10-27 14:14–14:41, on `aero_run_p2t3.exe`, under §4.1
  as amended.
- Each window is `--repeats 2 --guard` and was idle at its first attempt. The canaries before and after were in the 8 µs state:
  - E4: launch 8.4 / 8.3 µs;
  - glide: 8.5 / 8.3 µs;
  - teaser: 8.4 / 8.3 µs.
- No before-gate refusal and no fast-mode note.
- Each scene's 2-frame counting run ran under the hold. `items --task 3 … --before p2/t5/<w>_40f` gave the rows below.

| task | run | ms a step | shell | air | Robin | commit | driver | syncs | launches | graph launches | allocations | factor |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 3 | `p2/t3/e4_40f` (idle) | 185.1 | 95.0 | 49.7 | 30.8 | 8.3 | 1.4 | 219 | 2069 | 20 | 0.09 | 1.21× |
| 3 | `p2/t3/glide3_40f` (idle) | 142.9 | 69.3 | 43.9 | 20.9 | 7.5 | 1.2 | 190 | 1765 | 15 | 1.68 | 1.26× |
| 3 | `p2/t3/teaser_40f` (idle) | 197.4 | 139.7 | 35.5 | 15.9 | 5.1 | 1.2 | 176 | 1515 | 13 | 0.33 | 1.08× |

| task | run | K | capped | shell solves a step | Newton a solve | PCG a Newton step | Poisson a Robin solve | Poisson a commit | relax | anderson | robin_tol_max | poisson_warm | factor share | against the run before |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 3 | `p2/t3/e4_40f` | 4.053 | 0 | 5.053 | 3.48 | 194.4 | 11.07 | 4.11 | 1.000 | 2.05 | 1e-06 | 6.05 | 0.00 | 1.001× K, 1.000× Newton, 0.478× Poisson |
| 3 | `p2/t3/glide3_40f` | 3.149 | 0 | 4.149 | 3.40 | 168.9 | 9.28 | 3.98 | 1.000 | 1.21 | 1e-06 | 5.15 | 0.00 | 0.997× K, 1.000× Newton, 0.394× Poisson |
| 3 | `p2/t3/teaser_40f` | 3.328 | 0 | 4.327 | 3.91 | 317.9 | 9.71 | 6.76 | 1.000 | 1.36 | 1e-06 | 5.33 | 0.00 | 0.999× K, 1.000× Newton, 0.515× Poisson |

**Before → after, unrounded from the ledgers** (Task 5's windows → Task 3's):

| | E4 | the glide window | the teaser |
| --- | --- | --- | --- |
| Poisson a Robin solve | 23.173 → **11.068** | 23.572 → **9.280** | 18.858 → 9.707 |
| Poisson a commit | 30.310 → 4.106 | 27.930 → 3.981 | 22.924 → 6.761 |
| `robin_ms` a step | 58.154 → **30.793** | 47.055 → **20.866** | 27.996 → 15.927 |
| `commit_ms` a step | 20.063 → 8.258 | 18.086 → 7.541 | 9.967 → 5.055 |
| the step (`total_ms`) | 223.955 → 185.095 (1.21×) | 179.897 → 142.852 (1.26×) | 214.018 → 197.385 (1.08×) |
| `api_syncs` a step (counting runs) | 218.941 → 218.941 | 189.912 → 189.912 | 175.767 → 175.767 |
| launches a step | 2,059.1 → 2,068.5 | 1,756.4 → 1,764.7 | 1,507.1 → 1,514.8 |

- K, `air_ms`, the shell, the Newton steps and the PCG iterations did not move.
- The invariants hold on all three windows, with `poisson_resid_max` ≤ 1e-6.
- **The gate (§4.6, P-RB18): Poisson iterations a Robin solve on E4 11.068 ≤ 13.91 (0.6 × 23.185): MET (0.477×).** The glide window
  reads 9.280 ≤ 14.110 (0.395× its 23.517) and the teaser 9.707 ≤ 11.307 (0.515×). The glide whole's ≤ 14.574 is Task 12's.
- Against [E]:
  - a Robin solve 8–13: 11.07 ✓;
  - a commit 10–25: 4.11, below the range, because the commit starts from the last Robin solve's x, nearly its solution;
  - `robin_ms` 30–45: 30.79 ✓, from Task 5's 58.15 (the plan's 66.0 was Task 1's);
  - `api_syncs` ± 1: unchanged.
- Launches rose by 7.7–9.4 a step: the one-thread tolerance write before every graph launch, and sweep 0's sampling.

## Rulings

- **The tolerance word: `rel_own_d` always.**
  - What: the graph always reads `rel_own_d`. Before each launch, on `launch_stream`, `SetScalarKernel(rel)` or
    `CopyScalarKernel(*rel_device)` writes it. The variant's `rel_ptr` is therefore constant, instead of alternating between
    `rel_own_d` and the caller's pointer.
  - Why: a host tolerance and a device tolerance share one graph, and the regular sweeps never rebuild it (`test_air_robin_warm` (g):
    builds 1 → 1).
  - Cost if wrong: one 1-thread kernel per graph solve (about 3 µs), ordered before the graph on the same stream.
- **`S_sigma` in `SweepRecord`**, beside the plan's `tol` and `tol_ok`.
  - Why: test (b) recomputes each sweep's tolerance with `robin_tol_host` from the record's own S_σ, bit for bit.
  - Cost if wrong: 8 bytes a sweep record; no bit moves.
- **`record_warm_solves`**, a virtual on `AirModel` (default 0), forwarded by the facade.
  - Why: the driver is C++20 and holds the downloaded record as bytes; it cannot include the air's `StepRecord` layout. The air reads
    `warm_solves` from it, as the other record readers do.
  - Cost if wrong: none.
- **(b)'s bound after a refusal.**
  - What: asserted against the sweep's own bound max(1e-6, η(ε_a + ε_r dv)/S_σ), which is what `k_robin_tol` computes from that sweep's
    words. The plan's "the refusing sweep's" is printed beside it: 0.577 against its own bound, 0.575 against the refusing sweep's, both
    ≤ 1.
  - Why: the rule is evaluated on the next sweep's words.
  - Cost if wrong: none here; both hold.
- **The floor scenario.**
  - What: the plan's "the mock's σ̃ scaled by 1e4" becomes an initial velocity of 500 m/s, the mock's s = 500 and gravity 0. The mean S_σ
    is 500 against 0.0469 (1.07e4 ×).
  - Why: under gravity the scaled patch left the floor at steps 26–29, because dv grew past the floor's bound. At gravity 0 the patch is
    in equilibrium; all 30 sweeps run at 1e-6 and converge.
  - Cost if wrong: the floor is shown on a state without a gravity load.
- **(e)'s open level.**
  - What: the pocket's level is compared against (flowmap_phase() + 1) σ_s v / ρ, not σ_s v / ρ.
  - Why: the flow map's gauge accumulates over the phase. At phase 1 the cold path also reads 2 σ_s v / ρ (1.3333e-2).
  - Cost if wrong: none on the claim; the warm path's level equals the cold path's.
- **The warm repeat at 0 iterations is asserted at 1e-4 only.**
  - What: at 1e-5 and 1e-6 the repeat takes 1–2 iterations.
  - Why (corrected by Task 4, Task 3's review M2): at 1e-5 and 1e-6 the true recomputed (r0, r0) of the stored float x is at or above
    the threshold while the CG recurrence's residual had been below it (the recurrence's residual drifts from b − A x), so the repeat
    takes 1–2 iterations (V6b at 1e-5: 1; the pocket at 1e-6: 2). A recomputed residual below the threshold stops at 0 iterations, as at
    1e-4 (0.89 T in the print); `test_air_cg_graph` (h)'s 0 iterations at 1e-6 after a cold solve is the case where it is below.
  - Cost if wrong: none.
- **`nu_ref` is sized only under the calibration.**
  - Why: the regular runs allocate nothing new.
  - Cost if wrong: none.
- **The reference solve leaves the step record untouched.**
  - What: its datum, sides and solve write a scratch error word (`RobinState::ref_error_d`), not the record's. Channel 0's leaf tiles
    are saved and restored (`x_save_d`).
  - Why: (h) requires the record byte for byte.
  - Cost if wrong: one leaf-channel copy each way per calibrated sweep, under the calibration only.
- **After a refusal, Anderson's step still runs.**
  - What: the plan's code runs `aa.step` before the guard, so the refused sweep's mixed iterate is the next sweep's start.
  - Cost if wrong: a refused sweep could move the iterate. Under the adopted fixed 1e-6, `tol_ok` is 1 on every sweep, so the path
    never runs (0 refusals in the 1e-6 rows). Under "adaptive" it ran on 1,408 of E4's steps, one of the reasons the rule lost.
- **The decision build was incremental** (58ef07e's build plus the three changed files, then the whole tree; no CMake change).
  - Why: no CMake input changed, so the second-pass reason (the VS generator's stale solution) does not apply. ctest reran whole on it.
  - Cost if wrong: none seen (84 of 84; the windows' V4 reference identical to its calibrated twin).
- **Two V4 runs beyond the plan's:**
  - `p2/t3/v4_55_k8_s7_adopted_cal` re-reads §3.4's row at the adopted setting;
  - its comparison with `_adopted` shows the calibration hook moves no bit.

  Why: the row's reading in Step 8 was at the code's then-default ("adaptive"), which the decision replaced. Cost: two 6-s untimed runs.
- **(b)'s first form tallied a miss without failing.** The controller's ruling replaced that form at the fix round: the bound is
  asserted where ν* is resolved, and a miss fails the test.

## Concerns

The first three concerns below were settled by the controller's rulings (the fix round below):
- **(b) on PocketScene at 1e-6:** ruled noise against noise (max|ν*| 6.0e-8). The test now asserts the bound where ν* is resolved.
- **§3.4's §7.3 row on V4:** 9.53e-6 against the original 1e-6 (9.45e-6 at the adopted setting). The row was amended by the controller
  on 2026-10-27 to max(1e-6, 3 δ_cold) over the run, and the reading lies within it (1.89e-5). The 5 (3) per-step exceedances are
  reported as the per-step noise.
- **The J_c clause on E4:** E4's per-step floor is 0.178. Per the ruling, the per-step measure is reported where the repeat's floor
  is ≥ 0.01, and robin-calib implements that.

Still open:
- **1e-5 was excluded on E4 by the ratio clause alone. This is recorded for the owner; the clause stands, as the spec's.**
  - Value: max_f |ν − ν(1e-6)| / r^{k−1} up to 0.398 > η = 0.1, on 3.27 % of the sweeps.
  - Every other clause holds. Sweeps are +0.0077, and there are no capped steps. V4's J_c deviations are ≤ 1.3e-6 / 1.2e-4, and V4's
    ratio is ≤ 0.042.
  - 1e-5 would take 42.46 Poisson iterations a step on E4 against 60.04, and 7.00 a Robin solve against 11.10.
- **The per-sweep rule ("adaptive") is slower than every fixed tolerance on E4.** It takes 6.91 sweeps a step and caps 181 steps,
  because the guard refuses the lagging tolerance at nearly every step's stop (see the calibration). The plan's [E] for it does not
  hold. The rule stays selectable; the s7 default is the fixed 1e-6.
- The commit's Poisson iterations (4.11) lie below the plan's expected 10–25. The warm start is closer than the plan assumed; this is
  not a problem.

## Fix round (the controller's rulings on the hand-back, 2026-10-27)

Six rulings came back:
- (1) test (b) is asserted where ν* is resolved;
- (2) robin-calib's J_norm floor rule;
- (3) the §3.4 row, amended in the spec;
- (4) the "adaptive" finding, accepted and kept as is;
- (5) the commit's 4.11, a reading;
- (6) the rest of the rulings, accepted.

The work, on 03b76df, in one commit:

**(1) `test/test_air_robin_warm.cu` (b).**
- The header comment now states the amended rule. `CaseB` computes `resolved = e_cold <= 0.1 * max|nu*|`.
  - On a resolved cell it prints "asserted (…)" and ANDs `e_warm <= 3 e_cold + 1e-9 max|nu*|` into `bound_ok`. After the loops it runs
    `assert(asserted > 0)` and `assert(bound_ok)`.
  - On an unresolved cell it prints "nu* unresolved: reported (…), not asserted".
- The tally-and-print form is removed. The "iterations warm < cold" and the warm-repeat assertions are unchanged.

The rerun under `HOLD.p2t3` (`output/s7/scripts/p2/t3/tests/test_air_robin_warm_fix.log`), the six cells' rule lines:
```
(b) PocketScene, T 1e-04: nu* unresolved: reported (e_cold 3.6129e-06 > 0.1 max|nu*| = 6.0047e-09): e_warm 6.2882e-06, 3 e_cold + 1e-9 max|nu*| = 1.0839e-05, not asserted
(b) PocketScene, T 1e-05: nu* unresolved: reported (e_cold 4.3656e-07 > 0.1 max|nu*| = 6.0047e-09): e_warm 5.9023e-07, 3 e_cold + 1e-9 max|nu*| = 1.3097e-06, not asserted
(b) PocketScene, T 1e-06: nu* unresolved: reported (e_cold 3.6671e-08 > 0.1 max|nu*| = 6.0047e-09): e_warm 1.2049e-07, 3 e_cold + 1e-9 max|nu*| = 1.1001e-07, not asserted
(b) V6bAirMoving, T 1e-04: asserted (e_cold 8.5888e-06 <= 0.1 max|nu*| = 1.8839e-02): e_warm 1.3370e-05 <= 3 e_cold + 1e-9 max|nu*| = 2.5767e-05 (within)
(b) V6bAirMoving, T 1e-05: asserted (e_cold 1.3485e-06 <= 0.1 max|nu*| = 1.8839e-02): e_warm 1.1919e-06 <= 3 e_cold + 1e-9 max|nu*| = 4.0458e-06 (within)
(b) V6bAirMoving, T 1e-06: asserted (e_cold 1.2966e-07 <= 0.1 max|nu*| = 1.8839e-02): e_warm 1.0477e-07 <= 3 e_cold + 1e-9 max|nu*| = 3.8916e-07 (within)
(b) the bound e_warm <= 3 e_cold + 1e-9 max |nu*|: 3 cells asserted (all within), 3 with nu* unresolved reported
test_air_robin_warm: OK
```
- Mutation: the bound at 0.3 e_cold fails (`tests/test_air_robin_warm_mut.log`): "Assertion failed: bound_ok, file …
  test_air_robin_warm.cu, line 425", with the three V6b cells printed MISSED. Reverted and rebuilt, the test passes again
  (`tests/test_air_robin_warm_restored.log`).
- The whole suite after the change: `ctest -E test_air_open_sides -j 1` **84 of 84**, 284.3 s (`tests/ctest_fix.log`).

**(2) `tool/aero_s7.py` robin-calib.**
- New constants `ROBIN_JC_LIMIT` (0.01) and `ROBIN_REPEAT` ("1e-6b").
- `robin_calib_decision`:
  - computes each scene's floor, the repeat's per-step measure against the 1e-6 run;
  - keeps the per-wall measure a criterion on every scene;
  - applies the per-step measure only where the floor is below 0.01. Otherwise it records a note, "J_norm deviation … per step (the
    repeat's floor … >= 0.01: not a criterion)";
  - returns `notes` and `floors`.
- `robin_calib_text`:
  - prints each scene's floor rule and the notes after the variant's verdict;
  - shows a run without a J_c file (the cold run, mode 1) as "– (no J_c file)" instead of a per-wall 0.
- `tool/plane/test_aero_s7.py`:
  - `_calib_run` takes `jn_rel`, so the steps' J_norm moves apart from the walls' J_c;
  - `test_robin_calib_decides_by_the_rule` reads the split messages;
  - the new `test_robin_calib_jnorm_floor` covers both sides. With a floor of 0.02 ≥ 0.01, 1e-5's 0.02 per step is reported and 1e-5
    is in C, while 1e-4's per-wall 0.02 still excludes it. With a floor of 0.002, the same 0.02 excludes 1e-5.
- The three tool test files (`test_aero_s7.py`, `test_aero_v7.py`, `test_compare_glide.py`): **137 passed**
  (`tests/pytest_fix.txt`).
- `calibration.md` is regenerated from the existing runs (`robin_calib_fix.txt`, exit 0; the earlier one is kept as
  `calibration_before_fix.md`). The verdict: C = {1e-6} unchanged, and 1e-5 is excluded by the ratio clause alone.

**(3) The documents.** The measurements' §3.1.2 and §3.3, and this report's calibration, §3.4 reading and concerns, now give:
- the amended J_c rule, with the floor named;
- the V4 row "within the amended row (2026-10-27)";
- the per-step exceedances as noise.

No GPU run was needed beyond the test (no new timed run).
