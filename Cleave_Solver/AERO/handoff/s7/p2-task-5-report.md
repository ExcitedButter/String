# S7 phase 2, Task 5: the probe's three solves at 1e-4 (`acceleration.probe_tol`) — report

Status: DONE_WITH_CONCERNS (concerns at the end). Branch `s7-p2-t5` from `s7-perf` fa34719; code 4812b66; frozen runner
`.worktrees/s7-p2-t5/build/win-release-double/Release/aero_run_p2t5.exe`, SHA-256
`0bd1dec2cdfdced00e8f11ee9e16c0e0895c104ca0f9dddcef0680afd5ce4cde` (a copy of the `--clean-first` build of 4812b66, run once without arguments: exit 2, usage).

## What changed
- `src/air/robin.h:195,258`, `robin.cu:883,1256`: `SolveWallsClosed(solver, grid, tol = 1e-6)` and `SolveWallsClosedAsync(..., tol = 1e-6)`; the solve and the graph solve take `tol`.
- `src/air/air_solver.h:377-379,514`, `air_solver.cu:1363-1367,1533-1534`: `AirSolver::set_probe_tol` (refuses outside (0, 1e-2], NaN included, naming `probe_tol`), `mProbeTol`, the probe's solves and `WriteSolveSlot` at it.
- `src/air/air_facade.h:72`, `air_facade.cu:149`; `src/couple/air_model.h:154` (virtual no-op), `facade_air.h:57`, `facade_air.cu:243`; `aero_simulator.cu:498` (`air->set_probe_tol(acc.probe_tol)`).
- The key: `src/scene/scene_desc.h:283`, `scene_desc.cpp:867,872,1307` (parse, refusal "must be in (0, 1e-2]", writer); `acceleration.h:34,72,88`, `acceleration.cpp:62,88,116` (s7 1e-4, legacy 1e-6, JSON, banner `probe_tol %g`). No `src/cirrus` change.
- Tests: `test_air_probe.cu` (g); `test_scene_config.cpp` (probe_tol round trip, refusals "x", 0, 0.5); `test_aero_run_options.cpp` (defaults, banner, `--set` over both profiles).
- Folds from Task 10's review: M1 (the two sync exceptions, `air_solver.h:221-228`, `air_solver.cu` commit_device_body header); M3 (`air_solver.h`, the state after a deferred-NaN throw); M5 (`robin.cu` CommitSumsKernel header; `air_solver.h` last_commit_J under `SnapshotPolicy::Always`); M2 (case (f) of `test_air_commit_device.cu`, hook `air::SetCommitTriangleCount` in `air_test_hooks.h/.cu`, `AirSolver::set_test_commit_triangles`); M4 (`tool/aero_ledger_compare.py` with subcommands `air` and `mom`, pytests in `tool/plane/test_aero_s7.py`, `output/s7/scripts/p2/t5/v4_mom.py` a wrapper; the §3.3 sentence amended in the measurements document). M6 noted. None moves a bit (the V4 checks).

## Tests
- Failing first: `test_scene_config.cpp(504,13): error C2039: 'probe_tol': is not a member of 'cs::AccelerationDesc'`.
- ctest (`-E test_air_open_sides -j 1`, `output/s7/p2/t5/checks/ctest.log`): 81 of 82, 280.9 s; the failure was my case (f) first written without a snapshot (the discard after the throw has nothing to restore: M3's point); with the snapshot as in (d) `test_air_commit_device` passes alone (`checks/commit_device.log`): "(f) the triangle check: air robin: mom_tan: wall 232 (tile 62, cell 288, axis 2) has no triangle of the sheet". The other 81 passed, `test_air_probe` among them: (g) flat 33 against 45 iterations, sum within 6.40e-09, per-wall 6.53e-06; tilted 138 against 198, 3.02e-09, 1.97e-05; the refusals. The whole suite was not rerun after the test-only fix.
- pytest: the new comparers 2 passed (`test_aero_s7.py -k "ledger_compare or mom_compare"`); the rest of tool/plane was not rerun.

## Checks
- 485 files: `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells differ`.
- V4 legacy against `p2/ref`: `V4 VERDICT: IDENTICAL`; air ledger `EQUAL` (38 columns).
- V4 s7 against `p2/t10/v4_55_k8_s7`: `V4 VERDICT: IDENTICAL` (4 of 4 bgeo, stats.csv 0 cells, sheet.csv identical); the coupled ledger differs in `m_a_trace` only (the expected reading); `v4_mom.py`: `m_a_trace` largest relative difference 6.404e-09, `mom_err_bound` 0.000e+00, `V4 MOM VERDICT: OK`; air ledger: `m_a_heave`, `m_a_trace`, `probe_iters` differ (2 rows each, expected), the rest equal.

## Windows (`p2/t5/<scene>_40f`, all idle at the first attempt, launch 8.1-8.3 us; counting runs `_2f_counts`; log `output/s7/scripts/p2/t5_windows.log`)
| | E4 | glide | teaser |
| --- | --- | --- | --- |
| probe_ms on a probed step, before -> after | 48.90 -> 35.65 | 47.64 -> 34.40 | 24.22 -> 17.14 |
| probe_ms amortized a step | 2.445 -> 1.783 | 2.382 -> 1.720 | 1.211 -> 0.857 |
| air_ms a step | 50.123 -> 49.396 | 44.643 -> 43.956 | 35.762 -> 35.463 |
| syncs / launches a step | 219 / 2059 unchanged | 190 / 1756 | 176 / 1507 |
Expected [E]: probe ~ 2/3 (found 0.73x; the iterations 0.72x), air_ms -0.9 on the glide (found -0.69). Rows and reading in measurements section 3.2 and 3.3.

## Rulings
- Ruling: started the 485-file run and the V4 runs although the log's last line reads "POST-MERGE CHECKS OF TASK 2 DONE" (a typo in `p2_merge_t10.sh:152`; every step of the Task 10 queue had ended at 08:49:28, no GPU process, no hold or marker) - the line the brief names never appears - cost if wrong: none seen (both looks empty).
- Ruling: `test_air_probe` and `aero_run`/`cs_run` first launches ran once at 08:52 before I took the hold (nothing else was running) - cost: none.

## Concerns
- The probe's time fell 0.73x, not 0.67x: the iterations are affine in the decades (about 5.2 a decade plus 5.5 a solve), so time tracks them (0.72x on 0.71x). air_ms fell 0.69 ms, not 0.9: the plan took section 2.5's 2.8 ms as its base, the before window reads 2.382 ms, and 2.382 x (1 - 0.711) = 0.69 against the measured -0.687.

## Fix round (review)
(g) runs on the loop and the graph CG (four lines); the mutation `robin.cu:1267` tol -> 1e-6 fails it ("Assertion failed: iters_b < iters_a, test_air_probe.cu, line 394"), reverted OK. Stray comment removed; M1 comments re-wrapped (this relinks aero_run: the final tree's binary hash differs from the frozen runner's, no code changed).
