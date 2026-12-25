# Task 5 report: the air's synchronisations, timers, error words, maxima, logs and ledger file

Implementer: a fresh agent (Fable), 2026-10-22, on the new machine (`output/s7/briefs/env.md`: CUDA 13.4, VS 2026, driver 610.88,
RTX 4090). Base commit 5868317 on `s7-perf`. Commit: **7991da6** (`7991da633efae43bb928e9043ab822a9dffa08f7`, 33 files, +871 −164;
the report itself is left for the controller to add, as the earlier reports were). Hand-back: DONE_WITH_CONCERNS (below).

## What was built, step by step (the plan's Task 5, lines 3844-4352)

**Step 1, the failing test.** `test/test_air_step_errors.cu` as the plan writes it (plus `<vector>`): (a) a wall whose bit is cleared
after `begin_prescribed` — `robin_solve` no longer throws, the commit does, with the datum write's message; (b) each other error
kind injected into the record and reported by the commit with the synchronous check's text; (c) `LedgerWriter` byte for byte
`AppendLedgerRow`; (d) the commit's `max_speed` equal to the synchronous `VelocityLinfSync` and `dt_cfl` to `initial_dt_cfl()`,
bit for bit. The red build: see "The red-first compile" below.

**Step 2, the three headers.** `src/air/air_step_record.h` (`kNoStepError`, `StepErrorKind`, `StepRecord`, `SyncKernels()`),
`src/air/air_stage_events.h` (`StageEvents`, `IntervalEvents`; both as the plan's code, with `ms()` tolerant of an incomplete
event and a `wait_ms()` for the debug lines, below), `src/air/air_crosscheck.h` (`Crosscheck`, the six flags). Standard library and
the CUDA runtime only.

**Step 3, the error words.** `RobinState::record` (robin.h) points at the solver's device record; in `robin.cu`, `components.cu`,
`walls.cu` and `boundaries.cu` `CheckCuda` is a launch check (`cudaGetLastError`; `CS_SYNC_KERNELS` set synchronises too). The four
wall kernels (`WriteDatumKernel`, `WallSidesKernel`, `WallTermKernel`, `GaugeWallKernel`) write the record's words
`kErrDatumWall`, `kErrSidesNotLeaf`, `kErrProbeRhs`, `kErrGaugeNotLeaf` (a helper `ErrorWord(state, kind, what)` refuses a null
record); their synchronous reads and throws are gone; the gauge's two counts stay a D2H. `LabelComponents(grid, index, record)`
gives `LinksKernel` `&record->error[kErrLinkGhostParent]` (the two words consecutive, a `static_assert`); its D2H and throw are
gone; `LinkErrorMessage(index, link_error, leaf_serial)` downloads the one leaf tile and formats the old message. The messages
moved into `air_solver.cu`'s `ThrowStepError`, word for word. The wall build keeps its three reports where they were, each reading
the error words from the download it makes anyway: `PinnedBuffer` / `WallBuildStaging` (walls.h; `SheetWalls::staging`), one
`cudaMemcpyAsync` per array into pinned memory and one `cudaStreamSynchronize(cudaStreamPerThread)` per report (`Download`): three
synchronisations where there were six (the two thrust `copy_if`s keep their own, as before; A3's business).

**Step 4, the timers and the logs.** `FluidEuler` gains `air::StageEvents mStageEvents`, `readStageTimes()` and
`mMemoryInfoFrame`; the nine `cudaDeviceSynchronize(); x_time = timer.stop(...)` sites of `adaptAndAdvect`, `projectSolve` and
`AdvanceCommitEnd` are `mStageEvents.record(mark)` lines (the table of the plan's Step 4, each a line for a line; the member
`CPUTimer<> advance_timer` deleted with its two uses); the five `Info` lines are `Debug` lines (`AIR_DEBUG_LOG=1`), `PrintMemoryInfo`
once a frame at the debug level; `Advance` (the Driver's step) clears the marks, then ends with one
`cudaStreamSynchronize(cudaStreamPerThread); readStageTimes();`. `Common.h`: `DebugLogOn()`, `Debug(...)`. Task 0's NVTX blocks are
untouched. IMPORT.md: the two rows and the preamble's "the rows of S7 phase 1 Task 5 the lines of commit `5868317`".

**Step 5, the air solver's side.** `MsSince` is gone. `AirSolver` gains the device record and its pinned host copy (allocated at the
end of the constructor, after the scene's checks; freed in the destructor), `mIntervals` (`IntervalEvents`, behind a `unique_ptr`
and a forward declaration so that `air_solver.h` keeps including no CUDA header), `mLedgerWriter` (`mutable`: `ledger_row` is
`const`), `mCrosscheck`, `mLastDtCfl`; `mRobin->record = mRecordDevice` once. `start_step` launches `ResetStepRecordKernel<<<1, 32,
0, cudaStreamPerThread>>>` and clears both event sets. Every `MsSince` site is an interval: the wall build (the `after_adapt` hook)
and the walls' upload `kWalls`, the labelling `kComponents`, the gauge's wall pass `kGaugeWall` (`WallGauge` returns void now),
each Robin solve `kRobin`, the probe `kProbe`, both commits `kCommit` with the gauge's cell pass `kGaugeCell` inside. `BeginRow`
no longer reads the phase times or `CountLockedLeafTiles`: both `begin_step`s enqueue `CountLockedLeafTilesAsync(grid,
&record->n_locked_tiles, temp)` (walls.cu: a `cub::DeviceReduce::Sum` over the `LockedLeafTile` transform iterator; the temporary
storage `RobinState::locked_temp`, grown once). A12: both commits enqueue `VelocityLinfAsync(&record->max_speed, grid,
Tile::u_channel, LEAF)` after `AdvanceCommitEnd` (where `CFL_Time` and `VelocityLinfSync` ran) and call `read_step_record()`:
one `cudaMemcpyAsync` of the record, one `cudaStreamSynchronize`, `ThrowStepError`, `readStageTimes`, the row's eleven ms columns
from the marks and the intervals, `max_speed` and `n_locked_tiles` from the record; then `info.dt_cfl = DtCfl(grid, cfl,
max_speed)`, `CFL_Time`'s expression (`acc.voxelSize(acc.mMaxLevel) * cfl / max_vel`). `ledger_row` appends through
`mLedgerWriter`; `flush_ledger()`, `set_sync_timers(on)`, `last_dt_cfl()`, `crosscheck()`, `step_record_device()`,
`step_record_bytes()` added. `air::Air`, `AirModel` (virtual no-ops) and `FacadeAir` forward `flush_ledger` and `set_sync_timers`.
`coupled_run.cu`: `sim.air().set_sync_timers(desc.logging.timing)` after the simulator is built; the air ledger flushed at each
frame's end, in the fatal handler (in a try, before the log's flush), before the cfl-stop and stop-speed returns and at the end.
`air_ledger.h`: `LedgerWriter` as the plan's code. The three test hooks `ClearWallBit`, `InjectStepError`, `VelocityLinfNow`
(air_test_hooks.h/.cu).

**Carried items.** `test_air_probe` asserts 49 columns now (the 43 of S2 and Task 2's six: `cg_graph`, `particles_erased_level`,
`particles_erased_outside`, `nfm_samples`, `nfm_samples_unresolved`, `nfm_samples_coarser`), with a `flush_ledger()` before it
reads the file. `test_air_facade` (e) and `test_couple_facade_smoke` flush likewise before reading. `app/air_run/main.cpp`'s
`Output` flushes the ledger every frame (the solver's destruction flushes the rest).

## Deviations from the plan's text, each with its reason

- The plan's "`:163` kGaugeWall" is implemented in the caller of `WallGauge` (the function returns void; its ms was its own
  `MsSince`): one interval around the call.
- `IntervalEvents` is held through a `std::unique_ptr` with a forward declaration, not by value: `air_solver.h` is included by the
  test translation units and the facade and includes no CUDA header today; the plan's member by value would pull `<cuda_runtime.h>`
  into it.
- The locked-tile count's cub temporary storage is `RobinState::locked_temp`, not a member of `SheetWalls` (the plan's text): a
  step without a sheet (`begin_step(t, h)`, the solids' lock) counts too and has no `SheetWalls`; `RobinState` always exists.
- `VelocityLinfAsync` is declared at the top of `air_solver.cu` as `PoissonGrid.cu` defines it (`PoissonGrid.h` declares only the
  synchronous form), as `robin.cu` declares `SemiLagrangianBackwardPosition`: no Cirrus header changes beyond the two the plan names.
- The wall build's pinned staging reaches `BuildWalls` through a new parameter `WallBuildStaging& staging` (the member
  `SheetWalls::staging`): the plan puts the buffers in `SheetWalls`, which `BuildWalls` does not see. The first report runs after
  the band pass for `n_band > 0` too (it ran only for `n_band == 0`; a band error now ends the build one kernel earlier with the
  same message, since the errors ride the same download).
- `RobinState::error` and `ComponentIndex::errors` are removed (nothing reads them now); `components.cu`'s `kNoError` with them.
- The debug-level lines that printed a stage's time (`MGPCG speed`, `Particle advection time`, `P2G time`) keep their content:
  under `AIR_DEBUG_LOG` they wait for the stage's end mark (`StageEvents::wait_ms`, one `cudaEventSynchronize`), so the debug mode
  synchronises where the old timers did; without it nothing waits and nothing prints.
- `Advance` (the Driver's step) clears the stage marks at its start, beside the plan's `start_step` clear: the Driver has no
  `start_step`.
- `AirModel::flush_ledger` / `set_sync_timers` are virtual no-ops (the plan: "default no-op"), so `MockAir` is unchanged.
- `coupled_run.cu` flushes the air ledger at the normal end of the run too, and the fatal handler's flush is in a try (a write
  failure there must not hide the fatal error).
- Outside the plan's file list, for the buffered ledger (A14): `app/air_run/main.cpp` (one line: the flush every frame in `Output`),
  `test/test_air_facade.cu` and `test/test_couple_facade_smoke.cu` (a `flush_ledger()` before each reads the CSV it just wrote).
- The red-first compile ran at the build window, not before the implementation was written (below).

## The red-first compile

The plan's Step 1 build could not run before the implementation: the queue's timed B2 started at 15:03:25, nineteen seconds before
my first hold, and MSBuild refused the first attempt at once (`MSB1009: Project file does not exist`: a new test file's project
exists only after a reconfigure, which `--target` does not trigger). At the build window (15:30, B1w ended, the queue held) the
three new headers were set aside and the test's project built alone (`-m:12 -p:BuildProjectReferences=false`; the slash form of
the switch is mangled by Git Bash's path conversion):

```
D:/Github/aero_solver/src/air\air_solver.h(39): fatal error C1083: Cannot open include file: 'air_crosscheck.h': No such file or directory
red build exit 1 (Thu Oct 22 15:30:10 MDT 2026)
```

The test translation unit does not compile without Task 5's headers (the plan's expected failure, met at `air_solver.h`'s first
new include rather than the test's own `air_step_record.h` line: the solver header is included first). The headers were put back
and the test target rebuilt.

One finding of the first green run: as the plan writes it, `plate_scene()` leaves the scene's mesh path relative
(`asset/air/plate_10x10.obj`), which `ReadObj` opens as given; run from the repository root the test passed (all six message lines,
`test_air_step_errors: OK`), under ctest (working directory `build/win-release-double/test`) the constructor threw and the test
aborted with 0xC0000409 and no output. The test now sets `sheets[0]["mesh"]` to the absolute `CS_TEST_ASSET_DIR` path, as
`test_air_gauge` and `test_air_probe` do.

## Build and tests (Step 6)

**Build.** The whole tree (`cmake --build --preset win-release-double -- -m:12`, no target: the ctest set needs every test binary),
15:27:11 to 15:29:41, exit 0; no new warning in the touched files (the `FluidEuler.h(280)` sign-conversion warnings are
upstream's, at a line this task did not touch). Held under `HOLD.t5` from 15:20:40; the queue's B1w ended at 15:25:51 and B5 was
held ("held (HOLD.t5 exists; not counted toward the 12 h)").

**`test_air_step_errors`** (ctest, 3.08 s, after the mesh-path fix above):

```
(a) air robin: the datum write: wall 7 (tile 48, cell 56, axis 2) has no wall bit or no block on the grid
(b) kind 1: air robin: wall 3: its lower cell is not a leaf cell of level 5
(b) kind 2: air robin: the probe's right-hand side: wall 3: its lower cell is not a leaf cell of level 5
(b) kind 3: air robin: the walls' gauge: wall 3: its lower cell is not a leaf cell of level 5
(b) kind 4: air components: the leaf tile [0,0,0] of level 2 has a ghost neighbour whose parent is not a leaf
(b) kind 5: air components: the leaf tile [0,0,0] of level 2 has a non-leaf neighbour whose children on its side are not all leaves (2:1 balance)
test_air_step_errors: OK
```

**The whole set, first run** (`ctest -C Release -R . -E test_air_open_sides -j 1`, 15:32:08, 343.7 s): 65 of 67 passed; every
`test_couple_*` and `test_aero_*` passed, every deterministic air test passed (bitwise where it asserts it: `test_air_robin`,
`test_air_probe`, `test_air_gauge`, `test_air_snapshot`, `test_air_folded`, `test_air_walls`, `test_air_components`,
`test_air_boundaries`, ...), `test_air_probe` passes again (49 columns). Two tests that were green at 5868317 were red, both
aborting with 0xC0000409 (MSVC's `abort` after a failed assert) and no captured output:

```
14/67 Test #14: test_air_face_rule ................Exit code 0xc0000409***Exception:  11.05 sec
22/67 Test #23: test_air_solver_split .............Exit code 0xc0000409***Exception:   8.97 sec
```

Run directly, both said why:

```
steps: the Driver took 0, AirSolver 11; largest relative step size difference 0.000e+00
Assertion failed: same_frames, file D:\Github\aero_solver\test\test_air_solver_split.cu, line 218
(e) steps: the Driver took 0, AirSolver 11; largest relative step size difference 0.000e+00
Assertion failed: same_steps && dt_dev <= 1e-5, file D:\Github\aero_solver\test\test_air_face_rule.cu, line 496
```

Both compare the Driver's steps with AirSolver's by reading the Driver child's log for the `#     frame F dt X` lines that
`AdvanceBegin` printed with `Info` — the line that P6 and the plan's `:916` row move to the debug level. The finding is the test's
dependency on a log line, not an arithmetic difference (AirSolver's 11 steps and frames are the ones the Driver took before; the
step sizes agree to 0). The fix keeps P6: each of the two tests, and the heavy `test_air_open_sides` (its `StepSizes` reads the same
line from air_run's log; skipped by default, run at Tasks 11 and 18), sets `AIR_DEBUG_LOG=1` in its own environment before it
spawns the child (`_putenv_s` / `setenv`; `std::system`'s child inherits it), so the child's log carries the lines again. Rerun:

```
1/2 Test #14: test_air_face_rule ...............   Passed    9.68 sec
2/2 Test #23: test_air_solver_split ............   Passed    8.82 sec
```

`test_air_solver_split`'s Driver equality (frame 0 byte-identical, the same steps) holds with the Driver's `Advance` on the stage
marks and one synchronisation a step.

**The whole set, the clean run** (after the two test fixes; the library unchanged since the first run):

```
ctest --test-dir build/win-release-double -C Release -R . --output-on-failure -j 1 -E test_air_open_sides  (Thu Oct 22 15:41:52 ... 15:47:18)
100% tests passed, 0 tests failed out of 67
Total Test time (real) = 307.34 sec
```

67 of 67 (the 66 of 5868317 and `test_air_step_errors`; `test_air_open_sides` excluded as the brief says; `test_air_probe` green
again). Of them 23 `test_air_*`, 7 `test_couple_*`, 1 `test_aero_*`, 36 of the shell. The 485-file uncoupled baseline is not due:
the task changes nothing under `src/` outside `src/air`, `src/cirrus` and `src/couple` (`app/air_run/main.cpp` is an app).

**The synchronisation count.** Measured in Step 7's counting run (below): 1,005 synchronising API calls a step against Task 2's
1,107 (the only earlier count on a comparable scene; a different step, see Step 7).

## The per-item measurement (Step 7)

Both idle files existed (`affinity.json` 15:01, `canary_idle.json` 15:03: queue 1's `ccd` and `canary` steps), so Step 7 ran, under
`HOLD.t5` right after the suite, through the tool's own protocol. `aero_s7.py run` passes no own hold to its wait, so my standing
`HOLD.t5` would have blocked my own run, and releasing it would have let the queue's B5 start into the same window; a 20-line wrapper
in my scratchpad (`s7_under_hold.py`) imports `tool/aero_s7.py` unmodified and calls `wait_for_gpu` with `own_hold = HOLD.t5`, the
parameter `aero_s7.py ccd` passes for the same reason (a ruling below).

```
2026-10-22T15:47:21  p1/t5/e4_40f: canary before the run: air_ms_per_step 60.98 against idle 57.45 (+6.1 %): not started (try 1 of 10); the canary again after 120 s
2026-10-22T15:59:52  p1/t5/e4_40f: exit 0, 628 s, idle
2026-10-22T16:00:48  p1/t5/e4_2f_counts: exit 0, 25 s, untimed
| 5 | idle | 400.4 | 191.2 | 87.9 | 93.4 | 26.3 | 1.5 | 1005 | 14323 | 0 | 556.91 | – |
```

(the first canary came right after the test suite's GPU work; the second passed.) `items` ran without `--before`: `p1/t3/e4_40f`
does not exist on this machine (the overnight queue makes it); the row is appended to `doc/aero-s7-measurements.md` §2.2 with its
"change" cell left to the controller, and a paragraph says what the row is. Read with care: Task 2's counting row (1,107 syncs,
14,225 launches, 554 allocations a step) counted the legacy step; this run is the s7 step at C = 0.5, whose longer step runs more
sweeps and Robin solves a step, so the launches and allocations are not comparable with Task 2's, and the synchronisations
(1,107 → 1,005, −102) are a lower bound of what Task 5 removed a step of the same length. The plan's expectation for the like
comparison: the nine stage synchronisations, the `CheckCuda` synchronisations (≈ 25–35 at the legacy step; more at the s7 step,
which runs more Robin solves, each with its datum write, sides, gauge and recentring checks), the wall build's six downloads as
three, the commit's two maxima as one record read. `p1/t5/e4_40f` is the first 40-frame window of E4 at the s7 step on this
machine: 400.4 ms a step (shell 191.2, air begin 87.9, Robin 93.4, air commit 26.3, driver 1.5).

## Rulings (what — why — cost if wrong)

- Ruling: the red-first compile of Step 1 ran at the build window, with the three new headers set aside and the test's project built
  alone (`/p:BuildProjectReferences=false`) — why: the queue's timed B2 had started 19 s before my first hold, and env.md forbids a
  build during a timed run (MSBuild had refused my first attempt at once: the new test's project did not exist before a
  reconfigure); holding the queue while writing the code is forbidden too — cost if wrong: the red proof is the test translation
  unit's compile failure on Task 5's headers, the plan's expected failure, obtained after the implementation existed (set aside)
  rather than before it was written.
- Ruling: the ctest subset of Step 6 (`test_air|test_couple|test_aero`) and the brief's whole set are one run of the whole set
  (`-E test_air_open_sides -j 1`), the subset's results read from it, after `test_air_step_errors` alone — why: every test runs
  once with `--output-on-failure` either way, and a second round of the same GPU tests would hold the controller's queue for
  another ten minutes — cost if wrong: none for the evidence (a failing subset test would have been rerun alone).
- Ruling: the locked-tile count's temporary storage lives in `RobinState` — why and cost: above (the deviations).
- Ruling: the wall build's staging is a `WallBuildStaging` parameter of `BuildWalls` — why and cost: above.
- Ruling: the debug lines wait for their stage's mark only under `AIR_DEBUG_LOG` — why: the lines are for diagnosis, where a
  synchronisation is acceptable and the time is the point of the line — cost if wrong: a slower step in debug mode only.
- Ruling: tests that read the ledger file right after `ledger_row` flush it first, and `air_run` flushes every frame — why: A14
  buffers the rows; the plan's flush sites are the coupled runner's only — cost if wrong: four one-line edits outside the plan's
  file list.
- Ruling: the three tests that read the Driver's (or air_run's) `frame F dt X` line from a child's log set `AIR_DEBUG_LOG=1` in their
  environment before the spawn — why: P6 and the plan's `:916` row move that line to the debug level, and the tests' dependency is
  on a log line, not on the arithmetic (the steps agree to 0) — cost if wrong: a kept run's log without the variable (concern 1).
- Ruling: Step 7's runs went through `tool/aero_s7.py` unmodified, imported by a scratchpad wrapper that gives its wait my own hold
  (`wait_for_gpu(own_hold=HOLD.t5)`, the parameter `ccd` uses) — why: `run` passes no own hold, so my hold would have blocked my own
  run; releasing it would have raced the queue's held B5 into the same window (its wait polls every 600 s) — cost if wrong: the
  tool's `run` subcommand gaining an `--own-hold` option would make the wrapper unnecessary (a line for the controller).
- Ruling: the report file is left uncommitted for the controller, who committed the earlier reports (31eaf9e); the commit holds
  the plan's Step 8 list and the seven files the task had to touch beyond it (three tests' environment lines, three tests' flushes,
  `app/air_run/main.cpp`'s flush) — why: the plan's commit message names the code change; the hand-off record is the controller's
  — cost if wrong: one more file for the controller to add.

## Fix round 1 (review `handoff/s7/task-5-review.md`: 0 Critical, 1 Important, 4 Minor, spec compliant)

Commit **6de2e1a** (`6de2e1ad3f1519e3de087d060ff1d89b3a60728d`, 8 files, +60 −21) on `s7-perf`, by name: `test/test_air_open_sides.cu`, `src/air/air_solver.h`, `src/air/air_solver.cu`,
`src/air/boundaries.cu`, `src/air/walls.cu`, `src/couple/coupled_run.cu`, `src/air/air_crosscheck.h`, `src/cirrus/IMPORT.md`.

- **I-1, fixed.** `test_air_open_sides.cu`: the printed kept-run command (mode (iii)) is `AIR_DEBUG_LOG=1 build/.../air_run.exe ...`
  with a line saying why (and `set AIR_DEBUG_LOG=1` for cmd.exe); mode (ii) tests `StepSizes(log)` before it checks the kept run,
  and an empty result becomes mode (iii)'s skip (exit 77) with the reason "the kept run's log ... has no "frame F dt X" line: it was
  made without AIR_DEBUG_LOG=1 in the environment"; `Check`'s per-frame assert is preceded by a message naming the frame, the
  lines found and the cause (mode (i), where an empty log is a real failure). The header's modes say the same. The heavy test was
  not run (the brief excludes it); it compiles.
- **M-1, fixed.** `AirSolver::check_step_record()` (the record's copy, the synchronisation and `ThrowStepError`, `read_step_record`'s
  first part, which now calls it) runs at the end of `restore_snapshot` when the restore drops a step whose record was not read
  (`mRecordRead`, cleared at `start_step`, set by the read before it may throw): a discard, a restore within a step, the restore of
  a failed `begin_step`. The read comes after the restore is complete, so a throw leaves the solver restored and the step dropped
  (a read at the top would leave a half-restored state when it throws). A commit that threw at its read leaves its step in
  progress with `mRecordRead` set, so the discard that follows does not throw the same error again. Not pinned by a test: the
  plate scene's ring fills after 7 steps before a snapshot is allowed; a case for the next task that touches the test.
- **M-2, fixed.** `boundaries.cu`: `CheckLaunch` is gone; its two sites (`ApplyOpenSides`, `ApplyDryerDye`) call `CheckCuda`, whose
  comment says it was the launch check without the `CS_SYNC_KERNELS` synchronisation.
- **M-3, fixed.** `walls.cu`: a comment at the first report says it runs before the crossings for `n_band > 0` too, that a band
  error ends the build before the crossing kernel runs on the unrefined band, and that with both a band and a crossing error the
  band error is the one reported where the old order reported the open or level error.
- **M-4, fixed.** `coupled_run.cu`: one lambda `flush_air_ledger(frame)` wraps the frame-end flush, the two stop paths' and the exit's
  in a try; a write failure is logged (`frame N: the air ledger's flush failed: ...`) and the run goes on (the next flush or the
  solver's destruction writes what it can), as the fatal handler's own flush does.
- **The two nits, fixed.** IMPORT.md's "Built by CMake" bullet says that since Task 5 `FluidEuler.h` also includes
  `src/air/air_stage_events.h`, as it includes the other `src/air/` headers; `air_crosscheck.h`'s comment names the flag-setting hook
  as the one a later task adds (the plan's `air::SetCrosscheck`, none yet).

**Build and tests:** the whole tree (every test relinks against `air.lib`), 16:47:33–16:48:45, exit 0, beside Task 12's untimed
`aero_run.exe` (allowed; no marker); then, after two polls 30 s apart without a simulation process (16:50:47), the subset
`ctest -C Release -R "test_air|test_couple|test_aero" -E test_air_open_sides -j 1`: **30 of 30 passed** (267.8 s): 22 `test_air_*`
(`test_air_step_errors` 2.51 s among them), 7 `test_couple_*` (`test_couple_redo`, whose discards now run the M-1 read on the real
air, among them), 1 `test_aero_*`. `test_air_open_sides` compiled, not run (heavy). Hold protocol: `HOLD.t5` requested 16:37:21,
taken 16:47:06 when Task 12's `HOLD.t12` (16:28–16:47) went, released 16:55:50; the queue's order test waited on Task 12's run and
then on my hold; nothing touched.

## The hold protocol

- 15:03:44 `HOLD.t5` taken for the red-first build; MSBuild refused at once (no project yet); B2 had started at 15:03:25; released
  15:04:38 (54 s) — no build while the timed run ran.
- 15:20:40 `HOLD.t5` taken; B1w (timed, started 15:15:55) ran to 15:25:51; B5 was then held on `HOLD.t5`. Two polls 30 s apart
  without a simulation process (15:26:33); the full build 15:27:11–15:29:41; the red-first compile 15:30:09; the suite 15:32–15:37
  (two red), the three test fixes, the suite again 15:41–15:47 (67/67); Step 7 15:47–16:00; released 16:02:32 (41 min 52 s).
  `TIMED_RUN_IN_PROGRESS` was never present. No process of the queue was touched.

## Concerns

1. **The `frame F dt X` line and the heavy test.** `test_air_open_sides` now sets `AIR_DEBUG_LOG=1` before it launches air_run
   (mode (i), `AERO_RUN_HEAVY=1`, Tasks 11 and 18), but its modes (ii) and (iii) read a *kept* run's log: a kept run made by a plain
   `air_run` without the variable has no `frame F dt X` lines and the test would count 0 steps. I did not run the heavy test (the
   brief excludes it). If the controller prefers the line kept at `Info` (one line a step), the three tests' environment lines
   can go; the plan's `:916` row and P6 say debug, so I followed them.
2. **The ledger's stage columns changed meaning** (A1's stated risk, §9.4): the eleven ms columns are GPU-event intervals that
   include the host's gaps as the stream sees them, read at the commit; `ledger_values()` during a step shows them, `max_speed` and
   `n_locked_tiles` as 0 until the commit. No test read them during a step.
3. **The `TIMED_RUN_IN_PROGRESS` marker** of the day rule was absent during queue 1's timed B2 and B1w (15:03–15:26): queue 1's
   `run` steps do not write it. I went by the queue log and the process list instead (no build while B2 or B1w ran; MSBuild's
   one-second refusal at 15:03:55 compiled nothing).
4. **Step 7's comparison is confounded by the step change**: the row's syncs, launches and allocations are at the s7 step; Task 2's
   at the legacy step. The controller's `--before p1/t3/e4_40f` (once it exists) gives the like-for-like change; the sync count
   there should fall by more than the 102 seen against Task 2.
5. **A commit that throws at `read_step_record`** (an error word set) leaves the step in progress with `AdvanceCommitEnd` done and
   the time advanced, as a late throw in the commit did before; the facade's contract (restore or discard, then a redo) covers it,
   and the new test's six throwing commits are each followed by the solver's destruction.
6. **IMPORT.md's "Built by CMake" bullet** still says nothing of the stage events (a design note, not a row): Cirrus's `FluidEuler.h`
   now includes `src/air/air_stage_events.h` as it includes `air_dump.h` and `air_nvtx.h`; the row says so.
7. **`CheckLaunch` in boundaries.cu** (two call sites) is now identical to that file's `CheckCuda` but for the `CS_SYNC_KERNELS`
   synchronisation; left as it was (not in the plan's edit list) — a one-line clean-up for a later task.
8. **Timing of the tests' flushes.** `test_air_probe`, `test_air_facade` and `test_couple_facade_smoke` read the ledger right after
   writing it and now flush first; any other reader of `air_ledger.csv` during a coupled run (a tool tailing it) sees rows at frame
   boundaries, not per step — A14's intent.
