# Task 5 review: the air's synchronisations, timers, error words, maxima, logs and ledger file

Reviewer: a fresh agent (Fable), 2026-10-22, on the new machine (`output/s7/briefs/env.md`). Reviewed: commit **7991da6** on `s7-perf`
(33 files, +871 −164, on top of 1e84b8e), the implementer's report `handoff/s7/task-5-report.md` (4e87239), against the plan's Task 5
(`doc/aero-s7-phase1-plan.md:3844-4352`, the Global Constraints and P-R7, P-R11, P-R19) and the spec's §6.0 P1–P6, §6.1 A1, A2, A12,
A14, §3.4 row 1, §9.4, §9.6, §11.2 line 4.

**Spec: ✅** (every item the task owns is built as the spec and the plan say; each deviation is named in the report with a reason that
holds).
**Quality: Needs fixes** (one Important finding, a two-line fix in a test; four Minor).

## 1. Spec compliance, item by item

| item | verdict | where (the tree at 7991da6) |
| --- | --- | --- |
| **A1** the nine stage synchronisations and the host timers gone, the stage times from events | ✅ | `src/cirrus/src/FluidEuler.h:428`, `:434` (the solve), `:461`, `:522`, `:546`, `:573`, `:659`, `:697`, `:710`, `:829`, `:920`, `:1019` (each a `mStageEvents.record` where a `cudaDeviceSynchronize(); x = timer.stop()` was); `readStageTimes` `:114-122`; the `CPUTimer<> advance_timer` member deleted (`:869-870`); `MsSince` and `<chrono>` gone from `src/air/air_solver.cu`; the Driver's `Advance` has one `cudaStreamSynchronize(cudaStreamPerThread); readStageTimes();` (`:913-914`). The two `CheckCudaError` calls that stay in `adaptAndAdvect` (`:666`, `:831`) do not synchronise (`src/cirrus/src/HAGrid.cu:4-9`: `cudaGetLastError` and a print), so no stage synchronisation remains. |
| **A2** `CheckCuda` a launch check; the error words deferred to the step's record and thrown at the step's end with today's messages | ✅ | the launch checks `src/air/robin.cu:25-29`, `components.cu:39-43`, `walls.cu:40-44`, `boundaries.cu:18-22` (`CS_SYNC_KERNELS` synchronises, `air_step_record.h:32-36`); the four wall kernels take the record's word (`robin.cu:33-37` `ErrorWord`; `:590-593`, `:601-603`, `:642-646`, `:865-868`) and their synchronous reads and throws are gone; the links' two words consecutive (`components.cu:37` `static_assert`, `:503-506`); the messages in `ThrowStepError` (`air_solver.cu:66-84`) are 1e84b8e's `robin.cu:588` (with `WallName`'s format, `:541`), `:603`, `:650`, `:875` and `components.cu:504-506` word for word (`LinkErrorMessage`, `components.cu:568-575`); the record reset at every `start_step` (`air_solver.cu:372`) and read at the end of both commits (`:572`, `:718`; `read_step_record` `:730-749`). |
| **A2** the wall build's six downloads as three staged ones | ✅ | `walls.cu:46-62` (`StagedCopy`, `Download`: one `cudaMemcpyAsync` per array into pinned staging, one `cudaStreamSynchronize(cudaStreamPerThread)`), the three reports `:570-573`, `:587-589`, `:610-611`; `PinnedBuffer` / `WallBuildStaging` `walls.h:96-114`, `SheetWalls::staging` `:160`. Where 1e84b8e made seven host copies (`walls.cu:478` per report ×3, `:520`, `:538` ×2, `:557`), there are three synchronisations. |
| **A12** the commit's two maxima as one device max, `dt_cfl` from the same value bit for bit | ✅ | `air_solver.cu:567`, `:712` (`VelocityLinfAsync(&mRecordDevice->max_speed, …)` after `AdvanceCommitEnd`, where `CFL_Time` and `VelocityLinfSync` ran); `DtCfl` `:88-92` is `CFL_Time`'s expression (`FluidEuler.h:308-315`: `acc.voxelSize(acc.mMaxLevel) * cfl / max_vel`) on the record's value; `mRow.max_speed = r.max_speed` `:748`; pinned by test (d). `VelocityLinfAsync` reuses the reducer's temporary (`HAGrid.h:54-58`) where `VelocityLinfSync` allocated and freed a double per call. |
| **A14** the ledger buffered, flushed every frame, at exit and on every error path | ✅ | `LedgerWriter` `src/air/air_ledger.h:198-240` (the plan's code; the header lines as `AppendLedgerRow`'s, `:225-235`); `ledger_row` appends through it (`air_solver.cu:994`), `flush_ledger` `:997`; `coupled_run.cu:259` (every frame), `:264` (exit), `:198` (the fatal handler, in a try), `:230` (the cfl stop), `:249` (the stop); `app/air_run/main.cpp:113` (every frame). In the two real runs the air ledger holds a row per step (79 of 79, 1,561 of 1,561; below). Pinned byte for byte by test (c). |
| **P5** events, the `logging.timing` synchronising mode | ✅ | `src/air/air_stage_events.h` (`StageEvents`, `IntervalEvents`, every record on `cudaStreamPerThread`; `set_sync` → `cudaDeviceSynchronize` at every record, `:30-33`, `:80-89`); `set_sync_timers` `air_solver.cu:754-757`, forwarded by `air::Air` (`air_facade.cu:138`), `AirModel` (a virtual no-op, `air_model.h:106`), `FacadeAir` (`facade_air.cu:182`); wired at `coupled_run.cu:132` from `desc.logging.timing`. |
| **P6** the per-step logs at the debug level, `PrintMemoryInfo` once a frame | ✅ | `FluidEuler.h:435-439`, `:524`, `:661-664`, `:712-715`, `:951` (`Debug`), `:1012-1016` (`mMemoryInfoFrame`); `DebugLogOn` / `Debug` `src/cirrus/common/Common.h:58-65` (`AIR_DEBUG_LOG`). |
| **P-R19** the record standard-library-only; `step_record_device()` / `step_record_bytes()` | ✅ | `src/air/air_step_record.h` includes `<cstdlib>` only; `air_solver.h:313-315`, `air_solver.cu:761-763`; `last_dt_cfl`, `crosscheck`, `flush_ledger`, `set_sync_timers` as the Interfaces block (`air_solver.h:295-312`); `air_crosscheck.h` the Interfaces block's struct and six flags. |
| **§3.4 row 1** bitwise on the deterministic air tests | ✅ | the tests' own assertions are unchanged by the commit (the diff touches only their environment lines and flushes): `test_air_robin` (d), `test_air_solver_split`'s Driver equality (`:218`), `test_air_face_rule` (e); all green in my run (below). |
| **§9.4** the air ledger's stage columns from events | ✅ | `read_step_record` fills the eleven ms columns from the marks and the intervals (`air_solver.cu:737-747`); `ledger_values()`'s header says they are 0 until the commit (`air_solver.h:297-298`). |
| **§9.6** IMPORT.md rows with the right line numbers and the preamble's commit | ✅ | `src/cirrus/IMPORT.md:34` (the preamble: "the rows of S7 phase 1 Task 5 … the lines of commit `5868317`", the task's start), the two rows `:107-108`. Every cited line checked against `git show 5868317:src/cirrus/src/FluidEuler.h` (`:19`, `:106`, `:410-411`, `:417-423`, `:442`, `:503`, `:505`, `:527`, `:554`, `:640-645`, `:677`, `:690-695`, `:808`, `:845-849`, `:886-889`, `:894`, `:925`, `:986`, `:989`) and `common/Common.h` (`:21`, `:52`): all right; the two files are identical between 5868317 and 1e84b8e. |

The deviations the report names, each weighed: `IntervalEvents` behind a `unique_ptr` (keeps `air_solver.h` free of CUDA headers:
right, and the forward declaration matches the class); `locked_temp` in `RobinState` (the no-sheet `begin_step` counts too: right);
`VelocityLinfAsync` declared locally as `robin.cu` declares `SemiLagrangianBackwardPosition` (no third Cirrus header change: right);
`WallBuildStaging` as a `BuildWalls` parameter (the plan's member of `SheetWalls` is not visible there: right); the first report after
the band pass for `n_band > 0` (see M-3); the dead vectors removed; the debug lines' `wait_ms` (a synchronisation in debug mode only);
`Advance`'s clear (the Driver has no `start_step`); the extra flushes in three tests and `air_run`, and the three tests' `AIR_DEBUG_LOG`
lines (a consequence of P6; see I-1); the red-first compile at the build window under the day rule (the evidence is the plan's
expected failure, obtained after the code existed: acceptable, the test cannot compile without the headers either way). The test's
absolute mesh path (`test_air_step_errors.cu:27-28`) is a necessary fix the plan's text lacked (ctest's working directory).

## 2. The acceptance test

`test/test_air_step_errors.cu` is the plan's Step 1 text plus `<vector>` and the mesh path: (a) `:45-57` the real path (a wall's bit
cleared after `begin_prescribed`, `robin_solve` no longer throws, the commit throws the datum write's message), (b) `:59-73` the five
other kinds injected into the record and reported by the commit with the synchronous check's text, (c) `:75-94` `LedgerWriter` byte
for byte `AppendLedgerRow`, (d) `:96-102` the commit's `max_speed` equal to `VelocityLinfSync` and `dt_cfl` to `initial_dt_cfl()`
(`CFL_Time`'s expression), bit for bit. The spec's §11.2 review focus line 4 (an injected error of each kind reported at the step's
end with today's message) is pinned by (a) and (b); the six lines are quoted below from my run. Without the change: (a) fails (the
datum write's synchronous `logic_error` escapes `robin_solve`, an abort), (b) and (c) fail to compile (the hooks, the writer) and
would otherwise find no message; (d) is a regression pin that holds on both sides of the change, as a bitwise test should. One
nit: only (a) exercises a kernel's detection; the sides, probe, gauge and link kinds are injected words, as the plan wrote them.

## 3. Correctness with the synchronisations gone (each point of the brief)

- *A value read before its kernel ran.* Every host read that follows a launch check is a thrust copy (`robin.cu:603` `thrust::copy`;
  `:870-872` `host_vector`; `components.cu`'s `changed` reads; `boundaries.cu:239`, `:404-411`) or a `Download` ending in a stream
  synchronisation (`walls.cu:55-62`); the record is read after `cudaStreamSynchronize(cudaStreamPerThread)` (`air_solver.cu:731-734`).
  No pinned or mapped read without its synchronisation (`grep cudaMemcpyAsync|cudaMallocHost src/air`: the record and the staging only).
- *Events on the right stream.* Every record is on `cudaStreamPerThread` (`air_stage_events.h:30`, `:80`, `:87`), the air's stream;
  `FluidEuler.h` is included by air-library translation units only (`air_solver.cu`, `air_test_hooks.cu`, `snapshot.cu`,
  `air_euler_handle.cu`, the Cirrus `.cu`s), all compiled with the per-thread default stream; the per-thread stream is blocking, so an
  event recorded after legacy-stream work completes after it.
- *The staging buffers.* Each report's `Download` synchronises before `report()` reads; the next build's `reserve` (`walls.cu:486-496`)
  frees a buffer only after every copy into it was synchronised; the errors buffer is one pointer per build (`:523-524`); the band
  tiles, the counts and the walls each have their own buffer.
- *`read_step_record` on every path that used to throw.* Both commits (`:572`, `:718`); the probe's and the gauge's words are read
  by the commit that follows. A step that is discarded (or restored) without a commit never reads its words: M-1.
- *The words reset at every `begin_step`.* `start_step` (`:364-376`) is the first statement of both `begin_step`s (`:393`, `:428`),
  which `begin_prescribed` and `step_prescribed` go through; a restore always ends the step (`restore_snapshot` sets `mInStep` false,
  `:943`), so a redo is a new `begin_step` and a fresh record.
- *The ledger writer.* `append` and `flush` throw `std::runtime_error` on a failed stream; the destructor flushes and cannot throw
  (`air_ledger.h:204-206`); the fatal handler's flush is in its own try (`coupled_run.cu:197-201`); `close` clears the path. M-4 on
  where the frame-end flush's exception lands.
- *`set_sync_timers` really synchronising.* On, every `record`, `open` and `close` calls `cudaDeviceSynchronize()` after the event
  (`air_stage_events.h:30-33`, `:80-89`): the interval is then the host wall time between two synchronisations, the CPU timers' value.
- *Exceptions from a destructor or inside a capture.* None: `~LedgerWriter`, `~PinnedBuffer`, `~StageEvents`, `~IntervalEvents` and
  `~AirSolver` (`air_solver.cu:290-293`) throw nothing; no capture exists yet (a note for Task 7 below).
- *Resource leaks per step.* The record and its pinned copy once (`:282-283`, freed `:291-292`); 11 stage events and 64 interval pairs
  once; the locked-tile count's cub temporary grown once (`RobinState::locked_temp`); the staging grown by 1.5× on demand;
  `VelocityLinfAsync` replaces `VelocityLinfSync`'s `cudaMalloc`/`cudaFree` pair per commit. An interval pool used up is logged once
  and the interval untimed (`air_solver.cu:55-64`): a measurement loss, never a fault.
- *`test_air_probe`'s timer assertions* (`:248`, `:258`, `:229`) read `ledger_values()` after a commit: filled. No other code reads
  the row mid-step (`app/air_run/main.cpp:48` after the commit; nothing in `src/couple`).

## 4. The boundaries

- No translation unit includes both a contact_solver and a Cirrus header: the three new headers include `<cstdlib>`, `<cuda_runtime.h>`
  + `<vector>`, `<cstdint>` + `<string>` respectively (`air_step_record.h:9`, `air_stage_events.h:9-10`, `air_crosscheck.h:7-8`);
  `air_solver.h` includes only the two standard-library ones (`:39`, `:41`); `air_stage_events.h` reaches `FluidEuler.h` and
  `air_solver.cu` only; nothing under `src/couple` includes a new header.
- IMPORT.md: the two rows and the preamble's commit, line numbers verified (§1).
- `git diff --stat 1e84b8e..7991da6 -- app/config asset` is empty: no committed scene or parameter changed; nothing under `output/` or
  `build/` in the commit; the trailer `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` is on 7991da6.

## 5. The implementer's concerns, weighed

1. The heavy test's kept-run modes (ii)/(iii) → **I-1** below.
2. The ledger's ms columns 0 during a step: not a finding (documented at `air_solver.h:297-298`; no mid-step reader exists; the coupled
   ledger's `air_ms`, `robin_ms`, `commit_ms` are the shell's host clocks, non-zero in the counting run).
3. The `TIMED_RUN_IN_PROGRESS` marker absent during queue 1's timed runs: not the task's; I saw the same (B5 ran timed to 16:11:53 with
   no marker), a note for the controller's queue scripts.
4. The per-item row against Task 2's legacy step: not a finding; the row recomputes (§7); the like-for-like change waits for
   `p1/t3/e4_40f`.
5. `CheckLaunch` duplicating `CheckCuda` → **M-2**.

## 6. Findings

1. **Important (I-1).** `test/test_air_open_sides.cu:222-226` and `:101-104`. Mode (iii) prints the command that makes the kept run
   (`build/win-release-double/Release/air_run.exe app/config/air/teaser_box_open_sides.json > output/s2/…log`) without `AIR_DEBUG_LOG=1`,
   and the test's own `_putenv_s` (`:185`) only reaches a child it spawns itself (mode (i)). A kept run made as instructed has no
   `frame F dt X` lines (P6, `FluidEuler.h:951`), so mode (ii) fails `Check`'s `assert(it != steps.end() && it->second.size() >= 3)`
   with an abort (0xC0000409) and no message. The gate at Tasks 11 and 18 (mode (i), `AERO_RUN_HEAVY=1`) works; the documented kept-run
   path does not. Fix: prefix the printed command with `AIR_DEBUG_LOG=1 ` (and the header comment's modes, `:11-17`), and before the
   assert in `Check` (or in the mode (ii) branch) make an empty `StepSizes` result a clear outcome — a message naming the cause and
   exit 77 (ctest's skip), or an assert with the message printed first.
2. **Minor (M-1).** `src/air/air_solver.cu:923-926` (`discard`), `:928-950` (`restore_snapshot`). An error word written during a step
   that is then discarded or restored without a commit is never read: the next `begin_step` resets it (`:372`). Before the change the
   synchronous check threw at the launch; the plan's text asks for the read at the commits only, and a redo recomputes on the same
   grid, so a real inconsistency recurs at its commit — unless the redo's smaller h changes the band and masks it. Fix (this task or
   Task 16's readback): a `check_step_record()` (the copy, the synchronisation and `ThrowStepError`, without the row fill) at the top
   of `restore_snapshot` when a step has begun (`s.begin_steps == 1`), where the restore synchronises anyway; or state the gap in the
   facade's contract.
3. **Minor (M-2).** `src/air/boundaries.cu:25-28`. `CheckLaunch` is `CheckCuda` (`:18-22`) without the `CS_SYNC_KERNELS` synchronisation;
   its two call sites (`:301`, `:328`) should call `CheckCuda` and `CheckLaunch` go (the implementer's concern 7; outside the plan's edit
   list, so a clean-up for the next task that touches the file).
4. **Minor (M-3).** `src/air/walls.cu:570-573`. The first `report()` now runs after the band pass for `n_band > 0` too (1e84b8e ran it
   only for `n_band == 0`, else after the crossings, `:520-534`). Behaviour: a band error ends the build before the crossing kernel
   runs on the unrefined band (safer), and with both a band error and a crossing error the band error is the one reported (before: the
   open or level error, `report`'s order `:534-551`). Fine, but the report's reason ("the errors ride the same download") undersells it:
   a comment at `:573` should say the band error is now reported before the crossings.
5. **Minor (M-4).** `src/couple/coupled_run.cu:259`, `:264`. `flush_ledger()` throws `std::runtime_error` on a write failure outside
   the step's try (`:191-193`); the exception leaves `run_coupled` and is caught by aero_run's `main` (`app/aero_run/main.cpp:207`),
   which prints it and exits — without the fatal handler's line (the frame, the step, t) and the shell ledger's `sim.ledger_flush()`.
   Before the change `AppendLedgerRow`'s failure threw inside the step and reached the handler. Fix: catch at the frame-end flush as
   the fatal handler does (log "the air ledger's flush failed" and go on, or end the run through the handler's path). Nits with it:
   the "Built by CMake" bullet of `src/cirrus/IMPORT.md` could say that `FluidEuler.h` now includes `src/air/air_stage_events.h` as it
   includes `air_nvtx.h` (the implementer's concern 6); `src/air/air_crosscheck.h:5` names `air::SetCrosscheck`, which no task has
   written yet (say "a later task's").

Note for Tasks 7 and 9 (not a finding here): under `logging.timing` every mark and interval boundary is a `cudaDeviceSynchronize`
(`air_stage_events.h:33`, `:82`, `:89`), which a captured region must not contain; today every boundary lies outside the work a
capture will take (the kRobin interval brackets the whole solve), and the captures must keep it so.

## 7. What I verified by running

The hold protocol (`output/s7/waits.log`): `HOLD.r5` taken 16:08:53 (the queue's timed B5 was running: `aero_run_83a5db6.exe`, no
`TIMED_RUN_IN_PROGRESS` marker); B5 ended 16:11:53 (`baseline/b5_teaser_40f: exit 0, 358 s, idle`), the queue's next run was held on my
hold at 16:11:53; two polls without a simulation process at 16:15:11 and 16:15:41; the tests 16:15:41–16:16:11; released 16:16:11. A
second hold 16:17:58–16:19:02 (two empty polls, the one test with its output, release). No `HOLD.*` left; no process of the queue
touched (its next poll 16:21:53).

```
ctest --test-dir build/win-release-double -C Release -R "test_air_step_errors|test_air_probe|test_air_robin|test_air_solver_split|test_air_face_rule|test_couple_facade_smoke" --output-on-failure -j 1
1/6 Test #14: test_air_face_rule ...............   Passed    8.56 sec
2/6 Test #20: test_air_probe ...................   Passed    1.59 sec
3/6 Test #21: test_air_robin ...................   Passed    5.22 sec
4/6 Test #23: test_air_solver_split ............   Passed    6.49 sec
5/6 Test #24: test_air_step_errors .............   Passed    1.72 sec
6/6 Test #35: test_couple_facade_smoke .........   Passed    5.79 sec
100% tests passed, 0 tests failed out of 6      Total Test time (real) =  29.37 sec

ctest ... -R "^test_air_step_errors$" -V -j 1   (working directory build/win-release-double/test)
(a) air robin: the datum write: wall 7 (tile 48, cell 56, axis 2) has no wall bit or no block on the grid
(b) kind 1: air robin: wall 3: its lower cell is not a leaf cell of level 5
(b) kind 2: air robin: the probe's right-hand side: wall 3: its lower cell is not a leaf cell of level 5
(b) kind 3: air robin: the walls' gauge: wall 3: its lower cell is not a leaf cell of level 5
(b) kind 4: air components: the leaf tile [0,0,0] of level 2 has a ghost neighbour whose parent is not a leaf
(b) kind 5: air components: the leaf tile [0,0,0] of level 2 has a non-leaf neighbour whose children on its side are not all leaves (2:1 balance)
test_air_step_errors: OK
1/1 Test #24: test_air_step_errors .............   Passed    1.79 sec
```

The binaries are the commit's: `air.lib` 15:28, `aero_run.exe` 15:29, after every library source's last edit (`air_solver.cu` 15:22);
the test executables after their sources (15:40–15:41). Nothing was built.

The counting run, recomputed from `output/s7/p1/t5/e4_2f_counts/ledger.csv` (78 rows, steps 0–77): with the tool's own rule
(`counts_row`, `tool/aero_s7.py:376-381`: `slice(10, None)`, the 68 rows from step 10 on) `api_syncs` 1004.57, `api_launches`
14,323.07, `api_allocs` 556.91, `api_graph_launches` 0 — the report's 1,005 / 14,323 / 556.9 (the doc's row) exactly; over the 67 rows
after step 10 inclusive the means are 1,006.9 / 14,380 / 558.2 (step 10's row: 847 / 10,492 / 472). `uv run … aero_s7.py items --task
5 --run p1/t5/e4_40f --counts p1/t5/e4_2f_counts` reprints `| 5 | idle | 400.4 | 191.2 | 87.9 | 93.4 | 26.3 | 1.5 | 1005 | 14323 | 0 |
556.91 | – |`, the row at `doc/aero-s7-measurements.md:322`. `output/s7/p1/t5/e4_40f/run.json`: `"verdict": "idle"`, `"why": []`,
exit 0, 628.1 s, the canary before/after 7.7/7.8 µs, 21.80/21.75 µs, 55.79/54.85 ms against the idle 57.45, pinned 0xffff, driver
610.88, head 1e84b8e with the task's working-tree files listed (the run predates the commit; the library binary is the commit's).
Both runs' `air_ledger.csv` hold one row per step (79 of 79; 1,561 of 1,561): the buffered writer flushed every row in real runs.

Also checked without the GPU: the IMPORT.md line numbers against `git show 5868317:…` (§1); `git diff --stat 1e84b8e..7991da6 -- app/config
asset` empty; the commit's file list (no `output/`, `build/`); the trailer; the includes of the new headers and of `air_solver.h`; the
old `WallName` format (`git show 1e84b8e:src/air/robin.cu:540-542`) against `ThrowStepError`'s; `CheckCudaError` (`HAGrid.cu:4-9`) and
`maxAsyncTo` (`HAGrid.h:54-58`); the old wall build (`git show 1e84b8e:src/air/walls.cu:474-560`) against the staged one.

**C/I/M = 0/1/4**
