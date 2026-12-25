# Task 5 re-review: the fix round 1 (commit 6de2e1a)

Re-reviewer: a fresh agent, 2026-10-22, on this machine (`output/s7/briefs/env.md`, `output/s7/briefs/rereview-5.md`). Reviewed:
commit **6de2e1a** (8 files, +60 -21; HEAD 1c3e0ae adds no change under `src/`, `test/`, `app/`), against
`handoff/s7/task-5-review.md` (0 Critical, 1 Important, 4 Minor, two nits) and the "Fix round 1" section of
`handoff/s7/task-5-report.md`.

**Verdict: Task 5: complete.** All five findings and both nits are addressed; the fix holds; nothing outside the findings' scope is
changed and no arithmetic moves. Two new Minor findings (N1, N2) and three nits, none needing a round of their own.

## 1. Each finding

| finding | verdict | where | what I checked |
| --- | --- | --- | --- |
| **I-1** (Important) the kept-run command and mode (ii) | **addressed** | `test/test_air_open_sides.cu:15-17` (header: a kept run must have been made with `AIR_DEBUG_LOG=1`), `:106-109` (the message before `Check`'s assert), `:220-222` (mode (ii): `StepSizes(log).empty()` becomes the mode (iii) skip with its reason), `:230-236` (the printed command now `AIR_DEBUG_LOG=1 build/win-release-double/Release/air_run.exe ... > output/s2/teaser_box_open_sides.log`, plus the cmd.exe line) | Ran the test three ways (section 5): no kept run, a kept run whose log has no step line, a kept run whose log has too few. The second is the review's failure (a kept run made as the old text instructed): it now ends as exit 77 (ctest "Skipped") with the reason named; the third prints the frame, the line count and the cause before the assert. Mode (i) (`AERO_RUN_HEAVY=1`, the `_putenv_s` at `:190`) untouched. The order is right: the dating check (log and dump newer than `air_run.exe`) first, the empty-step check second, `Check` last. |
| **M-1** a dropped step's error words never read | **addressed** | `src/air/air_solver.cu:731-739` (`check_step_record()`: the copy, the synchronisation, `ThrowStepError`), `:741-742` (`read_step_record` calls it first), `:377` (`mRecordRead = false` at `start_step`), `:732` (set before the throw), `:960` (`if (dropped && !mRecordRead) check_step_record();`, last in `restore_snapshot`), `src/air/air_solver.h:349-359`, `:390` | See section 2. |
| **M-2** `CheckLaunch` | **addressed** | `src/air/boundaries.cu:18-24` (one `CheckCuda`), the two sites `:297`, `:324` call it | `grep CheckLaunch src app test`: only the comment at `boundaries.cu:19` remains. The one behavioural change is a `cudaDeviceSynchronize` at those two sites under `CS_SYNC_KERNELS=1` (the debug switch), which is what the review asked for. |
| **M-3** the first report's order | **addressed** | `src/air/walls.cu:573-575` | The comment says what the review asked (a band error ends the build before the crossing kernel runs on the unrefined band; with both errors the band error is reported) and agrees with `report()`'s code (`:526-554`) and the order of the calls (`:575` before `:583`). Comment only. |
| **M-4** the frame-end flush | **addressed** | `src/couple/coupled_run.cu:179-185` (`flush_air_ledger(frame)`: a try, `cs::log().error`), the sites `:240` (cfl stop), `:259` (stop), `:269` (frame end), `:274` (exit); the fatal handler's own flush `:206-211` unchanged | `grep flush_ledger` over `src app test`: the only calls outside tests are the lambda's, the handler's, and `app/air_run/main.cpp:113` (the Driver's `Output`, which has no handler to bypass and was not in the review's finding). Every frame-end, stop and exit site of `coupled_run.cu` goes through the lambda. See nit 2. |
| nit: IMPORT.md's build bullet | **addressed** | `src/cirrus/IMPORT.md:21-23` | Accurate against `src/cirrus/src/FluidEuler.h:15-20` (the five `src/air/` includes it names). No Cirrus source line changed, so no row is owed. |
| nit: `air_crosscheck.h`'s hook name | **addressed** | `src/air/air_crosscheck.h:5-6` | Says the hook is a later task's (the plan's `air::SetCrosscheck`, none yet). |

## 2. M-1 in depth (the brief's three questions)

*Does it run on every path that drops a step whose record was not read?* Yes. A step is dropped only by `restore_snapshot`
(`drop_step` has no other caller: `grep drop_step`); `restore()` and `discard()` both end there. The paths: a `discard()` in a step
(the redo, `aero_simulator.cu:417`); a `restore()` after a step that began, committed or not (a committed step's commit read the
record, `mRecordRead` is true, no second read); the `discard()` or `restore()` of a failed `begin_step` (`mRecordRead` was cleared at
`start_step`, the record holds the failed step's words: read). A `restore()` with no step begun since the snapshot (`dropped` false)
reads nothing, as it should. A throw from `RestoreFluidSnapshot` leaves things as before the fix (nothing read).

*Can it throw twice?* No. `mRecordRead` is set before the copy and before `ThrowStepError`, so a commit whose read threw leaves its
step in progress with the flag set, and the `discard()` that follows does not read or throw the same error again (`:960`). After a
late read that threw, the solver is restored (`mInStep` false, `begin_steps` 0, `mStepEnd` dropped): a second `discard()` throws the
call-order `logic_error`, a `restore()` has `dropped` false. After any `restore_snapshot` that dropped, the flag is true until the
next `start_step`.

*Can it throw in a destructor or a capture?* No. `check_step_record` is called from `read_step_record` (both commits) and
`restore_snapshot` (the public `restore`, `discard`) only; `~AirSolver`, the `OnFailure` guard and the ledger writer do not call it.
No capture exists yet; the copy plus `cudaStreamSynchronize` is illegal inside one, and `restore` is not a captured call (a note for
Task 7: keep it so).

The read-last placement (the review proposed the top) is a deliberate and sound choice: a throw from the top would leave a
half-restored solver, from the end it leaves a restored one. It costs N1.

`test_couple_redo` (i) runs the real facade through discards on the real air; it passed, so the late read does not fire on a clean
step. The error path of the late read has no test (the report says so; the review did not ask for one).

## 3. Scope and arithmetic

`git show 6de2e1a --stat`: 8 files, all named by the report. The diff touches no kernel, no reduction, no launch configuration and no
data path: M-1 adds a read of the record at a restore, M-2 a debug-only synchronisation, M-3 a comment, M-4 a try around host I/O,
I-1 and the nits text and a test's skip logic. Nothing under `output/` or `build/` in the commit; the trailer
`Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` is on it. The binaries (`air.lib` 16:48:10, `aero_run.exe` 16:48:43,
`air_run.exe` 16:48:23) are newer than every source the commit changed (last edit 16:26:17).

## 4. New findings

1. **Minor (N1).** `src/air/air_solver.cu:960` against `:952` (`drop_step`, whose body clears `mSheet->host_walls` at `:973`). The
   late read runs after `drop_step` has cleared the walls, so a datum-write error found at a discard is thrown as `air robin: the
   datum write: wall 7 has no wall bit or no block on the grid`, without the `(tile 48, cell 56, axis 2)` that the commit's read gives
   (`ThrowStepError`'s `wall_name`, `:68-71`, falls back to the bare number for an index past the empty vector; no undefined
   behaviour). The comment at `:956-959` ("thrown as the commit's read throws it") is true of the kind and the wall number, not of
   that one message. The other five kinds are unaffected (`wall_level` and the component index survive `drop_step`). Fix, when the
   file is next touched: take the record's copy and build the exception before `drop_step`, throw it last.
2. **Minor (N2).** `src/couple/aero_simulator.cu:417-418` and `:440-441`. Both call `air->discard(); put_back();` in one try; a
   `discard()` that now throws the deferred error (after a complete restore) skips `put_back()`, so `last_probe`, `probe_pending` and
   `carry` stay as the failed attempt left them while the air is back at its snapshot. It needs a record word set in a step that is
   dropped without reaching its commit read (a wall-check redo, or another exception first): an air already inconsistent, whose run
   ends through the handler (`coupled_run.cu:200-216`); before the fix the same error threw at the launch and `put_back()` ran. A
   library caller that goes on after the exception would see the partly rolled back run state. No change needed now; the shell's
   catch could `put_back()` whether or not the air's discard throws, when Task 16 moves the readback.

Nits (no action needed):

1. `test/test_air_open_sides.cu:233`: the printed command is POSIX-shell syntax (`VAR=1 cmd`); the line above gives cmd.exe's `set`;
   PowerShell's `$env:AIR_DEBUG_LOG = 1` is not mentioned.
2. `src/couple/coupled_run.cu:176-178`: "the run goes on" overstates it for a persistent write failure: a failed `std::ofstream` stays
   failed, so the next `ledger_row` append (`air_ledger.h:216-219`, outside the step's try) throws and leaves `run_coupled` through
   aero_run's `main`, one step later, with the log line the fix adds already written. And a failed exit flush (`:274`) now returns 0
   with the error only in the log. Both are what the review's "log and go on" gave.
3. `src/couple/coupled_run.cu:274`: the exit flush's label is `desc.simulation.frames`, not the last frame reached when `on_step` ends
   the loop early (a log label only).

## 5. What I ran

Hold protocol (`output/s7/waits.log`): `HOLD.rr5` taken 17:00:04 through the tool; no `TIMED_RUN_IN_PROGRESS`; `tasklist` without
`aero_run`, `cs_run`, `air_run` on two polls 30 s apart (17:00:08, 17:00:38); the four tests right after; released 17:01:00 (56 s).
No `HOLD.*` left, no process touched, nothing built.

```
ctest --test-dir build/win-release-double -C Release -R "test_air_step_errors|test_air_probe|test_couple_redo|test_couple_facade_smoke" --output-on-failure -j 1
1/4 Test #20: test_air_probe ...................   Passed    1.68 sec
2/4 Test #24: test_air_step_errors .............   Passed    1.78 sec
3/4 Test #35: test_couple_facade_smoke .........   Passed    6.04 sec
4/4 Test #38: test_couple_redo .................   Passed    3.80 sec
100% tests passed, 0 tests failed out of 4      Total Test time (real) =  13.31 sec
```

`test_air_open_sides` (no GPU: modes (ii) and (iii) read files only; run outside the hold), with `output/s2` created for the purpose
and removed after (it did not exist; `git status` clean):

```
no kept run:  SKIPPED, mode (iii): the kept run .../output/s2/teaser_box_open_sides.log with ... does not exist.
              Make the kept run ... with AIR_DEBUG_LOG=1 in the environment (the step lines the check reads; in cmd.exe: set AIR_DEBUG_LOG=1 first):
                AIR_DEBUG_LOG=1 build/win-release-double/Release/air_run.exe app/config/air/teaser_box_open_sides.json > output/s2/teaser_box_open_sides.log
              Test #19: test_air_open_sides ..............***Skipped
a kept run whose log has no step line (the review's failure):
              SKIPPED, mode (iii): the kept run's log .../teaser_box_open_sides.log has no "frame F dt X" line: it was made without
              AIR_DEBUG_LOG=1 in the environment (S7 P6 moved the Driver's step line to the debug level).
              Test #19: ...***Skipped
a log with two step lines:
              frame 1: 2 "frame 1 dt X" lines in .../teaser_box_open_sides.log (at least 3 expected: ...); a run made without
              AIR_DEBUG_LOG=1 in the environment prints none (S7 P6)
              Assertion failed: it != steps.end() && it->second.size() >= 3, file test/test_air_open_sides.cu, line 110
```

The heavy run itself (mode (i)) was not run (Tasks 11 and 18's gate; the brief excludes it).

**Task 5: complete.**
