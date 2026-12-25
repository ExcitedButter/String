# Task 13 re-review: fix round 1 (S7 phase 1)

Re-reviewer: a fresh reviewer (Sonnet 5.5), 2026-10-22, worktree `.worktrees/s7-shell` (branch `s7-shell`, HEAD 0e0d5ce; the fix is cfac051 on the
review commit 8889147). Read in full: the brief (`output/s7/briefs/rereview-13.md`), `env.md`, the review (`task-13-review.md`), the fix
commit's whole diff (15 files, +190 -57), the report's "Fix round 1" section, and the touched code as it stands (`contact_system.cu` 1105-1240,
1480-1500, 1676-1700; `stepper.cu` 660-735; the whole `test_debug_sweep_async.cu`).

**Verdict: Task 13: complete.** 1 Important and 6 Minor of the review: all seven addressed, the fix holds; no new finding above nit.

## What I verified by running

HOLD.rr13 19:48:08 - 19:49:16 (taken through `aero_s7.py hold rr13`; no `aero_run.exe`/`cs_run.exe`/`air_run` process on two polls 30 s apart, no
`TIMED_RUN_IN_PROGRESS`, no other hold). The binaries are cfac051's: the working tree is clean; the newest source of the fix (`test_debug_sweep_async.cu`,
19:14:36) is older than `test_debug_sweep_async.exe` (19:34:45) and `test_stepper_solve_commit.exe` (19:34:54). Each binary was started once first, directly
(exit 0 both; `test_debug_sweep_async: OK`, `test_stepper_solve_commit: OK`).

- `ctest --test-dir .../s7-shell/build/win-release-double -C Release -R "test_debug_sweep_async|test_stepper_solve_commit" --output-on-failure -j 1`:
  `1/2 Test #43: test_debug_sweep_async ... Passed 1.35 sec`, `2/2 Test #68: test_stepper_solve_commit ... Passed 0.86 sec`,
  `100% tests passed, 0 tests failed out of 2`.
- The test's own lines (first launch): `[error] frame 40 (step 40): 3 pairs violate the minimum separation`; `(b) injected: step 40 logged, max_penetration
  1.000000e-04`; `(a) CCD calls: 246 on the status path (S5) and 0 per pass for the first stepper, 0 and 240 for the CS_CCD_PASS_READBACK=1 one`; `(a) 40 steps
  compared (31 with a real distance, the closest 1.000146e-03 m), the CCD's counts and the states equal the per-pass readback's`; `(d) raw capacity 40: chunks down
  to 4 (pt) and 4 (ee) query objects against 16 and 36 at the default capacity; 20 steps: ...`; `(d) the status path: 120 CCD calls, 2 passes overflowed and
  redone; the per-pass stepper: 120 CCD calls per pass`; `(e) CS_CCD_PASS_READBACK=0, raw capacity 1: contact: a single query object produced more than 1
  broad-phase candidates` and the same for `=1`. The 246 and 240 are 41 and 40 steps of 6.0 CCD calls (the stepper ran the 41st step for (b)).
- `uv run --frozen --project tool/plane python -m pytest tool/plane -q -p no:cacheprovider -k "check_teaser or aero_v6 or check_throw or check_tools"`:
  `60 passed, 517 deselected in 1.75s`. The four reader tests by name (`-k "sweep_frames or log_violations or read_log"`): `5 passed, 572 deselected`.
  The relax_plane regeneration test was not run (by design, out of scope).
- The four regexes against old and new lines (a scratch script, same pattern as the four files): the old `frame (\d+): (\d+) pairs ...` matches
  `frame 40: 3 pairs ...` and not `frame 40 (step 40): 3 pairs ...` (the review's failure); the new `frame (\d+)(?: \(step \d+\))?: (\d+) pairs ...` matches both
  with groups `('40', '3')` and matches neither `frame 4 (step 4): outer` nor a line without the colon.
- The measurements paragraph's numbers recomputed from `output/s7/p1/{t12,t13}/e4_40f/ledger.csv` (all 1,560 steps): `total_ms` 402.76 -> 404.94, `shell_ms`
  191.66 -> 191.08 (-0.3 %), `shell_newton` 28.558 -> 28.593, `air_ms` +1.0 %, `robin_ms` +1.6 %: the paragraph's 404.9/402.8, 191.1/191.7, 28.59/28.56, +1.0 %, +1.6 %
  all reproduce, and the steps-after-the-10th statistic (403.32/405.56, 192.17/191.60) is the one the Task 12 paragraph and the report's table quote.
- `git diff --check cfac051^ cfac051` clean.

## Per finding

| # | Finding | Verdict | Where | Note |
| --- | --- | --- | --- | --- |
| I-1 | the four readers no longer match the violation line | **addressed** | `tool/plane/check_teaser.py:250`, `tool/aero_v6.py:265`, `tool/plane/check_throw.py:277`, `tool/plane/relax_plane.py:277` | All four patterns are `frame (\d+)(?: \(step \d+\))?: (\d+) pairs violate the minimum separation`, keeping N (the `frame` number) as the key; `check_throw` still maps to N + 1, `aero_v6.read_log` still returns `(N, K)`. Each reader has a test with the new line: `test_check_teaser.py:180` (`{40: 3, 1234: 2}`, new and old in one log), `test_check_tools.py:157-160` (check_throw; `{8: 3, 1: 10}`), `test_relax_plane.py:115` (`{3: 2, 9: 5}`), and a new `test_aero_v6.py:19` (`[(12, 4), (40, 3)]`, the frame lines beside, a missing log); all in the 60 passed. The docs name the new form: `doc/aero-s4-teaser.md:1298-1301`, `tool/aero_v6.py:38-39`, the four docstrings. `aero_s7.py:492` and `run_guard.py:40` test the substring and need nothing. No other reader of the line exists under `tool/`, `src/`, `test/`, `app/` (grep). |
| M-2 | the lost chunk doubling documented | **addressed** | `src/contact/contact_system.cu:1686-1691` (above `debug_sweep_async`), `src/contact/contact_system.cuh:160-162` | Both say the production sweep no longer feeds the CCD's chunk, that it acts only after an overflow (never in the 485 scenes, the coupled scenes or the glide), that the chunk then recovers by the CCD's own doubling, that the hit set, the candidates and the states do not depend on the chunking (test (d)) and only `hits` may differ. All of it agrees with what (d) asserts (states, candidates, kept, removed, `max_penetration` equal on three steppers; `hits` not compared with the full one). |
| M-3 | the three test cases | **addressed** | `test/test_debug_sweep_async.cu:70,86,102-112,152-157,159-171`; `contact_system.cu:1125-1127,1223,1492-1494,1820-1824`, `contact_system.cuh:171-178` | (i) The path taken: `ContactSystem::debug_ccd_paths` counts, in `candidates_and_hits`, each CCD call by the branch it takes (`++ccd_per_pass_path_` in the `pass_readback_` branch, `++ccd_status_path_` in the other) and the status path's overflowed passes in `finish_pass`'s rare branch. (a) asserts `sp > 0 && pp == 0 && ov == 0` for the first stepper and `sq == 0 && pq > 0` for the `CS_CCD_PASS_READBACK=1` one (246/0 and 0/240 in the run); (d) asserts `sp > 0 && pp == 0 && ov > 0` for `a` (2 passes overflowed and redone) and `sp == 0 && pp > 0` for `b`. A regression in the constructor's `getenv` would now fail (a) (`sq == 0` or `pq > 0`). (ii) A finite distance: `finite` counts the steps with `max_penetration > -1e29`, asserted `> 0` and printed (31 of 40, the closest 1.000146e-03 m; those are the 31 steps the review found real in `stats.csv`). (iii) The single-query-object throw: case (e), `debug_set_raw_capacity(1)` on both paths, asserts the message `contact: a single query object produced more than 1 broad-phase candidates` (both printed). The counters are host `long long` increments outside any arithmetic. |
| M-4 | the sweep's dependency recorded, the remaining `prepare_other` named | **addressed** | `contact_system.cu:1679-1685`; `doc/aero-s7-measurements.md:375-377` | The comment names the two assumptions (`last_pt_ranges_` fit the buffer; `box_v` and `tri_tree` unchanged since the CCD that produced them, their writers `update_boxes`/`build_trees` called from `begin_step` and `ccd_and_update` only) and what breaks (`k_dcd_pt` clamps at the capacity and misses pairs silently); the paragraph says the call stays "as the plan writes it" and that reusing the CCD's order would save its two synchronisations a step, "a further item". |
| M-5 | which statistic the paragraph quotes | **addressed** | `doc/aero-s7-measurements.md:376-380` | It now says: the ledger's means over all 1,560 steps of each window, `items`' own: 404.9 against 402.8 ms, `shell_ms` 191.1 against 191.7 (-0.3 %), 28.59 against 28.56 Newton steps; +1.0 % air and +1.6 % Robin: all reproduced above. |
| M-6 | `last_ranges_[1]` unused; `chunk_counts` / `chunk_counts_`; hooks marked | **addressed** | `contact_system.cu:1118-1121,1209-1210,1487-1491`; `contact_system.cuh:171-178` | `last_pt_ranges_` is the only kept range; `finish_pass` takes `Ranges* done = pass == 0 ? &last_pt_ranges_ : nullptr` and the ee pass passes null (`fold_round`/`sync_rounds`/`chunked_pass_sync` all test `if (done)`, so the ee path behaves as before minus the unread store); the pairs are `sync_counts_` / `pass_counts_[2]`; no `last_ranges_`/`chunk_counts` reference is left in `src` or `test` (grep). The hooks (`debug_set_raw_capacity`, `debug_chunk_lengths`, `debug_ccd_paths`) are marked "Test-only ... nothing in the solver calls them". |
| M-7 | two step numbers in one line | **addressed** | `src/solver/stepper.cu:722-729` (and `:367`), `src/solver/stepper.h:186-188,195`, `test/test_debug_sweep_async.cu:100` | The line's `(step S)` is now `steps_committed_ - 1` (computed after `++steps_committed_` at `:681`), the 0-based index of the step just committed: the coupled ledger's `step` column ("from 0, the shell's frame counter", `src/couple/ledger.h:7`) and cs_run's `stats.csv` `frame` (`stats.frame = frame` at the solve). It equals `closed`, the line's `frame` N: `frame` is advanced only by `commit()` (the one `++frame`, `stepper.cu:680`, no other write), a coupled redo runs before the commit (`aero_simulator.cu:705` returns before the commit at `:716`), so one commit per coupled step. `last_violation_step_` takes the same value (-1 stays "none": no collision with step 0); test (b) expects 40 for the 41st step and the log shows `frame 40 (step 40)`. `stepper.h` and the code comment say what S is, and that it equals F. The plan's literal text (`steps_committed_`, 41) is deviated from on purpose and the test comment says so. |

## Scope and arithmetic

The fix touches what the findings name and nothing else. The 15 files: the four readers and their four tests (one new file), two docs (`aero-s4-teaser.md`,
`aero-s7-measurements.md`), `contact_system.cu/.cuh`, `stepper.cu/.h`, `test_debug_sweep_async.cu`. Nothing under `src/cirrus/` (so no `IMPORT.md` row is due). In
`contact_system.cu` every changed line is a rename (`chunk_counts` -> `sync_counts_`, `chunk_counts_` -> `pass_counts_`, `last_ranges_[0]` -> `last_pt_ranges_`), the
`done` pointer (null for ee, which nothing read), three host counters, comments, and the one accessor; in `stepper.cu` the log call's number (`step` in place of
`steps_committed_`), the stored value and comments. No kernel, no argument of a kernel, no decision of the CCD (`fold_round`, `sync_rounds`, `finish_pass`'s
branches, the doublings, `read_status`, the sweep's launch) moved. The report says the 485 files were rerun (`p1/t13_fix1`: 485 identical, 0 differ, 0 missing, `stats.csv` 0 cells) and the
69 of 69 ctest; I did not repeat the 485 (the diff cannot move a bit, and `test_debug_sweep_async` (a) and (d), which compare states bit for bit on three steppers, pass).

## New findings

None above nit. Notes, none requiring a round:

- `tool/plane/check_teaser.py:18` and `:58` (module docstring) still quote the old line form only; the reader at `:244-250` and the doc say it reads both, and the
  old form remains true of the recorded S4/S5 logs.
- `frame N (step N)`: the two numbers are always equal now (the review's M-7 option to make the step the ledger's index); the line is R8-compliant and the reader
  keys on the first. If a future task wants the step to carry information the frame does not, the stepper's commit count is the place; not needed now.
- The first stepper of test (a) takes its CCD path from the process environment (`CS_CCD_PASS_READBACK` is read at construction, before the test's own
  `set_env`): with it exported as `1`, the new `sp > 0 && pp == 0` assertion fails (loudly, which is the purpose of M-3 (i)), with a bare assert.
- The original body of `task-13-report.md` (lines 29-81) still uses the pre-rename names (`chunk_counts_`, `last_ranges_`); the fix-round section (M-6) maps them.

Process: HOLD.rr13 taken 19:48:08, released 19:49:16.
