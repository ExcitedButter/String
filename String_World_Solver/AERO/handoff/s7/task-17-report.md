# Task 17 report: the runner's per-step I/O (D6)

Implementer: a fresh agent (Opus), 2026-10-24, in the main checkout on `s7-perf` (`output/s7/briefs/env.md`: CUDA 13.4, VS 2026, driver
610.88, RTX 4090). Started from **3286260** (Task 16's merge beside Task 11; the commits after it, to 6a835ea, are the controller's
documents). Plan: Task 17, `doc/aero-s7-phase1-plan.md` lines 8493-8689; brief `output/s7/briefs/task-17.md`. The code, the tests and
the measurements row are **d2ed736**; this report is the commit after it. Hand-back: **DONE_WITH_CONCERNS** - every test green, the
simulation's bits unmoved, the two downloads gone; the timed window refused by the canary (section 6), and D6's time lies outside the
ledger's step clock, so no window can show it (section 6, concern 1).

## 1. The state in eight lines

- **D6 built** as the plan's Steps 1-3 write them: `sheet_record_device` (one block of 256 threads, a fixed tree) into Task 16's
  `StepReadback::sheet`, launched after the shell's commit and before the step's copies; `to_sheet_record`; `last_sheet_record()`; the
  runner's rows from it; `Ledger::append` without its flush; every CSV flushed once a frame, at both stops, at exit and in the fatal
  handler.
- **`test_couple_sheet_record: 20 steps, the largest relative difference 5.941e-15: OK`** (the bound 1e-12; speed_max and finite exact;
  the NaN case finite 0).
- **Every coupled test passes** (`ctest -R "test_couple|test_aero"`: 9 of 9, twice); **the whole set 79 of 79** (`-E test_air_open_sides
  -j 1`: 78 passed and `test_air_robin_device` "Not Run" because another build relinked its binary at 04:20 while the set ran; run
  again alone: passed); **485 of 485** (twice).
- **The bits:** V4 σ_s 55 k8, 3 frames, s7 and legacy: 4 of 4 surfaces, 0 stats cells, every non-timing ledger column equal; `sheet.csv`
  within 4.7e-15 / 5.1e-15 of the host record (step, t, h, speed_max, finite exact); **the CSVs complete** after the runs (ledger 30 /
  309 rows, stats 30 / 309, sheet 31 / 310).
- **The counts** (2 frames of E4, the same 78 steps, against the start tree's own counting run): **syncs 243.01 -> 241.01 a step (-2.00,
  the two downloads)**, launches 2,128.69 -> 2,129.69 (+1, the record's kernel), graph launches 29.63, allocations 0.09.
- **The time** (untimed, indicative): the runner's time outside the step 0.17-0.20 -> 0.05-0.08 ms a step (**about -0.12 ms**), not the
  plan's 1-2 ms [E]; the ledger's `total_ms` does not contain it.
- **The window `p1/t17/e4_40f`: pending** (section 6) on the frozen `aero_run_t17.exe`.
- **Folded** (Task 16's review): M-2 `test_couple_sweeps` (p); M-3 `test_couple_redo` (k); M-4 three dead accessors removed (section 4).

## 2. What was built, step by step

**Step 1, the test** `test/test_couple_sheet_record.cu`: the plan's code, with `<algorithm>`,
`<string>`, `<vector>` and `core/device_buffer.cuh` added to its includes (`std::max({...})`, `cs::DeviceArray`). The red compile was
not run on its own: the code of Steps 1-3 was written before the first build (the controller's clean rebuild of the main checkout was
running; nothing of mine could build before it ended).

**Step 2, the device record** `src/couple/sheet_record_device.cuh/.cu`: the plan's kernel and `to_sheet_record` verbatim (the block size
a named constant). `AeroSimulator`: `last_sheet_record()` returns `Impl::last_sheet`, set after the step's one synchronisation to
`to_sheet_record(h_step->sheet)`; the launch is `sheet_record_device(stepper->device_x_prev(), stepper->device_v(),
stepper->device_mass(), nf, &d_end->sheet)` after D4's reduction (the step's last kernel) and before the two copies - `k_finish` ran in
`commit_enqueue` on the same stream, so `device_x_prev()` and `device_v()` hold x^{n+1}, v^{n+1}. The reference algebra
(`set_reference_algebra(true)`) forms the record on the host after its `stepper->commit()` from `positions()`/`velocities()`, 83a5db6's
runner's statements (Ruling 1). `ledger_flush()` existed (Task 5); its comment now names the runner's flushes.

**Step 3, the runner** (`coupled_run.cu`): a lambda `flush_csvs(frame)` - `stats.flush(); sheet.flush(); sim.ledger_flush();` and Task
5's guarded `flush_air_ledger(frame)` - at the frame's end (after the frame's log line, where the air ledger's flush was), at the CFL
stop (where `sim.ledger_flush()` and the air's flush were), at the stop-speed stop, after the frame loop, and in the fatal handler
before spdlog's flush and the `_Exit` or rethrow (replacing its air-only flush). The per-step `stats.flush()` and `sheet.flush()` are
gone; the step's sheet row is `sim.last_sheet_record()`; `sheet_state` serves the initial row only (Ruling 2); the air ledger's row
append stays per step (Task 5's buffered writer). `ledger.cu`: `Ledger::append` writes the row without flushing; `ledger.h`'s comment
says when it is written out.

**Step 4, build and test** (section 5). **Step 5, the measurement** (section 6). **Step 6, the commit**: d2ed736, by name, the plan's
subject, a body line naming the folds, the trailer.

## 3. Deviations from the plan's text, each with its reason

1. **Files beyond the plan's list:** `test/test_couple_sweeps.cu` (the ledger flushed before (a')'s mid-run read of the CSV, which
   `Ledger::append` no longer flushes; and the folds below), `test/test_couple_redo.cu`, `src/couple/wall_ops.h/.cu`,
   `src/core/device_arena.cuh/.cu` (the folds). `src/core` is outside `src/couple`: the 485-file check ran (485 of 485, twice).
2. **The test's includes** (Step 1): four added (above); the code as written.
3. **Line numbers** moved since 83a5db6 (`coupled_run.cu:171-179` is `:216-226` at 3286260, the flushes `:229`, `:245`, the stops
   `:249-250`, `:269`, the frame's end `:279`, the exit `:284`; `ledger.h:101` is `:139`); the steps applied by meaning.
4. **No red compile on its own** (Step 1's "Expected: FAIL"): see Step 1 above.
5. **The fatal handler's air-flush failure line** now reads "frame N: the air ledger's flush failed: ..." (the shared lambda's), where it
   read "the air ledger's flush failed: ..." (Ruling 4).

## 4. Folded from Task 16's review (separate hunks)

- **M-2, D5's tree beyond 256 walls:** `test_couple_sweeps` (p) - `launch_ledger_sums` on random walls (a tenth of the taus below
  tau_min, random has_m_a, unit normals, signed impulses) at n = 257, 3,600 and 12,000 (1 to 47 terms a thread) against the reference
  algebra's sequential loop (run_step_reference's statements, copied): m_a_trace and bound_mass within 1e-12 of themselves, J_norm and
  tan within 1e-12 of J_norm, the counts copied, a second launch bit for bit. Measured: at most 3.4e-15 (m_a_trace), 3.3e-15
  (bound_mass), 3.5e-15 (J_norm), 7.8e-15 (tan, of J_norm).
- **M-3, the deferred refusals and Task 5's N2:** `test_couple_redo` (k), through `RefusingAir`, a forwarding `AirModel` over a MockAir
  whose `walls()` reports one wall changed (Ruling 7). A wall on a triangle outside the sheet: the device algebra throws
  `WallOps::build: wall 3 crosses triangle 12, not one of the sheet's 12` at the step's end with the stepper at t^n + h (after the
  shell's commit, Task 16's ruling 7) and no ledger row; the reference algebra the same message at its build, the stepper at t^n. A
  wall of area 0: `wall_sheet_mass: wall 3 has m_f = 0.000000 (area 0.000000, tau -0.363491)`, the same two ways. A discard that throws
  after its restore: in the exception's catch (the mock's Robin solve failing at sweep 1, with a snapshot) the Robin solve's error is
  rethrown and the step taken again probes again (2 probe calls); in the redo loop ((a)'s first step) the discard's error is rethrown,
  and the step taken again has 4 attempts, each probing, its h, mu, J^0, wall checks, m_a and J_c bit for bit a clean run's.
- **M-4, dead code:** `WallOps::wall_triangle_bound()`, `WallOps::d_wall_triangle_index()` and `cs::DeviceCache::cached_bytes()`
  removed (no caller in src, app or test; `air::DeviceArena::cached_bytes`, a different class, stays: `test_air_arena` reads it).
  `SweepReadback::robin.solve` kept (Ruling 8).

## 5. Build and tests

The controller's clean rebuild of 3286260 ended at 04:00:48 and its verification at 04:05:37; its `aero_run.exe` frozen as
`aero_run_t17base.exe` (SHA-256 `f277ff8d130d064a1c3c71edd29565534fe45976bac2b58dfcc97588ad0a9ab6`) before my first build. Builds of the
whole tree (`-m:12`, no marker standing): 04:11-04:13 (exit 1: `test_couple_sweeps` (p)'s vectors parsed as functions, the most vexing
parse), 04:14 (exit 0); after the header edits the includers were touched (Concern 3: the first touch list missed 6 of them) and the tree
rebuilt 04:26-04:28 (exit 0; aero_run, cs_run and three coupled tests relinked). No warning at a line of this task.
`CMAKE_CUDA_ARCHITECTURES:STRING=89`. Every binary started once before use (no 126).

GPU rounds under `HOLD.t17`, each after two looks 30 s apart without a simulation process or the marker, released right after:
04:14:51-04:23:00, 04:25:06-04:25:46, 04:28:34-04:30:40. No edit or build under a hold.

```
test_couple_sheet_record: 20 steps, the largest relative difference 5.941e-15: OK
(o) sheet_mass: 20 steps (1 probe steps), the device algebra bit for bit the reference's (sums within 1e-12 of J_norm); the sheet record within 4.55e-16 of the host's, speed_max and finite exact
(o) contact_aware: 20 steps (2 probe steps), the device algebra bit for bit the reference's (sums within 1e-12 of J_norm); the sheet record within 3.91e-16 of the host's, speed_max and finite exact
(p) n =   257 walls (1 to 2 a thread): m_a_trace 3.93e-16, bound_mass 0.00e+00 relative; J_norm 1.98e-16, tan 6.35e-15 of J_norm
(p) n =  3600 walls (14 to 15 a thread): m_a_trace 3.42e-15, bound_mass 6.09e-16 relative; J_norm 1.92e-15, tan 2.40e-15 of J_norm
(p) n = 12000 walls (46 to 47 a thread): m_a_trace 2.59e-15, bound_mass 3.28e-15 relative; J_norm 3.47e-15, tan 7.81e-15 of J_norm
test_couple_sweeps: PASS
(k) a wall outside the sheet: the device algebra throws at the step's end, after the shell's commit (t = 5.0e-04 s), the reference algebra at its build (t = 0), the same message: "WallOps::build: wall 3 crosses triangle 12, not one of the sheet's 12"
(k) a wall of m_f 0: the device algebra throws at the step's end, after the shell's commit (t = 5.0e-04 s), the reference algebra at its build (t = 0), the same message: "wall_sheet_mass: wall 3 has m_f = 0.000000 (area 0.000000, tau -0.363491)"
(k) a discard that throws after its restore, in the exception's catch: the Robin solve's error rethrown, the run state put back (the step taken again probes again: 2 probe calls)
(k) a discard that throws after its restore, in the redo loop: its error rethrown, the run state put back (the step taken again: 4 attempts, each probing, bit for bit a clean run's)
test_couple_redo: PASS
ctest -R "test_couple|test_aero":  100% tests passed, 0 tests failed out of 9      (04:15:59, and again 04:29:10 after the relink)
ctest -E test_air_open_sides -j 1: 99% tests passed, 1 tests failed out of 79     (04:16:13-04:21:43; the one: test_air_robin_device "Not Run")
ctest -R test_air_robin_device:    100% tests passed, 0 tests failed out of 1      (04:25:36)
aero_s7.py uncoupled --tag p1/t17:  TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells differ   (twice)
```

`test_air_robin_device`'s binary carries the time 04:20:28 - written during my set by a build that was not mine (the controller's
verification had found it blocked, exit 126, at 04:01); ctest found no runnable file at that moment ("[unknown error]"). Run alone
after: passed. So the set is 79 of 79 on this tree.

**V4 σ_s 55 k8, 3 frames** (this tree's `aero_run.exe`, under the hold, after the final relink; `output/s7/p1/t17/v4_55_k8_s7`, `_legacy`):

```
s7 against p1/m5_review/v4_55_k8 (the controller's run of 3286260): surfaces 4 of 4 identical, stats.csv 0 cells; ledger 30 and 30 rows,
  no non-timing column differs; sheet.csv 31 rows, the centre and velocity within 4.663e-15 relative to the row's largest component,
  step, t, h, speed_max, finite exact; complete: ledger 30, stats 30, sheet 31 rows
legacy against p1/t16/v4_55_k8_legacy: 4 of 4, 0 cells; ledger 309 rows, none differs; sheet.csv within 5.107e-15; complete: 309, 309, 310
```

## 6. The measurement

**Counts** (untimed, 2 frames of `launch_e4.json`, 78 steps, the mean a step from the 10th): `p1/t17/e4_2f_counts` (`aero_run_t17.exe`,
the final link) against `p1/t17/e4_2f_counts_base` (`aero_run_t17base.exe`, 3286260), the same work (3,528.28 walls, 3.59 sweeps, 22.94
Newton steps, 25.29 Poisson iterations a Robin solve):

| | before | after | change |
| --- | ---: | ---: | ---: |
| api_syncs | 243.01 | 241.01 | -2.00 |
| api_launches | 2,128.69 | 2,129.69 | +1.00 |
| api_graph_launches | 29.63 | 29.63 | 0 |
| api_allocs | 0.09 | 0.09 | 0 |
| the runner's time outside the step, ms a step (frame 1, frame 2) | 0.200, 0.169 | 0.082, 0.048 | about -0.12 |
| `total_ms` a step (the ledger, untimed) | 244.18 | 243.92 | -0.26 (noise: an earlier link of the same code read 242.50) |

The base's counts equal Task 16's `p1/t16/e4_2f_counts` to the hundredth (Task 11's merge added no call). "Outside the step" is each
frame's wall clock (the runner's frame line) less the sum of its steps' `total_ms`: the runner's rows, its two downloads and host loop,
its flushes and its frame log, which `AeroSimulator::step`'s clock does not contain.

**The window** `p1/t17/e4_40f` (`run3.py`: `tool/aero_s7.py` unmodified, its `CANARY_TRIES` 3; the frozen runner
`build/win-release-double/Release/aero_run_t17.exe`, d2ed736's code, SHA-256 `e944b4e0ebb1d90c2e744eb672d9dd3a0b80675268d23808b943a904735d9fa1`):
**refused three times**: the canary before it read the launch round trip 5.6 µs (04:32:54), 5.7 (04:34:56) and 5.6 (04:36:58) against
the idle 7.7 (-27 %, outside the canary's 5 % band on the fast side: the regime Task 11 met at 03:39-03:43), the owner's desktop up
(Parsec, Wallpaper Engine); exit 6, nothing launched. Its time cells in §2.2 are "window pending"; for the night queue:
`uv run --frozen --project tool/plane python tool/aero_s7.py run p1/t17/e4_40f --scene app/config/aero/launch_e4.json --frames 40
--binary build/win-release-double/Release/aero_run_t17.exe`, then `aero_s7.py items --task 17 --run p1/t17/e4_40f --counts
p1/t17/e4_2f_counts --before p1/t16/e4_40f` (Ruling 10). The two runners stay in `build/win-release-double/Release/` (each ran its counting
run, exit 0).

## 7. Rulings (what - why - cost if wrong)

1. Ruling: under the reference algebra (`set_reference_algebra(true)`, test-only) `last_sheet_record()` is the host record of the
   downloaded state, 83a5db6's runner's statements, after the shell's commit - why: P-R11's reference path is 83a5db6's host statements,
   and it gives `test_couple_sweeps` (o) the host record of the same states in one process - cost if wrong: two downloads a step on a
   path no run takes.
2. Ruling: the initial row (step -1) keeps the host record (`sheet_state`) - why: the plan's Step 3; once a run - cost if wrong: none.
3. Ruling: the record's kernel runs at every step of the device path, n_free 0 included (the empty record, m_sum 0 and finite 1, as
   `sheet_record` of no vertex), after D4's reduction and before the step's copies - why: Task 16's site (after the shell's commit,
   before the copies); it reads only `k_finish`'s x^{n+1}, v^{n+1} on the same stream - cost if wrong: none.
4. Ruling: one lambda `flush_csvs` (stats.csv, sheet.csv, the coupled ledger, the air ledger's guarded flush) serves the frame's end, the
   two stops, the exit and the fatal handler - why: one list of the four files, so that no path forgets one; `CsvWriter::flush` does
   not throw, the air's flush keeps Task 5's try - cost if wrong: the fatal handler's air-flush failure line names the frame.
5. Ruling: `test_couple_sweeps` (a') flushes the ledger before it reads the CSV mid-run - why: `Ledger::append` no longer flushes - cost
   if wrong: one line in a test outside the plan's list.
6. Ruling: M-2 is a direct test of `launch_ledger_sums`, `test_couple_sweeps` (p) - why: the review's second option; independent of the
   mock's 10 walls and of E4's float atomics - cost if wrong: none.
7. Ruling: M-3 goes through a forwarding `AirModel` in the test (`RefusingAir`), with the beta rule "sum" over a diagonal mock - why:
   MockAir validates its walls at construction and its Robin solve refuses beta 0, so a refused wall under the sheet-mass rule would stop
   the step at the mock's own check before the deferred throw; MockAir stays as it is (no test-only option in `src`) - cost if wrong:
   the wrapper follows `AirModel`'s interface (a new pure virtual breaks its compile, visibly).
8. Ruling: M-4 removes the three accessors and keeps `SweepReadback::robin.solve` - why: the three have no caller; `robin.solve` is part
   of `RobinSweepWords`, `air_model.h`'s mirror of the air's words, copied as one struct with `nu_bad` - cost if wrong: 16 bytes a sweep
   copied unread.
9. Ruling: the counts' before is this task's own counting run of the start tree (3286260's clean build, frozen before my first build) -
   why: like for like on this machine state (Task 16's ruling 16); `p1/t16/e4_2f_counts` is 53af117 without Task 11 - cost if wrong:
   none (they agree to the hundredth).
10. Ruling: the window's `--before` is `p1/t16/e4_40f` (queue 8 makes it), and no window of the start tree is run - why: the brief
    names it; D6's time lies outside `total_ms`, so a like-for-like window would compare two clocks that both leave it out, and the
    night queue's capacity is better spent on the pending windows - cost if wrong: one more 10-minute window for the queue.
11. Ruling: D6's time is measured as the runner's time outside the step (the frame's wall clock less its steps' `total_ms`) on the
    counting runs - why: the ledger cannot show it; the frame line is the runner's own clock around the same work - cost if wrong: an
    untimed figure (indicative, under CUPTI's counting) stands where a protocol figure would; Task 19's cost table can take the window's
    wall time per frame instead.

## 8. The hold protocol

`HOLD.t17` three times for GPU work only (above), each taken after `HOLD.ctl` and `HOLD.r11` had gone, with two looks 30 s apart
without an `aero_run`/`cs_run`/`air_run` process or the marker; released right after. The counting runs ran without a hold of mine
through `tool/aero_s7.py run --untimed` (its own start condition), the window through `run3.py` after every hold of mine was released.
No build while the marker stood. Not mine and not touched: queue 6's waiter (`p1/t9/e4_40f`), queues 7-9, the reviewers' worktrees.

## 9. Concerns

1. **D6's gain cannot appear in a window's "ms a step".** The ledger's `total_ms` is the step's own clock; the runner's I/O comes after
   it. The gain measured outside the step is about 0.12 ms a step on this machine, not the plan's 1-2 ms [E] (two 200 KB downloads are
   tens of µs over PCIe 4; the three per-step flushes were small writes). §2.2's "ms a step" of Tasks 16 and 17 will not differ by D6;
   Task 19's cost table should read the run's wall time per step (or the frame lines) where it wants the runner's I/O counted.
2. **`sheet.csv` is no longer byte for byte an earlier tree's** past its initial row: the device sum's order (D6's 1e-12; measured
   4.7e-15 to 5.9e-15). The controller's verification scripts compare `sheet.csv` with `==` (`verify_main.sh`: "sheet.csv identical")
   - across d2ed736 they must take D6's tolerance (or compare this tree's runs among themselves, which are deterministic: one block, a
   fixed tree). Task 18's comparisons of `sheet.csv` against 83a5db6's references (the glide's trajectory: `compare_glide.py`'s
   tolerances) are unaffected at that level.
3. **The first touch list was written with CRLF line ends** (a Python `print` on Windows), so `xargs touch` created 23 empty files whose
   names end in U+F00D instead of touching the includers; found at the next `git status`, removed (empty, mine), and the includers that
   the first build had not recompiled (`test_couple_operators.cu`, `test_couple_oracles.cu`, `test_couple_scalar.cu`; MSBuild's own
   tracking had recompiled the rest) touched with the two `main.cpp` and rebuilt, their tests run again (9 of 9, 485 of 485, V4 as above),
   the counting run and the frozen runner taken from that link. The header edits changed no layout (a forward declaration, a
   non-virtual member, comments, and three removed non-virtual members of pimpl classes), so the stale objects could not have
   misbehaved; the rounds after the rebuild confirm.
4. **Another build in the main checkout during my test set** relinked `test_air_robin_device.exe` at 04:20 (section 5). My edits were in
   the tree from 04:05 on: a build of `aero_couple` or of a coupled test by anyone else after then compiled this task's code.
5. **The window is pending** (section 6): the canary's launch round trip reads 5.5-5.8 µs against the idle 7.7 (the faster regime Task
   11 met), with the owner's desktop up (Parsec, Wallpaper Engine); queue 6's own waiter is refused the same way.

## 10. Fix round 1 (the review's I-1 and Minors, `handoff/s7/task-17-review.md`)

**I-1, the torn last row.** With the per-step flush gone a run killed between two frame flushes left part of a row in the file (the
review's kill of the legacy V4 run: 206 flushed rows, 8 spilled ones and half a row in `ledger.csv`), and `aero_s7.py`'s reader
refused the file. Fixed in both writers:

- `cs::CsvWriter` (`src/io/mesh_io.h/.cpp`): `row()` appends the line to the writer's own buffer (`pending_`); `flush()` hands the
  pending lines to the stream in one write and flushes it; the stream has no buffer of its own (`pubsetbuf(nullptr, 0)` after the open,
  which the MSVC runtime takes), so the file changes only inside `flush()`, the destructor's or a re-open's; a failed write is reported
  by the next `row()` (as before, a `std::runtime_error`), and `flush()` still does not throw (the fatal handlers call it). The bytes are
  the same (text mode, the same lines): this tree's V4 s7 run (`p1/t17f1/v4_55_k8_s7`) has `sheet.csv` byte for byte Task 17's
  (`p1/t17/v4_55_k8_s7`), the surfaces 4 of 4, 0 stats cells, every non-timing ledger column; cs_run, which flushes every step, gives
  485 of 485.
- `air::LedgerWriter` (`src/air/air_ledger.h`, Task 5's): the same - the header lines and the rows go to `mPending`, written out by
  `flush()`, `close()` and the destructor in one unbuffered write; `append()` reports a failed earlier write, `flush()` throws on one
  (as before; the runner's flush is in Task 5's try). Its bytes are still `AppendLedgerRow`'s (test (c)).
- `tool/aero_s7.py`'s `read_csv`: a file whose last line has no newline (a kill inside a flush, or a CSV of an earlier tree) is read
  without that line, with the warning `aero_s7: <path>: the last row is cut short (N bytes without a newline): dropped`; the review's
  torn file now reads as 214 whole rows (16 bytes dropped). pytest `test_read_csv_drops_a_last_row_cut_short`; `test_aero_s7.py` 43 of 43.
- **The property's tests** (nothing killed): `test_mesh_io`'s "csv crash" - 5 rows of the ledger's 63 columns written and flushed, 40
  more (1,218 B each, 49 KB) written, then the file read while they are still the writer's (a killed process never runs the
  destructor): the header and 5 whole rows, ending in a newline; the flush after it: 45 whole rows (`crash image: 5 whole rows after 40
  unflushed ones of 1218 bytes each; 45 after the flush`). `test_air_step_errors` (c'): 3 rows appended and flushed, 40 more (4.8 KB, past
  the 4 KB stream buffer that spilled before), the file read: byte for byte `AppendLedgerRow`'s file after 3 rows; the flush: its 43
  (`(c') the crash image: the header and 3 whole rows (1231 bytes) after 40 unflushed rows; the flush: all 43, 6024 bytes`).

**The Minors, each in its own hunk:** M-1 the stale comments (`step_readback.h`'s `SheetRecordDevice` and `StepReadback`, `mesh_io.h`'s
"once per step so a crash loses at most one row", `device_arena.cu`'s blank line) and the exit flush's label (`frames_done`, the last
frame ended, after an `on_step` break); M-2 the measurements document's row and paragraph: the three per-row flushes cost about 5 µs a
step here (the review's measure), the removed work is the two downloads with their Eigen conversion and the host loop, the record's
kernel 26.0 µs a step inside the step on E4 (70.6 µs at 8,401 vertices, 162 µs at 20,011), **D6's net about -0.09 ms a step** (this
report's sections 1, 6 and concern 1 said -0.12 and blamed part of it on the flushes: read them with this correction); M-3 noted there
(the two-level tree for later phases' sheets; no change); M-4 `test_couple_sheet_record` gains the review's edge cases (n_free 0, 1, 255,
256, 257, 513, 8,401, 20,011 with 37 NaN/inf vertices past n_free; NaN and -inf in x and in v at the first, middle and last free vertex; a
speed overflow with finite components; two launches bit for bit; the empty record): `the edge cases (...): the largest relative
difference 7.388e-15`; M-5 the `robin.solve` note now at the field (`step_readback.h`).

**Build and tests.** `--clean-first` of the whole tree (05:21-05:27, exit 0; the writers' classes changed size, `AirSolver` holds a
`LedgerWriter`), no warning at a line of this round; every binary started once (exit 0 or 2, no 126). Under `HOLD.t17`
05:28:08-05:29:43 (two looks 30 s apart, no simulation process, no marker): `ctest -R "test_couple|test_aero|test_mesh_io|
test_air_step_errors"` **100% tests passed, 0 tests failed out of 11**; `test_couple_sheet_record: 20 steps, the largest relative
difference 5.941e-15: OK`; `aero_s7.py uncoupled --tag p1/t17f1` with this tree's cs_run: **TOTAL 485 reference bgeo files: 485
identical, 0 differ, 0 missing; stats.csv: 0 cells differ**; V4 as above. The fix's runner frozen as
`build/win-release-double/Release/aero_run_t17f1.exe` (SHA-256 `14803c607b4684cd2d6558099725fd520f8c953ca34b1ddeb23c20a25cc2d37e`);
`aero_run_t17.exe` (d2ed736) stays beside it: the writers' change moves nothing a window measures, so either serves queue 10's window.

Ruling: the writers buffer whole lines in a string and write them unbuffered at the flush, rather than `read_csv` alone tolerating a torn
tail - why: the controller asked both; the file then never holds part of a row whatever reads it (the viewer, a reviewer's script) -
cost if wrong: a crash inside a flush (a few µs a frame) or a power loss can still cut the last line, which `read_csv` drops.
Ruling: `read_csv` drops a last line by its missing newline, not by its field count - why: a row cut inside its last field has the
header's field count and a wrong last value; every line the writers write ends in a newline - cost if wrong: none found.
