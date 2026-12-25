# Task 17 review: the runner's per-step I/O (D6)

Reviewer: a fresh agent (Sonnet), 2026-10-24 04:44-05:20 MDT, in `.worktrees/s7-r17` (detached at 3e4657a, configured and built there;
`CMAKE_CUDA_ARCHITECTURES:STRING=89` read from its cache). Read: the plan's Task 17 (lines 8493-8689), the spec's D6, §3.4 row D6, A14,
Tasks 5/16's records, the report, `git diff 3286260..3e4657a`, the ledger. Judged: d2ed736 (code, tests, §2.2 row) and 3e4657a (report).

**Spec: ✅**

**Quality: Approved** (one Important finding, a robustness regression the spec's stated risk does not cover; its fix is small and
should land before Task 18's long runs: see I-1)

## 1. Spec compliance, item by item

| item | verdict | where |
| --- | --- | --- |
| the sheet record computed on the device: centre and velocity sums as a fixed-order tree (strided per thread in index order, then a halving tree), no contraction | ✅ | `src/couple/sheet_record_device.cu:21-33` (per-thread partials with `__dadd_rn`/`__dmul_rn`), `:37-44` (the tree), `:45-48` (thread 0 writes); one block of `kRecordBlock = 256` (`:9`, `:55`) |
| `speed_max` and `finite` with the intrinsics the plan writes: the host's `vi[0]*vi[0] + vi[1]*vi[1] + vi[2]*vi[2]` without contraction, `std::max` as `(a < b) ? b : a`, `finite` the AND of `isfinite` over six components | ✅ | `:27` (finite), `:31-32` (speed, maximum of finite speeds; a maximum is order-free, so exact), `:40-41` (tree for the maximum and the flag) |
| filled at Task 16's launch site: after the shell's commit and the step's last kernel, before the copies, on the same stream | ✅ | `src/couple/aero_simulator.cu:1302` (`commit_enqueue`, whose `k_finish` writes x^{n+1}, v^{n+1}), `:1325-1328` (D4's reduction), `:1332` (the record kernel), `:1334-1337` (the two copies and the one synchronisation) |
| `last_sheet_record()` converts after the readback | ✅ | `:1338` (`to_sheet_record(h_step->sheet)`), `:1498` (accessor); `to_sheet_record` = `sheet_record_device.cu:59-68` (the division by `m_sum`, 0 when not > 0, as `coupled_run.cu`'s `sheet_record`) |
| the reference algebra forms the record on the host from the downloaded state (83a5db6's statements) | ✅ | `aero_simulator.cu:992-999` (test-only path; Ruling 1) |
| `Ledger::append` without its per-row flush | ✅ | `src/couple/ledger.cu:23-26`; `Ledger::flush()` `ledger.h:140` |
| the runner's flushes: every CSV (`stats.csv`, `sheet.csv`, `ledger.csv`, `air_ledger.csv`) once a frame, at the stop, at exit, in the fatal handler; none per step | ✅ | `coupled_run.cu:199-204` (`flush_csvs`; its lambda is the one list of the four files), `:226` (fatal handler, before spdlog's flush and the `_Exit`/rethrow), `:252` (CFL stop), `:271` (stop-speed / non-finite stop), `:281` (the frame's end), `:286` (exit); the per-step `stats.flush()`/`sheet.flush()` are gone (`:233`, `:248`); the initial row keeps its flush (`:163-164`) |
| the fatal handler's flush cannot throw | ✅ | `CsvWriter::flush` is `ofstream::flush` with no exception mask (`src/io/mesh_io.cpp:181-184`); the air's flush keeps Task 5's `try` (`coupled_run.cu:190-196`) |
| the simulator's accessors | ✅ | `aero_simulator.h:192-199` (`ledger_flush`, `last_sheet_record`), `.cu:1497-1498` |
| §3.4 row D6: centre and velocity within 1e-12 of the host record, `finite` and `speed_max` exact | ✅ | measured 5.941e-15 over the V4 sheet's 20 steps (`test_couple_sheet_record`), 4.55e-16 and 3.91e-16 over (o)'s two rules, 4.66e-15 (s7) and 5.11e-15 (legacy) on 31/310-row `sheet.csv` files against the start trees' |

Plan-text deviations (all reported, all accepted): block size a named constant; the test's four added includes; no separate red
compile; line numbers moved. Files beyond the plan's list (`test_couple_sweeps.cu`, `test_couple_redo.cu`, `wall_ops.h/.cu`,
`device_arena.cu/.cuh`) are the folded items' and are named in the commit body. No TU mixes a contact_solver and a Cirrus header
(`aero_simulator.cu` and `sheet_record_device.*` include `couple/` and `core/` headers and the existing `air/air_nvtx.h` only); no
committed scene or parameter changed; nothing under `output/`, `build/` or `src/cirrus/` in either commit (no IMPORT.md row due);
both commits carry the `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` trailer; **no stray empty file** (`find -size 0`
over `src`, `test`, `app`, `tool` in the worktree and the main checkout: only the tracked `tool/robot/roborender_sim/__init__.py`
and the venvs; `git status` of the 3e4657a tree is clean).

## 2. Findings

**Critical:** none.

**Important**

1. **I-1. A killed run leaves a torn last row in `ledger.csv` (and can in the others); the project's own `read_csv` then raises.**
   `cs::CsvWriter` (`src/io/mesh_io.cpp:164-184`, `mesh_io.h:27-42`) is a plain `std::ofstream`: with the per-step flush gone, its
   4 KB buffer spills at arbitrary byte offsets between the frame's flushes, so the file ends at a row boundary only after a flush.
   Shown by running: V4 σ_s 55 k8, `--profile legacy` (103 steps a frame, `output/s7/p1/t17_review/kill_legacy`), my own process (PID
   1756) stopped 2.5 s into frame 3 after frame 2's line: frames 1-2 are complete in `ledger.csv`, `stats.csv` and `sheet.csv` (206
   rows each, 207 in `sheet.csv` with the initial one), but `ledger.csv` holds eight further complete rows (the buffer's spills) and then half a row,
   `214,0.0103920000` (216 lines; the last has 2 of 63 fields, no newline). `aero_s7.read_csv` (`tool/aero_v7.py:445-459`) on that
   file: `ValueError: ... inhomogeneous shape`. Rows of `stats.csv` (340 B) and `sheet.csv` (110 B) are smaller and did not tear in this kill
   (a spill needs 4 KB unflushed); two kills of the s7 profile (10-step frames: one in frame 4, one in frame 3) left all four CSVs
   whole, because fewer than 8 ledger rows (520 B each) had accumulated; on E4's and the glide's frames of 39 or more steps every kill past the eighth step of a frame tears the
   ledger. Before D6 every row was whole at every step boundary. The spec's risk sentence ("a crash loses at most a frame of rows",
   D6) and the plan do not say a partial row can remain; the air ledger's writer (`src/air/air_ledger.h:204-243`, Task 5) is the same
   `std::ofstream` and has the same property (it ended on a newline in my kill by chance). Triggers that skip the fatal handler: a
   kill by a watchdog or the owner, Ctrl-C (`aero_run` installs no handler: no `SetConsoleCtrlHandler`, no `signal` in `app/` or
   `src/`), an OOM kill, a power loss, a reboot in the night's 10-hour gate. **Fix (either, the first is ten lines):** (a) have
   `CsvWriter` keep its rows in a `std::string` and write them only in `flush()` and the destructor (and the air ledger's writer the
   same), so a file always ends at a flushed boundary; cs_run, which flushes every step, is unchanged; (b) or make `read_csv` drop a
   last row whose field count is not the header's (with a warning), and amend the D6/A14 risk sentence to say the tail may be torn.
   Since Task 18 builds after this review's commit (ledger 04:55), the fix costs nothing in rebuilds if made now.

**Minor**

1. **M-1. Stale comments and one cosmetic.** `src/couple/step_readback.h:29` ("Task 17 fills it") and `:34` ("sheet stays zero until
   Task 17's kernel writes it") describe the state before this task; `src/io/mesh_io.h:26` ("call once per step so a crash loses at
   most one row") is true of cs_run only now; `src/core/device_arena.cu:97-98` has two blank lines where the removed accessor stood;
   `coupled_run.cu:286` flushes a second time after the last frame's own flush (harmless, the plan prescribes both) and, after an
   `on_step` break, names `desc.simulation.frames` in the air-flush failure line. Fix: edit the comments.
2. **M-2. The measurements document and the ledger name the wrong remainder of the 0.12 ms.** `doc/aero-s7-measurements.md` (Task 17's
   paragraph: "the host loop and the three per-step flushes the rest") and the ledger entry of 04:40 ("the plan's 1-2 ms was the old
   machine's per-row flush cost") are not what this machine shows: a write-and-flush of a 700 B, 420 B and 110 B row to three files on
   D: costs 6.3-6.7 µs a step against 1.2 µs buffered (3,000 steps, Python proxy for the same `WriteFile`; about 2 µs a flush), i.e.
   5 µs a step of the 120 µs. The bulk is the two downloads of all 8,401 vertices (403 KB) with their conversion to Eigen
   matrices (`Stepper::positions`/`velocities`, an element loop over 8,401 vertices each) and the host loop. The plan's 1-2 ms [E] was
   never a measurement of the old machine's flush either (nothing in the tree measures it). Fix: reword both; Task 19 reads §4.
3. **M-3. The record kernel is one block and sits on the step's critical path.** In situ on E4 (nsys, one frame, 39 launches)
   `k_sheet_record` takes 26.0 µs a step for 2,963 free vertices; alone, 70.6 µs at 8,401 and 162 µs at 20,011 (nsys on the scratch
   test below; about 8 µs per 1,000 vertices, latency-bound: 33 serial iterations a thread at n = 8,401). It follows the step's last
   kernel and precedes the readback copy, so it is inside `total_ms`: D6's net on E4 is about -0.12 ms (runner) + 0.026 ms (kernel)
   = -0.09 ms a step, 0.04 % of the step. This is the plan's design verbatim and the cost is small here; for a sheet of 20,000+
   vertices (phase 2/3 scenes) a two-level tree (e.g. 32 blocks, then one) would take it to a few µs. No change asked now; note it
   in the measurements.
4. **M-4. The committed test covers the kernel thinly.** `test/test_couple_sheet_record.cu` has one NaN, at vertex 0 of the velocity
   array (a thread-0 vertex), no +-inf, no NaN in x, no vertex past the first 256 or at the tail, no `n_free` below the block size or
   0, and no determinism check. I wrote a scratch test (not committed, not in the tree; kept at
   `C:\Users\bird_\AppData\Local\Temp\claude\d--Github-aero-solver\c1466563-ecaf-43c1-aa25-8fd328474b09\scratchpad\r17\test_couple_r17_edge.cu`)
   that runs `sheet_record_device` against `sheet_record` on synthetic arrays for n_free = 0, 1, 2, 3, 255, 256, 257, 511-513, 1000,
   8401, 20011 (37 garbage NaN/inf vertices beyond `n_free` that must not enter), NaN and -inf in x and in v at the first, middle and
   last vertex, a speed overflow with finite components, and a repeated launch bit for bit: **PASS, largest relative difference
   7.388e-15**, and memcheck, racecheck, initcheck and synccheck report 0 errors on it. So the kernel is right where the committed
   test does not look; add a trimmed version of the scratch test to `test_couple_sheet_record.cu` if the controller wants the
   guard in the tree.
5. **M-5. `SweepReadback::robin.solve` is kept (Task 16's M-4), with its reason only in the report.** `h_sweep->robin.solve` has no
   host reader (`aero_simulator.cu:1098` reads only `robin.nu_bad_wall`/`nu_bad`); `admm_device.cu:90` copies the 16 B as part of
   `RobinSweepWords`, the air's own record. Kept rightly (the struct is copied whole, the review allowed "or note them"), but the
   note belongs at the field: one comment at `step_readback.h:16`.

## 3. The folded items (Task 16's review): 3 of 3 addressed

- **M-2 (the D5 sums beyond 256 walls): addressed.** `test/test_couple_sweeps.cu` `test_ledger_sums_at_scale` (p): `launch_ledger_sums`
  on random walls (a tenth of the taus below `tau_min`, random `has_m_a`, signed impulses, unit normals) at 257, 3,600 and 12,000
  walls (1-2, 14-15 and 46-47 terms a thread) against the reference algebra's own statements (checked against
  `aero_simulator.cu:1019-1028`), `m_a_trace`, `bound_mass`, `J_norm` within 1e-12 of themselves, `tan` of `J_norm`, the counts
  copied, a second launch bit for bit. **Run by me:** `(p) n = 257: 3.93e-16, 0, 1.98e-16, 6.35e-15; n = 3600: 3.42e-15, 6.09e-16,
  1.92e-15, 2.40e-15; n = 12000: 2.59e-15, 3.28e-15, 3.47e-15, 7.81e-15`. (The comparison is against the reference algebra's
  double sequential sum; the review's other option, a `long double` sum, would separate the two orders' errors; the 1e-12 bound has
  100x margin either way.)
- **M-3 (the deferred refusals, Task 5's N2): addressed.** `test/test_couple_redo.cu` `test_deferred_refusals` (k), through
  `RefusingAir`: both refusals with 83a5db6's messages (checked against `.worktrees/base`: `wall_ops.cu:303`, `beta.cu:40`) on the
  device path (thrown at the step's end, after the shell's commit, stepper at t^n + h, no ledger row) and the reference path (at its
  build, stepper at t^n), a throwing discard in the exception's catch and in the redo loop with the run state put back (probes 2 and
  5, the redo case bit for bit a clean run's). **Run by me:** the four `(k)` lines, `test_couple_redo: PASS`.
- **M-4 (dead code): addressed.** `WallOps::wall_triangle_bound`, `WallOps::d_wall_triangle_index` (`wall_ops.h`, `wall_ops.cu`) and
  `cs::DeviceCache::cached_bytes` (`device_arena.cuh`, `.cu`) removed; no remaining caller (`grep` over `src`, `test`, `app`: only the
  air's own `DeviceArena::cached_bytes`, read by `test_air_arena`); `SweepReadback::robin.solve` kept (M-5 above: right, the note
  misplaced).

## 4. What I ran, and the hold protocol

- Configured and built in `.worktrees/s7-r17` the brief's targets (exit 0), then `test_couple_operators`, `test_couple_scalar`,
  `test_couple_step_policy` and my scratch test (CPU only). `aero_run.exe` and `cs_run.exe` without arguments: exit 2 (no 126).
- **HOLD.r17 04:48:43-05:05:03** (taken, then no `aero_run`/`cs_run`/`air_run` process or marker on two polls two minutes apart): `ctest -R "test_couple_sheet_record|test_couple_sweeps|
  test_couple_redo|test_couple_oracles|test_couple_facade_smoke|test_aero_run_options"`: **100% tests passed, 0 tests failed out of
  6**; `ctest -R "test_couple|test_aero"` (without the scratch test): **9 of 9**; the test binaries directly for the lines quoted in
  this file (`test_couple_sheet_record: 20 steps, the largest relative difference 5.941e-15: OK`, (o) 4.55e-16 and 3.91e-16, (p),
  (k)); the scratch test; compute-sanitizer memcheck/racecheck/initcheck/synccheck on the scratch test (0 errors; racecheck and
  initcheck of `test_couple_sheet_record` itself were stopped by PID as too slow, memcheck of it ran to its `OK` line without a
  summary I kept); `aero_s7.py uncoupled --tag p1/t17_review --cs-run <worktree cs_run>`: **485 reference bgeo files: 485 identical,
  0 differ, 0 missing; stats.csv: 0 cells differ**; two kills (legacy and s7 profile) of my own `aero_run` by PID (I-1).
  Deviations from `env.md`: I built three small test targets (about 1.7 min, 04:49-04:50:41) while holding, which the rule forbids
  (nothing queued waited on it), and the compute-sanitizer runs kept the hold for 12 minutes.
- **HOLD.r17 05:07:35-05:08:15** and **05:09:05-05:09:36**: nsys of the scratch test and of one E4 frame with my `aero_run` (M-3). The
  second hold's two process polls were 14 s apart, not 30; no simulation process or marker was present at either.
- Outside a hold (`aero_s7.py run --untimed`, which waits for holds and a free GPU itself): V4 σ_s 55 k8, 3 frames, this tree's
  `aero_run`: s7 twice (`p1/t17_review/v4_55_k8_a`, `_b`), legacy once (`_legacy`), and E4's two frames with `--api-counts`
  (`p1/t17_review/e4_2f_counts`).
- Not run: the timed window (pending, queue 10 on the frozen `aero_run_t17.exe`: **the time row is pending**); the whole 79-test
  ctest (the report's 79 of 79 is read, not reproduced: only the nine coupled tests and the 485-file check were); the open-sides test.

### The bits (item 2 of the brief)

```
a against b (this tree, twice, s7):   compare_run_dirs ref_files 4, identical 4, differ 0, missing 0, stats_cells_differ 0; sheet.csv TEXT IDENTICAL; ledger non-timing columns: none differ
start tree (p1/m5_review/v4_55_k8) against a:  4 of 4, 0 stats cells; ledger 30 and 30 rows, no non-timing column differs;
    sheet.csv 31 rows: header, row count, the first row (step -1) and step, t, h, speed_max, finite identical;
    centre and velocity: largest difference 4.663e-15 relative to the row's largest component (3.0e-15 of speed_max); D6's 1e-12 holds with 200x margin
p1/t16/v4_55_k8_legacy against this tree's legacy:  4 of 4, 0 stats cells; ledger 309 and 309, none differs; sheet.csv 310 rows, 5.107e-15 (3.1e-15 of speed_max)
the implementer's p1/t17/v4_55_k8_s7 against mine: sheet.csv and the rest identical (same bits on two links)
```

### The numbers (item 4 of the brief), recomputed

`p1/t17/e4_2f_counts_base` (start tree) -> `p1/t17/e4_2f_counts` -> my `p1/t17_review/e4_2f_counts` (78 steps, the mean a step from the
10th; the same 3,528.28 walls, 3.59 sweeps, 22.94 Newton steps):

| | start tree | the implementer's | mine |
| --- | ---: | ---: | ---: |
| api_syncs | 243.01 | 241.01 | 241.01 |
| api_launches | 2,128.69 | 2,129.69 | 2,129.69 |
| api_graph_launches | 29.63 | 29.63 | 29.63 |
| api_allocs | 0.09 | 0.09 | 0.09 |
| the runner's time outside the step, ms a step (frame 1, frame 2) | 0.200, 0.169 | 0.082, 0.048 | 0.085, 0.051 |
| `total_ms`, untimed, mean from the 10th | 244.18 | 243.92 | 245.38 |

The start tree's counts equal Task 16's `p1/t16/e4_2f_counts` to the hundredth (243.01 / 2,128.69, outside 0.202, 0.163), an
independent third run. Three runs of the new code agree on the outside figure to 0.004 ms. `total_ms` moves +-1.5 ms between
untimed runs of the same code: no window can resolve D6.

**Was the plan's 1-2 ms wrong, or does something remain?** Wrong on this machine, and it was an estimate [E] of items that are
cheap here: the three per-row flushes ~5 µs a step, the two downloads + conversions + host loop ~0.11 ms, the kernel adds 0.026 ms
inside the step (E4). Nothing is missing: the remaining 0.05-0.08 ms outside the step is the rows' formatting, the log call and the
frame-line bookkeeping, unchanged by D6.

## 5. Ruling proposal: the `sheet.csv` check in the verification scripts

`verify_main.sh:33-34`, `verify_merge2_v4.sh:20`, `verify_merge3.sh:34-35` and `verify_merge4.sh:34-35` compare `sheet.csv` with `==`.
Across d2ed736 that fails by construction (the device sum's order). Proposed form, for any comparison of a run of a tree before
d2ed736 with one after it (the helper I used, `cmp.py`, is at `C:\Users\bird_\AppData\Local\Temp\claude\d--Github-aero-solver\c1466563-ecaf-43c1-aa25-8fd328474b09\scratchpad\r17\cmp.py`; it calls `aero_s7.compare_run_dirs` and
prints the numbers below):

- **Exact (string equality):** the header, the row count, the whole first row (step -1, the initial state, still the host record,
  `coupled_run.cu:163`), and on every row the columns `step`, `t`, `h`, `speed_max`, `finite`.
- **Within 1e-12 of a stated scale:** the six centre and velocity columns of every row after the first: positions against the row's
  largest |component| of the reference centre, velocities against the row's `speed_max` (the mass-weighted mean of any velocity
  component is at most `speed_max`, and the device-against-host sum difference is of the order n eps times that mean). **Not a
  per-component relative:** at row 2 of the V4 run `vx_c` = 5.69e-15 and `vy_c` = 1.20e-15 are cancelling sums whose absolute
  differences (4.7e-25, 2.4e-26) are 1e-22 of `speed_max` but 8.2e-11 and 2.0e-11 of themselves; 2 of 180 components exceed a
  per-component 1e-12. Measured against the form above: 4.66e-15 and 3.0e-15 (s7), 5.11e-15 and 3.1e-15 (legacy).
- **Between two runs of a post-D6 tree (and of any later tree against it): `==` again** (one block, a fixed tree: my two s7 runs and
  the implementer's are byte for byte equal). The scripts that become comparisons against `p1/t17*` outputs keep their `==`.
- Unaffected: `aero_s7.py`'s finiteness read (`:504`), the V4 order test (`:594-634`, runs of one tree), `aero_v4.py`'s blow-up rule
  (`speed_max`, `finite`: exact), Task 18's `compare_glide` tolerances.

## 6. Ruling proposal: Task 19's accounting of D6

1. **The cost table cannot show D6.** `cost_row` (`tool/aero_s7.py:355-372`) takes `min_per_sim_s` from the sum of the steps' `total_ms`
   and `driver_ms` as `total_ms` minus the four phases; `total_ms` is `AeroSimulator::step`'s clock, and the runner's rows, flushes,
   downloads and frame bookkeeping come after it. The spec's §2.5 driver line (1.8 -> 0.5-1 ms) belongs to D1-D5 (Task 16), not D6.
   Task 17's window will therefore read within noise of Task 16's; that is the expected result, not a miss. D6's verifiable effects
   are the counts: syncs -2.00 and launches +1.00 a step, and the CSVs complete at every frame.
2. **Record D6's gain as measured, not as the spec's [E].** In §2.2's Task 17 row and §2.7: runner's time outside the step 0.17-0.20
   -> 0.05-0.08 ms a step (-0.12 ms; five counting runs agree to 0.02 ms, untimed), plus the kernel's 0.026 ms inside the step on E4
   (nsys): about -0.09 ms a step, 0.04 % of E4's 244 ms; the spec's "≈ 1-2 ms" (§6.3 D6, plan Task 17 Step 5) missed by a factor of
   ten, the per-row flush being ~2 µs on this machine (M-2). The 2,963 free vertices of E4 (the downloads were all 8,401) set the
   kernel's size; the glide's sheet is the same.
3. **Add the wall clock beside the step clock in the report.** One more column, "wall ms a step" = each frame line's milliseconds
   (`aero_run.log`: `frame N ... X ms`) summed over the run / steps, and "outside the step" = that less Σ `total_ms` per step; the
   headline minutes per simulated second stays on `total_ms` (like for like with B1's 60.2, which is a `total_ms` sum: confirm that
   in the baseline row's source before quoting a factor) and the wall figure stands beside it with the difference named. The frame
   line excludes `export_frame`, `dump_air` and the per-frame flush; the run's wall time in `run.json` includes them.
4. **Fill §2.2's cells honestly:** Task 17's ms cells from its window when the queue gives it (against `p1/t16/e4_40f`, itself
   pending), the factor read as noise unless it exceeds the window-to-window spread; the counts cells are final (241 / 2,130 / 30 /
   0.09).

C/I/M = 0/1/5
