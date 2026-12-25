# Task 13 report: the CCD's round trips and the debug sweep without synchronisation (S5, S6, R8)

Implementer: a fresh agent (opus), 2026-10-22, on the new machine (CUDA 13.4, VS 2026, driver 610.88, RTX 4090), in the worktree
`.worktrees/s7-shell` (branch `s7-shell`, base 95b75b2 = Task 12's code 693f1a8 with its report and review). Plan: Task 13,
`doc/aero-s7-phase1-plan.md` lines 6887-7147. Code commit: **642ae43** (14 files, +653 −121; the report a separate commit). Hand-back: DONE_WITH_CONCERNS (below).

## What was built, step by step

**Step 1, the test** `test/test_debug_sweep_async.cu`: the plan's text (a)-(c), with one compile fix (below), plus two checks in (a)
and a case (d) beyond the plan's list:

- (a) 40 steps of `two_cubes_momentum.json` (the debug sweep on) on the asynchronous stepper and on a second built with
  `CS_CCD_PASS_READBACK=1` (83a5db6's per-pass readback): after every commit `max_penetration` equals minus the synchronous reference
  sweep's distance at the same x bit for bit; the reference finds no violation; **added:** the asynchronous sweep read at once
  (`Stepper::debug_sweep_now`) equals the reference too, and the two steppers' `max_penetration` are equal; the candidates, hits,
  kept, removed, filtered passes, prescribed hits and outer iterations equal; the states (x^n) bit for bit.
- (b) `debug_inject_violation(3, -1e-4)` before step 41: the step-end readback logs `frame 40 (step 41): 3 pairs violate the minimum
  separation`, `last_violation_step()` is 41 and `max_penetration` 1e-4 to 1e-12.
- (c) before any CCD `debug_sweep_now` throws `std::logic_error` "... no CCD pass yet ...".
- **(d), added: the overflow's redo** (S5's rare path, which no committed scene reaches): both CCD paths with the raw buffer cut to 40
  entries (`ContactSystem::debug_set_raw_capacity`, a new test hook), 20 steps: the chunk decisions equal on the two paths
  (`debug_chunk_lengths`, a new test accessor) and halved below a third stepper's at the default capacity (pt 16 → 4, ee 36 → 4
  query objects); the states bit for bit, the candidates, kept and removed pairs, prescribed hits, outer iterations and
  `max_penetration` equal on all three.

**Step 2, S5** (`contact_system.cu`). `k_pack_status` packs 9 words as the plan writes it (`[0]` alpha bits, `[1]` the hit count,
`[2]` the prescribed hits, then per pass at 3 and 6 the candidates' sum, the peak, the overflowed ranges' count, folded on one thread
from the pass's per-range counts with the host loop's test `c >= cap || c < 0`). `chunked_pass(pass, ...)` builds the pass's ranges
from its chunk, enqueues each range's query and narrow phase into `chunk_counts_[pass]` and keeps the ranges in
`round_ranges_[pass]`; nothing is downloaded. `candidates_and_hits` enqueues both passes, packs and downloads the 9 words once
(`read_status`), then `finish_pass` per pass: with no overflow the candidates and the peak are the status words, the ranges become
`last_ranges_[pass]`, and the chunk doubles under 83a5db6's rule (`peak < cap / 4 && chunk < n_query`); with an overflowed range the
pass's counts are downloaded and folded by 83a5db6's host loop (`fold_round`: the same candidates, peak, halves, chunk update and throw
for a single query object), the halves redone round by round as 83a5db6 does (`sync_rounds`), and the status packed and read again
(the redone ranges' hits). The hit-storage logic reads words 0-2 as before. `chunked_pass_sync` is 83a5db6's `chunked_pass` (its loop
now in the two helpers it shares with the rare path; P-R11), used by the reference sweep and, when `CS_CCD_PASS_READBACK=1` was set at
the system's construction (`pass_readback_`, read once by the constructor), by the CCD itself. `active_set.cu:209` stays.

**Step 3, S6.** `ContactSystem::debug_sweep_async(x)` (the plan's body): throws `std::logic_error` before any CCD (`ccd_done_`, set by
`ccd_and_update`); resets the minimum, the violations and the range counts; re-enumerates `last_ranges_[0]` (the last CCD's pt ranges,
all of which fit the buffer) through `query_other_range_async` and `k_dcd_pt`; downloads nothing. `d_debug_min_bits()`,
`d_debug_violations()` hand the words out. `debug_min_distance` (83a5db6's synchronous sweep) is kept as the reference. In
`Stepper::commit()` the sweep is launched (`dcd_pending = 1`); the step-end readback adds two `cudaMemcpyAsync` (the min bits, the
violations) before its one `cudaStreamSynchronize`; after it `max_penetration = -(shifted >= 1e29 ? 1e30 : shifted - 1.0)` and a
violation logs `frame F (step S): N pairs violate the minimum separation` (R8; S = `steps_committed_`, the stepper's commits;
`last_violation_step_` keeps it). `StepEnd` gains `dcd_min_bits`, `dcd_violations`, `dcd_pending`. The test entries
`debug_sweep_now`, `debug_inject_violation`, `last_violation_step` as the plan's interface.

**Task 12's review's four Minor findings**, folded in:

- **M-1** (a test of the `solve()`+`commit()` readback path): `test_stepper_solve_commit` (a) now asserts after every `solve()` that
  `last_stats().energy` is NaN and `time_ms` 0, and after the `commit()` that the energy is finite and bitwise `step()`'s, and that
  `step_time_ms()` and `time_ms` are > 0; a new case (g) pins the targets' key (cloth_hang's corners translating, time-based path:
  `prepare_targets()` at t + h, again at t + h/2 after `set_step(h/2)` — a stale key would keep the t + h targets — at t + h through a
  `prepare_targets()`/`solve()` pair, at the next t + h after the commit). `test_wall_term` (g) pins the commit-time throw: a bad id
  given through the stepper's term, the term disabled so that no kernel reads it, `solve()`, then `commit()` throws `WallTerm::set_walls:
  a vertex id outside [0, 4) in 1 of 2 triangles` with the step closed, and the next `step()` commits.
- **M-2** (over-promising comments): `wall_term.cuh` (`set_walls`) and the `throw_if_bad()` call in `Stepper::commit()` now say that
  the commit-time throw is a diagnostic for ids the caller vouches for (P-R24): a bad id that is used is read out of range during the
  solve, so the throw is reached only when those reads did not fault (or the term was off); a caller that cannot vouch for its ids
  calls `throw_if_bad()` before the term is used.
- **M-3** (the duplicated scan pair): `cs::exclusive_scan_ints(DeviceArena*, first, last, out)` in `core/device_arena.cuh/.cu` holds the
  `if (arena) par_nosync(*arena) else thrust::device` pair once; `ContactSystem::build_incidence` and `WallTerm::set_walls` call it, and
  their thrust includes are gone.
- **M-4** (two nits): the comment above `using DevicePool = DeviceArena;` (`active_set.cuh`) no longer describes the class (it points
  to `device_arena.cuh` and says who keeps instances); `test_device_arena` runs three cycles and asserts that the third allocates
  nothing at all, its `reset()` included (`before` sampled before the reset).

## Deviations from the plan's text, each with its reason

- **The plan's test does not compile as written**: its `download` helper declares `std::vector<cs::real3> h(size_t(n));`, which C++
  parses as a function declaration (the most vexing parse; nvcc: "expression must have class type"); it is
  `h(static_cast<size_t>(n))`. Everything else of (a)-(c) is the plan's text.
- **The sweep's start is one one-thread kernel** (`k_dcd_reset`: the minimum's bits at 1e30, the violations at 0, the m range counts
  at 0) instead of two `DeviceVar::set_async` through a pinned word and a `cudaMemsetAsync`: the same values on the same stream, one
  launch, and `DeviceVar` keeps its API (no pinned word per variable).
- **83a5db6's host loop is written once**: `chunked_pass_sync`'s loop is split into `enqueue_round` (the round's memset, queries and
  narrow phases), `fold_round` (the host fold of :1103-1117 at 83a5db6, statement for statement) and `sync_rounds` (enqueue, download,
  fold until no range overflows), which `finish_pass`'s rare path reuses from its downloaded first-round counts on ("redone exactly as
  :1103-1117 does"). `chunked_pass_sync` gained an optional out-parameter, the ranges that fit, so that the
  `CS_CCD_PASS_READBACK=1` path also leaves `last_ranges_` for the asynchronous sweep.
- **The CS_CCD_PASS_READBACK=1 path reads the status as 9 words** (the pass words zero) where 83a5db6 read 3: the same one copy.
- **Beyond the plan, for the overflow's path** (the brief's "the same decisions from the same values ... the overflow's redo", which
  no committed scene reaches): the raw buffer's usable capacity is a member `raw_cap_` (= `kRawCapacity`, 16 M, unless the new test
  hook `ContactSystem::debug_set_raw_capacity` lowers it) passed where `kRawCapacity` was passed as a capacity (the queries' `resSize`,
  the narrow and sweep kernels' `cap`, the chunked passes' `cap`, `k_pack_status`); the buffers stay sized `kRawCapacity`. With the
  default the arguments are the same values as before. `debug_chunk_lengths` reads the two chunk lengths. Test (d) uses both.
- **The injection kernel writes through `const_cast`** of `d_debug_min_bits()` / `d_debug_violations()` (the plan's interface hands out
  const pointers for the readback; the words are ordinary device memory of the contact system). Test-only.
- **The commit's order**: the wall term's deferred throw (Task 12) stays first after the synchronisation, then the energy, then the
  sweep's words (`max_penetration`, the R8 line): a step with a bad wall id throws before its sweep is decoded, as it threw before the
  sweep at 83a5db6 (there at `set_walls`).
- **Files beyond the plan's list**, all for Task 12's review's Minor findings (named above): `src/core/device_arena.cuh/.cu`,
  `src/fem/wall_term.cuh/.cu`, `src/contact/active_set.cuh`, `test/test_device_arena.cu`, `test/test_stepper_solve_commit.cu`,
  `test/test_wall_term.cu`. No file under `src/` outside these and the plan's.
- **The build command**: `contact_solver` is not an MSBuild target of the VS generator (Task 12's finding): the whole tree was built
  (about 2 min after the edits), and a second invocation built the new test (the glob re-configures at the first).
- **Step 1's red build was not run as a build of its own**: the test and the code were written before the first build of the task;
  at 95b75b2 `Stepper::debug_sweep_now` does not exist, so the red is the plan's expected compile failure by construction. The first
  build with the test failed for the parse above; the second was green.

## Test results (under HOLD.t13)

`HOLD.t13` 18:14:03-18:26:59 (taken after Task 6's `HOLD.t6` and its timed window; every GPU test behind a gate script: no
`aero_run`/`cs_run`/`air_run` process on two polls 30 s apart and no `TIMED_RUN_IN_PROGRESS`).

- Build: the whole tree green (exit 0), then the new test (second invocation). New warnings: none in the touched files (the two
  `#177-D` remarks of `contact_system.cu` and `stepper.cu` are older code).
- `test_debug_sweep_async` (the plan's lines and the added ones):
  ```
  (c) before any CCD: ContactSystem::debug_sweep_async: no CCD pass yet (the sweep reuses the last pass's ranges)
  (a) step 1: max_penetration -1e+30 (the reference's -1e+30), candidates 1529, hits 0, kept 0
  (a) step 40: max_penetration -1e+30 (the reference's -1e+30), candidates 1270, hits 0, kept 0
  [error] frame 40 (step 41): 3 pairs violate the minimum separation
  (b) injected: step 41 logged, max_penetration 1.000000e-04
  (a) 40 steps compared, the CCD's counts and the states equal the per-pass readback's
  (d) raw capacity 40: chunks down to 4 (pt) and 4 (ee) query objects against 16 and 36 at the default capacity; 20 steps: the
      states, candidates, kept, removed and max_penetration equal on both paths and at the default capacity, the chunk decisions equal
  test_debug_sweep_async: OK
  ```
  (Steps 5-35 of the 40 have real distances, e.g. -0.0016 m at step 5, and hits at steps 5 and 10: `stats.csv` of the uncoupled
  run.) The first run of (d) used a capacity of 256, which this 18-vertex scene (about 130 candidates a pass) never overflows: the
  assertion that the path was taken failed, and 40 was chosen.
- Task 12's review's tests: `(a, b) cycle 0: 1 cudaMalloc(s) in the scan, 0 in the reset before it, capacity 0 bytes` / `cycle 1: 0 ...
  1 in the reset ...` / `cycle 2: 0 ... 0 in the reset before it, capacity 6400 bytes` / `test_device_arena: OK`;
  `test_stepper_solve_commit` (a) `cloth_hang: ... the energy NaN after each solve(), finite after its commit() and bitwise step()'s
  (1.1358529603962315e-06 at the last), step_time_ms() > 0 (7.664 ms)` and the same for the sphere on the plane, `(g) the targets' key:
  at t + h, again at t + h/2 after set_step(h/2) (not the stale ones), at t + h after set_step(h) and through the solve, at the next
  t + h after the commit`, `OK`; `test_wall_term` `(g) commit() refused: WallTerm::set_walls: a vertex id outside [0, 4) in 1 of 2
  triangles` / `(g) the next step() commits (the term left without walls)` / `test_wall_term: OK`.
- `ctest --test-dir build/win-release-double -C Release -E "test_air_open_sides" --output-on-failure -j 1 --timeout 1800`: **100% tests
  passed, 0 tests failed out of 69** (357 s; Task 12's 68 and the new one).
- `aero_s7.py uncoupled --tag p1/t13 --cs-run <the worktree's cs_run>`: card_shuffle_20 21/21, card_shuffle_probe2 61/61,
  cube_on_slope 151/151, sphere_in_sphere 151/151, two_cubes_momentum 101/101; **`TOTAL 485 reference bgeo files: 485 identical, 0
  differ, 0 missing; stats.csv: 0 cells differ`** — `max_penetration` among the 24 compared columns, bit for bit (of the five scenes
  only `two_cubes_momentum` has the debug sweep on: 31 of its 101 rows carry a real distance, the others -1e30), and the CCD's
  `candidates`, `hits`, `kept`, `removed` columns in all five.

## Step 4b: the coupled V4 σ_s 55 k8 check

The plan's four untimed runs (`aero_s7.py run ... --frames 3 --profile s7|legacy --untimed`, `--binary` the worktree's
`aero_run_pre_t12.exe` (Task 12 Step 0, Task 5's code 4e87239) for "before" and its `aero_run.exe` (this task) for "after"), 18:26-18:38
(the legacy "after" waited 9 min behind the Task 6 reviewer's `HOLD.r6`), then the plan's comparison (a script file with the plan's
statements, plus an informative ledger comparison):

```
s7 {'ref_files': 4, 'identical': 4, 'differ': 0, 'missing': 0, 'stats_cells_differ': 0} sheet.csv identical: True
s7 ledger.csv: 30 vs 30 rows, 53 non-timing columns, 0 cells differ (informative)
legacy {'ref_files': 4, 'identical': 4, 'differ': 0, 'missing': 0, 'stats_cells_differ': 0} sheet.csv identical: True
legacy ledger.csv: 309 vs 309 rows, 53 non-timing columns, 0 cells differ (informative)
```
exit 0. The runs have 30 coupled steps under s7 and 309 under legacy (the plan's "24 ... 150" was an estimate; the first 20 steps
are among them either way). So S1, S4-S9 (Tasks 12 and 13) leave the coupled V4 σ_s 55 k8 scene's surfaces byte for byte, `stats.csv`'s non-timing columns
and the sheet's record as they were, in both profiles (§3.4's S1, S4-S9 row: its last item). The scene's config has the debug sweep
off (`max_penetration` 0 in every row), so **beyond the plan** the s7 pair was run again with `--set
logging.debug_check_penetration=true` (`p1/t13/v4_55_k8_s7dcd_{before,after}`): `{'ref_files': 4, 'identical': 4, 'differ': 0,
'missing': 0, 'stats_cells_differ': 0} sheet.csv identical: True`, `max_penetration` about -3.3355e-3 m in every row, no violation
line: S6 on the coupled path, bit for bit against Task 5's synchronous sweep.

## Step 5: the per-item measurement

`aero_s7.py run p1/t13/e4_40f --scene app/config/aero/launch_e4.json --frames 40 --binary <the worktree's aero_run> --poll-s 15`
(timed, 18:38-18:49, **idle**, 634 s; the canary before 7.8 µs / 21.96 µs / 54.93 ms, after 7.6 / 21.94 / 57.58 against the idle 7.7 /
21.77 / 57.45; run with the task's edits built but not yet committed, which `run.json`'s status shows), `p1/t13/e4_2f_counts` (2
frames, `--api-counts`, untimed), and `aero_s7.py items --task 13 --run p1/t13/e4_40f --counts p1/t13/e4_2f_counts --before
p1/t12/e4_40f`:

```
| 13 | idle | 404.9 | 191.1 | 89.8 | 95.6 | 26.7 | 1.7 | 952 | 14324 | 0 | 527.38 | 0.99× |
```

| | Task 12 (`p1/t12`) | Task 13 (`p1/t13`) |
| --- | ---: | ---: |
| ms a step / shell / air / Robin / commit / driver | 402.8 / 191.7 / 88.9 / 94.1 / 26.4 / 1.6 | 404.9 / 191.1 / 89.8 / 95.6 / 26.7 / 1.7 |
| the ledger's `shell_ms` (steps after the 10th) | 192.17 | 191.60 (−0.3 %) |
| syncs a step (CUPTI, the counting run) | 975.04 | **951.69** (−23.35) |
| launches a step | 14,323.07 | 14,324.07 (+1.00) |
| allocations a step | 527.38 | 527.38 |

The two counting runs are step for step the same work (78 steps; 4.588 solves, 9.176 outer iterations, 22.941 Newton steps a step
after the 10th), so the counts compare directly. The row is in `doc/aero-s7-measurements.md` §2.2 with its paragraph (and the
Step 4b result). **The time gain is not resolved**: the shell is 0.57 ms a step shorter (the plan's ≈ 0.6-1.1 ms), but the air (+1.0 %)
and the Robin solves (+1.6 %), which the task does not touch, move more, and the window-to-window spread is about 1 %; the task's
measured gain is its counts (S5 + S6: −23.35 synchronisations a step, the plan's "≈ 20 a step and the sweep's 3").

## The synchronisations a step, before and after (by the code)

By the counter's definition (`cudaDeviceSynchronize`, `cudaStreamSynchronize`, `cudaEventSynchronize`, `cudaMemcpy`, `cudaMemset`):

| where | before (Task 12) | after (Task 13) |
| --- | --- | --- |
| a CCD call (one an outer iteration, 9.176 a step) | the pt pass's counts `cudaMemcpy`, the ee pass's counts `cudaMemcpy`, the status `cudaMemcpy` (3; with `cand_count`/`alpha_bits`/`pres_count`'s `set`, `prepare_other`'s reduce and sort, unchanged) | the status `cudaMemcpy` (9 words) (1) — an overflow adds that pass's counts and its redo rounds' downloads and a second status read, as 83a5db6 did |
| the active-set union | its counts' readback (`active_set.cu:209`) | the same |
| the debug sweep (once a step, `debug_check_penetration`) | `dcd_min.set`, `dcd_violations.set`, the counts' download, `dcd_violations.get`, `dcd_min.get` (5; plus `prepare_other`) | none of these (a one-thread reset kernel; `prepare_other` as before) |
| the step-end readback (`Stepper::commit`) | 2 `cudaMemcpyAsync` (energy parts, the wall term's bad count) + 1 `cudaStreamSynchronize` | 4 `cudaMemcpyAsync` (+ the sweep's minimum and violations) + the same 1 `cudaStreamSynchronize` |

So −2 × 9.176 − 5 = −23.35 a step, the measured difference to the hundredth; +1 launch a step (`k_dcd_reset`). S5's "four
readbacks an outer iteration" are two: the status and the union's counts.

## Rulings

- Ruling: the asynchronous sweep re-enumerates the last CCD pass's ranges and so no longer doubles the CCD's chunk length, which
  83a5db6's sweep did as a side effect of its own `chunked_pass` (its pass's `peak < cap / 4` rule fed the next CCD's chunk) — S6
  prescribes the last pass's ranges (they are the ones known to fit; a re-chunked sweep could overflow and would need a redo, i.e. a
  readback) and the CCD's own decisions are unchanged — cost if wrong: only after an overflow (the chunk below the query count; never
  in the 485-file scenes, the coupled scenes or the glide, where the chunk stays the whole pass) the chunk grows back by the CCD's
  doubling alone; the hit set, the candidates and the states do not depend on the chunking (test (d)); `hits`, which counts an
  overflowed range's partial narrow phase twice (already run-to-run variable at 83a5db6 after an overflow), could differ.
- Ruling: the reference sweep (`debug_min_distance`, now test-only) runs on a copy of `chunk_pt` — a reference called between steps
  (test (a)) must not change the system it observes, and the production sweep no longer moves the chunk (above) — cost if wrong:
  none for the arithmetic (the sweep's result does not depend on its chunking); a caller that relied on the reference's doubling
  (none in the tree) would see the CCD's chunk only.
- Ruling: the asynchronous sweep keeps the plan's `tri_tree.prepare_other(box_v)` (a `thrust::reduce` whose result comes to the host
  and a `thrust::sort_by_key`, both synchronous) although the last CCD's pt pass left the same Morton order of the same boxes — the
  plan writes it, and it keeps the sweep independent of what ran on the tree in between — cost if wrong: about two synchronisations
  and two allocation pairs a step that a reuse of the CCD's order could save (a later item).
- Ruling: `CS_CCD_PASS_READBACK` is read with `std::getenv` by `ContactSystem`'s constructor and means "on" only for the exact value
  `1` — the plan's switch, read once so that two systems of one process take the two paths — cost if wrong: none (test-only).
- Ruling: the R8 line's step is `steps_committed_`, the stepper's commit count after this commit (1-based: the plan's test expects 41
  for the 41st step), beside 83a5db6's `frame` (the closed step's 0-based counter) — the plan's text — cost if wrong: none (the two
  differ by one by construction; nothing else moves the frame counter).
- Ruling: test (d) (the overflow's redo, beyond the plan) and its two test hooks were added — the rare path is new code (the pass's
  counts downloaded only on an overflow, folded and redone) that no committed scene reaches, and the brief names its decisions —
  cost if wrong: two small test-only entry points on `ContactSystem` and a member in place of a constant in the CCD's arguments.
- Ruling: the per-item window and Step 4b were run with `--poll-s 15` (the tool's waiting interval) — the night queue's glide waits
  with the default 600 s, and a short wait of mine keeps the queue's three-hour item from starting between my runs — cost if wrong:
  none (the protocol's checks are the same).

## Concerns

- The shell's time gain is below the 40-frame window's resolution (−0.3 % in `shell_ms`, within the spread); the counts moved exactly
  as the code says. The controller's re-measurement at the merge stands, as for Task 12.
- The sweep still pays `prepare_other` (a `thrust::reduce` read to the host and a synchronous sort, with their allocations) each step,
  as the plan writes it; reusing the last CCD pass's Morton order of the same boxes would remove them (a ruling above).
- The CCD still writes `cand_count`, `alpha_bits` and `pres_count` with three `DeviceVar::set` (`cudaMemcpy`) per call, about 27
  synchronisations a step that no item of the plan names (a one-thread kernel would do them on the stream).
- The overflow's path is tested only on a toy scale (test (d): an 18-vertex scene with the raw buffer cut to 40 entries); the coupled
  scenes and the glide never overflow the 16 M buffer.
- The asynchronous sweep no longer doubles the CCD's chunk after an overflow (a ruling above): a behaviour difference against
  83a5db6 confined to scenes that overflow the raw buffer with the debug sweep on, where only the run-to-run variable `hits` count can
  differ.
- The step-end readback's scope (Task 12's review note) is unchanged: the sweep's kernels are on the legacy stream, before the
  readback's copies and its `cudaStreamSynchronize(0)`.
- `HOLD.t13` periods: 18:14:03-18:26:59 (the builds, the new test twice, ctest, the three touched tests, the 485-file check). Step 4b
  and the window ran without a hold of mine (the tool waits for others' holds: the Task 6 reviewer's `HOLD.r6` delayed the legacy
  "after" run by 9 minutes); the night queue's C = 0.5 glide waited behind the holds and my runs (its 600 s polls) and was free to
  start from 18:49:26.

## Fix round 1 (the review `handoff/s7/task-13-review.md`: spec compliant, 0 Critical, 1 Important, 6 Minor)

Fix commit: **cfac051** (15 files, +190 −57), on 8889147 (the review). `HOLD.t13` 19:24:26-19:44:13; the build waited for Task 7's timed
window (`TIMED_RUN_IN_PROGRESS` 19:24-19:33), then every GPU test behind the gate script as before.

- **I-1, the violation line's readers.** The four regexes (`tool/plane/check_teaser.py` `log_violations`, `tool/aero_v6.py` `VIOLATION`,
  `tool/plane/check_throw.py` `log_violations`, `tool/plane/relax_plane.py` `sweep_frames`) are now
  `frame (\d+)(?: \(step \d+\))?: (\d+) pairs violate the minimum separation`: both the new line and 83a5db6's (the recorded S4/S5
  logs) are read, N still the `frame` number the readers key on. One pytest case per reader with the new line beside the old:
  `test_check_teaser.py::test_log_violations_read_the_line_with_its_step`, `test_check_tools.py::test_log_violations` (extended, for
  check_throw), `test_relax_plane.py::test_sweep_frames_reads_both_line_forms`, and a new `tool/plane/test_aero_v6.py`
  (`test_read_log_takes_both_violation_line_forms`; no test of `aero_v6.py` existed). Their docstrings and the two documentation
  mentions (`doc/aero-s4-teaser.md`, `tool/aero_v6.py`'s usage text) name the new form. `uv run --frozen --project tool/plane python -m
  pytest tool/plane -q -p no:cacheprovider -k "check_teaser or aero_v6 or check_throw or relax_plane or check_tools"`: **67 passed, 1
  failed, 509 deselected**; the failure is `test_relax_plane.py::test_committed_obj_is_the_relaxed_generator_output` (the regenerated
  OBJ's SHA-256 against the record: one of the six asset-regeneration tests that fail on this machine by design, the ledger's
  2026-10-22 ruling). The five reader tests pass by name.
- **M-2 / M-7, the step and the limitation.** The line's step is now the 0-based index of the committed step
  (`steps_committed_ - 1`): the coupled ledger's `step` column (one stepper commit per coupled step, `aero_simulator.cu`) and cs_run's
  `stats.csv` `frame` row, so a reader joins the line to its row; the comment at the log call and `stepper.h` say so (it equals the
  line's `frame` N, the counter before the commit). `last_violation_step()` returns the same index; test (b) now expects 40 for the
  41st step (the plan's text had the 1-based 41): `[error] frame 40 (step 40): 3 pairs violate the minimum separation`, `(b) injected:
  step 40 logged, max_penetration 1.000000e-04`. The lost chunk doubling is documented at `debug_sweep_async` and in
  `contact_system.cuh`: it acts only after an overflow (never in the committed scenes at their sizes), the chunk then grows back by
  the CCD's own doubling alone, the hit set, the candidates and the states are unaffected, only `hits` of an overflowing scene may
  differ.
- **M-3, the three test cases** in `test_debug_sweep_async`: (i) `ContactSystem::debug_ccd_paths` (test-only counters: CCD calls on the
  status path, on the per-pass path, and the status path's overflowed passes): `(a) CCD calls: 246 on the status path (S5) and 0 per
  pass for the first stepper, 0 and 240 for the CS_CCD_PASS_READBACK=1 one` (asserted), and in (d) `the status path: 120 CCD calls, 2
  passes overflowed and redone; the per-pass stepper: 120 CCD calls per pass` (asserted: the rare path ran); (ii) (a) requires a real
  distance: `(a) 40 steps compared (31 with a real distance, the closest 1.000146e-03 m)`; (iii) a new case (e), a single query object
  over the capacity (`debug_set_raw_capacity(1)`) on both paths: `contact: a single query object produced more than 1 broad-phase
  candidates` twice. `test_debug_sweep_async: OK`.
- **M-4.** The comment at `debug_sweep_async` records its dependency (`last_pt_ranges_` fit the buffer, `box_v` and `tri_tree`
  unchanged since the CCD that produced them; otherwise `k_dcd_pt` would clamp at the capacity and miss pairs) and the remaining
  `prepare_other` (a host-read reduce and a synchronous sort) as a further saving; the measurements' paragraph names it too.
- **M-5.** The measurements' paragraph quotes one statistic, the row's own (the ledger's means over all 1,560 steps, `items`'):
  the step 404.9 against 402.8 ms, `shell_ms` 191.1 against 191.7 (−0.3 %), the Newton steps 28.59 against 28.56. (In section
  "Step 5" above, the table's `shell_ms` line 192.17 / 191.60 is the other statistic, the steps from the 10th on.)
- **M-6.** `last_ranges_[1]` is gone (`last_pt_ranges_`: only the pt pass's ranges are kept, the ones the sweep reads; `finish_pass`
  and the per-pass path keep none for ee); `chunk_counts` / `chunk_counts_` are `sync_counts_` (the sync path's) and `pass_counts_`
  (the CCD's first rounds); the test hooks of `ContactSystem` are marked test-only in the header (`debug_set_raw_capacity`,
  `debug_chunk_lengths`, `debug_ccd_paths`; the stepper's `debug_sweep_now` and `debug_inject_violation` already were).

Tests of the fix round: the whole tree built (no new warning); `test_debug_sweep_async: OK` (above); ctest `-E test_air_open_sides
-j 1`: 68 passed and `test_stepper_solve_commit` "Not Run" (`Process not started ... [unknown error]`, BAD_COMMAND: Windows refused
the first launch of the freshly linked binary, as Task 12's reviewer met); run directly it passes (`test_stepper_solve_commit: OK`,
its (a)-(g) lines as before) and `ctest -R "test_stepper_solve_commit|test_debug_sweep_async"` then reads `100% tests passed, 0
tests failed out of 2`, so **69 of 69**; `aero_s7.py uncoupled --tag p1/t13_fix1`: **`TOTAL 485 reference bgeo files: 485 identical,
0 differ, 0 missing; stats.csv: 0 cells differ`**. The arithmetic is untouched (renames, a counter, the log line's number, comments);
Step 4b and the per-item window were not rerun.
