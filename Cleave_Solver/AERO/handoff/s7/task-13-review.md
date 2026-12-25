# Task 13 review: the CCD's round trips and the debug sweep without synchronisation (S5, S6, R8)

Reviewer: a fresh reviewer (Sonnet 5.5), 2026-10-22, worktree `.worktrees/s7-shell` (branch `s7-shell`), code commit 642ae43 on 95b75b2, report 30e97f1.
Read in full: the review brief, `env.md`, plan Task 13 (lines 6887-7147) with the Global Constraints and P-R9/P-R11, spec §6.2 S5/S6, R8, §3.3,
§3.4's S1/S4-S9 row, §3.6, the report, the whole diff `95b75b2..642ae43` (14 files) and the touched files as they stand (`contact_system.cu`
around every hunk, the LBVH's `prepare_other`/`query_other_range_async`, `stepper.cu`'s `commit()`, the tests), Task 12's review, and the readers of
the sweep's log line under `tool/`.

**Spec: ✅**
**Quality: Needs fixes**

The solver code is correct and the acceptance reproduces. One Important finding sits outside the solver: the R8 line's new text is no longer
matched by four readers in `tool/`, which then report "no violation". Six Minor findings. No Critical.

## What I verified by running (HOLD.r13 18:55:13-18:56:59; no `aero_run`/`cs_run`/`air_run` process and no `TIMED_RUN_IN_PROGRESS`)

- The binaries are 642ae43's: the working tree is clean, every source in the diff has an mtime (<= 18:13:27) before `aero_run.exe`/`cs_run.exe`
  (18:15) and the test sources (<= 18:17:49) before their binaries (18:18). Each of the five test binaries was started once first (exit 0).
- `ctest --test-dir .../s7-shell/build/win-release-double -C Release -R "test_debug_sweep_async|test_stepper_solve_commit|test_wall_term|test_device_arena|test_couple_redo" --output-on-failure -j 1`:
  `100% tests passed, 0 tests failed out of 5` (test_couple_redo 3.74 s, test_debug_sweep_async 1.23 s, test_device_arena 0.12 s,
  test_stepper_solve_commit 0.80 s, test_wall_term 0.17 s). The tests' own lines (from the first launches):
  - `(c) before any CCD: ContactSystem::debug_sweep_async: no CCD pass yet (the sweep reuses the last pass's ranges)`; `(a) step 1: max_penetration
    -1e+30 (the reference's -1e+30), candidates 1529, hits 0, kept 0`; `(a) step 40: ... candidates 1270`; `[error] frame 40 (step 41): 3 pairs violate the
    minimum separation`; `(b) injected: step 41 logged, max_penetration 1.000000e-04`; `(a) 40 steps compared, the CCD's counts and the states equal the
    per-pass readback's`; `(d) raw capacity 40: chunks down to 4 (pt) and 4 (ee) query objects against 16 and 36 at the default capacity; 20 steps: ...
    the chunk decisions equal`; `test_debug_sweep_async: OK`.
  - `test_stepper_solve_commit` (a) `the energy NaN after each solve(), finite after its commit() and bitwise step()'s (1.1358529603962315e-06 at the last),
    step_time_ms() > 0 (6.796 ms)`, (g) `the targets' key: ...`, `OK`; `test_wall_term` (g) `commit() refused: WallTerm::set_walls: a vertex id outside [0, 4)
    in 1 of 2 triangles` / `the next step() commits (the term left without walls)` / `OK`; `test_device_arena` `cycle 0: 1 cudaMalloc(s) in the scan, 0 in the
    reset before it` / `cycle 1: 0 ..., 1 in the reset` / `cycle 2: 0 ..., 0 in the reset before it, capacity 6400 bytes` / `OK`.
- `aero_s7.py uncoupled --tag p1/t13_review --cs-run <the worktree's cs_run>`: card_shuffle_20 21/21, card_shuffle_probe2 61/61, cube_on_slope 151/151,
  sphere_in_sphere 151/151, two_cubes_momentum 101/101; `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells differ`.
  `max_penetration` is among the compared columns (`STATS_TIMING` excludes only ten timing columns, `aero_s7.py:88-89`); in this run's `two_cubes_momentum`
  `stats.csv` 31 of the 100 rows carry a real distance (steps 5-35, -0.00163 ... -0.0594) and the rest -1e+30, all equal to 83a5db6's text. The scene of
  `test_debug_sweep_async` is the same one (candidates 1529 at step 1, 1270 at step 40, as in this `stats.csv`), so its (a) compares real values at steps 5-35.
- The syncs, recomputed from `output/s7/p1/t12/e4_2f_counts/ledger.csv` and `.../t13/e4_2f_counts/ledger.csv`, rows from step 10 on (68 rows): syncs 975.04 ->
  951.69 (-23.35), launches 14,323.07 -> 14,324.07 (+1.00), allocations 527.38 -> 527.38; both runs 78 steps, 4.588 solves, 9.176 outer iterations, 22.941 Newton
  steps a step. The accounting 2 x 9.176 + 5 = 23.35 closes with the code (the pt and ee counts' `cudaMemcpy` gone from each CCD call; the sweep's
  `dcd_min.set`, `dcd_violations.set`, counts download and two gets gone). `p1/t13/e4_40f` against `p1/t12/e4_40f` (their `ledger.csv`, steps after the 10th):
  `shell_ms` 192.24 -> 191.67 (-0.57 ms, -0.3 %), `total_ms` 403.42 -> 405.67, `air_ms` +0.9 %, `robin_ms` +1.6 %, both `run.json` verdict `idle`: the report's
  numbers reproduce, and its reading (the shell's gain is below the window's resolution) is the honest one.
- Step 4b, the plan's comparison re-run on the stored outputs (`compare_run_dirs` + `sheet.csv` as text): `s7 {'ref_files': 4, 'identical': 4, 'differ': 0,
  'missing': 0, 'stats_cells_differ': 0} sheet.csv identical: True`, the same for `legacy` and for the extra `s7dcd` pair (the sweep on, `max_penetration` -0.0033355...
  in every row, equal digit for digit before and after, no violation line). The "before" is `aero_run_pre_t12.exe` (Task 5's code), the "after" the
  worktree's `aero_run.exe`; `run.json` records the working tree as dirty because the runs were made before the commit, but nothing changed between the
  build and the commit (above).
- Beyond the brief (a regression hunt): the readers of the sweep's log line. `check_teaser.log_violations` and `aero_v6.read_log` run on a log holding the
  old line and on one holding the new line: old -> `{40: 3}` / `[(40, 3)]`, new -> `{}` / `[]` (finding 1).
- `git diff --check 95b75b2..642ae43` clean. HOLD.r13 released at 18:56:59.

## 1. Spec compliance, item by item

| Item | | Where | Note |
| --- | --- | --- | --- |
| S5 the passes' counts folded into the 9-word status on the device | ✅ | `contact_system.cu:356-376` (`k_pack_status`, the plan's body with the host loop's test `c >= cap \|\| c < 0`), `:960-962` (`kStatusWords = 9`), `:1227-1232` (`read_status`) | `cap` is `raw_cap_` (16 M by default), the same values the CCD passed before |
| S5 one status readback for both passes and the hits | ✅ | `:1482-1496`: `chunked_pass(0..)`, `chunked_pass(1..)` enqueue, `read_status` once, then `finish_pass` per pass | the pt pass's `prepare_other` stays before both passes, as before. 3 `cudaMemcpy` per CCD call -> 1 |
| S5 same decisions from the same values | ✅ | `finish_pass` `:1203-1224`: no overflow -> candidates and peak are status words 3/4 (6/7), `done` = the first round's ranges, doubling `peak < cap / 4 && chunk < n_query` after | `fold_round`/`sync_rounds`/`chunked_pass_sync` (`:1140-1185`) are 83a5db6's loop statement for statement (checked against the removed lines: the halving `mid = q0 + (q1 - q0) / 2`, `chunk = max(1, min(chunk, mid - q0))`, the single-object throw, the doubling) |
| S5 overflow: that pass's counts downloaded, the overflowed ranges redone as 83a5db6 did, the status read again | ✅ | `finish_pass` `:1212-1220` (download, `fold_round`, `sync_rounds`, `redone = true`), `:1495` (`read_status(st, 0, 0)` when redone; `r.prescribed_hits = st[2]` and `st[1]`, `st[0]` are read after it) | the second pass's words come from the first status (its first round was enqueued before it), correct; pt's and ee's buffers, counts and trees are separate so one pass's redo does not touch the other's first round |
| S5 per-pass path kept behind `CS_CCD_PASS_READBACK=1` | ✅ | `:1010` (constructor, `std::getenv`, exactly "1"), `:1483-1487` | read once into `pass_readback_`; two steppers of one process take the two paths (the stepper's constructor builds the `ContactSystem`, `stepper.cu:303`) |
| S5 `active_set.cu:209` stays | ✅ | untouched | four readbacks an outer iteration -> two (the status and the union's counts) |
| S6 sweep from the last pass's pt ranges, nothing downloaded | ✅ | `:1672-1695` (`last_ranges_[0]`, `dcd_counts_`, `query_other_range_async` + `k_dcd_pt` per range), ranges kept at `:1536-1537` | `prepare_other` stays (finding 4) |
| S6 its two words read with the step-end readback, ordered before the copies | ✅ | `stepper.cu:690-699` (launch), `:707-712` (two `cudaMemcpyAsync` on stream 0 before the one `cudaStreamSynchronize(0)`), `:719-727` (decode) | the sweep's kernels and the query kernels are on the legacy stream like the copies; `prepare_other`'s thrust calls use the default policy; the energy and wall words keep their order |
| S6 `max_penetration` per step | ✅ | `stepper.cu:720` | `-sweep_distance(bits)` = `-(shifted >= 1e29 ? 1e30 : shifted - 1)`, the decode `debug_min_distance` ends with; 485 of 485 and the `s7dcd` pair prove it bit for bit on real values |
| R8 the violation line names the step | ✅ | `stepper.cu:722-724` (`frame {} (step {}): {} pairs violate ...`), `last_violation_step_` | see finding 1 for what the new text costs; finding 7 for the numbering |
| the reference sweep kept | ✅ | `:1698-1731` (`debug_min_distance`) | test-only now; runs on a copy of `chunk_pt` (a named ruling, below) |
| `ccd_done_` and the "no CCD pass yet" refusal | ✅ | `:1123`, `:1537`, `:1673-1674` | every `solve()` runs a CCD in its outer loop (`stepper.cu:937`), so `commit()` always follows one; the throw is unreachable in a stepper run |
| test entries | ✅ | `stepper.h:190-195`, `stepper.cu:1101-1119` | the plan's signatures |
| Task 12's M-1 (the solve()+commit() path and the commit-time throw pinned) | ✅ | `test_stepper_solve_commit.cu:176-181` (NaN after `solve()`, finite and bitwise `step()`'s after `commit()`, times > 0), `:414-452` (the targets' key: `set_step` re-evaluates, the commit clears it), `test_wall_term.cu:715-742` | the targets test would fail with a stale key (`at_half` must differ from `at_h` and equal the expected bits) |
| M-2 (over-promising comments) | ✅ | `wall_term.cuh:46-53`, `stepper.cu:712-716` | now "a diagnostic for ids the caller vouches for (P-R24)" |
| M-3 (the duplicated scan pair) | ✅ | `device_arena.cu:21-26`, `device_arena.cuh:50-54`, callers `contact_system.cu:1244`, `wall_term.cu:266` | the thrust includes moved with it; `core` keeps no header mix |
| M-4 (the two nits) | ✅ | `active_set.cuh:29-32`; `test_device_arena.cu` three cycles, the third asserting `pool.mallocs() == before_reset` | `DevicePool fr_pool` (`contact_system.cu:941`) is the "compact_friction's caller" the new comment names |

The deviations the report names:

- `h(static_cast<size_t>(n))` ✅: `std::vector<cs::real3> h(size_t(n));` is a function declaration (the most vexing parse); the fix changes nothing else of (a)-(c).
- One reset kernel (`k_dcd_reset`, `:903-908`) in place of two `set_async` and a `cudaMemsetAsync` ✅: the same three values on the same stream in one launch; `DeviceVar`
  keeps its API (+1 launch a step, as counted).
- The host loop written once ✅: `enqueue_round`/`fold_round`/`sync_rounds` are the removed loop split into pieces, used by `chunked_pass_sync` and by `finish_pass`'s rare
  path; P-R11 covers the kept `chunked_pass_sync`, and the split removes a second copy of the fold rather than adding one.
- The reference sweep on a copy of the chunk length ✅ with a remark: it is a change to a function the plan says is "unchanged", but the reason holds (a reference called
  between steps must not feed the CCD's chunk) and it cannot change a result (chunk-independent).
- Beyond the plan, `raw_cap_`, `debug_set_raw_capacity`, `debug_chunk_lengths`, test (d): accepted (the rare path is new code that nothing else reaches). With the default
  the arguments are the same values as before (`kRawCapacity`).

## 2. The acceptance

- `test_debug_sweep_async` (a)-(c) are the plan's text with extra assertions (the reference finds no violation, `last_violation_step() == -1`, the async sweep read
  at once equals the reference, the two steppers' `max_penetration` equal), and (d) is the added overflow case; all pass (above).
- 485 of 485, `max_penetration` among the compared columns: reproduced.
- Step 4b both profiles identical against `aero_run_pre_t12.exe`, plus the s7 pair with the sweep on: reproduced from the stored outputs (30 shell steps at the s7 step,
  309 at the legacy one, the first 20 among them).

## 3. Correctness

- **The CCD's decisions.** The doubling, the hit storage (`st[1]` > `storage_cap()` -> the retry paths), the overflow's halving and redo, and the throw for a single query
  object are the same statements on the same values; the only reordering is that the ee pass's first round is enqueued before the pt pass's redo rounds, which touch other
  buffers, other counts and another tree, and the hit set does not depend on the order (atomic appends, then the merge's unique). `r.candidates`, `peak` and the chunk
  updates are computed from the downloaded counts in the rare path exactly as the host loop did, and from the device fold otherwise (an integer sum and a max: no
  rounding). The `candidates_and_hits` retry (`return false`) re-enters with new `last_ranges_`.
- **The sweep's ranges and counts are valid when it runs.** The sweep's inputs are `box_v`, `tri_tree` and its other-side Morton order. Their writers are
  `update_boxes` (`:1049`) and `build_trees` (`:1065`), called only from `begin_step` (`:1637`) and `ccd_and_update` (`:1529`). The last CCD of a step precedes the
  commit (a later `begin_step` belongs to a later `solve()`, whose CCD again precedes its commit), and the active-set union (`merge`, `:1558`) changes pairs, not boxes or
  trees. So the sweep re-enumerates the last CCD's candidates: `prepare_other` re-sorts the same boxes (a radix sort: the same order), so each range holds the same query
  objects and yields the same count, which fit. `k_dcd_pt` clamps at `cap` as the CCD's narrow kernel does; the sweep has no overflow guard of its own (it cannot read
  back), which is sound only while the assumption above holds (finding 4 names it as a documented dependency).
- **Order and visibility.** The sweep, its reset kernel, the injected-violation kernel (when set) and the four step-end copies are all stream-0 operations in program order;
  the one `cudaStreamSynchronize(0)` follows. Faults of the sweep's kernels now surface there (inside `commit()`), as Task 12's review noted for the energy kernels.
- **The hook is not reachable in production.** `debug_inject_violation`/`inject_pending_` are set only by the method; `grep` over `src`, `app` and `test` finds callers
  in `test_debug_sweep_async.cu` only. It is a public member of `Stepper` and the injection kernel lives in the production TU, as `debug_set_hit_capacity` already does
  for the contact system (finding 6).
- **Edge cases.** No surface triangles or vertices (planes only): `m = 0`, `k_dcd_reset` sets the words, the sweep returns -> `max_penetration` -1e30 as the
  reference. A pass with no query objects returns early and clears its ranges. `dcd_counts_` is sized at the CCD and re-checked in the sweep. A throw of the wall check
  (`stepper.cu:716`) comes before the sweep's decode, as it came before the sweep at 83a5db6 (there at `set_walls`); `dcd_pending` is cleared at the next commit's start.

## 4. The implementer's concerns, weighed

2. *The new sweep no longer doubles the CCD's chunk after an overflow* (the brief's item 4): **Minor** (finding 2). It acts only when a pass overflows the 16 M buffer with the sweep
   on (none of the 485, the coupled or the demo scenes: their chunk stays the whole pass). The arithmetic does not move: `alpha`, `T_v`, the hit set after the merge's unique, the
   candidates and the states do not depend on the chunking, and test (d) pins that on three steppers (two capacities, both CCD paths) bit for bit. What can differ from 83a5db6 is
   (i) `stats.hits`, which already counts an overflowed range's partial narrow phase twice and varies with which entries the raw buffer happened to hold, and (ii) how fast a halved
   chunk recovers (one doubling per CCD, 9 or so a step, against that plus the sweep's one). §3.6 asks that the arithmetic not move, and it does not; I would require a
   documented limitation next to `debug_sweep_async` (the report's ruling is not in the code), not a test (a test cannot assert equality with a behaviour the task deliberately removes).
1. *No time gain resolved*: not a finding; reproduced above (-0.57 ms of `shell_ms`, inside the spread, the counts are the task's output).
3. *The syncs left in place*: not findings for this task; see finding 4 (the sweep's) and the note on the CCD's three `DeviceVar::set` calls (about 27.5 a step, `candidates_and_hits`
   `cand_count.set(0)`, `alpha_bits.set`, `pres_count.set`), which no item names and a `k_dcd_reset`-style kernel would remove.
4. *The overflow path tested on an 18-vertex scene*: accepted. `fold_round` and `sync_rounds` are the sync path's own code (covered by `CS_CCD_PASS_READBACK=1` and the reference sweep),
   and what is new, the device fold's `over` count and `finish_pass`'s branch, is exercised in both passes (pt 16 -> 4, ee 36 -> 4 query objects) with a status re-read. Not exercised: the throw
   for a single query object (finding 5).
5. *The window run on the uncommitted build of the same code*: resolved. Nothing was edited between the build (18:15) and the commit (18:50); the measurements paragraph says it.

## Findings

1. **Important — the R8 line's new text is no longer matched by four readers in `tool/`, which then report no violation.** `stepper.cu:722` logs `frame {} (step {}): {} pairs violate
   the minimum separation` (the plan's text). The regex `frame (\d+): (\d+) pairs violate the minimum separation` in `tool/plane/check_teaser.py:249`, `tool/aero_v6.py:264`,
   `tool/plane/check_throw.py:277` and `tool/plane/relax_plane.py:276` does not match it: I ran `check_teaser.log_violations` and `aero_v6.read_log` on a one-line log, old line -> `{40: 3}` /
   `[(40, 3)]`, new line -> `{}` / `[]`. `check_teaser.py` is the gate's teaser reader (plan line 8778; its `sweep_violations` row says "0 steps reported in the log"), `check_throw.py`
   puts the count in its per-frame rows as `None`; none of the tests catches it because `test_check_teaser.py:173` feeds the old line. `aero_s7.py:492` and `run_guard.py:40` test the
   substring and are unaffected, so the spec's §3.3 rule ("no line ...") still holds in the tool that applies it; what goes silent is the per-step record of a violation in the readers
   that exist to report it. No later task of the plan touches these files (grep). Fix, in this task or its next commit: accept the optional step in the four patterns, e.g.
   `frame (\d+)(?: \(step \d+\))?: (\d+) pairs violate the minimum separation` (keeping N, the 0-based counter the readers and their docstrings key on), add a `test_check_teaser.py`
   case with the new line, and update the sentence in `doc/aero-s4-teaser.md:1298` and `aero_v6.py:38`; or keep the old `frame N: ` prefix and append the step after it.
2. **Minor — the lost doubling is a behaviour change documented only in the report.** `contact_system.cu:1672-1695` (`debug_sweep_async`) and `contact_system.cuh:157-160` do not say that
   the production sweep, unlike 83a5db6's, no longer feeds the CCD's chunk adaptation (`:1699` only says it for the reference). Add one sentence at both places: after an overflow the
   chunk recovers by the CCD's own doubling alone, the hit set and the states are unaffected, `stats.hits` of an overflowing scene may differ from 83a5db6's.
3. **Minor — test strength.** (i) Nothing in `test_debug_sweep_async.cu` shows that `per_pass` (`:64-66`) and `a`/`b` of (d) took the per-pass path and the others the status path
   (the flag is a private member); a regression in the constructor's `getenv` would make (a) and (d) compare the default path with itself and pass. A test accessor
   (`debug_ccd_pass_readback()` beside `debug_chunk_lengths`) and one assertion each would close it. (ii) (a) prints only steps 1 and 40, both -1e+30; the real distances of steps 5-35 are
   compared but never shown or required: assert that some step compared a finite value. (iii) The single-query-object throw (`fold_round`) has no case; with `debug_set_raw_capacity(1)` on
   this scene it would run in milliseconds.
4. **Minor — the sweep still synchronises twice and trusts the CCD's ranges without a guard.** `prepare_other` (`:1682`) does a `thrust::reduce` whose result comes to the host and a
   `thrust::sort_by_key` (temporaries by `cudaMalloc`/`cudaFree`: the allocations a step are unchanged, 527.38). The plan writes the call and the report rules on it; but the CCD's pt pass left the
   same boxes' order in the tree, and nothing between it and the sweep touches either, so the call could go (a later item, to be named in the measurements' paragraph, which says what stays).
   If it stays or goes, a comment at `:1672` should record the sweep's dependency: `last_ranges_[0]` fit the buffer and `box_v`/`tri_tree` are unchanged since the CCD that produced them; a
   change that refits the tree or rewrites `box_v` after the CCD would make `k_dcd_pt` clamp silently at `cap` and miss pairs.
5. **Minor — doc nit in `doc/aero-s7-measurements.md`.** The paragraph says "the step is 405.6 against 403.3 ms" while the row says 404.9 / 402.8: both reproduce (the ledger's `total_ms` over
   the steps after the 10th: 405.67 / 403.42; the sum of the five phase means over all steps: 404.94 / 402.76), the paragraph does not say which it quotes.
6. **Minor — test hooks in the production classes.** `ContactSystem::debug_set_raw_capacity`/`debug_chunk_lengths` (`contact_system.cuh:169-172`), `Stepper::debug_inject_violation` with a
   `const_cast` write into the contact system's words (`stepper.cu:694-696`), `Impl::raw_cap_` replacing a constant in a dozen call arguments. Accepted for the coverage they buy (and the plan's own
   interface asks for the stepper's), and none is reachable by the solver. Two small things: `last_ranges_[1]` (the ee ranges, declared `:1121`, assigned `:1485`, `:1203-1224`) is written and never read, and `chunk_counts`
   (`:1118`, the sync path's) beside `chunk_counts_` (`:1119`, the CCD's) differ by one underscore.
7. **Minor — two step numbers in one line.** `frame N` is the 0-based counter before the commit, `step S` = `steps_committed_` is 1-based (S = N + 1 whenever nothing else moves `frame`), and the
   ledger's `step` column is 0-based; a reader matching `step 41` to the ledger's row 41 is off by one. `stepper.h:187` says what S is; say also that it is N + 1 and not the ledger's index.

## Notes for Tasks 14+ (not findings)

- `candidates_and_hits` still opens with three synchronous `DeviceVar::set` calls (`cand_count`, `alpha_bits`, `pres_count`), about 27.5 of the 951.69 syncs a step; `prepare_other` is about
  two more per CCD pass. A one-thread reset kernel as `k_dcd_reset` does it would take them without a new mechanism.
- The step-end readback's stream scope is unchanged (everything is on the legacy stream or a blocking stream); Task 14's move of the Newton step onto the PCG's stream keeps the sweep's
  ordering only while that stream stays `cudaStreamDefault`.
- Process note (the hold tool): `aero_s7.py hold <who>` waits for every other `HOLD.*` file before it takes its own (`take_hold`), so a hold requested while a build's hold stands does not return; my
  second request (an optional re-run of the 485 files with `CS_CCD_PASS_READBACK=1`) was cancelled for that reason and is not part of the verdict.

C/I/M = 0/1/6
