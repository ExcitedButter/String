# S7 phase 2, Task 5 review (the probe's three solves at 1e-4, `acceleration.probe_tol`; 4812b66 + 6bcd3a8)

Reviewer: sonnet, worktree `.worktrees/s7-r-p2t5` (detached 6bcd3a8), 2026-10-27 09:30-09:56.

Spec: ✅
Quality: Approved (after the fix round abde432; the first round: Needs fixes, one Important)

## Findings

1. **Important** - `test/test_air_probe.cu:361-396` (case (g)): both twin solvers run the loop CG (neither calls `set_cg_graph(true)`; the
   file's only `cg_graph` mention is a comment at :271). The production s7 path is the CG graph: `SolveWallsClosedAsync` ->
   `solvePcgGraphAsync(grid, 1000, tol, ...)` (`robin.cu:1267`). Mutation of mine: `robin.cu:1267` `tol` -> `1e-6` (the tolerance
   not forwarded to the graph solve), `test_air_probe` rebuilt and run under my hold: **still `test_air_probe: OK`**, with (g)'s same
   numbers (33 against 45, 138 against 198). No test fails on that mutation; only the windows' `probe_iters` (110.0 -> 79.0) show the graph path
   honouring the key. Fix: run (g)'s twin pair a second time with `set_cg_graph(true)` on both solvers (the same assertions; the
   iterations of b fewer than a's), or parameterise the loop over `{false, true}`. (The graph itself is sound: `GMGSolver.cu:~808`
   compares `v.rel != rel` and recaptures, `CgStartKernel` takes `rel` at capture; the probe is variant 0, the commit and the Robin
   solves carry wall blocks and so other variants; no thrash is visible, `probe_ms` fell as the iterations did.)
2. **Minor** - `test/test_air_probe.cu:263`: a stray unindented `// (g) S7 phase 2 Task 5: ...` comment sits between `solver.flush_ledger();`
   and the unrelated ledger-file block (a duplicate of the header line :37). Delete it.
3. **Minor** - the V4 coupled-ledger check of `mom_err_bound` is vacuous: in `v4_55_k8_s7` and Task 10's reference the column is 0 in all
   30 rows, because V4 runs `beta_rule` 0 (R0): the bound is `2 sum (beta_f + m_a,f)(...)` over the added mass "in force", and with R0
   none is in force (the probe only fills `m_a_trace` for display). So `v4_mom.py`'s "mom_err_bound 0.000e+00" proves nothing about the
   spec 436 row ("`mom_err_bound` within 1e-4"), and the §3.3 sentence "the trajectory does not depend on m_a" holds for R0 only. The
   E4/glide/teaser windows are R0 too (`beta_rule` {0} on every row) and are not bitwise reproducible run to run (Task 10's own
   `e4_40f` against `e4_40f_a` already differ in `J_norm` from row 1), so no scene in the evidence puts a 1e-4 `m_a` into a
   trajectory. Fix: say so in §3.3 (one sentence); a scene with R>=1 is a later task's evidence, not this one's.
4. **Minor** - `doc/aero-s7-measurements.md` §3.2 ("the cause was not measured") and the report's concern ("unexplained"): the data
   explain it. See "The evidence"; add the two sentences (iterations affine in decades; the plan's -0.9 based on 2.8 ms amortized).
5. **Minor** - `air_solver.cu:851-852` and `air_solver.h:223-228`: the M1 sentences were spliced into existing comment lines, leaving
   lines of about 230 characters (`... Cirrus's): the gauge terms' sizes; the datum u_f = ...` and `... FluidEuler.h:512-531): the same
   statements by kernels, ...`) against the file's ~140. Re-wrap.
6. **Minor** - traceability: `p2/t5/v4_55_k8_{s7,legacy}/run.json` record `head fa34719` with `status` M on 16 `src/` files (run at
   08:59/09:00, the code committed at 09:01:36). The binary's SHA-256 is the frozen runner's `0bd1dec2...ce4cde`, the same as every window's
   (whose `head` is 4812b66, status clean), so the V4 verdicts stand by the hash; the report says so only for the windows. One line in
   §3.3 ("the V4 runs preceded the commit; the binary is the same by hash") closes it.

## Spec (each item, file:line)

- Key `acceleration.probe_tol`, s7 1e-4 / legacy 1e-6: ✅ `acceleration.cpp:62` (`value_or(s7 ? 1e-4 : 1e-6)`), `acceleration.h:34,72`; `resolved_config.json`
  of `e4_40f` reads `1e-04` ... `0.0001`, of `v4_55_k8_legacy` `1e-06`; the banners read `probe_tol 0.0001` / `probe_tol 1e-06` (the logs).
- Path key -> solve: ✅ `resolve_acceleration` (`acceleration.cpp:62`) -> `aero_simulator.cu:498` `air->set_probe_tol(acc.probe_tol)` -> `AirModel`
  virtual no-op (`air_model.h:154`; the only override is `FacadeAir`, `facade_air.cu:243`) -> `air::Air::set_probe_tol` (`air_facade.cu:149`, through
  `Forward`, so the exception type passes) -> `AirSolver::set_probe_tol` (`air_solver.cu:1363`) -> `probe_enqueue` (`air_solver.cu:1533`)
  `SolveWallsClosedAsync(..., mProbeTol)` and `WriteSolveSlot(..., mProbeTol, ...)` (:1534) -> `robin.cu:1267` `solvePcgGraphAsync(grid, 1000, tol, ...)`
  (loop: `robin.cu:891` `solver.solve(..., tol, ...)`). The graph is re-captured when `rel` changes (`GMGSolver.cu` variant check `v.rel != rel`) and the
  tolerance is read at capture by `CgStartKernel`.
- Refusal outside (0, 1e-2], NaN included, naming `probe_tol`: ✅ setter `air_solver.cu:1363-1366` (`!(tol > 0 && tol <= 1e-2)`, `std::invalid_argument`),
  parser `scene_desc.cpp:872` (`check(...)`, "must be in (0, 1e-2]", key path `acceleration.probe_tol`; `as_number` at :867 refuses "x"), banner
  `%g` at `acceleration.cpp:113-117`; tested: `test_scene_config.cpp` ("x", 0, 0.5), `test_air_probe.cu` (g) (0, -1e-4, 0.1, NaN). The writer round trip: `scene_desc.cpp:1307`, tested.
- Default 1e-6 on both signatures: ✅ `robin.h:195,258`.
- **Commit untouched**: ✅ `air_solver.cu:877,878,1307` still `1e-6` (`projectSolveAsync(..., 1e-6)`, `WriteSolveSlot(..., 1e-6, ...)`, `WarnNotConverged(r.commit, 1e-6)`); the Robin
  solves `air_solver.cu:959-992` too. The probe is the only caller of `SolveWallsClosed*`.
- No `src/cirrus` change: ✅ (`git diff fa34719..6bcd3a8 --stat -- src/cirrus` empty). C++17/C++20 boundary: ✅ (no header of either added to a unit of the other; `scene_desc.h`, `acceleration.h` are plain).
- Legacy bit for bit: ✅ `checks/v4_legacy_compare.txt` `V4 VERDICT: IDENTICAL` (309 coupled-ledger rows, no non-clock column differing) and `v4_legacy_air_ledger.txt` EQUAL (38 columns).
- `app/config` unchanged: ✅ (empty diff). Nothing under `output/` or `build/` committed: ✅ (0 files). Trailer on both commits: ✅ (`Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>`; the repo's env.md form).

## The folds (`folds-t5.md`)

- M1 (contract text names the dryers' readback and the legacy loop CG's synchronous solve): ✅ `air_solver.h:223-228`, `air_solver.cu:851-852` (accurate: `boundaries.cu:233-246` copies the counts to a host vector
  for any `mBoxNumSolids > 0`; `FluidEuler.h:512-531` is the synchronous branch). Formatting: finding 5.
- M3 (the air's state after a deferred-NaN throw): ✅ `air_solver.h:236-237`, true to `restore_snapshot` (`air_solver.cu:1654` throws `logic_error` "restore without snapshot" with none).
- M5 (`CommitSumsKernel` header, `last_commit_J`'s snapshot cost): ✅ `robin.cu:736-739` (the predicated selects and the store's branch described correctly), `air_solver.h:258-260`.
- M2 (case (f), hook): ✅ `test_air_commit_device.cu:351-387`; hook `air_test_hooks.h:198-200`, `.cu:871`, `AirSolver::set_test_commit_triangles` (`air_solver.cu:1340`), used at `air_solver.cu:892-893`
  as `mTestCommitTriangles >= 0 ? it : int(normals.size())`: inert by default (-1), one predicted host int select per step, nothing on the device path. The throw is the smallest wall
  (the test asserts `rec.error[kErrCommitTriangle] == first`, the first wall with `triangle >= max_tri`, and the message's wall number); the discard after the snapshot is silent. I ran it: "(f) ... wall 232 (tile 62, cell 288, axis 2) has no triangle of the sheet".
  The first version's 0xc0000409 is the test's uncaught `logic_error("restore without snapshot")` from `discard()` (`air_solver.cu:1654`), a clean exception, not a fault in the device path; in production it
  is the caller's `discard` after a failed step with `SnapshotPolicy::WhenNeeded` and no snapshot: a throw, and exactly what M3's sentence now documents (Task 10 review Minor 3 stands).
- M4 (`tool/aero_ledger_compare.py`): ✅ read whole. `air`: every column but `*_ms` and `growth_calls` compared as text (38 columns), the expected columns named by the caller (`--expect`; none built in),
  exit 0 only with equal row counts (> 0) and no unexpected column. `mom`: all but `*_ms`, `api_*`, `growth_calls`, `graphs` exact except `--rel` (default `m_a_trace,mom_err_bound`), each within
  `|a-b| <= tol max(|a|,|b|)` per row, equal values (zeros included) skipped, a zero against a nonzero is relative 1 (fails), NaN against a number infinite, a missing rel column fails. The two pytests
  discriminate (a differing cell is named and fails; 4e-4 over the bound fails; another column differs; zero against 1e-20 fails; clock/`api_*` ignored). `v4_mom.py` is a thin wrapper
  (everything the check needs is in the tree's tool/; the wrapper itself is under ignored `output/`, as the rule wants). §3.3's sentence on the ten digits is amended. I ran the `mom` mode on the windows (below) and the pytests (132 pass).

## The evidence (recomputed from the ledgers with my own script; scratch under the session scratchpad)

Windows, Task 10 -> Task 5 (`air_ledger.csv` `probe`/`probe_ms`/`probe_iters`; coupled `ledger.csv` `air_ms`, `sweeps`, ...):

| | E4 | glide | teaser |
| --- | --- | --- | --- |
| probed steps | 78 of 1,560 (`probe` column) | 78 of 1,560 | 40 of 800 |
| `probe_iters` (3 solves, mean on probed) | 110.01 -> 78.97 (0.718x) | 110.58 -> 78.59 (0.711x) | 80.38 -> 55.48 (0.690x) |
| `probe_ms` on a probed step | 48.90 -> 35.65 (0.729x) | 47.64 -> 34.40 (0.722x) | 24.22 -> 17.14 (0.708x) |
| amortized (sum / steps) | 2.445 -> 1.783 (-0.662) | 2.382 -> 1.720 (-0.662) | 1.211 -> 0.857 (-0.354) |
| `air_ms` a step | 50.123 -> 49.396 (-0.728) | 44.643 -> 43.956 (-0.687) | 35.762 -> 35.463 (-0.299) |

All match the report and §3.2 to the digit. Gates: sweeps 4.0513 -> 4.0487 (E4), 3.1532 -> 3.1583 (glide), 3.3287 -> 3.3300; Newton 17.555 -> 17.551, 14.116 -> 14.125, 16.923 -> 16.913; Poisson iterations
23.179 -> 23.173, 23.555 -> 23.572, 18.859 -> 18.858; K_min 2.0 throughout: within 0.4 %, the run-to-run spread. The step 224.65 -> 223.96 (E4). All six window `run.json`: `binary_sha256` `0bd1dec2...ce4cde`, `head` 4812b66 (clean), verdict
`idle` (timed) / `untimed` (counts), launch 8.1-8.3 us, start 09:04-09:28; the V4 runs carry the same hash (finding 6); the counts runs' syncs/launches as the report (219/2059, 190/1756, 176/1507).

**The expectation's reading.** The time tracks the iterations (E4 0.729x on 0.718x, glide 0.722x on 0.711x, teaser 0.708x on 0.690x; a per-solve constant of about 1 % remains outside the CG loop). The iterations are not proportional to decades because they are affine
in them: the test's flat plate gives 45 -> 33 and the windows 110.0 -> 79.0 over the three solves, i.e. about 5.2 iterations a decade plus a constant of about 5.5 a solve, so 6 -> 4 decades is 0.71x, not 0.667x. The
-0.9 ms was based on §2.5's older amortized 2.8 ms (2.8 x 1/3 = 0.93); the before window reads 2.382: 2.382 x (1 - 0.7107, the glide's iteration ratio) = 0.689 against the measured -0.687 `air_ms` (and -0.662 amortized `probe_ms`). **The gap is explained**, nothing left
over beyond 0.025 ms (the spread); the concern in the report is not a defect.

Byte checks: `uncoupled` 485 identical, 0 differ (`checks/uncoupled.txt`); V4 legacy IDENTICAL, air ledger EQUAL (38 columns); V4 s7 IDENTICAL in 4 of 4 bgeo, stats, sheet, the coupled ledger differing in `m_a_trace` only; `v4_s7_mom.txt`:
`m_a_trace` 6.404e-09 (row 7) against 1e-4. **`mom_err_bound` is identically 0 in both runs** (all 30 rows, my count): V4 is R0 (`beta_rule` 0), no added mass in force (finding 3). The air ledger's three columns differ in **2 rows** because the probe
runs on steps 0 and 20 of the 30 (`probe` column rows [0, 20]) and the three columns are filled on probed steps only; the coupled ledger carries `m_a_trace` forward, so its row 7 differs too. I also
ran the `mom` mode on the three windows against Task 10's: they diverge from row 1 in `J_norm`, `dv`, `r_p` (as Task 10's own `e4_40f` against `e4_40f_a` do), so the windows give no bitwise comparison; the V4 pair is the check, as the report has it.

## The rulings

1. Starting the 485 run and the V4 runs despite the log's last line (the typo `POST-MERGE CHECKS OF TASK 2 DONE` for Task 10's queue, `p2_merge_t10.sh:152`): sound - the queue's last step ended 08:49:28 and no GPU process, hold or marker stood (my own `tasklist`/marker looks at 09:50 are empty too).
2. The unheld `test_air_probe` and first launches at 08:52: sound in effect (nothing else ran, no marker), and a deviation from the rule that a GPU test takes the hold; the report said so openly; no cost. Not a finding.

## What I ran

- Build (worktree `build/win-release-double`, `CMAKE_CUDA_ARCHITECTURES` 89, `FETCHCONTENT_SOURCE_DIR_*` pointed at the main build's `_deps/*-src` because GitLab refused the Eigen clone, 3 times): `test_air_probe`, `test_air_commit_device`, `test_scene_config`, `test_aero_run_options`, no errors.
- `test_scene_config: OK`; `test_aero_run_options: OK` (CPU).
- Under hold `rp2t5` (taken 09:50:45, released 09:51:13; again around the mutation run, released 09:54:15; GPU free of other compute processes each time; no timed run, no marker):
  `test_air_probe: OK` with (g) flat "sum m_a within 6.40e-09, M_dd within 6.40e-09 of tr M_a, the per-wall largest |dm_a| / max m_a 6.53e-06; 33 against 45 iterations", tilted "3.02e-09, 3.07e-09, 1.97e-05; 138 against 198", "set_probe_tol refuses 0, -1e-4, 0.1 and NaN naming probe_tol";
  `test_air_commit_device: OK` with (a)-(e) and "(f) the triangle check: air robin: mom_tan: wall 232 (tile 62, cell 288, axis 2) has no triangle of the sheet", (e) "140 comparisons, 0 mismatches".
- pytest `test_aero_s7.py test_aero_v7.py test_compare_glide.py`: **132 passed** (5.2 s).
- Mutations (reverted with `git checkout` of both files; the worktree is clean at 6bcd3a8): (1) `acceleration.cpp:62` s7 default `1e-4` -> `1e-6`: **`test_aero_run_options` fails** at `test_aero_run_options.cpp:137` (`s7.probe_tol == 1e-4 && leg.probe_tol == 1e-6`);
  (2) `robin.cu:1267` graph solve's `tol` -> `1e-6`: **`test_air_probe` still passes** (finding 1). I did not mutate the setter's bound or the loop path's `tol`; (g)'s four refusals and its 33/45 iterations cover them by reading.
- Not run: the whole ctest suite (the brief says the post-merge queue reruns it), `test_air_facade_device`, `aero_run`, any timed run. The first ctest failure and its fix: `git log` shows one version of `test_air_commit_device.cu` (4812b66 only), the fix test-only as the report says; `checks/ctest.log` 81 of 82, `checks/commit_device.log` OK.
- No permission prompt refused an action.

C/I/M = 0/0/0 after the fix round (first round 0/1/5)

## Fix round (abde432)

Re-read `git diff 6bcd3a8..abde432` (5 files: `test/test_air_probe.cu`, `src/air/air_solver.cu/.h`, the measurements document, the report). Header after the round: **Spec: ✅; Quality: Approved; C/I/M = 0/0/0.**

- Finding 1 (Important): ✅ fixed. (g) now loops `{loop CG, CG graph} x {flat, tilted}` with `a.set_cg_graph(graph), b.set_cg_graph(graph)` (`test_air_probe.cu:361-367`), distinct scene names per mode. Rebuilt `test_air_probe` (touched the sources; one pass) and ran it under hold `rp2t5` (taken/released 10:01-10:02, GPU free of others, no marker):
  `(g) flat, loop CG ... 6.40e-09 ... 6.53e-06 ... 33 against 45`; `(g) tilted, loop CG ... 3.02e-09 ... 1.97e-05 ... 138 against 198`; `(g) flat, graph CG ... 6.40e-09 ... 6.53e-06 ... 33 against 45`; `(g) tilted, graph CG ... 3.02e-09 ... 1.97e-05 ... 138 against 198`; refusals line; `test_air_probe: OK`.
  Mutation re-applied (`robin.cu:1267` `tol` -> `1e-6`), rebuilt, run under hold (10:02): both loop lines print, then **`Assertion failed: iters_b < iters_a, ... test_air_probe.cu`** on the first graph configuration; the line is `test_air_probe.cu:394` (`assert(iters_b < iters_a);`). Reverted with `git checkout src/air/robin.cu`, rebuilt, rerun under hold (10:03): `test_air_probe: OK`. Worktree clean at abde432 (detached).
- Finding 2 (stray comment): ✅ the line is deleted (`test_air_probe.cu:263`).
- Finding 3 (`mom_err_bound` vacuous under R0): ✅ the sentence is in section 3.3 and the report ("identically zero ... R0 ... a scene with R >= 1 is a later task's evidence").
- Finding 4 (explanation): ✅ section 3.2 and the report now give the affine iterations (5.2 a decade + 5.5 a solve) and the 2.8 ms base (2.382 x (1 - 0.711) = 0.69 against -0.687).
- Finding 5 (long lines): ✅ `air_solver.cu:850-854` and `air_solver.h:222-228` re-wrapped (a short orphan line remains in the .h at :227, harmless; the .cu line 854 still runs about 150 characters before its break). Not a finding.
- Finding 6 (V4 runs' head): ✅ the section 3.3 line is added.

**The hash.** The final tree's `aero_run` differs from the frozen runner's `0bd1dec2...` only by comments (the diff outside the test and documents is two comment blocks; I read it whole). Release code is semantically identical, the windows and V4 verdicts are tied to the frozen hash, and the line-number shift touches no emitted behaviour. Nothing more than the post-merge queue's V4 check on the merged tree is needed (that check, and its ctest, will exercise the merged binary); rerunning the windows for a comment re-wrap would buy nothing.

C/I/M = 0/0/0
