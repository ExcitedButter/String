# S7 phase 2, Task 10 review - the air's commit on the device (P-RB14, P-RB15, P-RB21; the hand-off's addition, spec 9.2)

Reviewer: rp2t10. Worktree `.worktrees/s7-r-p2t10` (detached at f0d3319, built in its own `build/win-release-double`), 2026-10-27 08:05-08:30.
Range read: 6ce7072..f0d3319 (9aeef1d, 7c28a53, 8b92d0b, f0d3319), the report, the brief, the controller's ledger entries, the runs under
`output/s7/p2/t10/` and the traces under `output/s7/prof/p2/t10/`.

**Spec: ✅**
**Quality: Approved**

Findings: no Critical, no Important, six Minor. Nothing was fixed or committed. The code is bit for bit the host's by the tests, the
crosscheck and the byte checks; the one synchronisation left is where the report says and was there before.

## Findings

No Critical. No Important.

**Minor 1 - the "no synchronisation, no host read" contract overclaims** (`src/air/air_solver.h:222-231`, `src/air/air_solver.cu:852-860`,
the report's "outside the commit's own statements"). Two syncs remain on the device path and neither is in the contract text:
(a) `UpdateDryerAreas` (`src/air/boundaries.cu:233-256`) copies the dryers' face counts to the host (`thrust::host_vector h(counts...)`);
it runs inside `projectGradient`'s `applyVelocityBC`, which is the commit's own step 3, so "outside the commit's own statements" is a
stretch (it is outside the commit's *code*, inside Cirrus's call). It returns early only when `params.mBoxNumSolids == 0`, so it runs for
any scene with a box solid, not only "a scene with a dryer" (the report, concern 2). (b) Under the legacy profile (and the CG graph's
debug-log or crosscheck fallback) `projectSolveAsync` takes the synchronous `mSolver.solve` branch (`FluidEuler.h:512-531`), so the commit
syncs there; the report says so in its ruling but the header does not. Fix: name both exceptions in `commit_device`'s contract and in
`commit_device_body`'s header comment. `git diff 6ce7072..f0d3319 --stat -- src/air/boundaries.cu` is empty: the sync is not the task's.

**Minor 2 - `kErrCommitTriangle` is untested, and a test is cheap** (`robin.cu:728-736`, `air_solver.cu:132-133`; the report's concern 4).
`CommitReadoutAsync` takes `n_tri` as an argument; a test hook that passes a smaller `n_tri` (or a wall list with one triangle index
corrupted) would drive the atomicMin and the message ("air robin: mom_tan: wall N has no triangle of the sheet") in ten lines. Its
absence does not matter for production (the triangle index and the normals come from one build) but the word, its position in
`ThrowStepError` (after `kErrGaugeNotLeaf`, as the host order has MomTan after ReadJ and the gauge) and the zeroed terms are never run.
The atomicMin gives the smallest index, which is the wall the host's ascending loop would name first: read, not run.

**Minor 3 - a deferred NaN input leaves the air advanced** (`air_solver.cu:861-908`, `finish_step` `:828-849`). The host path threw from
`commit_body` before any state changed (`:1165-1166`); the device path has already run the solve on the NaN datum, advanced
`current_time` and `time_step_counter` and written NaN into the grid when `finish_step` throws. Recovery is `discard()` through a
snapshot (test (d) takes one). Under `SnapshotPolicy::WhenNeeded` (the default, `aero_simulator.cu:316`) there may be none. This is the
A2 deferral the phase already uses for the Robin input check, and a NaN w_c is a shell blow-up the driver cannot continue from anyway, so
Minor. Fix: one sentence in the contract ("the air's state is undefined after this throw; discard() restores it only with a snapshot").

**Minor 4 - the V4 air-ledger comparer compares cells at `%.10g`, not bits, and is not in the tree**
(`output/s7/scripts/p2/t10_air_ledger_compare.py:34-37`, reading the CSV the ledger writes at 10 digits). The "bit for bit" claim for
`J_norm` and `mom_tan` therefore rests on tests (a), (b), (e) (`SameBits` on the row, the crosscheck's `CompareBits`), which is
sound; the V4 verdicts add "equal to 10 digits plus the coupled bgeo, stats and sheet byte-identical" (the bgeo are driven by J_c and the
whole coupled loop, so a J_c bit error would show there). The report and §3.3 should say "10 digits" for the air ledger. The script lives
under `output/` (rightly uncommitted) so the check cannot be re-run from a clean tree; the 38 columns are all but `*_ms` and
`growth_calls` (the allocation tally, which differs by design: the new arrays grow once).

**Minor 5 - small stale or loose comments.** `robin.cu` `CommitSumsKernel` header: "The same instruction stream in every thread (no
divergence...)" - the two `k == 0 ?` selects on the pointer and on `fabs(x)` are predicated and harmless, but it is not literally the
same stream (and the same test of `k` is the lane-0 write at the end). `air_solver.h:248-253` says `last_commit_J` after a device commit
"is downloaded at the first call (one synchronisation), and by snapshot()": under `SnapshotPolicy::Always` that is one extra
`cudaMemcpy` pair a step after every device commit; the default policy takes few snapshots, but the cost is not stated. The plan's
`CommitSumsAsync(state, d_walls, n, normals, n_tri, rho)` signature differs from the built `CommitSumsAsync(state, n)` (the ruling for
8b92d0b covers it; the plan's text is not annotated).

**Minor 6 - the device path with zero walls and a Robin solve before the commit are covered only indirectly.** `CommitSumsAsync`
launches with `n == 0` "so that thread 0 writes `commit_on_device`" (`robin.cu:1250-1253`); no test has a sheet with zero walls on the
device path (`!mSheet` takes the host body, `air_solver.cu:792-797`). Tests (a)-(e) call `commit_device` without a Robin solve before it;
the production order (Robin solves, then the commit) is covered by `test_air_facade_device` (vi), the coupled V4 runs and the windows.
Not a defect found; a one-wall-less case would close it.

## Spec compliance (item by item)

- ✅ **P-RB14, the condition.** `air_solver.cu:800`: `mHasComponents && mComponents->n_open == mComponents->n && !mForceHostCommit`.
  `finish_step` reports `n_pockets` from `info.n_pockets = mComponents->n - mComponents->n_open` (`:662`): the same quantity, so "no
  pocket" is `n_pockets == 0` exactly. A pocket step takes the host path unchanged (w_c downloaded, the leak h A v, `commit_on_device`
  0): test (c), and my mutation that dropped the `n_open == n` clause failed (c) at `test_air_commit_device.cu:293`
  (`rec.commit_on_device == 0`).
- ✅ **P-RB15, the arithmetic.** Read against the host: `CommitReadoutKernel` (`robin.cu:709-737`): `jx = rho * f.tau * f.area * d` is
  ReadJ's `rho * tau * area * (double(y) - double(x))` (left to right, products only); `J_c = __dadd_rn(__dadd_rn(jx, -J_prev), -K)`
  is `J_x - J_prev_mat - K` (`air_solver.cu:1190` host); `D = __dadd_rn(d, -gauge_jump)` is the host's jump; the mom term
  `__dmul_rn(jump, __dadd_rn(__dmul_rn(tau, nv[a]), -[a == axis]))` with `jump = __dmul_rn(__dmul_rn(rho, area), D)` is MomTan's
  `m[a] += rho * f.area * jumps[w] * (tau * n[a] - [a == axis])`, each product rounded once, the addition `__dadd_rn`, no contraction.
  `CommitSumsKernel` (`:743-753`) sums four contiguous arrays on four threads from 0.0 in index order: J_norm of `fabs(J_c)`, the three
  mom components; the host sums are serial in index order. The host loops compile without FMA (the host flags are `/O2` with no
  `/arch:AVX2`, read from the build log). `MomTan` split into `MomTanSums` + norm: the statements are the same (diffed: `m[3]`
  zeroed, the empty-walls early return kept before the norm, the throw text identical). The per-wall bad-triangle check by atomicMin:
  smallest index = the host's first. **Run:** a mutation that reversed the three mom sums fails (b) at line 198 (mom_tan
  8.1489000410426211e-08 against ...426383e-08); one that dropped `gauge_jump` from D fails (b) at line 198 (mom_tan 8.1489000e-08
  against 8.1467352e-08). One mutation survived: `jump = rho * (area * D)` for `(rho * area) * D` - an equivalent mutant on these scenes
  (the wall areas are dyadic, `dx^2`, so both associations are exact), not a test gap.
- ✅ **P-RB21.** `IntervalCloser` (`air_solver.cu:94-104`) on `commit_body` (`:748` and the gauge interval `:1198`),
  `commit_device_body` (`:865`, `:880`), `robin_solve` (`:958`), `robin_solve_device` (`:1004`) - the plan's three sites plus the
  gauge cell and the new body. `close()` keeps the end event where the explicit close stood (`:753`, `:906` etc., checked each). The
  destructor calls `IntervalEvents::close`, which only records an event: no throw during unwinding. The probe's two intervals (`:1461`,
  `:1495`) and begin_step's four (`:613-653`) are explicit open/close with no throwing statement between them that the task touches;
  the plan names only the three. Capacity `kMaxRobinSolves + 16` = 80 (`air_stage_events.h:62`); a step opens at most 64 Robin + 2 walls + 1
  components + 1 gauge wall + 3 probes + 1 commit + 1 gauge cell = 73 (`start_step` clears the pool, `:524`).
- ✅ **No synchronisation and no host read on the device path** (the one exception below). `commit_device_body` and every call it makes
  read whole: `CommitDatumAsync` (`cudaMemcpyAsync` D2D on `cudaStreamPerThread`, three kernels), `projectDivergence`,
  `projectSolveAsync` (graph branch: `solvePcgGraphAsync`, result in the device record) and `WriteSolveSlot` (a slot kernel; the loop
  fallback writes the host values by `HostSlotKernel`), `WriteGaugeField`, `projectGradient`, `CommitReadoutAsync`, the D2D copy of J_c,
  `CommitSumsAsync`, `CopyLeafChannel`, `AdvanceCommitEnd`, `VelocityLinfAsync`: no `cudaMemcpy`, `cudaStreamSynchronize`,
  `cudaDeviceSynchronize`, blocking thrust policy or host read of a device value. The trace agrees: `commit.air` counts 10.32 -> 1.00
  synchronising calls a step (`checks/sync_rel_t2.txt:123`, `checks/sync_rel.txt:131`). **The one left** is `UpdateDryerAreas`
  (`boundaries.cu:233-256`) inside `applyVelocityBC` in `projectGradient`: it is exactly where the report says; it was there before
  (`git diff` of `boundaries.cu` empty; Task 2's trace counts the 10.32 including it, `DryerFacesKernel` is in both traces' top
  kernels); see Minor 1 for the wording. No other synchronisation is left. The legacy loop CG is synchronous inside
  `projectSolveAsync` by construction (and does not need to be otherwise: the plan's condition has no profile clause, and the
  windows are s7).
- ✅ **The deferred input check** (`kErrCommitInput`, `ThrowStepError` `:119-120`): the text `AirSolver::commit: wall {}: w_c {} (must be
  finite)` is `commit_body`'s (`:1166`) with `commit_bad` for the value; test (d) asserts the exact string with `nan`. Position in the
  error order: after the Robin input check, before the datum word. **`kErrCommitTriangle`**: Minor 2.
- ✅ **The crosscheck** `kCheckCommitDevice` (`air_solver.cu:912-951`) compares u_f, gamma_f, J_x, J_c, D, J_norm and the three mom sums
  with the host statements on downloads of the same w_c and sides, behind `if (mCrosscheck.flags & kCheckCommitDevice)`; nothing on the
  production path. Test (e): 140 comparisons, 0 mismatches (run). **`ForceHostCommit`** (`air_test_hooks.cu:870`) and
  `components_on_demand` / `last_commit_J` from the device arrays: read, and exercised by (a) (Q and mean_x, `last_commit_J` bit for bit).
- ✅ **The profiles.** Spec 6.0 / the profile rule (`doc/aero-s7-performance-spec.md:465-467`): "Changes that leave the arithmetic as
  it is (removing a synchronisation that feeds no decision, ...) apply in both profiles and keep the uncoupled baseline byte-identical";
  a key (`acceleration.<key>`, 9.3) is for a change whose arithmetic differs, because "under legacy every key means what it meant at
  83a5db6". The device commit is bitwise the host's (tests, crosscheck, V4 IDENTICAL under both profiles, legacy against `p2/ref`), so
  it needs no key and applies in both. The judgement stands. (The 485-file uncoupled baseline was not rerun; the task touches no
  shell code, and the air's V4 legacy rerun against `p2/ref` is the relevant check: concern 5 accepted.)
- ✅ **No `src/cirrus` change** (`git diff 6ce7072..f0d3319 --stat -- src/cirrus` empty; no IMPORT.md row owed). **C++17/C++20
  boundary:** the new test is C++17 linking `air`; `air_step_record.h` (standard library only) is the one header the C++20 side shares,
  and `test_air_facade_device.cu` now includes it beside `air_facade.h` (both C++17, no contact_solver or Cirrus header together).
- ✅ **Boundaries.** No `app/config`, `output/` or `build/` file in the range; the trailer `Co-Authored-By: Claude Fable 5.1` on all four
  commits; the commits' file lists match the plan's section (17 files, `src/air`, two tests, the tool, two documents).

## Correctness, line by line (what I read and what I concluded)

- **The record.** `StepRecord` grows by `commit` (SolveSlot), `commit_J_norm`, `commit_mom[3]`, `commit_bad`, `commit_on_device`,
  `commit_pad`; `error[]` gains two words (`kNumStepErrors` 11 < the reset block's 32 threads). `ResetStepRecordKernel` zeroes every new
  member (`:63-76`: the mom words on lanes 0-2, the rest on lane 0). The driver copies by `step_record_bytes()` = `sizeof(StepRecord)`
  (asserted in test (vi)); the build was `--clean-first`, and mine (a fresh worktree) is a full build.
- **`finish_step`'s check** (`:836-842`) catches a record copied before `CommitSumsKernel` ran for a device commit (path word 0, step
  device) and a stale device record for a host step (word 1, step host). It cannot catch a copy taken after the sums kernel and before
  `VelocityLinfAsync`'s max (the one-stream order makes that impossible in the driver: the copy is enqueued after the commit).
- **The datum kernel** gives `atomicMin` of the wall index, the smallest non-finite one; `CommitBadKernel` reads `w_c[w]` after it on the
  same stream.
- **D2D copies.** `w_c` into `w_c_d` and J_c into the caller's `d_J_c`, both `cudaMemcpyAsync` on the air's per-thread stream. The driver
  consumes `S.J_c` on stream 0 (`launch_ledger_sums`, `aero_simulator.cu:1436-1440`) and the blocking per-thread stream orders with the
  legacy default stream both ways (spec P3), as the old host path's H2D copy was ordered; no event needed.
- **`last_J_host_valid`, `last_J_walls`, `q_source`, `q_pending`.** `begin_step` sets `q_pending` false (`:252`), so a pending
  device-commit Q cannot outlive its step; `robin_enqueue` sets `q_source` 0 with its pending (`:1082`); the host commit sets
  `last_J_host_valid` true (`:1221`); `snapshot()` downloads first, `restore_snapshot` sets true and `mCommitOnDevice` false. Nothing in
  `src` reads `last_J_c`/`last_J_x` except the accessor, the snapshot and the hook (grepped), so begin_step cannot see a stale host
  vector. `EnsureSize` growth is `reserve` (contents kept) then `resize(capacity)`, so `J_c_d` and `commit_J_x_d` survive a growth.
  `commit_J_x_d` separate from `J_x_d` is right (the next step's Robin solves rewrite `J_x_d`).
- **Stream ordering of the new kernels:** all on the per-thread default stream with the existing air kernels; `UploadGaugeTerms` stages
  3 n doubles in the pinned buffer rewritten only after the next step's syncs (unchanged discipline).
- **The canary amendment (7c28a53), `git diff 9aeef1d..7c28a53 -- tool/` read whole:** `one_sided(key, when)`; `canary_in_band` one-sided
  before and after for the launch only (above idle by more than 10 % refuses; below passes); the PCG and the air step stay symmetric
  (`canary_within` loops all three keys with their own bands; the new pytest asserts the -6 % PCG before is refused); the gate logs the
  fast pass (`aero_s7.py:2234-2236`); the verdict note joins the before and after notes (`canary_fast_notes`); `rejudge` uses the same
  `canary_in_band`. Nothing else of the judgement changed. Section 1.9 of the measurements checks: the three refusals at 06:26:00,
  06:30:05, 06:34:11 read 5.5 against 8.1 (-32.1 %) in `scripts/p2/t10_windows_run1.log:3-5`; the controller's canary of 06:38 is in the
  ledger entry; the bound recomputed from the counting runs: 218.94 x 3.1 us = 0.679 ms = 0.30 % of 224.65; 189.91 x 3.1 = 0.589 ms =
  0.33 % of 180.47; 175.77 x 3.1 = 0.545 ms = 0.25 % of 214.32: the paragraph's 0.25-0.33 % holds.

## The tests (item 3)

- **Discrimination.** (a) the flat plate on the CG graph with three solvers (host, device, ForceHostCommit) compares J_c, last_J, Q, mean_x,
  channels 0-4, the CommitInfo and the row bit for bit; (b) the tilted plate (mom_tan 1.65e-9 non-zero, loop CG) is the only test with a
  non-trivial mom sum; (c) pockets on the host path with a leak recomputed from the walls (`h * sum A w_c`, not a constant); (d) the exact
  message, the step in progress, the discard, the redo; (e) the crosscheck on v6b. The test undefines `NDEBUG` (line 22), so the asserts
  run. The pytest `test_the_launch_band_is_one_sided_before_and_after_a_run` covers -32 % before (started, named), before and after
  both named, +12 % before refused after three tries, +12 % after refused, and the PCG's -6 % before refused.
- **My mutations** (worktree, reverted with `git checkout`, rebuilt, retested; nothing committed):
  1. `D = d` (gauge_jump dropped): (b) fails at `test_air_commit_device.cu:198` ("the commits differ", mom_tan 8.1489000410426211e-08 /
     8.1467352398603306e-08).
  2. the three mom sums read in reverse order: (b) fails at `:198` (mom_tan ...426211e-08 / ...426383e-08, a 1.4e-14 relative difference,
     so the test resolves a pure reordering).
  3. the device path forced for pocket steps (`n_open == n` removed): (c) fails at `:293` (`rec.commit_on_device == 0`); (a) and (b)
     pass first.
  4. `jump = rho * (area * D)`: passes - an equivalent mutant (dyadic areas), see above.
  The tree is restored (`git status` clean), the two device tests rebuilt and rerun: OK.

## The evidence (item 4)

- **Windows' verdicts** (`run.json`, `canary_*.json`): all six plain windows `verdict: idle`, `why: []`, no `verdict_note`. Task 10's
  canaries: launch 8.4/8.3 (E4), 8.2/8.3 (glide), 8.4/8.3 (teaser) us before/after; PCG 21.93-22.03 us; air step 55.3-58.5 ms - the 8 us
  state, in band, no fast-mode note. (Task 2's before windows had the fast mode after the run: E4 5.5, glide 5.9 us - the two sets differ in
  the launch state after the run only, by the ruling's own bound 0.3 %.)
- **Runners.** The plain windows, counts and V4 runs carry `binary_sha256` 90ebc26f...203881 (`aero_run_p2t10b.exe`); the `_a` runs
  003c09e6...bc6e (`aero_run_p2t10.exe`); `t2/*_40f` carry Task 2's 1824bdd3...cb4c. No run on the wrong runner.
- **Recomputed from the ledgers** (means over all rows, my script): `commit_ms` E4 20.351 -> 20.096, glide 18.306 -> 18.051, teaser 10.202 ->
  9.955; the air ledger's own 20.301 -> 20.050, 18.256 -> 18.004, 10.166 -> 9.917; the step 225.175 -> 224.651, 180.505 -> 180.466, 214.418 ->
  214.316; `api_syncs` (counting runs, from step 10) 228.265 -> 218.941, 198.221 -> 189.912, 183.767 -> 175.767; launches 2056.5 -> 2059.1,
  1753.5 -> 1756.4, 1504.1 -> 1507.1; `n_pockets` max 0 in every window and counting run. The `_a` windows' E4 `commit_ms` 21.886 (step
  225.893). All equal §3.2's two rows a window and the report's table.
- **The gate's reading (K 4.0590 -> 4.0513, Newton, Poisson iterations within 0.2 %).** Task 10 moves no bit; the 0.2 % is run-to-run. Evidence:
  Task 2's own E4 attempts read K 4.0590, 4.0538, 4.0551, 4.0545 (`t2/e4_40f`, `_shared1..3`), Task 10's two runners 4.0513 and 4.0513; the
  per-step ledgers of two runs of the *same* code diverge from step 1 (`J_norm` differs from row 1 between `t2/e4_40f` and `t2/e4_40f_shared1`,
  and between `t10/e4_40f` and `t10/e4_40f_a`), the sweeps differing from step ~600 on - the particles' atomics. Task 10's 4.0513 is 0.06 %
  below Task 2's lowest, inside the spread.
- **The synchronisations' classes** (`checks/sync_rel_t2.txt`, `sync_rel.txt`): `commit.air` 10.32 counted / 10.32 round trips / 2.43 blocking ->
  1.00 / 1.00 / 0; the step 228.25 -> 218.93 (-9.32); the other ranges unchanged. `sync_rel_a.txt` vs the plain: `CommitSumsKernel` 2.018 ms a
  step (157.4 ms / 78, `prof/.../sync_rel_a_e4_graph_cuda_gpu_kern_sum.csv`) against 0.099 ms (7.72 ms / 78) after 8b92d0b; `CommitReadoutKernel`
  2.10 -> 3.0 us. The commit.air range's wall in the trace 1302.8 -> 1249.9 ms (16.70 -> 16.02 ms an instance, profile run).
- **The byte checks** (`checks/*compare*.txt`): `V4 VERDICT: IDENTICAL` x4 (s7 and legacy, each runner), `AIR LEDGER VERDICT: EQUAL` x4.
  The comparer compares 38 columns (all but `*_ms` and `growth_calls`, the allocation tally) at the CSV's `%.10g` (Minor 4); the coupled
  bgeo/stats/sheet byte comparisons are the exact ones.
- **Concern 1 (commit_ms 17.5-19.5 expected, 20.10 measured).** The report's explanation is supported by the traces. In Task 2's trace
  `commit.air` is already GPU-busy 0.939 of its wall (1223.9 of 1302.8 ms: `sync_rel_t2.txt:76`); after the change 0.968 (1210.2 of 1249.9,
  `sync_rel.txt:76`). The ten round trips' host time was 13.70 ms of a 16.7 ms commit, i.e. the host *waiting* for the GPU's CG and gauge
  work, not bubbles; the idle fraction available to remove was about 1 ms a step and the change removed 0.68 ms in the trace (0.26 ms in
  the unprofiled ledger). The 2.0 ms sums kernel cost 1.5 ms of `commit_ms` one-for-one (21.886 vs 20.351 at +1.535), the signature of a
  GPU-bound commit. The gap is the plan's expectation model, not a defect of the change: it priced the round trips as pipeline bubbles.

## The rulings (item 5)

1. `commit_J_x_d` separate from `J_x_d`: sound (the Robin solves rewrite `J_x_d`; the snapshot needs the last commit's).
2. `last_J_walls`: sound (a growth keeps contents; the device arrays are written by the device commit only).
3. `finish_step`'s `commit_on_device` check: sound; what it catches and cannot is above. Cost of a misuse: a throw.
4. `commit_pad`: sound (the record is copied by size; tail bytes are defined; size unchanged).
5. Device-to-device copies as `cudaMemcpyAsync`: sound; the plan's "approximately 2 counted" is the counter's, the measured -9.32 stands.
6. `MomTan` split: sound, diffed.
7. The device path under both profiles: sound under spec 6.0 / line 465-467 (no key for a bitwise replacement); legacy V4 IDENTICAL to `p2/ref`.
   One qualification: the legacy commit keeps its syncs (Minor 1), as the ruling states.
8. Test (a) on the CG graph with a third solver, (b) on the loop CG: sound; the two slot kernels and the hook are exercised.
9. The closer also on `commit()`'s and the gauge cell's intervals: sound.
10. 8b92d0b (the per-wall mom terms in the readout kernel, contiguous sums): sound. It reads P-RB15's "ProbeSumsKernel's form" as the
    plan's text asks; bits unchanged (tests, crosscheck, both V4s, the mutations above); the plan's kernel body cost 2.0 ms a step, measured
    with the trace, kept as `_a`. The bad-triangle check per wall by atomicMin gives the same wall.
11. The synchronisation "before" as a new trace of Task 2's runner, and the `_a` names: sound (like-for-like; the `_a` evidence is named in
    §3.2 where used).


## What I ran

- Built in the worktree only (`win-release-double`, arch 89): `test_air_commit_device`, `test_air_facade_device`, `test_air_robin`,
  `test_air_gauge`, `test_air_facade`; second pass for the new targets; no `aero_run`.
- GPU tests under `HOLD.rp2t10` (each hold released at once; no `aero_run*`/`cs_run` process, no `TIMED_RUN_IN_PROGRESS` at any start;
  `nvidia-smi` listed only desktop graphics clients):
  - `ctest -R "test_air_commit_device|test_air_facade_device"`: 2 of 2 passed (3.5 s and 0.5 s).
  - `test_air_commit_device`: (a) 676 walls, J_norm 1.582323e-07, mom_tan 0, commit_iters 15; (b) 1052 walls, J_norm 1.873259e-07,
    mom_tan 1.653951e-09, commit_iters 22; (c) leak 7.656250e-05 per pocket (sum 1.531250e-04); (d) "AirSolver::commit: wall 3: w_c nan
    (must be finite)", the redo 15 iterations; (e) "v6b's air, 20 steps (20 on the device path): 140 comparisons, 0 mismatches"; "test_air_commit_device: OK".
  - `test_air_facade_device`: "(vi) step 2's commit_device: the record's commit slot 16 iterations, residual 7.539629e-07, the CommitInfo's; the
    leak 0" and OK (the report quotes 7.539697e-07: the facade scene's CG residual differs at the 5th digit between runs - the test asserts
    record = CommitInfo within one run, not across runs).
  - `test_air_robin`, `test_air_gauge`, `test_air_facade`: passed. (`test_air_robin_device` matched my regex but was not built: not run.)
  - the three mutations above (each: edit, rebuild `test_air_commit_device`, run, revert).
- Pytest: `test_aero_s7.py test_aero_v7.py test_compare_glide.py` in the worktree: **130 passed**. I also ran all of `tool/plane` from the
  main checkout (7 min of CPU, no timed run was going): 6 failed, 576 passed, 32 skipped; the failures are in other files (for example
  `test_relax_plane.py::test_committed_obj_is_the_relaxed_generator_output`, `test_throw_glide.py::test_the_s4_schedule_is_unchanged`),
  not the files Task 10 touches; not investigated.
- Not run: the full ctest (82 of 82 is the implementer's record, `tests/ctest.log`), `test_couple_*` (would need the coupled build), any timed run.
- No permission prompt refused an action. Scratch in the session temp only; nothing written on C: except that scratch.

C/I/M = 0/0/6
