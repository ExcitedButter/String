# S7 phase 1 — the final whole-branch review (the controller, Claude Fable 5.1, 2026-10-26)

Branch `s7-perf` against `dev` (the merge-base 31eaf9e, which is `dev`'s head). Reviewed: the branch-level invariants by the controller;
the whole diff by three readers (the air and Cirrus; the shell and the coupling; the apps, tests and tools — `final-review-notes-*.md`)
whose findings the controller verified against the code before ruling; the per-task reviews (every task 0–20, 7b and 16b reviewed and
approved after its fix rounds; the review files beside this one); the documents; and the final tree's checks below.

## Verdict: Approved for the tag `s7-phase1`

Two fix rounds came out of this review and are merged (A: 808d81d; B: c249fe0); Task 16b (d932151) merged after them; the final tree was
rebuilt from clean and passed every check (§5). The code is complete for phase 1 as the plan writes it; the headline and the budget miss
are the step policy's and are reported as such.

## 1 The branch-level invariants (the controller, 2026-10-26 03:27)
- 202 commits before the fix rounds (223 at the tag), every one with the trailer; nothing under `output/`, `build/`, `.superpowers/` or
  `.worktrees/` committed.
- No committed scene, config or asset changed (`app/config`, `scene`, `asset`, `examples`: an empty diff). The new behaviour sits behind
  the `acceleration` section, absent from every committed config; its eight keys default to the legacy behaviour under the legacy
  profile and the s7 behaviour under the s7 profile (the shell reader's table).
- The C++17/C++20 boundary: no translation unit includes both a shell/contact header and a Cirrus header; `air_types.h` and
  `air_facade.h` are Cirrus-free; `src/couple/air_model.cu` includes no air header; the standards per target as the spec writes them.
- IMPORT.md: every Cirrus file the phase changed carries S7 rows with its items (Task 20's audit per commit; the air reader's 6 of 6 rows
  against the diff); the preamble one sentence with its clauses through every merge.

## 2 The readers' findings and their disposition
- **Important, fixed (fix round B, a33cf69):** the tile pool's reservation had no ceiling (`FluidEuler.h:345`: 4 × ring × first-grid
  tiles in one cudaMalloc, about 0.4 MB a tile — 21.5 GiB on the open-sides heavy scene, which is why that test paged where 83a5db6 ran).
  Now `min(4 × ring × tiles, max(ring × tiles, 0.5 × free))` with growth beyond it at the high water; the heavy test passes (395 s on the
  final tree; the pool 9.6 GB).
- **Important, fixed (B):** `AddWarpCount` reduced over `__activemask()` (`FlowMap.h:55`; the A15 evidence counters, not the physics) —
  undefined under independent thread scheduling; now the coalesced-threads idiom; every count equals its host recount.
- **Important, a documentation precision (README, a856725):** `--profile legacy` reproduces the shell-only outputs byte for byte; the
  coupled step's device algebra runs under both profiles (D1–D5) and agrees with 83a5db6's host algebra to about 1e-15 relative, within
  the spec's §3.4 tolerance (Task 16's review).
- **Important, fixed (fix round A, b33d50e):** a timed run that could not be pinned to the measurement set was only logged (every timed
  row of the phase carries the P-core mask; no number affected) — now the verdict "unpinned", repeated like a shared run;
  `test_device_arena` passed if the arena served nothing; `test_air_graph_feasibility` passed vacuously without the conditional node;
  `--set` accepted comment keys and null and misnamed a missing argument.
- **Minors fixed (A and B):** the task reviews' leftovers (Task 11's M-3/M-4/M-7, Task 17's N-1 and three nits, Task 16's M-5, Task 15's
  M-1/M-7, Task 14's M-6 as a recorded limitation), the spec's S3 and capped-steps amendments, the exit-6 message, `StepPolicyInputs::C`,
  the step record's leak on a throw, the host Robin call's nu error word, `fr_h2`/`fr_scalar` by `loose_resize`.
- **Minors recorded for phase 2** (the reader notes carry file:line): the air — an interval left open when `robin_solve` throws;
  `IntervalEvents`' 64 against `kMaxRobinSolves` 64; no capture guard on the arena's thrust-temporary path; unchecked CUDA returns on
  `HAGrid.h`'s asynchronous paths; the "CalculateNeighborTiles once per generation" block copied six times; dead code (`last_dt_cfl`);
  stale comments and counts; process-wide `static` buffers in `ReseedParticles` and `MakeTiles`; the record handoff's size unchecked;
  the labelling's passes before an invalid topology is reported; the serial sums of `ProbeSumsKernel`; its test gaps. The shell — on the
  device path the PCG "no iterate" error, the deferred refusals and `commit_finish`'s wall error are thrown after state has changed (the
  discard path's invariants to be stated); `pcg_fused.cu`'s per-process `static` cache; `step_policy.cu`'s ceil for x > 2^31 (unreachable
  with the checked inputs); `last_stats().stage_ms` host times after S1 unless timing is on. The tools — the docstring's stale 5 %;
  `trace_report`'s misplaced docstring; a silent tasklist failure during a timed run; a shared run with a non-zero exit reported as 5; no
  child cleanup on an exception in the poll loop; the process poll's regex; `--profile`/`--canary` argument gaps; duplicated test
  generators; the canary's upper median; a stale toolkit number in a comment. Also Task 11's M-3 remainder (the march digest, the
  sampler hook) and the 3.7 % / 2.6 % silent-zero NFM samples.

## 3 The gates and the measurements (the record)
- The fidelity gate (Task 18, its review and fix round, the legacy-step teaser row): the glide 18 of 18 by the repeat rule against this
  machine's B1 (one of three C = 0.5 runs lands 12 frames early, exactly at the ±0.06 s tolerance); the invariants over every flight; the
  demos 7,006 of 7,006 and the 485 files byte-identical; V4 to the digit; the order test 0.980–1.270; ctest 80 of 80; the oracle the
  baseline's distribution; the heavy open-sides test passes since fix round B.
- The cost (Task 19, its review and two fix rounds): the glide end to end 43.82 min per simulated second against B1's 65.21 — **1.49×**
  (the step policy 1.17×, the rest of phase 1 1.27×); the 40-frame windows 1.48× (E4), 1.55× (the glide), 1.33× (the teaser); **the
  target 6–8× and the budget 2.1–2.8× are missed**: per step the tree is inside the budget's range, but C = 0.5 — chosen by the fidelity
  gate — runs 7,800 steps a simulated second where the budget assumed 4,000. Phase 2's budget at C = 0.5: 13.0–21.5 min per simulated
  second on the factor path.
- The item gates: allocations met over the flight and, after Task 16b, on the floor (390 of 390 floor steps with growth calls → 2, every
  remaining call a logged high-water growth); synchronisations missed on every reading (241 counted a step; about 74 blocking on E4 whole
  against 70 — phase 2's list); launches met; the Poisson iteration's busy fraction met (≥ 0.968); the adaptation met; steps a frame met;
  D8 met; A15 within (the landing's exposure, read at equal time after touchdown).
- The protocol's final rules (the rulings of 2026-10-25): the canary's bands 10 % on the launch round trip and the air step, 5 % on the
  PCG, before and after a run each the median of three; the in-run check from step 1,000 for whole runs of 3,000 steps or more on a
  two-regressor work-mix fit; the idle values of 2026-10-22 re-taken at phase 2's start; an unpinned timed run is no idle sample.

## 4 The recorded limitations (for the tag and the owner's report)
The touchdown margin; the capped steps after touchdown (10–16 % of the floor steps) and in the teaser's release transient (the C = 0.5
step's: the legacy step caps 0 of that window's 185 steps); the synchronisation gate; S3 built, measured and not adopted; the silent-zero
NFM samples (2.6 % glide, 3.7 % E4); Task 15's pipelined kernel behind its key; a replay-time launch failure of the Newton graph aborts
the run (a capture refusal degrades); the ncu table not measured (the owner's performance-counter permission); the coupled run's own
run-to-run spread (the air's non-reproducibility: E4's first contact pair 1.0945 s against 1.1419 s on the same binary); the (d5) march
digest and the sampler hook (Task 11's M-3, phase 2).

## 5 The final tree's checks (`output/s7/scripts/final/final_checks.sh`, 2026-10-26 06:49–08:16; the source e265281, the same code as
the tagged commit — the commits after it are documents)
- The main checkout rebuilt `--clean-first` on CMAKE_CUDA_ARCHITECTURES 89: 0 errors (`p1/final/build.log`); the binaries' SHA-256 in
  `p1/final/binaries.txt`.
- ctest whole under HOLD.ctl: **100 % tests passed, 0 failed out of 80**; the heavy open-sides test (`AERO_RUN_HEAVY=1`): **passed, 395 s**.
- The 485-file uncoupled baseline: **485 identical, 0 differ, 0 missing; stats.csv 0 cells differ**.
- The coupled V4 σ_s 55 k8 scene, 3 frames, s7: **IDENTICAL** against `p1/t16` (surfaces, stats) and `p1/t17f1` (surfaces, stats,
  `sheet.csv`).
- The tool's three test files: 123 passed; `pytest tool/plane`: 569 passed, 32 skipped, **6 failed — the ruled asset-regeneration byte
  checks of 2026-10-22** (`test_bake_hand` ×3, `test_dryer`, `test_relax_plane`, `test_throw_glide`'s schedule, the largest difference
  3.6e-15).
- The six demos: **7,006 identical, 0 differ, 0 missing; stats.csv 0 cells differ**.

## 6 The tag and the merge
The tag `s7-phase1` (annotated) on the commit that carries this verdict; `s7-perf` merged into `dev` as a merge commit (`--no-ff`),
not pushed. The worktrees under `.worktrees/` hold `output` junctions: remove each with `cmd /c rmdir <wt>\output` before
`git worktree remove`.
