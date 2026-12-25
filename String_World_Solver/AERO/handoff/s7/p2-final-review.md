# S7 phase 2 — the final whole-branch review (the controller, Claude Fable 5.1, 2026-10-29)

Branch `s7-perf` against the tag `s7-phase1` (64e11c9; `dev`'s head before this phase's merge 6d1424e — the merge of phase 1's closing ledger entry after phase 1's merge f7624cf). Reviewed: the branch-level invariants
by the controller; the whole diff `s7-phase1..c4fbf74` (Task 14's merge; the commits after it are the fix round's comments and documents and the ledger) by three readers (the air and Cirrus; the shell and the coupling; the tests, tools
and documents — `p2-final-review-notes-*.md`) whose findings the controller verified against the code before ruling; the per-task
reviews (every task 0–14, 5b and 10b reviewed and approved after its fix rounds; the review and re-check files beside this one); the
documents; and the final tree's checks below.

## Verdict: Approved for the tag `s7-phase2`

No Critical and no Important finding. One fix round came out of this review and is merged (C: 7b0774d, merged bacb306 — comments, pointers and documents only; no non-comment source line differs from the source the final tree's checks built). The failure-path Minors are recorded for phase 3a (§2). The code is complete for phase 2 as the plan writes it; the headline target is missed and the plan's own budget met, the miss being the step count's and the factor path's landing cost's, reported as such (§3); the one gate letter missed (V5's 2.5 card) is the machine's and the spread's, not phase 2's. The final tree's checks passed (§5).

## 1 The branch-level invariants (the controller, 2026-10-29 17:11, re-read at the tag 18:53)
- 140 commits since `s7-phase1` at c4fbf74 (16 merges; 144 at the tag, 17 merges), every one with the trailer; nothing under `output/`, `build/`,
  `.superpowers/` or `.worktrees/` committed.
- No committed scene, config or asset changed (`app/config`, `scene`, `asset`, `examples`: an empty diff). Every phase-2 behaviour sits
  behind the `acceleration` section's keys, absent from every committed config; each key defaults to the phase-1 behaviour under the
  legacy profile and to §3.1's adopted value under the s7 profile (`sweep_start` "iterate", `relax` 1.0, `anderson` 3, `robin_tol`
  1e-6, `robin_warm` true, `mg_level_iters` 2, `mg_cycle` "V", `mg_coarsest_iters` 10, `probe_tol` 1e-4, `probe_stream` false,
  `shell_preconditioner` "auto" → the factor path with the supernodal solve (b2)); the legacy profile's coupled outputs byte-identical to
  phase 1's reference (`p2/ref/v4_55_k8_legacy`, 83a5db6's bytes) at every merge's post-merge queue.
- The C++17/C++20 boundary: no translation unit or header under `src/`, `test/`, `app/` includes both a shell/contact header and a
  Cirrus header (312 files scanned by direct includes); `air_types.h` and `air_facade.h` Cirrus-free; `src/couple/air_model.cu`
  includes no air header.
- IMPORT.md: every Cirrus file the phase changed (FlowMap.cu/.h, FluidEuler.h, GMGSolver.cu/.h — Tasks 3, 4, 5b, 10b) carries rows naming
  S7 phase 2 and its task (Task 14's audit, its review); the preamble names each task's commit.

## 2 The readers' findings and their disposition
- **No Critical, no Important** from any of the three readers (17:12–17:23; the air and Cirrus 0/0/5, the shell and the coupling 0/0/7,
  the tests, tools and documents 0/0/7; `pytest tool/plane` once: 6 failed, 591 passed, 32 skipped in 504 s — the six the ruled
  asset-regeneration byte checks). What the readers traced and confirmed: the legacy profile unchanged through every `acceleration` key
  (the sweeps, the consensus, the PCG's preconditioner selection, the Newton graph, the Robin solve's warm start and tolerance, the
  multigrid, the probe — the one new path a legacy run takes, the commit on the device for a step without a pocket, ruled by P2-RC13 and
  pinned bit for bit by `test_air_commit_device` on the loop CG); the s7 defaults equal to §3.1; "W" refused at the key level with its
  message and kept through the test hooks; the drop rule a restart; the stop test on N v; the factor PCG's stop in the block-Jacobi
  norm; no race in the factor worker, the fixed-lag swap or the upload (ThreadLocal capture mode; the retired / ready events; the
  staging buffer synchronised; every swap re-captures); no allocation in the step on the factor path; Task 11's start words, rider and
  asynchronous forms as claimed; every test read discriminating (`test_lbvh_device_box` (a)–(c), `test_couple_anderson` (a)–(d),
  `test_shell_factor_pcg` (a)–(h), `test_debug_sweep_async` (f), `test_aero_run_options`' pins); `#undef NDEBUG` in every changed test
  that carries asserts; no test output outside `CS_TEST_OUTPUT_DIR`; `app/` unchanged; about 40 IMPORT.md line pointers resolving;
  ten spot-checked numbers of §3 equal to their run files; 14 + 5 claims of the task reports checked (two shell claims hold only as
  M1 and M4 below say).
- **Minors fixed (fix round C, 7b0774d, merged bacb306 at 17:26 — the tool's tests 143 passed on the merged tree):** the comment, pointer and document items — IMPORT.md's Task 10b row (`:85`, not `:83`); the stale
  comments on the multigrid's s7 default (`aero_simulator.cu:510`) and on the factor path's adoption (`acceleration.h:53`, `:75`,
  `aero_simulator.cu:434`, `test_aero_run_options.cpp:274`); the sweep-start source's equivalence noted (`aero_simulator.cu:420`); the S7
  spec's §9.3 pointer naming the rows the plan amended in place; R31 (1), (4), (6) dated; ctest's two skips disclosed in the README
  and MIGRATION; the glide ratio labelled; `invariants`' "finding" value documented. The diff's source lines comments only — the
  compiled code of the checked tree unchanged.
- **Minors recorded for phase 3a** (the reader notes carry file:line): the shell — a first factorization that fails leaves the run on
  block-Jacobi with no retry while its warning says "until the next factor" (`begin_factor_solve`, `RefactorRule`; speed only, never
  seen); after a failed swap that keeps the previous factor `use_factor` is decided from the failed job's h (a valid preconditioner,
  the h rule not honoured there); the s7 default throws at construction in a float build (`set_shell_preconditioner`: map "auto" to
  block-Jacobi there); `Pcg::solve_factor_async`'s "no WHILE node" branch is unreachable from the stepper and its documented "the
  caller continues the solve" is not implemented (a throw there); environment switches (`CS_FACTOR_CROSSCHECK`, `CS_FACTOR_SWEEP0`,
  `CS_FACTOR_TRSV`, `CS_SWEEP_CROSSCHECK`, `CS_SWEEP_LOG`, `AERO_ROBIN_CALIBRATE`) change a run without appearing in
  `resolved_config.json`. The air — `projectSolve` / `projectSolveAsync` reset `warm_start` and `rel_device` only on a normal return
  (no production path affected); the in-place probe branches close their interval by hand, not with `IntervalCloser`;
  `test_air_nfm_trace` asserts the per-step equality but not a total above 0. The tools — `invariants`' third `ok` value "finding" for
  any future reader folding with `all()`. Also, carried from phase 1's recorded list: what phase 2 touched — the Robin and commit
  intervals closed by `IntervalCloser` (Task 10, P-RB21) and the silent-zero NFM samples located (Task 10b) — and the rest unchanged
  (the air's `IntervalEvents` bound, the arena's thrust path, `HAGrid.h`'s unchecked asynchronous returns, the duplicated
  neighbour-tiles block, `last_dt_cfl`, the static buffers, the record handoff's size, the labelling's order, `ProbeSumsKernel`'s serial
  sums; the shell's errors thrown after state changed on the device path, `pcg_fused.cu`'s static cache, `step_policy.cu`'s ceil,
  `last_stats().stage_ms`; the tools' notes; Task 11's march digest and sampler hook).

## 3 The gates and the measurements (the record)
- The fidelity gate (Task 12, its review and re-check, the attribution runs): **(a)–(d), (f) PASS** — the glide 18 of 18 by the repeat
  rule against this machine's B1 (the touchdowns 2.320 / 2.310 s against 2.370: within on both runs at margins +10 / −0 ms, run 2
  exactly at the ±0.06 s tolerance's edge; P2-RC15's two limits of C = 0.5 re-measured: the landing's capped steps 0.80 / 0.85 % of the
  floor steps against phase 1's 10.1 / 13.8 %, the flight's 0; the teaser's release-window capping 0 of 142 against phase 1's 63 of
  142); the health invariants (A15 within at equal exposure: the aligned reading 0.82× / 0.77× at touchdown + 20 ms, the whole-glide
  ratio 4.77× / 4.46× disclosed beside); ctest 92 of 92, the heavy open-sides test passed (401.9 s), pytest as ruled; the oracle the
  baseline's distribution (4 / 4 / 2 against 5 / 4 / 1 and 2 / 7 / 1; frame 0 identical); the demos 7,006 of 7,006 and the 485 files
  byte-identical under the legacy profile; the coupled V4 legacy check IDENTICAL / EQUAL; §3.5 of the spec whole (V4 to the digit: the
  k0 blow-ups at steps 7 / 16 / 79, k8's fall, `tol`'s sweeps 1.454 … 1.028; the order test at C = 0.5 dx 1.027–1.137, dv 0.976–1.307;
  V6(b) 97.1 % capped from 0.1 s; V6(c)'s runaway inside the band). **(e) FAIL on one letter:** V5's 2.5 card flutters (net +17.4°)
  where S3M's tumbled (−266°) — and flutters in every attribution run (the s7 repeat −28.6°, the legacy profile +25.1°, the all-keys
  form +17.8°): the machine's and the run-to-run spread's, not phase 2's keys (ruling G; no P2-RC16 group ran, no key reverted); V6(a)'s
  plateau misses its letter's 0.54 m/s on its last 10 ms (0.5378 / 0.5305 / 0.5342 at 0.350 / 0.355 / 0.360 s), the same with the cold
  start, in a bitwise repeat and under the legacy profile (0.5382 / 0.5312 / 0.5344): not phase 2's (ruling H); V6(c) ended by the
  clock guard (h = 6.8e-18 s at step 2,182) where the plan expected the non-finite rule — a wording amendment (R31).
- The cost (Task 13, its review and fix round): **the glide end to end 18.74 min per simulated second** on the step clock (18.40 and
  19.08 for the two gate glides; 18.84 on the wall clock) against phase 1's 43.82 and B1's 65.21 — **2.34× over phase 1, 3.48× over B1;
  the target's 3–5× over phase 1 (8.76–14.61 min) and the absolute "about 2 min" missed** (a finding, not a merge criterion, §2.4,
  §4.6); **within the factor path's budget 13.0–21.5 min at 68 % of its range** (block-Jacobi's 17.1–24.1 beside). The split at the
  touchdown: the landing 19.2 / 23.0 % of the glides' step clock (the shell 722 / 807 ms a step there against phase 1's 390 / 466 — the
  factor path's PCG at 41.5 / 40.8 iterations a Newton step after the landing against 2.77 / 2.66 in flight, F4); the flight alone
  15.31 min (2.79×), still a miss; the fall-back estimate (the landing at phase 1's own shell) 17.19 min — arithmetic, not a measurement.
  The per-stage comparison at C = 0.5 (the shell 53.1, the air's begin_step 55.8, the Robin solves 25.0, the air's commit 8.8, the driver
  1.4 = 144.1 ms a step against phase 1's 337.1); the floor 37.2 ms a step (4.84 min at 7,800 steps), the air 62 % of the step. Phase
  3a's budget at C = 0.5: 13.44–14.15 min with the NFM pass at its gate, 16.88–17.20 without (1.32–1.39× and 1.09–1.11× over phase 2),
  the kept shell and Robin solves 81–85 % of that step.
- The item gates (§4.6's phase-2 row, on E4's window with the glide whole beside, P2-RC11): mean sweeps 4.0519 against ≤ 3.539 (0.75 ×
  phase 1's) **missed** (the glide whole 3.8448 against ≤ 3.318); Poisson iterations a Robin solve 6.0047 against ≤ 13.91 **met** (5.2599
  against ≤ 14.57); Newton steps a shell solve 3.1683 against ≤ 3.000 **missed** (3.5410 against ≤ 3.410; 3.21 in flight, 12.5 / 14.3
  after the landing); the factor path's decision recorded with its numbers (nnz(L) 1,571,061; a job 107.7 / 107.4 ms median; 113 jobs a
  glide; fresh / stale / absent 97.73 / 2.26 / 0.01 % of the Newton steps); the Robin tolerance and multigrid variants' table (§3.1.2,
  §3.1.3). Phase 1's synchronisation gate on phase 2's tree (Task 11): 121.15 host round trips a step on E4 (178.85 before), 122.15
  counted, 36.43 blocking — met on the blocking calls, missed on the counted calls and the round trips by the air's begin_step (phase 3a's).
- The protocol's rules of phase 2 (the ledger's rulings): the one-sided launch band after and before a run (2026-10-27; R31 (10)); the
  re-judging of every timed run under the final rules (`rejudge`); the owner rule in Python (a quiet-desktop wait before every GPU step,
  a watcher stopping the run's own process by PID when the owner returns; a stopped run repeated, not counted); every number read
  from a run's own files with its verdict beside it (E4 whole shared on both phases, quoted as information).

## 4 The recorded limitations (for the tag and the owner's report)
The headline target missed (2.34× of the 3–5× over phase 1; the factor path's budget met); the factor path's cost after a landing (F4:
the landing 19–23 % of the glide's step clock at about 13× block-Jacobi's per-iteration cost — a fall-back rule past the paired
break-even is phase 3a's candidate, its gain bounded below by the 17.19-min estimate); the touchdown at the tolerance's edge (F5: one of
two runs exactly at 12 frames; a 5 ms quantum); the capped steps after the touchdown (0.80 / 0.85 % of the floor steps; the teaser's
26 of 8,000 after its landing); the sweeps and Newton item gates missed; phase 1's synchronisation gate still missed on the counted
calls and the round trips (the air's begin_step: phase 3a's); V5's 2.5-card regime on this machine (flutter in every run, S3M's tumble
not reproduced under any profile: the letter and its re-measurement the owner's); V6(a)'s plateau band on its last 10 ms (the band's end
or S3M's resolution the owner's); V6(c)'s ending rule (the clock guard); the silent-zero NFM samples located (the faces next to the
domain's six faces, 2.66 / 3.36 % of the samples on the first 0.2 s) and not fixed — the boundary-treatment ruling the owner's; the
dryer's face-count readback left in the commit's range (P-RB14; phase 3a's); the W-cycle refused on the composite grid (the owner's
spec question); the ncu table not measured (the owner's performance-counter permission); the coupled run's own run-to-run spread (the
oracle's clusters; the 2.5 card's two s7 runs); E4 whole shared on both phases (the in-run window check from step 10,000).

## 5 The final tree's checks (`output/s7/scripts/p2/final_checks.sh`, 2026-10-29 17:14–18:51, launched on the idle desktop with the owner rule around every GPU step; the source daceec4, the same compiled code as the tagged commit — the commits after it, fix round C (7b0774d, merged bacb306) and this one, change comment lines and documents only)
- The main checkout rebuilt `--clean-first` on CMAKE_CUDA_ARCHITECTURES 89 (17:15–17:23): 0 errors, 7,065 warning lines
  (`p2/final/build.log`); a second pass 0 errors (`build2.log`); the binaries' SHA-256 in `p2/final/binaries.txt` — they differ from
  the gate's (a clean rebuild of the same source need not be bitwise; the checks below decide) and are unchanged through the checks
  (`binaries_end.txt`).
- ctest whole under HOLD.ctl, after a 92 s wait for a quiet desktop: **100 % tests passed, 0 failed out of 92** (402.86 s; the two
  skipped by design, `test_air_nfm_trace` and `test_air_open_sides`, counted passed by ctest); the heavy open-sides test
  (`AERO_RUN_HEAVY=1`): **passed, 401.60 s**.
- The 485-file uncoupled baseline: **485 identical, 0 differ, 0 missing; stats.csv 0 cells differ**.
- The coupled V4 σ_s 55 k8 scene: the legacy profile against `p2/ref/v4_55_k8_legacy` **IDENTICAL** (4 of 4 files, stats, `sheet.csv`;
  the coupled ledger's 309 rows equal in every non-clock column) and the air ledger **EQUAL**; the s7 profile against `p2/t9/v4_55_k8_s7`
  **IDENTICAL** (30 rows) and the air ledger **EQUAL**; the s7 profile with the probe on its own stream against this queue's s7 run
  **IDENTICAL** and the air ledger **EQUAL**.
- The tool's three test files: 143 passed (4.94 s); `pytest tool/plane`: 591 passed, 32 skipped, **6 failed — the ruled
  asset-regeneration byte checks of 2026-10-22** (`test_bake_hand` ×3, `test_dryer`, `test_relax_plane`, `test_throw_glide`'s
  schedule), 422 s.
- The six demos (17:51–18:51): **7,006 identical, 0 differ, 0 missing; stats.csv 0 cells differ** (the teaser 801 files, 925 s; the
  three teaser glides 2,001 each, 853 / 897 / 841 s; the two freefalls 101 each, 34 / 32 s).
- No owner stop in the queue's log; the owner idle throughout (41,808 s at the launch, 47,736 s at the end).

## 6 The tag and the merge
The tag `s7-phase2` (annotated) on the commit that carries this verdict; `s7-perf` merged into `dev` as a merge commit (`--no-ff`),
not pushed. The worktrees under `.worktrees/` hold `output` junctions: remove each with `cmd /c rmdir <wt>\output` before
`git worktree remove`.
