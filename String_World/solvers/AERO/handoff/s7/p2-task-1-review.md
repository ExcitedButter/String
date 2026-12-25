# Review of S7 phase 2, Task 1 (the warm-started sweeps) - 058c09c, 84e0a79

Spec: ✅
Quality: Needs fixes (two Important, no Critical; a document correction and a test assertion, neither touches the code under review)

Reviewer worktree `.worktrees/s7-r-p2t1` (detached at 84e0a79), `win-release-double`, CMAKE_CUDA_ARCHITECTURES 89 (checked in the cache).

## Findings

**Important**
1. `doc/aero-s7-measurements.md` section 3.2 (line ~1762) and `handoff/s7/p2-task-1-report.md:140` say "d_cold_inner is 0 in every run
   (no cold solve's outer iteration reached `inner_max_iters`), so delta_cold is the perturbed start's d_cold_pcg". Not so for V6(a):
   `output/s7/p2/t1/xcheck_v6a/sweep_crosscheck.csv` has 84 of 580 rows with d_cold_inner > 0 (largest 2.771e-6 m; first at step 833),
   28 of them among the 63 rows over the tolerance; step 857 sweep 3 has tol_state 8.81e-7 m against 8.57e-9 m for its neighbours
   for that reason. (V4 and E4: 0 rows, as stated.) The statement is the stated reason for reading delta_cold as the PCG start's alone,
   and it hides that on V6(a)'s landing the cold reference is itself spread by the inner cap (consistent with the "33 of 63 ran 48 Newton
   steps or more" row, which I reproduce). Fix: correct both texts (V6(a): 84 rows, max 2.77e-6 m, the tolerance raised on them) and let
   the finding's "Read" paragraph say so. The 63 count is unaffected (recomputed: 63 of 580, 19 steps).
2. No test asserts that the warm start engages. (a) sets `set_resolve_from_iterate(true)` and asserts only restore-equality, so it passes
   with the stepper ignoring the flag; (b) has Newton steps 7/7 warm/cold at every step (K_min 6) and asserts only `n_warm <= n_cold`;
   (c) asserts d <= tol, which a cold-forced run satisfies with d = 0; (d) asserts the flag reaches the stepper, not its effect. Phase 1's
   `test_stepper_solve_commit.cu:297-300` only prints the difference. With `sweep_start=cold` forced inside `solve_impl`, all of
   test_couple_warm_sweeps would pass. Fix: one assertion where the warm start must differ, e.g. in (a) on cloth_hang (399 Newton steps in
   the first solves against 335 in the warm later ones are already printed) assert `newton_later < newton_first`, or in (c) assert
   `newton_warm < newton_cold` or d_warm_cold > 0 on at least one CSV row.

**Minor**
1. `test/test_couple_warm_sweeps.cu`: `patch_triangles()` is copied "verbatim" and only called as `(void)patch_triangles();` in `main` - dead code.
2. (b) never has d_cold_inner > 0 (always 0), so InnerPlusOne's effect is asserted nowhere (only the V6(a) run exercises it).
3. `run.json` of the three windows has no binary/SHA field (the brief expected one). The SHA-256 of
   `build/win-release-double/Release/aero_run_p2t1.exe` in the main checkout is f8b4955268fcaa50690b54697f232c7014119855c89d6b2ed70be46cd8f8fb50
   (recomputed), matching the report's `f8b4955268fcaa50...` and the measurements' `f8b49552...`; each `run.json` says head 058c09c, status clean.
   The binding of binary to windows rests on the report; record the full hash in the document next time.
4. Sync arithmetic: the document says the Newton records saved (-8.86) less the later solves' copies (+3.49) is "-5.37, as measured",
   while the counts give 235.5 against 241.0 = -5.5 on E4 (0.13 a step unexplained). Say "-5.4 against -5.5 measured". Also the
   document's "the energy tolerance is above |E| itself" holds for V4/E4 but not at V6(a)'s late steps (|E| up to 7.1e-12 against tol_E 1e-12
   absolute); the conclusion (the check is nearly vacuous, largest dE/tol_E 0.0037) stands.

## Spec compliance
- Key `acceleration.sweep_start`: ✅ `scene_desc.h:279`, `scene_desc.cpp:861-870, 1297` (other word or boolean refused with `expected "iterate" or "cold"`),
  `acceleration.cpp:50-55` (key; absent: s7 true, legacy the scene's `coupling.resolve_from_iterate`, false without coupling), `:66-67` (superseded
  under s7 and wherever the key is given), `acceleration.h`, banner and JSON block. Matches section 9.3's table (spec line 1556) and 7.1.
- Driver: ✅ `aero_simulator.cu:409` `set_resolve_from_iterate(acc.sweep_iterate)`; the two-argument constructor resolves against legacy, so
  the MockAir tests keep their behaviour (test (d) asserts it).
- A later solve's state: ✅ phase 1's path unchanged (`stepper.cu` solve_impl: x_start = previous anchor, k_predict resets anchor and x-hat to x^n,
  k_start_at on the free rows, mu/d_hat/stall from the step's saved state, snapshot kept via `take_snapshot=!later`, sweep 0 cold).
- No `src/cirrus/` change ✅; C++17/C++20 boundary ✅ (host settings headers include no Cirrus header); no committed config changed ✅
  (`git diff --stat -- app/config src/cirrus` empty); nothing under `output/` or `build/` committed ✅; both commits carry the trailer ✅.

## Correctness
- Snapshot/restore (`stepper.cu:1390-1422`, `contact_system.cu` `SavedSet saved_[2]`): a later solve reads the anchor (saved), the contact set with
  ages/ninact/multipliers (slot 1), mu/d_hat/stall (re-read from the step's first-solve save at the solve's start), the friction snapshot (not
  retaken), the trees (refit from the anchor), held mask and targets (keyed per step). The extra state saved (final energy parts and cache, stats,
  RMS velocity, solve-event count) makes the stepper read as after the saved solve. Slot 1 never touches slot 0; a slot outside {0,1} throws;
  `dbg_saved_` is cleared by commit and discard. I found nothing a later solve reads that is not restored; test (a) is the proof (bit-for-bit x,
  Newton, PCG, outer and pair counts on host and device decisions, with contact and a held mask, committed states equal to a stepper that never saved).
- Perturbed start: `k_hash_start` is a pure function of the scalar index (splitmix64, 53 bits, [-1,1)), zero on held rows, scale 1e-3 max|Db|;
  r0 = b - A x0; `rr_current` false after it; the criterion relative to r0'z0. At 0 the old copy r = b runs: bit-neutral (485 and 7,006 files below).
- Streams: every D2D copy is `cudaMemcpy` on the default (blocking) stream, the PCG's stream is `cudaStreamDefault`, `reduce_max_abs_diff` is a
  host-synchronising reduction: program order holds; test (a) on the device decisions (Newton graph replays across the restore) is the check.
- Graph invariants: the variant is read once at the top of `solve_impl` into `active_variant_` and reset by a destructor guard on every exit (throws
  included); `plain_variant()` is false for None/InnerPlusOne; the plain variants take the host decisions and set `use_graph/use_fused` false in
  `pcg_options()` only.
- Crosscheck off: `CS_SWEEP_CROSSCHECK` read once in the constructor (malformed value throws); `solve_shell` takes the old `stepper->solve()` unless
  `xcheck_from >= 0`; `sweep_crosscheck_text` returns "" for 0 solves, so `log_sweep_crosscheck` prints nothing without it, also on the fatal path.
- Statistics restore: test (c), the ledger's 570 non-clock cells and x^n bit for bit the run's without the crosscheck (ran: OK).

## The tests
Discrimination: (a) catches a stale anchor or contact set (the second solve would start from the first's result); (b) catches a perturbed start
ignored (`d_pcg > 0` asserted, 2.5e-12 to 5.3e-12) and a wrong path (`pcg_fused_solves` per variant); (c) catches stale statistics (bit-for-bit
ledger); (d) the plumbing; `test_scene_config` (round trip, "warm" and a boolean refused with both values named), `test_aero_run_options`
(defaults, superseded lists, banner both ways, `--set` both ways, legacy fallback to the scene's selector, resolved config and its re-parse) and
`test_sweepcheck_counts_the_rows_over_a_tolerance` discriminate their points. Gap: Important 2. The implementer's unobserved failing compile is
acknowledged in the report; I did not find a test that is vacuous otherwise.

## The evidence (recomputed)
- Gate, from the `ledger.csv` pairs (sum shell_newton / sum shell_solves): E4 5.0000 -> 3.3588 (0.672x) against <= 3.000: **missed**; glide window
  5.6837 -> 3.3156 against <= 3.410 (0.6 x 5.6837): within; teaser 6.3689 -> 3.7763 against <= 3.821: within.
- Other rows: PCG iterations a Newton step 237.36 -> 191.87 (-19.2 %), 181.11 -> 168.07 (-7.2 %), 321.68 -> 315.21 (-2.0 %); sweeps a step
  4.7192 -> 4.7115, 3.3840 -> 3.3769, 3.8150 -> 3.8112; shell ms a step 182.6 -> 103.0, 126.5 -> 71.4, 253.9 -> 149.4; total 320.6 -> 240.4,
  240.5 -> 185.0, 332.4 -> 227.6. `aero_s7.py items --task 1 ...` re-run for the three windows prints exactly the times and counts rows of section 3.2.
- Windows: the three `run.json`: verdict `idle`, exit 0, median window check with none out, canaries before/after E4 8.0/21.80/57.65 and
  8.2/21.78/56.67, glide 8.2/21.78/54.96 and 8.1/21.78/55.93, teaser 8.0/21.79/57.43 and 8.2/21.99/55.03 (idle 8.1/22.00/57.78), pinned 0xffff.
- Crosscheck: `aero_s7.py sweepcheck p2/t1/xcheck_v4_55 p2/t1/xcheck_v6a p2/t1/xcheck_e4` re-run (exit 1): the three lines equal the report's and
  section 3.2's character for character (V4 240/0/0; V6(a) 580/63/0, d/tol 747.2 at step 857 sweep 4, Newton 14.000/16.852; E4 7348/0/0,
  3.016/5.000). V6(a) from the CSV: 63 rows at 19 of 105 steps, first at t = 0.5957 s, max d 6.40e-6 m, median 1.86e-7 m, warm energy lower in 48,
  33 rows with a solve at >= 48 Newton steps; the per-step maxima agree with the table.
- Byte checks redone with `cmp`: 485 of 485 uncoupled bgeo identical to `baseline/uncoupled`; 7,006 of 7,006 demo bgeo identical to `baseline/demos`;
  `p2/t1/v4_55_k8_legacy` against `p2/ref/v4_55_k8_legacy`: 4 of 4 bgeo and sheet.csv identical, stats.csv and ledger.csv differ only in the clock
  columns (time_ms, ms_*; shell_ms, air_ms, robin_ms, commit_ms, total_ms); `p2/t1/v4_55_k8_s7` against `p1/final/v4_55_k8_s7`: 4 of 4 bgeo identical,
  stats.csv differs (by design).

## The rulings (eight)
1. Summary logged by `coupled_run.cu`: sound (covers the `_Exit(3)` path). 2. Snapshot also keeps energy parts, stats, RMS velocity, event count:
sound, test (c) needs it. 3. Non-string `sweep_start` refused with the two-value message: sound. 4. Test (c) at `increment_velocity_tol` 3e-6:
sound (with 0 the tolerance's first term vanishes and the comparison is round-off against round-off; 3e-6 is every committed aero config's); it
makes (c) unable to tell warm from cold, which is Important 2's gap, not the ruling's fault. 5. (b)'s wall term off in the first solve, on in later
ones: sound (CM 5.1). 6. (a) also on the device decisions with a reference stepper and held corners: sound, an improvement. 7. d on the device:
sound. 8. Code committed before the measurements, runner frozen from that tree: sound. The controller's rulings on the gate miss and V6(a) are not judged.

## What I ran
- Configured and built `test_couple_warm_sweeps`, `test_scene_config`, `test_aero_run_options` in the worktree's `build/win-release-double` (exit 0).
  Hold `rp2t1` 20:18:52-20:19:57 (no GPU process on two polls 30 s apart, no marker).
- `ctest -j 1 -R "test_couple_warm_sweeps|test_scene_config|test_aero_run_options"`: `100% tests passed, 0 tests failed out of 3`.
- `test_couple_warm_sweeps.exe` direct: `(b) 20 steps: d_warm_cold up to 4.441e-16 m (d / tol up to 7.55e-07), d_cold_inner up to 0.000e+00, d_cold_pcg 2.546e-12 to 5.290e-12 ... Newton steps warm 140, cold 140`;
  `(c) the patch, 10 steps, 14 regular sweeps: sweep crosscheck summary: 14 later solves compared, 0 over the state tolerance, 0 over the energy tolerance`;
  `(c) ...: the header and 14 rows; the ledger's 570 non-clock cells bit for bit the run's without the crosscheck, x^n too`; `(d) resolve_from_iterate: ...`; `test_couple_warm_sweeps: OK`.
- Not run: pytest, the full ctest, any timed run, source mutations (no edits made).

C/I/M = 0/2/4

## Re-review of fix round 1 (35676e5, ccee2f1; worktree detached at ccee2f1)

Scope: Important 1 and 2 and the four Minors; the runner's source is untouched (`git diff 058c09c ccee2f1 -- src app` empty per the coordinator), the windows and byte checks not re-judged.

- **Important 2 - closed.** Rebuilt `test_couple_warm_sweeps` at ccee2f1; under hold `rp2t1` (no GPU process on two polls, no marker) `ctest -j 1 -R test_couple_warm_sweeps`: Passed (9.77 s). Direct run lines: `(a) cloth_hang, the host decisions ... the later solves from the same inputs: 335 warm, 394 cold` (device decisions identical), sphere 80 warm / 80 cold (printed, not asserted), `(b) 20 steps: d_warm_cold up to 4.441e-16 m ... Newton steps warm 140, cold 140`, `(b') 3 steps: ... d_cold_inner up to 3.331e-16 ... Newton steps warm 18, cold 18`, `test_couple_warm_sweeps: OK (cases abcd)`. Mutation (local, uncommitted: `from_iterate = false && later && resolve_from_iterate` at stepper.cu:1226), rebuilt: `test_couple_warm_sweeps.exe a` -> `Assertion failed: newton_later < newton_cold, ... line 167`; `... b` -> `Assertion failed: d_wc_max > 0.0, ... line 276`. Reverted with `git checkout -- src/solver/stepper.cu`; `git status --short` empty. Both assertions discriminate. Remark (not a finding): (b)'s d_wc_max > 0 is a round-off-level bit difference (4.4e-16), exact by design and deterministic; the cloth_hang sums (335/394) carry the real effect.
- **Important 1 - closed.** The corrected §3.2 and the report agree with `xcheck_v6a/sweep_crosscheck.csv`, recomputed: 84 rows with d_cold_inner > 0, first at step 833, largest 2.771e-6 m at step 871 sweep 2, 28 among the 63 over rows; 54 rows with tol_state raised above 4 h vtol by 3 d_cold; step 857 sweep 3 tol_state 8.81e-7 m from d_cold_inner 2.937e-7 m; V4/E4 0 rows; the "Read" paragraph now says the cold reference is itself spread by the inner cap (28 of 63).
- **Minor 1 (dead `patch_triangles`) - closed** (function and call gone; the test builds and runs).
- **Minor 2 (InnerPlusOne's effect) - closed**: (b') at `inner_max_iters` 1 asserts d_cold_inner > 0 (3.3e-16 m measured, a bit-level difference: weak in size but it does prove the variant took effect; (b) at the default cap gives exactly 0).
- **Minor 3 (binary hash) - closed**: `aero_s7.py` writes `binary_sha256` into run.json and run.txt (`file_sha256`, None for an unreadable binary); `pytest tool/plane/test_aero_s7.py -q -p no:cacheprovider`: `63 passed in 1.51s` (includes `test_run_records_the_binarys_sha256`, timed and untimed, and the absent binary); the full runner hash `f8b4955268fcaa50690b54697f232c7014119855c89d6b2ed70be46cd8f8fb50` is cited in §3.2 and equals my earlier recomputation. The three windows' run.json predate the field, as the document says.
- **Minor 4 (sync line, energy sentence) - closed**: "-5.4 against -5.5 measured (0.13 a step unexplained)"; the energy sentence from the CSVs, all recomputed: max |E| 3.37e-13 (V4), 6.83e-12 (E4, 6,027 of 7,348 rows above 1e-12), 7.07e-12 (V6(a), 356 of 580 rows above, first at step 809), largest dE/tol_E 0.0037 (V6(a)). The coordinator's correction (E4's |E| reaches 6.8e-12) is right and my earlier V6(a)-only remark is superseded.
- **Argv case selection - no change to ctest**: `main` defaults to "abcd" (the run above printed `cases abcd`), and the CTest entry passes no arguments (`test/CMakeLists.txt` registers it as before), so ctest runs all four cases.

Nothing open. Quality: Approved
C/I/M after the round = 0/0/0
