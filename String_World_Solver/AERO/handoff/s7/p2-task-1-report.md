# S7 phase 2, Task 1 report - the warm-started sweeps (spec §7.1)

**Status:** DONE_WITH_CONCERNS (branch `s7-p2-t1` from s7-perf 35b7678, Task 0 merged in at the controller's word; the code 058c09c,
the measurements and this report in the commit after it). The concerns: E4's Newton-steps gate is missed (3.3588 against ≤ 3.000), and
V6(a)'s landing has 63 of 580 later solves over §3.4's state tolerance (§7.1's named risk; a finding, nothing tuned).

## What changed (file:line at 058c09c)

- **The key** `acceleration.sweep_start` ("iterate" | "cold"; P2-RA1): `src/scene/scene_desc.h:279` (`AccelerationDesc::sweep_start`),
  `src/scene/scene_desc.cpp:861-870` (read as a string, refused otherwise with `expected "iterate" or "cold"`, a boolean included),
  `:1297` (written as given); `src/scene/acceleration.h:23-31` (the table's row), `:59` (`AccelerationSettings::sweep_iterate`),
  `src/scene/acceleration.cpp:52-55` (resolved: the key when given; absent, s7 true, legacy the scene's `coupling.resolve_from_iterate`,
  false without a coupling section), `:66-67` (`coupling.resolve_from_iterate` superseded under s7 and wherever the key is given),
  the JSON block's `"sweep_start"` and the banner's `, sweep_start iterate|cold` after `cg`. The driver
  `src/couple/aero_simulator.cu:409`: `stepper->set_resolve_from_iterate(acc.sweep_iterate)` (under legacy the same value as before;
  the two-argument constructor resolves against legacy, so every MockAir test keeps its behaviour). The stepper's path
  (`stepper.cu`'s `x_start`, `k_start_at`, the frozen μ, d̂, snapshot and stall state) is phase 1's, unchanged.
- **ContactSystem's second slot** (`src/contact/contact_system.cu:983-991` `SavedSet saved_[2]`, `:1598-1636` `save_set(slot)`,
  `restore_set(slot)` with `std::out_of_range` outside {0, 1}; `contact_system.cuh:124-136`, `int slot = 0`; every existing caller
  unchanged).
- **The stepper's test-only hooks** (`src/solver/stepper.h:114-134`; `stepper.cu:273-288` the members, `:544-548` the plain loop in
  `pcg_options()`, `:607` the host decisions for the plain variants, `:897` `inner_max_iters + 1`, `:1163-1169` the variant read once a
  solve and reset however it ends, `:1390-1422` `debug_save_solve_state` / `debug_restore_solve_state` / `debug_solve_energy`,
  `:1452-1456` the public wrappers). Beyond the plan's contract the snapshot also keeps the solve's final energy parts, its
  statistics, the RMS velocity and the solve-event count, so that after a restore `last_stats()`, the step's energy and the step's
  shell time read as after the saved solve (the crosscheck's cold solves leave nothing in the step's row but the clocks).
- **The perturbed start** (`src/linsys/pcg.cuh:82-86` `PcgOptions::debug_x0_rel`; `pcg.cu:129-161` `k_hash_start`, `k_sub`,
  `:515-526` the start in `solve_plain`, `:543` `rr_current` false after it). With `debug_x0_rel` 0 the plain loop's operations
  are 83a5db6's (the 485 files and the 7,006 demo files identical).
- **The driver's crosscheck** (`src/couple/aero_simulator.h:129-149` `SweepCrosscheckSummary`, `sweep_crosscheck_text`,
  `sweep_crosscheck_columns`, `:198-207` `set_sweep_crosscheck`, `sweep_crosscheck_summary`; `aero_simulator.cu:384-393` the members,
  `:410-419` `CS_SWEEP_CROSSCHECK` read once, `:553-632` `solve_shell` and `crosscheck_solve` (cold, InnerPlusOne, PlainZero,
  PerturbedPcg from the snapshot, then the production warm solve; d on the device by `reduce_max_abs_diff` over every vertex),
  `:1579-1606` the CSV beside the ledger, `:1626-1629` flushed with it). The summary is logged at warn by the coupled runner
  (`src/couple/coupled_run.cu:95-97`, `:115`, `:236`: every exit of `run_coupled`, its fatal handler's included).
- **The tool** `aero_s7.py sweepcheck RUN ...` (`tool/aero_s7.py:588-638`, the parser's entry, the docstring's line) and its pytest
  (`tool/plane/test_aero_s7.py`, `test_sweepcheck_counts_the_rows_over_a_tolerance`).
- **The tests:** `test/test_couple_warm_sweeps.cu` (new; (a)–(d)), `test/test_scene_config.cpp` (the key's round trip and refusals),
  `test/test_aero_run_options.cpp` (the defaults, the superseded key, the banner both ways, `--set acceleration.sweep_start=cold`
  under s7 and `=iterate` under legacy, the legacy fallback to the scene's selector, the resolved config's key and its re-parse;
  the h0 policy's and the resolved config's superseded lists gain `coupling.resolve_from_iterate`).

## The steps as built

- **Step 0** (the main checkout's final phase-1 binary `479020eb…`, untimed): `p2/t1/v4_55_k8_s7_before` against `p1/final/v4_55_k8_s7`
  and `p2/t1/v4_55_k8_legacy_before` against `p2/ref/v4_55_k8_legacy`: `V4 VERDICT: IDENTICAL` both (30 and 309 ledger rows; Task 0's
  legacy reference existed when I reached the step).
- **Steps 1–6** as the section writes them, with the deviations under Rulings. Built `--clean-first` (the headers' layouts changed:
  `AccelerationDesc`, `contact_system.cuh`, `stepper.h`, `pcg.cuh`, `aero_simulator.h`); the new test's project appeared only after the
  build's own CMake re-run and was built on its own. No binary was refused at its first launch.
- **Step 7:** `ctest -E test_air_open_sides -j 1` **80 of 80** (79 + 1), 274.5 s; `test_couple_warm_sweeps: OK` with its lines (below);
  `pytest tool/plane` 571 passed, 32 skipped, the six ruled asset tests failed; **485 of 485 identical**, stats.csv 0 cells; **demos 7,006
  of 7,006 identical**; **legacy V4 `p2/t1/v4_55_k8_legacy` against `p2/ref/v4_55_k8_legacy`: IDENTICAL** (4 of 4 bgeo, 0 cells,
  sheet.csv identical, no ledger column differing); s7 V4 `p2/t1/v4_55_k8_s7` against `p1/final/v4_55_k8_s7` not identical by design
  (stats.csv 149 cells, sheet.csv differs; the bgeo frames identical), Newton steps a shell solve 7.4778 → **6.3000** (V4's K_min 6),
  PCG a Newton step 64.16 → 44.86 — the next task's s7 reference.
- **Step 8** (untimed, the frozen runner): the three crosscheck lines, `sweepcheck` exit 1 (V6(a)):
  - `p2/t1/xcheck_v4_55: 240 later solves, 0 over the state tolerance, 0 over the energy tolerance; the largest d/tol 0.006836 at step
    27 sweep 2; the largest dE/tol_E 1.801e-12; the warm and cold Newton steps a later solve 6.142, 7.467; the largest d_cold_pcg
    2.316e-11 m and, beside it, d_cold_path 2.547e-11 m`
  - `p2/t1/xcheck_v6a: 580 later solves, 63 over the state tolerance, 0 over the energy tolerance; the largest d/tol 747.2 at step 857
    sweep 4; the largest dE/tol_E 0.003686; the warm and cold Newton steps a later solve 14.000, 16.852; the largest d_cold_pcg
    5.529e-10 m and, beside it, d_cold_path 2.851e-10 m`
  - `p2/t1/xcheck_e4: 7348 later solves, 0 over the state tolerance, 0 over the energy tolerance; the largest d/tol 0.05078 at step 0
    sweep 1; the largest dE/tol_E 1.447e-11; the warm and cold Newton steps a later solve 3.016, 5.000; the largest d_cold_pcg
    1.122e-10 m and, beside it, d_cold_path 8.880e-11 m`
- **Step 9** (timed, `build/win-release-double/Release/aero_run_p2t1.exe` in the main checkout, SHA-256
  `f8b4955268fcaa50690b54697f232c7014119855c89d6b2ed70be46cd8f8fb50` (recomputed at fix round 1), the
  worktree's build of 058c09c; 18:22–18:49, each window idle at its first attempt; no build, no other GPU work meanwhile): the rows
  below, appended to `doc/aero-s7-measurements.md` §3.2 with the reading, the checks in §3.3, the gate's row in §3.6.
- **Step 10:** two commits on `s7-p2-t1` (the code with the section's message; then the document and this report).

## The tests' lines (`test_couple_warm_sweeps`, ctest's run)

- (a) sphere_drop_plane in contact and cloth_hang (its corners on the held mask until frame 20, up to 1,617 pairs), each on the host
  and on the device decisions: 40 steps, a later solve restored and re-solved bit for bit at every step (x of every vertex, Newton
  steps, PCG iterations, outer iterations, pairs), and the committed states and energies equal a stepper's that never saved nor
  restored. Newton steps 399 in the first solves against 335 in the warm later ones on cloth_hang; 81 against 80 on the sphere.
- (b) the V4 sheet's shell (441 vertices, 800 wall triangles, h 4.9e-5 s): 20 steps, d_warm_cold up to 4.441e-16 m (d/tol up to
  7.55e-7), d_cold_inner 0, d_cold_pcg 2.546e-12 to 5.290e-12 m (> 0 at every step), **d_cold_path 0** (the plain loop on the host
  decisions is the fused device path bit for bit on this shell-only problem; the path each variant took is asserted from its
  statistics: no fused solve in the plain variants, every Newton step fused in the others), dE/tol_E up to 4.81e-23, Newton steps warm
  140, cold 140 (7 a solve each: K_min 6 keeps one Newton step an outer iteration either way).
- (c) the patch: 14 later solves compared, 0 over either tolerance (the largest d/tol 2.259e-12), 14 CSV rows under the header, the
  ledger's 570 non-clock cells and x^n bit for bit the run's without the crosscheck.
- (d) s7 true; legacy false (both constructors); `--set acceleration.sweep_start=cold` under s7 false.

## The windows (before: Task 0's `p2/ref/`)

| scene | times row (`items --task 1`) | counts row |
| --- | --- | --- |
| E4 | 1, idle, 240.4, 103.0, 49.9, 66.0, 20.3, 1.3, 235, 2133, 21, 0.09, 1.33× | 1, idle, 4.712, 0, 5.712, 3.36, 191.9, 23.19, 30.33, 1.000, 0.00, 1e-06, 0.00, 0.00, 0.998× K, 0.672× Newton, 1.000× Poisson |
| glide window | 1, idle, 185.0, 71.4, 44.6, 49.5, 18.3, 1.2, 200, 1772, 15, 1.56, 1.30× | 1, idle, 3.377, 0, 4.377, 3.32, 168.1, 23.59, 27.96, 1.000, 0.00, 1e-06, 0.00, 0.00, 0.998× K, 0.583× Newton, 1.003× Poisson |
| teaser | 1, idle, 227.6, 149.4, 35.7, 31.1, 10.2, 1.2, 186, 1522, 14, 0.33, 1.46× | 1, idle, 3.811, 0, 4.811, 3.78, 315.2, 18.85, 22.89, 1.000, 0.00, 1e-06, 0.00, 0.00, 0.999× K, 0.593× Newton, 1.000× Poisson |

**Newton steps a shell solve, before → after** (the ledgers' sums, `output/s7/p2/{ref,t1}/<w>_40f/ledger.csv`): E4 5.0000 → **3.3588**
(gate ≤ 3.000: **missed**, deciding); the glide window 5.6837 → 3.3156 (≤ 3.410: within; the glide whole is Task 12's reading against
3.410); the teaser 6.3689 → 3.7763 (≤ 3.821: within). E4's split from its crosscheck run (`p2/t1/xcheck_e4`, the same binary): sweep 0
5.0000 Newton steps, the later solves 3.0158 warm against 5.0000 cold from the same inputs (2, 3, 4 Newton steps in 1,473, 4,286 and
1,589 of 7,348) — the [E] expected about 2 a later solve. The shell 182.6 → 103.0, 126.5 → 71.4, 253.9 → 149.4 ms a step (−43.6,
−43.6, −41.2 %); the step 320.6 → 240.4, 240.5 → 185.0, 332.4 → 227.6 ms (1.33×, 1.30×, 1.46×); K 4.7192 → 4.7115, no capped step;
PCG iterations a Newton step −19.2 %, −7.2 %, −2.0 % (the [E] said ±5 %); syncs a step −5.5, −2.1, −1.8 (the Newton records saved
less the later solves' `x_start.copy_from`, a counted D2D copy: −8.86 + 3.49 = −5.4 against −5.5 measured on E4's counting run, 0.13
a step unexplained).

## Rulings

- Ruling: the crosscheck's summary is logged by the coupled runner (`coupled_run.cu`'s `log_monitors`, called at every exit, and the
  step's fatal handler), not by `app/aero_run/main.cpp` — why: the simulator lives inside `run_coupled`; logging there needs no new
  interface (the plan let the implementer pick the smaller change), and it also covers the CUDA-error path, which leaves by `_Exit(3)`
  before main's handler — cost if wrong: the line also appears in a coupled `cs_run` run under the variable (it is test-only).
- Ruling: the snapshot also keeps the solve's final energy parts, statistics, RMS velocity and solve-event count, beyond the plan's
  anchor and contact set — why: after a restore the step's energy, `last_stats()` and shell time must be the production solve's, not a
  cold variant's (test (c): the ledger's non-clock cells bit for bit) — cost if wrong: none (test-only path).
- Ruling: `sweep_start` that is not a string is refused with `expected "iterate" or "cold"` (not the parser's "expected a string") —
  why: the plan's test asks the message naming the two values for `true` — cost if wrong: one message.
- Ruling: test (c) runs at `increment_velocity_tol` 3e-6 m/s (every committed aero config's) instead of the copied patch's 0 — why:
  with 0 the state tolerance's first term 4 h vtol vanishes and 3 δ_cold is round-off (the first run: all 14 rows over, d 5e-19 m
  against 6e-20 m) — cost if wrong: the test does not exercise a degenerate tolerance no coupled scene has.
- Ruling: test (b)'s wall term is off in each step's first solve and on in the later ones (CM §5.1's sweep 0 and regular sweeps) —
  why: with the wall on from the first solve the later solves solve the first one's problem again — cost if wrong: none.
- Ruling: test (a) also runs on the device decisions and against a reference stepper, and holds cloth_hang's corners until frame 20
  (the scene's corners are prescribed regions; a held mask exists only with a release, as `test_stepper_solve_commit` (f) makes it) —
  why: s7's path and a held mask are what the warm start meets in production — cost if wrong: none.
- Ruling: the crosscheck's d are computed on the device (`reduce_max_abs_diff` over every vertex), not from host downloads — same
  value — cost if wrong: none.
- Ruling: the code committed (058c09c) before the measurements and the binary frozen from that tree; the document and this report in
  a second commit — why: the frozen runner is then a committed tree's — cost if wrong: two commits for the section's one.

## Deviations and concerns

- **Test first, not observed.** The code and the tests were written in one pass and built once; Step 1's failing compile was not
  observed separately.
- **E4's gate missed** (3.3588 > 3.000; the glide window and the teaser within their own 0.6×): the later solves take 3.0 Newton steps
  (1.5 an outer iteration), not about 2. Neither reading holds the merge (§4.6 (3)); the controller rules.
- **V6(a)'s crosscheck: 63 of 580 later solves over the state tolerance** at 19 of 105 steps, all after the first floor pairs (t ≥
  0.5957 s): d up to 6.40e-6 m (step 857 sweep 4, tol 8.57e-9 m; e_warm 2.657778e-12, e_cold 2.659123e-12 kg m²), median 1.9e-7 m; the
  energies within the energy tolerance (1e-12 absolute, within 7× of |E| there), the warm one the lower in 48 of 63; the per-step
  table is in §3.2. E4 and V4: 0 over. §7.1's named risk; nothing tuned; the controller's call.
- **The energy tolerance is nearly vacuous on these scenes** (corrected at fix round 1): tol_E = 1e-12 absolute in every row; |E| at
  most 3.4e-13 kg m² on V4 (the tolerance above |E|), up to 6.8e-12 on E4 (above 1e-12 in 6,027 of 7,348 rows) and 7.1e-12 on V6(a)
  (356 of 580 rows): the tolerance within 7× of |E| there; the largest dE/tol_E 0.0037. The state check carries §3.4's row.
- **δ_cold** (corrected at fix round 1; the first hand-back said d_cold_inner was 0 in every run, which holds for V4 and E4 only): on
  V6(a) 84 of 580 rows have d_cold_inner > 0 (from step 833; the largest 2.771e-6 m at step 871 sweep 2), 28 of them among the 63 over
  the tolerance, which 3 δ_cold raises above 4 h vtol on 54 rows (step 857 sweep 3: 8.81e-7 m). At the landing the cold reference is
  itself spread by the inner cap.
- The [E] misses: the PCG iterations a Newton step fell 19 % on E4 (expected ±5 %); the shell's −41 to −44 % is under §7.1's 45–60 %.

## Fix round 1 (the review `handoff/s7/p2-task-1-review.md`, 0/2/4; the controller's rulings of 20:25)

The runner's source is untouched (`git diff 058c09c -- src app` empty): the windows and the byte checks stand on 058c09c. The tests
and the tool in 35676e5; the document and this report in the commit after it.

**What changed (file:line at 35676e5):**
- Important 2 (ii), the spec's effect: `test/test_couple_warm_sweeps.cu:131-137` — at every step of (a) the same later solve is solved
  cold first (`set_resolve_from_iterate(false)`, then restored away), its Newton steps summed; `:167` on cloth_hang (both decision paths)
  `assert(newton_later < newton_cold)`; both sums printed for every case.
- Important 2 (i), exact: `:276` (b) `assert(d_wc_max > 0.0)` (an ignored warm start reproduces the cold solve bit for bit).
- Minor 2: `:172-178`, `:268-278` (b') — 3 steps at `inner_max_iters` 1, `assert(d_inner_max > 0.0)` (InnerPlusOne's effect); its
  other assertions skipped there (its solves stop at the lowered cap).
- Minor 1: `patch_triangles()` deleted. `:459-482` `main` takes the cases to run in argv[1] (default "abcd"; ctest runs all), so that
  a later case's assertion can be shown failing alone.
- Minor 3: `tool/aero_s7.py:1905-1914` `file_sha256`, `:2061`, `:2088` `binary_sha256` in run.json, `:1918` in run.txt (None when the
  binary cannot be read); the docstring's `run` line; `tool/plane/test_aero_s7.py:1209` `test_run_records_the_binarys_sha256` (timed
  and untimed runs, the hash of a stand-in binary's bytes, None for an absent one). The three windows' `run.json` are as they were; the
  document cites the frozen runner's full hash f8b4955268fcaa50690b54697f232c7014119855c89d6b2ed70be46cd8f8fb50 (recomputed).
- Important 1 and Minor 4: `doc/aero-s7-measurements.md` §3.2 (the δ_cold paragraph, the finding's Read, the sync sentence, the full
  hash), §3.3 (the fix round's line); this report's concerns. One correction to the instruction's wording, from the CSVs: the energy
  tolerance is above |E| on V4 only — E4's |E| reaches 6.8e-12 (6,027 of 7,348 rows above 1e-12), like V6(a)'s 7.1e-12; written so.

**The test's lines** (`ctest -R test_couple_warm_sweeps -V`, under `HOLD.p2t1` 20:32:21–20:33:02, passed):
- `(a) cloth_hang, the host decisions: ... Newton steps 399 in the first solves; the later solves from the same inputs: 335 warm, 394
  cold` (the device decisions the same); `(a) sphere_drop_plane in contact, ...: 80 warm, 80 cold` (not asserted: no saving there).
- `(b) 20 steps: d_warm_cold up to 4.441e-16 m (d / tol up to 7.55e-07), d_cold_inner up to 0.000e+00, ...; Newton steps warm 140, cold 140`
- `(b') 3 steps: d_warm_cold up to 1.554e-15 m (d / tol up to 2.64e-06), d_cold_inner up to 3.331e-16, ...; Newton steps warm 18, cold 18`
- (c), (d) as before; `test_couple_warm_sweeps: OK (cases abcd)`.

**The two assertions under a local mutation** (`src/solver/stepper.cu:1226` `const bool from_iterate = false && later &&
resolve_from_iterate;`, built into `cs_device`, `aero_couple` and the test, run case by case under `HOLD.p2t1` 20:30:00–20:30:38,
then reverted — `git diff -- src` empty — and rebuilt; the test passed again, above):
- case a: `(a) cloth_hang, the host decisions: ... Newton steps 378 in the first solves; the later solves from the same inputs: 347
  warm, 347 cold` then `Assertion failed: newton_later < newton_cold, file ...\test\test_couple_warm_sweeps.cu, line 167` (exit 127).
- case b: `(b) 20 steps: d_warm_cold up to 0.000e+00 m (d / tol up to 0), ...; Newton steps warm 140, cold 140` then
  `Assertion failed: d_wc_max > 0.0, file ...\test\test_couple_warm_sweeps.cu, line 276` (exit 127).
- cases c and d passed under the mutation (as the review said; the two new assertions are the ones that catch it).

**Checks:** `pytest tool/plane/test_aero_s7.py` 63 passed (61 + the sweepcheck test + the hash test). The worktree's `aero_run.exe`
was relinked after the mutation's revert from the same source (a new link, SHA-256 a0d897f6…); the frozen runner in the main
checkout is untouched.

**Ruling:** the cold later solve of (a) runs before the warm one at every step and is restored away — why: the warm solve then
commits, so the reference stepper's comparison (committed states bit for bit) also proves the extra cold solve leaves nothing behind —
cost if wrong: none. **Ruling:** (b') at `inner_max_iters` 1 for 3 steps asserts d_cold_inner > 0 only (3.3e-16 m: the cap moves the
cold solve by round-off there, but strictly) — why: under the lowered cap the other assertions measure a non-converged loop — cost if
wrong: InnerPlusOne's effect asserted at a small size; V6(a)'s run shows it at 2.77e-6 m.

## Holds and timed runs

Holds `HOLD.p2t1`: 17:10:16–17:10:52, 17:11:54–17:12:36, 17:13:55–17:14:34 (the new test's rounds), 17:15:08–18:19:42 (the full
ctest, the 485 files, the demos). Timed windows 18:22–18:49 (the marker raised by `aero_s7.py run` itself); the untimed V4 runs,
counting runs and crosschecks went through the tool's own waits (17:03, 18:21, 18:49, 18:49–20:01).
