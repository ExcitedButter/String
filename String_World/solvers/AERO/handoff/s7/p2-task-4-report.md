# S7 phase 2, Task 4: the multigrid's cycle variants — the level smoothing, the coarsest sweeps, the W-cycle — report

Status: DONE_WITH_CONCERNS (the concerns are at the end: P-RB11's W-cycle is not symmetric on the composite grid, and test (b)'s bound
is printed, not asserted, as the plan's Step 6 lists a W variant that misses it).
- **The decision: (2, V, 10) adopted under s7** (`acceleration.mg_level_iters` 2; legacy keeps (1, V, 10)). On E4's first 0.2 s, on one
  binary in one queue, `robin_ms + commit_ms` a step **39.011 → 33.548 ms, 14.00 % below (1, V, 10)**, both windows idle (rule: ≥ 2 %).
- Poisson iterations a Robin solve on E4: 11.068 (Task 3) → **6.001** (0.542×); the step 185.10 → 178.85 ms (1.035×). The glide window
  142.85 → 139.54 (1.024×), the teaser 197.39 → 193.54 (1.020×).
- The W-cycles are screened out on cost (4.85 and 8.96 ms an iteration, 12× and 22× (1, V, 10)'s) and miss (b)'s symmetry bound
  (s 0.33–1.0 against 1e-5); (1, V, 20) is screened out (the same iterations at 1.27× the time an iteration).

- Branch `s7-p2-t4` from `s7-perf` 52bca75. **eb0e007**: the code, the tests, the tool, the folds M1–M3. The second commit holds the
  decision: the s7 default (`acceleration.cpp`, the comment table in `acceleration.h`), the options test, the measurements' §3 and this
  report.
- The code runner (the queue's, the E4 pair's): `.worktrees/s7-p2-t4/build/win-release-double/Release/aero_run_p2t4.exe`, SHA-256
  `49ce29a711a113153711f4a4e8a01f56c7d3d399f0892321ad08b32ddc7070de`, a copy of eb0e007's build (`--clean-first`, then a second pass);
  its first launch exited 2 (`output/s7/scripts/p2/t4/tests/first_launch_aero_run_p2t4.txt`). The checks ran on it too.
- The decision's runner (the glide's and the teaser's windows, the counting runs, the next task's V4 reference):
  `aero_run_p2t4dec.exe`, SHA-256 `cd6f0869ec08e2c04926ac2b8a47695c535bd3a4f64dd215bedf97021818b6e3`, eb0e007 plus the second commit's
  `acceleration.cpp` and `.h` and the options test, built `--clean-first` and a second pass; first launch exit 2.
- An earlier runner `36b175db…821a` (the same code before four comment and line re-wraps) ran the first tests and checks; I rebuilt
  clean, froze the runner again and repeated them (equal results). Its outputs are kept as `tests/*_first*`, `checks_first/` and
  `output/s7/p2/t4/*_first`.

## What changed (eb0e007)

### Cirrus (three IMPORT.md rows "S7 phase 2 Task 4", numbering 52bca75's lines)

- `src/cirrus/src/GMGSolver.h`:
  - `:85-88` `int cycle = 0` (0 V, 1 W) with its comment;
  - `:117-124` `WCycle` and `Cycle` with their comment (the launch formula of W);
  - `:184-186` `graph_body_nodes()`; `:210-212` the private `WLevel`;
  - `:218-228` `Variant` gains `cycle` (its comment: a change rebuilds the slot).
- `src/cirrus/src/GMGSolver.cu`:
  - `:473` `WReinitKernel`: a block per tile of `dAllTiles`; the tiles of a level below l get x := 0 and rhs := f (0 on GHOST), as
    `VCycle`'s initialisation leaves them; level l's GHOST tiles get x := 0.
  - `:490` `WCycle`: `VCycle`'s initialisation (the same lambda), then `WLevel(mMaxLevel)` (at `mMaxLevel` 0 the coarsest sweeps).
  - `:522` `WLevel`: P-RB11's contract. The pre-smoothing; two passes of (`WReinitKernel` before the second, the restriction, `WLevel(l −
    1)` or the coarsest's two sweeps, the prolongation); no smoothing between them; the post-smoothing reversed.
  - `:545` `Cycle`: `WCycle` at `cycle` 1, else `VCycle`.
  - `:637-638` M1's two comment lines at the recentring of x0.
  - `:728` (`solvePcg`), `:818` (`iterationTail`), `:976` (the graph's prologue): `Cycle` in place of `VCycle`.
  - `:908` `graph_body_nodes`; `:955` the variant compare gains `v.cycle != cycle`; `:998` records it.
- `src/cirrus/src/FluidEuler.h`:
  - `:111-114` `int mMgLevelIters = 1, mMgCycle = 0, mMgCoarsestIters = 10` with their comment;
  - `:499-500` `projectSolve` sets `mSolver.cycle = mMgCycle` and passes the two counts where it passed `1, 10`;
  - `:533-540` `projectSolveAsync` likewise (both paths).

### The air

- `src/air/air_graph.h:46-53`, `air_graph.cu:162-164,181`: `WhileGraph::body_nodes()` (`cudaGraphGetNodes` on the body after its
  capture; a host query).
- `src/air/robin.h:238-241,309-312`, `robin.cu:945-953,1379-1396`: `SolveWallsClosed(…, tol, level_iters, cycle, coarsest_iters)` and
  `SolveWallsClosedAsync(…, tol, level_iters, cycle, coarsest_iters, stream)`. Each sets `solver.cycle` and passes the counts. Their
  defaults are dropped, as the plan's interface has none.
- `src/air/air_solver.h:322-323` (the join contract's list), `:429-434`; `air_solver.cu:1475-1490`: `set_multigrid`. It joins the
  probe first, then validates all three settings before setting any: `level_iters` < 1, a cycle not 0 or 1, and `coarsest_iters` odd
  or < 2 are refused with `std::invalid_argument` naming the setting and its key. `:1726-1728`: `probe_enqueue` passes `mFluid`'s
  settings.
- `src/air/air_facade.h:73-76`, `air_facade.cu:151-154`: `Air::set_multigrid`.
- `src/air/air_test_hooks.h:246-249,314-326`, `air_test_hooks.cu`:
  - `:1025-1036` `SolveCg` and `:1621-1639` `CgSolvePeriod` read the solver's `set_multigrid` settings; they had the fixed 1, 10. The
    defaults are unchanged, so every earlier test is unchanged.
  - `:1681` `ApplyPreconditioner` and `:1695` `CgBodyNodeCount`, each on a `GMGSolver(1, 1)` of the hook's own with the solver's wall
    blocks.

### The driver and the keys

- `src/couple/air_model.h:155-157` `virtual void set_multigrid(int, int, int) {}`; `facade_air.h:58`, `facade_air.cu:245-248` the
  forwarding.
- `src/couple/aero_simulator.cu:505-506`: `air->set_multigrid(acc.mg_level_iters, acc.mg_cycle_w ? 1 : 0, acc.mg_coarsest_iters)`,
  beside `set_cg_graph`.
- `src/scene/scene_desc.h:290-294`, `scene_desc.cpp:850,877-883,893-897,1337-1339`: the keys `mg_level_iters` (an integer ≥ 1),
  `mg_cycle` ("V" or "W"), `mg_coarsest_iters` (an even integer ≥ 2), the parser's checks and the writer.
- `src/scene/acceleration.h:46-49,95-99,116`, `acceleration.cpp:73-83,114-115,154-158`: the settings `mg_level_iters`, `mg_cycle_w`,
  `mg_coarsest_iters`, `resolve_acceleration`, `acceleration_to_json` and the banner ", mg 1V10".
- **The decision (second commit)**: `acceleration.cpp` resolves `mg_level_iters` to 2 under s7 (1 under legacy), with a comment that
  names the measurement; `acceleration.h`'s table reads 2 / 1; `test_aero_run_options.cpp` expects s7 2 ("mg 2V10"), legacy 1 ("mg
  1V10"), `--set acceleration.mg_level_iters=1` back to 1 under s7, and `resolved_config.json` writing and re-parsing 2.
- **The fix round (the controller's ruling on the hand-back): `acceleration.mg_cycle` "W" is refused at the key**, so no scene file
  reaches P-RB11's W-cycle. It stays the measured option through `AirSolver::set_multigrid(…, 1, …)` and the test hooks; no Cirrus or air
  code changed. The lines:
  - `src/scene/scene_desc.cpp:880` refuses a non-string with `expected "V"`.
  - `scene_desc.cpp:894-899` refuses "W" in the file's `check` form: "acceleration.mg_cycle: W is not accepted (S7 phase 2 Task 4: the
    W-cycle of P-RB11 is not symmetric on the composite grid and its PCG can fail to converge; it stays as the measured option through
    the test hooks)". Any other word is refused with `'<word>': expected "V"`.
  - `src/scene/acceleration.cpp:77-82`: `resolve_acceleration` refuses a cycle other than "V" too (a description built in code), and
    sets `mg_cycle_w = false`.
  - **The `mg_cycle_w` field and the driver's `mg_cycle_w ? 1 : 0` stay as they are** (my call): the banner and `acceleration_to_json`
    read the field; dropping it would touch the driver for no bit.
  - `acceleration.h:47-48,98-99,119` and `scene_desc.h:291-292`: the comments.
  - `test/test_scene_config.cpp:556-573`: the "V" round trip, "W" refused naming the key, the finding and P-RB11, and the other refusals'
    `expected "V"`.
  - `test/test_aero_run_options.cpp:193-226`: `--set acceleration.mg_cycle=W` refused naming the key, (3, V, 20) over each profile
    ("mg 3V20"), "F" refused with `expected "V"`. The s7 banner `mg 2V10` and the legacy `mg 1V10` are unchanged.
  - The test's quoted lines (`output/s7/scripts/p2/t4/tests/fix_test_scene_config.log`):
    ```
      acceleration mg_cycle W      -> acceleration.mg_cycle: W is not accepted (S7 phase 2 Task 4: the W-cycle of P-RB11 is not symmetric on the composite grid and its PCG can fail to converge; it stays as the measured option through the test hooks)
      acceleration mg_cycle another word -> acceleration.mg_cycle: 'F': expected "V"
    ```
  - Built `--clean-first` and a second pass. **ctest -E test_air_open_sides: 85 of 85**, 314.5 s (`tests/ctest_fix.log`). The three tool
    test files: 138 passed (`tests/pytest_fix.txt`). No new run.
  - **The final tree's `aero_run.exe` hash (`c3831648…0a4c`) differs from both frozen runners** (`49ce29a7…70de`, `cd6f0869…b6e3`):
    the scene library relinks it, and no solver code changed. As with Task 5, the post-merge queue's V4 check on the merged tree is the
    proof of equivalence. The windows and the V4 references stand: none of them set the cycle to "W".

### The tests and the tool

- `test/test_air_multigrid.cu` (new, C++17, links `air`): (a)–(e) below, on a uniform box, `PlateScene` and `V6bAirMoving`.
- `test/test_scene_config.cpp:556-574`: the round trips and eight refusals. `test/test_aero_run_options.cpp:191-216,323-325`: the
  defaults, the banner, the keys over each profile, three refusals, and `resolved_config.json`.
- `tool/aero_s7.py:1234-1470` `mg-table` (`mg_row`, `lstsq_fit`, `mg_screen_row`, `mg_test_log`, `mg_screen_decision`, `mg_decision`,
  `mg_table_text`, `cmd_mg_table`), `:41-45` the docstring, `:3250-3258` the subparser. `tool/plane/test_aero_s7.py:1649-1770`
  `test_mg_table_fits_screen_and_adoption` on synthetic ledgers: the fits recovered exactly with R² 1, R² < 1 under noise, the screen's
  formula and its TIME lines, the adoption at > 2 %, (1, V, 10) staying at 1 %, a shared window and a W variant that missed (b) not
  adopted, and three refusals.

### The folds from Task 3's review (`folds-t4.md`)

- M1: `GMGSolver.cu:637-638`, two comment lines: the recentring of x0 is kept per spec 7.3 (i), unobservable in the converged
  solution, and no test pins it.
- M2: `handoff/s7/p2-task-3-report.md` (its "Rulings", the warm repeat's item): the sentence replaced by the review's reading — the true
  recomputed (r0, r0) of the stored float x at or above the threshold while the recurrence's residual had been below it (V6b at 1e-5: 1
  iteration; the pocket at 1e-6: 2). **The measurements' §3.3 Task 3 paragraph did not carry the sentence**, so the reading is added there
  as one bullet under (b).
- M3: `test/test_air_robin_warm.cu:10-11,366-372`: (b)'s third scene `OpenPocketBox` (`PocketScene`'s box with z+ open), the same T set
  and rule. **Its cells are unresolved too** (max|ν*| 5.52e-8), reported, not asserted:
  ```
  (b) OpenPocketBox, T 1e-04: nu* unresolved: reported (e_cold 4.6871e-06 > 0.1 max|nu*| = 5.5211e-09): e_warm 6.3828e-06, 3 e_cold + 1e-9 max|nu*| = 1.4061e-05, not asserted
  (b) OpenPocketBox, T 1e-05: nu* unresolved: reported (e_cold 4.6585e-07 > 0.1 max|nu*| = 5.5211e-09): e_warm 6.2641e-07, 3 e_cold + 1e-9 max|nu*| = 1.3976e-06, not asserted
  (b) OpenPocketBox, T 1e-06: nu* unresolved: reported (e_cold 3.5476e-08 > 0.1 max|nu*| = 5.5211e-09): e_warm 9.1670e-08, 3 e_cold + 1e-9 max|nu*| = 1.0643e-07, not asserted
  ```
  The other (b) assertions hold there: both converged, warm < cold iterations (8/25, 15/31, 23/37), and the warm repeat at 1e-4 takes 0
  iterations.
- M4, M5: noted, nothing to do.

None of the folds moves a bit (the V4 runs below).

## IMPORT.md rows

There are three rows at the table's end, each "S7 phase 2 Task 4": `src/GMGSolver.h`, `src/GMGSolver.cu` and `src/FluidEuler.h`. They
number 52bca75's lines:
- `GMGSolver.h` after `:84`, `:112`, `:171`, `:194`; `Variant` `:200-209`;
- `GMGSolver.cu`: after `VCycle` (`:402-466`); above `:555`; `:644`, `:734`, `:891`; after `:823`; `:870`, `:913`;
- `FluidEuler.h`: after `:110`; `:494-495`; `:527`, `:530`, `:534`.

The preamble names "the rows of S7 phase 2 Task 4 (the multigrid's cycle variants …, the three at the end) the lines of commit `52bca75`".

## Tests

**Failing first** (`output/s7/scripts/p2/t4/tests/step1_fail_to_compile.txt`, 52bca75 plus the test files):
- `test_air_multigrid.cu(86)`: `namespace "air" has no member "CgBodyNodeCount"`; `(117)` `ApplyPreconditioner`; `(146)` `class
  "air::AirSolver" has no member "set_multigrid"`;
- `test_scene_config.cpp(562,13)`: `'mg_level_iters': is not a member of 'cs::AccelerationDesc'`;
- `test_aero_run_options.cpp(194,9)`: `'mg_level_iters': is not a member of 'cs::AccelerationSettings'`.

**ctest** `-E test_air_open_sides -j 1`: **85 of 85**, 317.3 s on eb0e007's build (`tests/ctest.log`; Task 3's 84 +
`test_air_multigrid`). It ran **85 of 85** again on the decision's build, 314.7 s (`tests/ctest_decision.log`). The earlier runner's run
was also 85 of 85 (`tests/ctest_first.log`).

**`test_air_multigrid`** (`tests/test_air_multigrid.log`, `test_air_multigrid: OK`):
- **(a) the shape.** The body's node count less (1, V, 10)'s equals the formula's difference for every variant:
  - `UniformBox` (M 3): 12, 20, 185, 373 (the body 58 at (1, V, 10));
  - `PlateScene` (M 5): 20, 20, 869, 1,633 (70);
  - `V6bAirMoving` (M 5): 20, 20, 869, 1,633 (73).
- **(b) the symmetry**, s = |a − b| / (|a| + |b|) the largest of 8 pairs, against max(10 s_V, 1e-5):

  | variant | UniformBox | PlateScene | V6bAirMoving | \|a − b\| / √((r₁, M r₁)(r₂, M r₂)), the largest |
  | --- | ---: | ---: | ---: | --- |
  | (1, V, 10) | 4.02e-7 | 6.48e-7 | 6.14e-7 | ≤ 2.1e-9 |
  | (2, V, 10) | 2.77e-7 | 3.64e-7 | 5.00e-7 | ≤ 1.9e-9 |
  | (1, V, 20) | 2.25e-7 | 4.82e-7 | 1.12e-5 (above the number; a V variant: noted) | ≤ 2.1e-9 |
  | (1, W, 10) | 6.48e-7 (within) | **0.332 MISSED** | **1.0 MISSED** | 8.5e-10 (uniform), 3.9e-3, 2.7e-3 |
  | (2, W, 20) | 1.03e-7 (within) | **1.0 MISSED** | **1.0 MISSED** | 5.5e-10 (uniform), 3.8e-3, 2.6e-3 |

  - The following are asserted for every variant: (r, M r) > 0 on all 16 vectors (the least 9.7e5 on the plate); z(r₁) recomputed
    after z(r₂) is bit for bit the same; z is linear to 1.6e-7 of its largest value. So a miss comes from the cycle itself, not from a
    stale state.
  - The bound is asserted on the uniform box only, the case without a coarse–fine interface. Elsewhere it is printed, not asserted (the
    rulings).
- **(c) the solves**, a datum's b at 1e-6. The graph matches the loop bit for bit (x, the iterations, the residual) at every variant:
  - `PlateScene`: 15, 10, 15, 17, 13 iterations;
  - `V6bAirMoving`: 58, 30, 58, **1,000 (1, W, 10): not converged (relative residual 1.553e-4)**, 58.
  - Convergence is asserted for the V variants only.
- **(d) the settings**:
  - `set_multigrid` refuses (0, 0, 10), (1, 2, 10), (1, −1, 10), (1, 0, 9) and (1, 0, 0), naming `level_iters`, `cycle`, `cycle`,
    `coarsest_iters` and `coarsest_iters`.
  - V → W → V rebuilds the graph twice: builds 7 → 8 → 9 (7 instantiations, 2 updates).
  - The switch back gives (1, V, 10)'s x bit for bit (15 iterations; W 17).
- **(e) the screen's µs an iteration** (`V6bAirMoving`, `CgSolvePeriod` on the graph path, 20 and 60 iterations, 5 repeats): (1, V, 10)
  400.68, (2, V, 10) 544.90, (1, V, 20) 508.15, (1, W, 10) 4,851.11, (2, W, 20) 8,956.67.

**The others.** `test_air_robin_warm: OK`, with (b)'s third scene above. `test_scene_config: OK` and `test_aero_run_options: OK`, on both
builds.

**pytest.** The three tool test files (`test_aero_s7.py`, `test_aero_v7.py`, `test_compare_glide.py`): **138 passed**
(`tests/pytest.txt`), Task 3's 137 + `test_mg_table_fits_screen_and_adoption`.

## Checks (eb0e007's code runner; `output/s7/scripts/p2/t4/checks/`, log `checks.log`)

- **The 485 files** (`tests/uncoupled.txt`): `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells
  differ`.
- **V4 s7**: `p2/t4/v4_55_k8_s7` against Task 3's `p2/t3/v4_55_k8_s7_adopted`: **`V4 VERDICT: IDENTICAL`**; 30 rows, no differing
  non-clock column; **`AIR LEDGER VERDICT: EQUAL`**. (1, V, 10) is bit for bit.
- **V4 legacy**: `p2/t4/v4_55_k8_legacy` against `p2/ref/v4_55_k8_legacy`: **IDENTICAL** (309 rows), the air ledger **EQUAL**.
- **V4 with `probe_stream` true**: `p2/t4/v4_55_k8_s7_stream` against `p2/t4/v4_55_k8_s7`: **IDENTICAL**, **EQUAL**.
- **On the decision's runner** (`checks/v4_*`, `output/s7/scripts/p2/t4/t4_adopted.log`):
  - **`p2/t4/v4_55_k8_s7_adopted` is the next task's s7 reference** (untimed; the banner `mg 2V10`).
  - `_adopted_stream` (the key true) against it: **IDENTICAL**, **EQUAL**.
  - The code runner with `--set acceleration.mg_level_iters=2` (`p2/t4/v4_55_k8_s7_2V10`) against it: **IDENTICAL**, **EQUAL**. The
    decision's default is the E4 window's setting.
  - `p2/t4/v4_55_k8_legacy_dec` against `p2/ref`: **IDENTICAL**, **EQUAL**.
  - `_adopted` against `p2/t4/v4_55_k8_s7`: NOT IDENTICAL, as expected. The bgeo are identical; `stats.csv` differs in 119 cells, and
    the Poisson columns and their consequences differ in both ledgers.
- **The invariants** (`checks/invariants_windows.txt`) hold on `e4_40f_1V10`, `e4_40f_2V10`, `glide3_40f` and `teaser_40f`: every Poisson
  solve within 1e-6, no capped step, no pocket, leak, redo or flag.

## The measurement (Step 6)

**One queue** `output/s7/scripts/p2/t4/t4_queue.sh` (log beside it), 2026-10-27 16:30–16:52, on the code runner. It started after
`p2_merge_t3.log`'s "POST-MERGE CHECKS OF TASK 3 DONE" (15:41:03).
1. The screen, untimed, under `HOLD.p2t4`: `p2/t4/screen_<v>`, a 2-frame E4 run per variant (78 steps; the steps from the 10th read).
2. The reference `p2/t4/e4_40f_1V10`, timed.
3. `mg-table --screen-only` (`screen.txt`).
4. The screened-in `p2/t4/e4_40f_2V10`, timed.
5. `mg-table` (`output/s7/p2/t4/table.md`, `mg_table.txt`).

Both windows were `--repeats 2 --guard` and idle at the first attempt. Their canaries were in the 8 µs state: launch 8.3 / 8.3 and
8.3 / 8.4 µs before / after; no fast-mode note. Both `run.json` name `49ce29a7…70de` and the head eb0e007, clean.

**The screen:** screened `robin_ms + commit_ms` a step = P × (e)'s µs / 1000 + S × a, with a = 2.1379 ms from the reference window's fit.

| variant | P (Poisson a step) | S (Robin solves a step) | µs an iteration | screened ms | against the best |
| --- | ---: | ---: | ---: | ---: | --- |
| (2, V, 10) | 38.43 | 4.309 | 544.90 | **30.150** | best: timed |
| (1, V, 10) | 70.01 | 4.309 | 400.68 | 37.265 | +23.6 % (the reference: timed anyway) |
| (1, V, 20) | 70.01 | 4.309 | 508.15 | 44.790 | +48.6 %: out |
| (1, W, 10) | 62.71 | 4.309 | 4,851.11 | 313.405 | +939.5 %: out |
| (2, W, 20) | 43.60 | 4.309 | 8,956.67 | 399.749 | +1,225.9 %: out |

The screen runs' own untimed `robin_ms + commit_ms` from step 10 read 36.9, 31.3, 44.8, 345.0 and 458.1 ms, which confirm the
screened values. Every screen run converged every solve: `poisson_resid_max` ≤ 1e-6, and the W variants' largest solve took 74 and 20
iterations. E4's warm-started W solves converged.

**The table** (`output/s7/p2/t4/table.md`; the fits over the 1,550 steps from the 10th):

| (ν, cycle, c) | body nodes | Poisson a Robin solve / a commit | ms an iteration (b / d) | ms a Robin solve (a + b Ī) | ms a commit (c + d C̄) | robin_ms + commit_ms a step | total ms a step | sweeps | verdict |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| (1, V, 10) | 73 | 11.01 / 4.04 | 0.3594 / 0.2278 | 6.094 | 8.225 | 39.011 | 185.14 | 4.0606 | idle; screened 37.27 ms |
| **(2, V, 10)** | 93 | 5.97 / 2.32 | 0.4857 / 0.2809 | 5.047 | 8.029 | **33.548** | 179.16 | 4.0652 | idle; screened 30.15 ms |
| (1, V, 20) | 93 | 14.03 / 9.56 (screen) | 0.5081 (screen, V6b) | 9.268 (screen) | – | 44.790 (screened) | – | 3.3088 (screen) | screened out (+48.6 %) |
| (1, W, 10) | 942 | 12.48 / 8.91 (screen) | 4.8511 (screen, V6b) | 62.702 (screen) | – | 313.405 (screened) | – | 3.3088 (screen) | screened out (+939.5 %) |
| (2, W, 20) | 1706 | 8.74 / 5.93 (screen) | 8.9567 (screen, V6b) | 80.455 (screen) | – | 399.749 (screened) | – | 3.3088 (screen) | screened out (+1225.9 %) |

The fits:
- (1, V, 10): robin_ms = 2.1379 S + 0.35936 I (R² 0.877); commit_ms = 7.3050 + 0.22780 C (R² 0.372).
- (2, V, 10): robin_ms = 2.1486 S + 0.48575 I (R² 0.889); commit_ms = 7.3784 + 0.28092 C (R² 0.223).

The commit's time is mostly its fixed part, which explains the low R².

**The decision** (mg-table's line): "the adoption (the least mean robin_ms + commit_ms a step, at least 2 % below 1V10's 39.011 ms,
idle): **2V10 ADOPTED (39.011 -> 33.548 ms, 14.00 % below)**". The W variants missed (b)'s bound: 1W10 (PlateScene s 0.332,
V6bAirMoving s 1) and 2W20 (s 1, 1). Among the V variants, (1, V, 20) on V6bAirMoving (s 1.12e-5) lies above the number; it is noted,
not excluded.

**The windows on the adopted default** (`t4_adopted.sh`, log beside it, 17:07–17:27), on the decision's runner:
- `p2/t4/glide3_40f` (17:09–17:15) and `p2/t4/teaser_40f` (17:17–17:21) were idle at the first attempt. Their canaries were in the 8 µs
  state: launch 8.3 / 8.2 and 8.3 / 8.3 µs.
- The counting runs `p2/t4/{e4,glide3,teaser}_2f_counts` ran untimed with `--api-counts`, under the hold.
- `items --task 4` ran for the three windows against `p2/t3/<scene>_40f`, with E4's run `p2/t4/e4_40f_2V10`
  (`checks/items_*.txt`).

| task | run | ms a step | shell | air | Robin | commit | driver | syncs | launches | graph launches | allocations | factor |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 4 | `p2/t4/e4_40f_2V10` (idle) | 178.9 | 95.0 | 48.9 | 25.5 | 8.0 | 1.4 | 219 | 2110 | 20 | 0.09 | 1.03× |
| 4 | `p2/t4/glide3_40f` (idle) | 139.5 | 69.5 | 43.8 | 17.7 | 7.3 | 1.2 | 190 | 1806 | 15 | 1.68 | 1.02× |
| 4 | `p2/t4/teaser_40f` (idle) | 193.5 | 139.0 | 35.2 | 13.4 | 4.7 | 1.2 | 176 | 1548 | 13 | 0.33 | 1.02× |

| task | run | K | capped | shell solves a step | Newton a solve | PCG a Newton step | Poisson a Robin solve | Poisson a commit | relax | anderson | robin_tol_max | poisson_warm | factor share | against the run before |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| 4 | `p2/t4/e4_40f_2V10` | 4.056 | 0 | 5.056 | 3.47 | 194.6 | 6.00 | 2.35 | 1.000 | 2.06 | 1e-06 | 6.06 | 0.00 | 1.001× K, 1.000× Newton, 0.542× Poisson |
| 4 | `p2/t4/glide3_40f` | 3.149 | 0 | 4.149 | 3.40 | 169.1 | 5.05 | 2.09 | 1.000 | 1.21 | 1e-06 | 5.15 | 0.00 | 1.000× K, 1.000× Newton, 0.545× Poisson |
| 4 | `p2/t4/teaser_40f` | 3.328 | 0 | 4.327 | 3.91 | 317.2 | 5.46 | 3.73 | 1.000 | 1.36 | 1e-06 | 5.33 | 0.00 | 1.000× K, 1.000× Newton, 0.563× Poisson |

Unrounded, Task 3's windows → Task 4's:

| | E4 | the glide window | the teaser |
| --- | --- | --- | --- |
| Poisson a Robin solve | 11.068 → **6.001** | 9.280 → 5.054 | 9.707 → 5.463 |
| Poisson a commit | 4.106 → 2.351 | 3.981 → 2.094 | 6.761 → 3.734 |
| `robin_ms` a step | 30.793 → 25.500 | 20.866 → 17.723 | 15.927 → 13.439 |
| `commit_ms` a step | 8.258 → 8.034 | 7.541 → 7.279 | 5.055 → 4.651 |
| the step (`total_ms`) | 185.095 → 178.853 (1.035×) | 142.852 → 139.544 (1.024×) | 197.385 → 193.537 (1.020×) |
| `api_syncs` a step | 218.941 → 218.941 | 189.912 → 189.912 | 175.767 → 175.767 |
| launches a step | 2,068.5 → 2,110.3 | 1,764.7 → 1,806.5 | 1,514.8 → 1,547.9 |

- K, the shell, `air_ms`, the Newton steps and the PCG iterations do not move.
- **The §4.6 gate** (Poisson iterations a Robin solve on E4 ≤ 13.91) reads **6.001, 0.259× phase 1's**. Task 3 had met it at 11.068.
- The launches rose by 33–42 a step: the CG graphs' captures count as API launches, with 20 more cycle launches in the prologue and 20
  in the body at each build.

**Against the plan's [E]:**
- An iteration at (1, V, 10): 0.397 expected, measured 0.359 ms (E4's fit) and 0.401 ms (V6b's (e)).
- (2, V, 10): ≈ 0.66 expected, measured 0.486 (E4) and 0.545 (V6b). The 20 added smoother launches cost about 6 µs each.
- (1, V, 20): 0.43–0.46 expected, measured 0.508 (V6b), with no fewer iterations.
- (1, W, 10): 1.3–2.5 expected, measured **4.85**. (2, W, 20): 2–4 expected, measured **8.96**. That is about 5 µs a launch on the coarse
  levels against the plan's 1.5–3.
- The W bodies' host cost (2–7 ms a build) was not measured in a window: the W variants were screened out.

## Rulings

- **(b)'s symmetry bound is printed, not asserted, except on the uniform box.**
  - What: every variant's line prints "within" or "MISSED". The test asserts positivity, determinism and linearity for every variant,
    and the bound only on the uniform box (no coarse–fine interface).
  - Why: the plan's Step 6 lists a W variant that misses the bound and does not adopt it, so the miss is a reading for the table and
    the controller, not a stop. The uniform box keeps WLevel's recursion pinned: a recursion bug would miss there.
  - Cost if wrong: the controller wants a hard failure. That is a one-line change, but then the test fails on P-RB11's own contract.
- **(c) asserts convergence for the V variants only.** The graph matches the loop bit for bit for every variant.
  - Why: (1, W, 10) did not converge on V6b in 1,000 iterations; that is the W's asymmetry, not a plumbing error.
  - Cost if wrong: none for the adoption, which excludes the W variants.
- **M is the finest level that holds tiles** (`TileCountsPerLevel`'s last non-zero entry, the grid's `mMaxLevel`), not the plan's
  `size() − 1`.
  - Why: the grid has 10 layers and uses 6 (4 on the uniform box). The cycle starts at `mMaxLevel`.
  - Cost if wrong: none (printed beside the counts).
- **The test-only hooks use a `GMGSolver(1, 1)` of their own.** `ApplyPreconditioner` and `CgBodyNodeCount` do not touch the solver's
  graph cache; they use the solver's wall blocks, the Robin solves' operator. `SolveCg` and `CgSolvePeriod` read the solver's
  `set_multigrid` settings, which (c), (d) and (e) need.
  - Cost if wrong: none (the defaults are 83a5db6's; every earlier test is unchanged).
- **`SolveWallsClosed*` take the tolerance and the three settings without defaults**, as the plan's interface has none. There is one
  caller, `probe_enqueue`.
- **The screen's a comes from the reference window, run between the screen runs and the screen's verdict.**
  - Why: the plan's formula needs (1, V, 10)'s a on the reference window, and the reference is timed in any case.
  - Cost if wrong: none (one queue, one binary).
- **The screen's µs an iteration is `V6bAirMoving`'s**, per the plan's (e), not E4's.
  - The (1, V, 10) screen reads 37.27 against its window's measured 39.01.
  - The ordering matched the windows: (2, V, 10) screened 19 % below and measured 14 % below.
- **The glide's and the teaser's windows, the counting runs and the V4 reference ran on the decision's runner.** E4's adopted window is
  the decision pair's (the code runner with `--set`).
  - Why: they are the shipped default's windows, as Task 3's were.
  - The tie: the V4 scene on the code runner with the `--set` is byte-identical to the decision runner's default.
- **A clean rebuild before the first commit.** Four comment and line re-wraps came after the first tests. The first runner
  (`36b175db…`) was replaced, and its tests and checks repeated with equal results (`*_first`).
- **`acceleration.h`'s comment table is in the decision's commit**, beside the plan's list (`acceleration.cpp`, the options test, the
  document).
  - Why: the table states the default.
  - Cost if wrong: none (a comment).
- **M2 in the measurements**: the §3.3 Task 3 paragraph had no such sentence, so the corrected reading was added as one bullet.
- **`set_multigrid` validates all three settings before setting any**, so a refused call leaves the previous settings.
- **The variant key compares the cycle in the same cache slot.** A switch rebuilds the slot, as the plan says; no slots were added.

## Concerns

- **P-RB11's W-cycle is not symmetric on the composite grid, and the PCG with it can fail.**
  - On the plate box and `V6bAirMoving`, s = 0.33–1.0 against the bound 1e-5; the normalised asymmetry is 2.6e-3–3.9e-3, against the
    V-cycles' ≤ 2.2e-9.
  - With (1, W, 10), the PCG did not converge on V6b's datum: 1,000 iterations, relative residual 1.55e-4. On E4's warm-started solves it
    converged.
  - On a uniform grid without a coarse–fine interface the same code is symmetric (6.5e-7, 1.0e-7), and the linearity and determinism
    checks rule out a stale state.
  - My reading of the cause: the contract's second pass re-solves the coarse leaves from x = 0, with the fine residual taken at GHOST x =
    0. That is not a correction of the composite state, so "(I − P B R A)² between the smoothers" holds only without coarse–fine
    interfaces.
  - The W-cycles also cost 12–22× the V-cycle's time an iteration, so the decision does not rest on this. P-RB11's claim and the plan's W
    estimates are worth a pointer for Task 14 / the owner.
- **The plan's bound is not asserted** (the first ruling). The W misses are listed and not adopted, which is the plan's Step 6.
- **(1, V, 20) on `V6bAirMoving`: s = 1.12e-5, above the number 1e-5** (the bound is the W variants'). It is likely float-level: the
  normalised asymmetry is 1.2e-9, the V-cycles' size. Noted only; the variant is screened out on cost.
- **M3's third scene does not resolve ν*** (max|ν*| 5.5e-8, like `PocketScene`'s), so no asserted cell comes from a scene with a recentred
  group. The fold allows this as a result.
- **Spec §9.3's `mg_*` rows** read "1, "V", 10 until §7.3's measurement". The s7 default is now (2, V, 10): a pointer for Task 14.
- A note for later launch-bound estimates: a coarse-level kernel in the CG graph costs about 5–6 µs here, against the 1.5–3 µs the plan
  assumed.
