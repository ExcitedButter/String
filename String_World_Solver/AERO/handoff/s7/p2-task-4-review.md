# S7 phase 2 Task 4 — review (the multigrid's cycle variants), 0c5065c

Reviewer worktree `.worktrees/s7-r-p2t4` (detached 0c5065c; build `win-release-double`, arch 89, the six test targets in two passes).

**Spec: ✅**
**Quality: Approved**

## Findings

1. **Minor — a mutation no test catches: `WReinitKernel` launched with an empty body.** With the kernel's effect removed (the launch kept, so
   (a)'s node formula holds), `test_air_multigrid` prints `OK`: (b) asserts the symmetry bound only on the uniform box, where the
   re-initialisation changes nothing the bound sees, and (c) asserts convergence for the V variants only. The re-initialisation's effect is
   pinned by no assertion. W is unreachable from the keys (0c5065c) and not adopted, so it costs nothing at run time. Fix, if W is ever
   revived: assert on the uniform box that z(W) differs from z(W without the re-init), or that (r, M r) matches a reference value.
2. **Minor — no ctest reaches the settings through `projectSolve`/`projectSolveAsync` or the probe.** (c), (d) and (e) go through `SolveCg` /
   `CgSolvePeriod`, which read `fluid.mMg*` themselves; `set_multigrid` appears in no test but `test_air_multigrid`. A mutation that stops
   `probe_enqueue` (`air_solver.cu:1726-1728`) or `FluidEuler.h:499-500, 536, 540` forwarding the settings is caught by no ctest. The run level does
   carry it: in the screen's air ledgers the probe's mean iterations are 77.75 (1V10), 42.00 (2V10), 77.75 (1V20), 80.25 (1W10), 48.75 (2W20)
   and the Robin/commit iterations move likewise, so the code forwards. A test would set (2, V, 10) and compare the iterations of a probe and
   a Robin solve against (1, V, 10)'s.
3. **Minor — `mg-table`'s R² for the no-intercept fit is the centred one.** `robin_ms = a S + b I` has no intercept; the table and the document
   report R² 0.877 (1V10) and 0.889 (2V10). The uncentred R² (the form that fits a no-intercept model) is 0.9969 and 0.9973. The coefficients
   match; the number understates the fit and the document does not name its definition. Name the definition in §3.1.3 or report both.
4. **Minor — the glide's, teaser's and counting runs carry `status` "M src/scene/acceleration.cpp, acceleration.h" with head eb0e007.** The
   binary hash (`cd6f0869…`) names the build, and the decision commit holds those two files, so the account is complete; a reader of
   `run.json` alone cannot reproduce from the head. No action beyond the report's existing account.

## Spec items (judge 1)

- Keys: `mg_level_iters` an integer ≥ 1 (`scene_desc.cpp`), `mg_cycle` a string checked against "V" (case-sensitive; "W" refused by the controller's
  ruling, the message names the key and the finding), `mg_coarsest_iters` an even integer ≥ 2; parse, writer (`scene_desc_to_json`),
  `resolve_acceleration`, `acceleration_to_json`, banner `mg 2V10` (s7) / `mg 1V10` (legacy): ✅. The spec's "V" or "W" is narrowed by the ruling.
- P-RB10 ✅: `SolveWallsClosed` (`robin.cu:945-953`) and `SolveWallsClosedAsync` (`:1379-1396`) take the three settings and set `solver.cycle`;
  `probe_enqueue` passes `mFluid`'s; `FluidEuler.h:499-500` and `:533-540` read `mMg*` in both paths. No other solve call site in `src/` or `test/`
  uses a hard-coded 1, 10 except older test hooks that use their own local GMGSolver.
- P-RB11 `WCycle` ✅ line for line (see the paragraph below). `Cycle` dispatches at the three call sites (`GMGSolver.cu:728, 818, 976`); at
  `cycle` 0 it calls `VCycle` unchanged, so the launches and their order are `VCycle`'s. The graph variant key gains `v.cycle != cycle` and records it
  (`:955, :998`); (d) shows builds 7 → 8 → 9.
- IMPORT.md: three rows; the line numbers I checked against 52bca75 (`GMGSolver.h` :84, :112, :171, :194, :200-201, :209; `GMGSolver.cu` :402/:466,
  :555, :644, :734, :823, :870, :891, :913; `FluidEuler.h` :110, :494-495, :527, :530, :534) all land on the named lines; the preamble clause is present.
- `set_multigrid` joins the probe first, validates all three before setting any, and is in the header's join list (`air_solver.h:322-323`) ✅.
- C++17/C++20 boundary ✅ (`test_air_multigrid.cu` includes air headers only).
- Folds: M1 two comment lines at `warmStart`'s recentring ✅; M2 the corrected sentence in Task 3's report (and a bullet in §3.3, which had no
  such sentence) ✅; M3 (b)'s third scene `OpenPocketBox` runs (nine lines; its cells unresolved, reported) ✅.

## Correctness (judge 2)

- `WReinitKernel`: a block per tile of `dAllTiles`; tiles of level < l with a LEAF|NONLEAF|GHOST type get x := 0 and rhs := f (0 on GHOST) on all
  512 cells; level l's GHOST tiles get x := 0; nothing else. f is never written by the cycle (the f channel is read-only: only x and rhs change),
  so the second pass sees the same f. ✅
- Recursion ends at l = 1, where the coarsest's two halves (`coarsest_iters / 2` forward, then reversed) run; `coarsest_iters` odd or < 2 refused at
  the key, `set_multigrid` and `resolve_acceleration`. At `mMaxLevel` 0 `WCycle` reduces to the coarsest sweeps, as `VCycle` does.
- Launch formula W(ν, c) = 1 + (2^M − 1)(4ν + 5) + 2^(M+1) c: the +5 is the pre/post smoothing (4ν) plus the restriction, prolongation and the
  reinit per pass counted as in the plan; (a) matches it on three scenes (my run: M 3: 12/20/185/373; M 5: 20/20/869/1633, bodies 58/70/73).
- `ApplyPreconditioner` writes r into the leaf tiles' r channel, runs `Cycle` on a `GMGSolver(1, 1)` of its own with the solver's wall blocks and
  downloads z; it overwrites the newest grid's channels 0-5 (documented as scratch), not the solver's cache or state. `set_multigrid` takes
  effect at the next solve through the variant key.
- The 'V' branch of `Cycle` is `VCycle` verbatim; no reordering.

## The W-cycle against the contract (the main judgement)

The implementation follows P-RB11 exactly (the initialisation lambda is `VCycle`'s; `WLevel` is the plan's pseudocode statement for statement,
including the reinit before the second pass only and no smoothing between passes). The asymmetry is a property of the contract on the composite grid,
not an implementation slip. Reading: coarse LEAF cells at a coarse–fine interface are unknowns of their own (VCycle solves them from x = 0). The
contract's second pass zeroes x on every level below l, so it re-solves those coarse leaves from scratch with rhs = f + (restricted residual of level
l, taken with GHOST x = 0), instead of correcting pass 1's coarse state. Pass 1's coarse-leaf values are discarded, and the fine residual no longer
sees the coarse state that the prolongation will write; the composition is not (I − P B R A)² on the composite state, so the A-self-adjointness
argument holds only where no coarse leaf exists (the uniform box: s 6.5e-7 and 1.0e-7). Evidence: I patched the worktree (reverted) with a switch
and ran `test_air_multigrid` on it: (2) the second pass without zeroing level l's GHOST x is worse: s 1.0 on both open scenes, normalised asymmetry
7.9e-3 to 1.2e-2, PCG not converging on any W solve (1000 iterations, residual 1.3e-4 to 1.8e-1); (3) the re-init keeping the LEAF tiles' x of the
levels below l (the closest to a correction) improves the normalised asymmetry about 4x (plate 1.1e-3, V6b 6.9e-4 and 4.9e-4, from 3.9e-3 and
2.7e-3) and PCG converges on V6b (85 and 35 iterations), but s stays 0.23 to 0.97, still far above 1e-5; (1) dropping the reinit launch is caught by (a). A
symmetric W-cycle on the composite grid needs the second pass's coarse leaves to be corrected against the composite residual (FAS-like), which is a new
contract, not a fix of this one. The refusal of "W" at the key is sound: the parser, `resolve_acceleration` (any cycle but "V"; `mg_cycle_w`
false), the two tests' expectations; `git diff 8b03055..0c5065c --stat` shows no Cirrus or air file; the final tree's `aero_run` hash differs from the
frozen runners with no solver code changed, which the post-merge V4 check proves.

## The evidence

- **The screen** (`screen_*`, untimed, 2 frames, binary `49ce29a7…`, all five): recomputed with a script of my own from the ledgers (steps from the
  10th, 68 rows): P (Poisson a step) 70.01, 38.43, 70.01, 62.71, 43.60; S 4.309; with the (e) µs (400.68, 544.90, 508.15, 4851.11, 8956.67) and
  a = 2.1379 (my fit on the reference window): screened ms 37.265, **30.150**, 44.790, 313.405, 399.749 (1V10, 2V10, 1V20, 1W10, 2W20) — equal to
  `table.md`. Within 10 % of the best: 2V10 alone; 1V10 (+23.6 %) was timed as the reference; the timed windows were exactly those two.
- **The timed windows**: `e4_40f_1V10` and `e4_40f_2V10`: verdict `idle` at the first attempt (waited 0.3 s), canary launch 8.3/8.3 µs, same `binary_sha256`
  `49ce29a7…`, head eb0e007 "clean". Steps 10-1559 (1550). Fits recomputed from the ledgers (my script, no intercept for the Robin fit; one for the
  commit): 1V10 a 2.1379, b 0.35936, c 7.3050, d 0.22780 (R² commit 0.3724); 2V10 a 2.1486, b 0.48575, c 7.3784, d 0.28092 (R² 0.2232); means robin+commit
  39.011 and 33.548; all equal to `table.md`. (The tool's R² for the Robin fit is the centred one, finding 3.)
- **The decision by the rule**: (39.011 − 33.548) / 39.011 = 14.00 % ≥ 2 %, window idle, no W variant adopted (they failed (b) and are screened out
  on cost): 2V10 adopted correctly. The step 184.853 (my 1V10 mean, all steps) vs Task 3's 185.095: (1, V, 10) is the same solver within 0.13 %.
- Poisson iterations a Robin solve (my definition Σ(I)/Σ(S) over all steps): 11.032 → 5.982 on E4, glide 9.030 → 4.917, teaser 9.544 → 5.381; `items`
  gives 11.068 → 6.001, a definitional difference of 0.3 %; the ratio 0.542 either way. The commit's 4.106 → 2.351, robin_ms 30.793 → 25.500,
  commit_ms 8.258 → 8.034, step totals 185.095 → 178.852, 142.852 → 139.544, 197.385 → 193.537 match the report exactly.
- **Byte checks** (from `checks.log`, `t4_adopted.log` and the compare files): 485 identical; V4 s7 IDENTICAL to `p2/t3/v4_55_k8_s7_adopted`
  (4 of 4 bgeo, 30 rows), V4 legacy IDENTICAL to `p2/ref`, stream IDENTICAL, the air ledgers EQUAL; on the decision runner adopted vs stream,
  code runner `--set mg_level_iters=2`, and legacy IDENTICAL/EQUAL; adopted vs 1V10 NOT IDENTICAL as expected.
- **The `*_first` outputs**: runner 36b175db… (before four comment re-wraps); the bgeo of `v4_55_k8_{s7,legacy,s7_stream}_first` are byte-identical
  to the final ones (4 of 4 each; stats.csv differs only in the timing columns); `uncoupled_first` and `checks_first` give 485 identical and IDENTICAL/EQUAL.
  The final set is on the final code: only comments moved between the builds.
- Runner hashes: the screen/E4 pair and `v4_55_k8_*` (first set) `49ce29a7…`; glide, teaser and counting runs, `_adopted`, `_dec` `cd6f0869…`.
- [E] table: measured ms an iteration 0.359/0.486 (E4 fit) against the plan's 0.397/0.66; W 4.85 and 8.96 ms against 1.3-2.5 and 2-4; consistent with
  the report's note that a coarse-level kernel costs about 5 µs.

## The rulings (judge 6)

- The adoption of (2, V, 10), the rule applied on one binary with both windows idle: sound (arithmetic verified).
- (b) printed, not asserted, except on the uniform box: sound; it deviates from the plan's Step 1 text but follows Step 6's "listed and not adopted"; the
  uniform-box assertion catches an unreversed post-smoothing (my mutation: `all_ok` fails at line 164).
- (c) asserts convergence for the V variants only: sound; (1, W, 10) does not converge on V6b (1000 iterations, residual 1.553e-4, reproduced).
- M = finest level holding tiles (not `size() − 1`): sound; printed beside the counts.
- The screen's a taken from the reference window; µs an iteration from V6b: sound, the screen ordering matched the windows (2V10 screened 19 % below,
  measured 14 %).
- The controller's refusal of "W" at the key, and `mg_cycle_w` kept: supported by the evidence above.
- No ruling is unsupported.

## Boundaries (judge 7)

`git diff 52bca75..0c5065c --stat -- app/config output build` is empty; the trailer is on all three commits; the decision commit holds the options
test and `acceleration.cpp/.h` (the adopted variant) plus the document and the report; the document's table and the report's numbers agree and trace to
files. `src/cirrus` changes carry their IMPORT.md rows.

## What I ran

- Build (own worktree, `-m:8`, two passes): all six targets built.
- Under `HOLD.rp2t4` (taken 17:59:28, released 18:00:42; no timed marker, no `aero_run`/`cs_run` process): `ctest -R "test_air_multigrid|test_air_cg_graph|test_air_robin_warm|test_air_probe$|test_scene_config|test_aero_run_options"`:
  **100 % passed, 6 of 6** (38.9 s). Result lines quoted above: (a) counts as listed; (b) s: V variants ≤ 6.5e-7 (1V20 on V6b 1.12e-5), 1W10 0.332/1.0,
  2W20 1.0/1.0; (c) 15/10/15/17/13 on the plate and 58/30/58/1000 (not converged)/58 on V6b; (d) builds 7 → 8 → 9; (e) 402.44, 541.88, 506.27, 4840.87,
  8946.69 µs; `test_air_robin_warm: OK` (nine (b) lines).
- Mutations in the worktree, under the hold (taken 18:02-18:03 and 18:05, each released straight after; reverted with `git checkout`): the reinit kernel
  dropped: (a) fails (`n - base == formula`, line 99); the reinit's body emptied: all pass (finding 1); the post-smoothing not reversed: `all_ok` line 164;
  the three variants above for the contract. The settings not forwarded to the probe: no test calls it (finding 2).
- Pytest: the three files, **138 passed** (4.6 s). A run of the whole `tool/plane` directory also gave 6 failures in files outside the brief
  (`test_dryer`, `test_relax_plane`, `test_throw_glide`, …: generator reruns and committed-file checks), not attributed to this task and not checked on 52bca75.
- No timed run, nothing on C:, no permission refusal.

C/I/M = 0/0/4
