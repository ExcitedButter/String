# Task 11 report: the step limit's counters (A15); the end of the air's batch

Implementer: a fresh agent (Opus), 2026-10-24, in the main checkout on `s7-perf` (`output/s7/briefs/env.md`: CUDA 13.4, VS 2026, driver
610.88, RTX 4090). Started from **0143277** (the second shell merge; the controller's commits after it, to be17d80, are ledger-only). The
code, the tests, the IMPORT.md rows, the README, the measurements rows and this report are one commit (its hash is in the hand-back).
Hand-back: **DONE_WITH_CONCERNS** - everything ran but the timed window (the canary refused it three times) and the heavy open-sides
test (stopped: the GPU's memory is oversubscribed with the owner's desktop up); and the plan's code for the NFM tally changed the air's
bits, so the tally's place deviates from the plan (section 3, item 1).

## 1. The state in eight lines

- **A15 built** (Steps 1-5): the level-returning sampler, the tally in the RK4 stage, the NFM pass's counts, the particles' counts
  (the level mismatch and outside the fluid), the record's five fields wired into the air ledger and `step_limit_counts()` through
  `air::Air`, `AirModel` and `FacadeAir` (mirrored, layouts asserted), `StepMonitors` sums and maxima, the runner's summary line, the
  four hooks, the IMPORT.md rows; Task 10's review M-1 to M-6 and M-8 folded (section 4).
- **`test_air_advection_walls: OK`** with the plan's lines: `(d1) outside: counted 2, recount 2`; `(d2) level: counted 10, recount 10
  (edge i = 143)`; `(d3) outside: 128 samples, 128 unresolved; band at level 5: 128, 0, 0; as level 6: 128 coarser` (and 64 coarser on
  the chain that holds the initial grid); six `(d4)` lines with the counts equal to the recount (3,790,744 / 199,146 / 3,003,500 at
  step 1 ... 3,791,036 / 151,354 / 562,901 at step 6); `(d5)` 0 words differ at steps 3 and 6.
- **Step 6:** the air, couple and aero set 38 of 38; **the whole ctest set 78 of 78** (`-E test_air_open_sides -j 1`, 03:33-03:38).
- **The bits:** the coupled V4 σ_s 55 k8 scene's 3 frames **byte for byte** the start commit's runner and Task 10's runs under s7 and
  legacy (surfaces, `stats.csv`, `sheet.csv`, every non-timing ledger column; only the air ledger's NFM counters, 0 before, differ).
- **Step 7, the oracle: PASS** - `cmp` of frame 0 silent; every channel within 1.25 x the A-B floor against both references (0.94-0.96
  x against oracle_A, 0.96-1.02 x against oracle_B). **`test_air_open_sides`: not completed** (section 5).
- **Step 8:** the counts are Task 10's to the digit (357.47 syncs, 2,090.07 launches, 29.63 graph launches, 55.68 allocations a step);
  **the window `p1/t11/e4_40f` is pending** (canary 5.5-5.6 µs against the idle 7.7, -27 %, three tries); the counters' kernel cost
  measured by nsys: the NFM pass +0.20 ms a step (15.12 -> 15.31 ms, +1.3 %).
- **A15's first look** (E4's first 2 frames): s7 erases 10 particles at a level mismatch (legacy 0), removes 12 % more at walls a
  simulated second, and leaves the NFM fractions where legacy has them: 3.66 % of the samples unresolved, 18 % coarser.

## 2. What was built, step by step (the plan's Task 11, lines 6331-6623)

**Step 1, case (d) of `test_air_advection_walls`** (its header comment gains the case's text, `#include <memory>`): the plan's code but
for (d3) (section 3, item 2), a `(d5)` print line and an `fflush(stdout)` after each (d) line (an `assert` that fires otherwise loses the
buffered lines under ctest, which hid the first failure's values).

**Step 2, the sampler and the march** (`FlowMap.h`, `FlowMap.cu`). `KernelIntpVelocityAndJacobianMAC2Level`: the boolean sampler's loop,
statement for statement, returning the level that resolved the sample, -1 after the zero velocity and Jacobian; the boolean sampler is
upstream's, unchanged (section 3, item 1). `FlowMap.h` gains `StepLimitCounters`, `StepLimitTraceKind`, `kStepLimitTraceHeader`,
`NfmTally` and the inline device functions `TallySample`, `AddWarpCount` (`__reduce_add_sync` over `__activemask()`, one `atomicAdd` by
the lowest active lane, read from `%laneid`), `TraceStepLimitItem`, `TraceFace`. `RK4ForwardPositionAndF` takes `NfmTally* tally =
nullptr`; its four samples are `const int levelK = KernelIntpVelocityAndJacobianMAC2Level(...)` with the same arguments, and after its
last update `if (tally)` the four levels go into the tally. `NFMBackMarchPsiAndT` and `NFMBackMarchPsiAndTAtWalls` take the same last
parameter and pass it to every stage.

**Step 3, the NFM lambda** (`FluidEuler.h`): a copy `counters` of `mStepLimit` that the lambda captures and the chain `mNfmChain =
{nfm_start_idx, n}` before the launch; per cell `NfmTally tally` (`face_level = info.mLevel`) and `tp = counters.nfm_samples ? &tally :
nullptr`; both marches take `tp`; after the axis loop `AddWarpCount` of the three counts and, with the trace, `TraceFace`. A face that
took the semi-Lagrangian value keeps the samples its march took up to the crossing.

**Step 4, the particles** (`FMParticles.cu/.h`): the advection kernel takes `const StepLimitCounters counters` last; the block's level
mismatch adds `end_idx - begin_idx` (thread 0); per particle `level_fail = !valid_before_walls` (after the two sampling failures, before
the walls' test), counted by `AddWarpCount` outside the `if (p_idx < end_idx)` body (0 for an idle thread); the host function takes
`const StepLimitCounters* counters = nullptr` and passes a copy; `MarkParticlesOutsideFluidRegionAsInvalid` takes the same pointer and
counts `remove_flag`; `FluidEuler.h` passes `&mStepLimit` at both calls.

**Step 5, the air's side.** `StepLimitCounts` in `air_types.h` and `couple/air_model.h` (`facade_air.cu` asserts its size, every offset
and its member count, Task 10's pattern; `test_air_facade_cxx20` checks it plain and the call's signature). `AirSolver`'s constructor
points `mFluid->mStepLimit` at the record's five fields (zeroed by `ResetStepRecordKernel` since Task 5); `start_step` zeroes the trace's
slot counters when the trace is on; `read_step_record` fills the ledger's five columns and `mStepLimitCounts` (with the row's
`particles_removed_at_walls`); the destructor frees the test trace. `step_limit_counts()` on `AirSolver`, `air::Air`, `AirModel` (zeros)
and `FacadeAir`. `StepMonitors` gains `StepLimitCounts sums, max_per_step`, raised after each committed step's commit under every policy
(`add_step_limit`, one call line); `coupled_run.cu`'s `log_monitors` prints the plan's line (`t_end` the stepper's time). The four hooks:
`TraceStepLimit` (8 header words + 5 x 2^22 slots), `LastStepLimitTrace` (per-kind sums; `std::logic_error` on an overflow or with the
trace off), `CompareTalliedMarches` and `MarchTally` (test kernels along the last NFM pass's chain: `mNfmChain` over `mAccsD`,
`mTimeStepsD`). IMPORT.md: five rows (`FlowMap.h`, `FlowMap.cu`, `FMParticles.h`, `FMParticles.cu`, `FluidEuler.h`) at 0143277's line
numbers, the preamble's sentence.

**Step 6, the build and the tests**, **Step 7, the end of the batch**, **Step 8, the measurement**: section 5. **Step 9, the commit**: the
plan's file list less `air_step_record.h` (its reset of the five fields was already Task 5's) plus `src/air/robin.cu` (M-1),
`src/air/README.md` (M-6), `test/test_air_robin_device.cu` (M-2, M-3), `test/test_air_facade_device.cu` (M-8),
`test/test_air_facade_cxx20.cpp` and this report.

**The files of `src/couple` (Task 16 works there in parallel)**, each additive: `air_model.h` (the struct and one virtual with its
default), `facade_air.h` (one override), `facade_air.cu` (the static_asserts, a `from_air` overload, the forward), `aero_simulator.h`
(two members of `StepMonitors` and a comment), `aero_simulator.cu` (a helper `add_step_limit` in the anonymous namespace and one call line
after the cfl monitor in `run_step`: Task 16's device-path branch of `run_step` needs the same line), `coupled_run.cu` (`log_monitors`:
the summary line, and its parameter is no longer `const`, since `stepper()` is not). Not touched: `mock_air.cu`, `wall_ops`, `beta`,
`step_readback.h`, `src/solver/stepper.cu`; in `air_solver.cu`'s record only the reads of the five fields.

## 3. Deviations from the plan's text, each with its reason

1. **The NFM tally's place, and the boolean sampler (found by the V4 byte check, bisected).** The plan's code - the boolean sampler as
   `return ...Level(...) >= 0;` and `TallySample(tally, ...Level(...))` at each sample - built and passed every test, (d5) included, but
   the coupled V4 σ_s 55 k8 scene differed from the start commit's: identical through step 5 (the first flow-map cycle), then from the
   sixth step (phase 0 of the second cycle) J at 1e-8 relative, r_p, r_d, the shell's iterations (3,603 -> 3,585) and the sheet's centre
   in its 16th digit, under both profiles (s7 from coupled step 5, legacy from step 19). Bisected with runners of my own (the start
   commit's sources rebuilt as `aero_run_0143277.exe`, byte for byte Task 10's runs): the counters switched off at run time - the same
   difference (so it is the compiled code, not the counting); the boolean sampler restored to upstream's - the same; `RK4ForwardPositionAndF`
   restored (no tally) - byte for byte; the four levels kept in locals and tallied after the stage's last update - **byte for byte**, with
   the counts unchanged (the V4 and E4 counters equal to the plan's build's). The cause is nvcc's code for the march (its SASS's FP stream
   moves by a few instructions with any change there; the tally where each sample is taken moved it into other bits), which (d5) cannot
   see (it compares two marches of one build). Adopted: the deferred tally, and the boolean sampler left as upstream wrote it (its other
   callers compile as before). Checked further: a no-sheet stream scene through the Driver gives the start commit's air_run's 5 dumps byte
   for byte (the plain march, tally null), and the SASS of the particles' advection kernel with walls has the start commit's FP stream
   instruction for instruction (without walls the same instructions reordered; P2G's float atomics forbid a byte check with particles).
2. **(d3)'s band check runs on the box after 7 steps**, not on (d1)'s box after its second step: that box's last chain holds the initial
   grid, which has no band (step 1 refines it), so the band points' samples there resolve coarser (64 of 128 at face level 5: the
   counter is right and the plan's expectation was not); after 7 steps the chain is the grids of steps 5 and 6, both with the band, and
   the plan's assertions hold as written. The initial-grid chain's count is printed and asserted (`coarser > 0`), the hole on (d1)'s box.
3. **`AddWarpCount`'s leader lane from `%laneid`** (not `threadIdx.x & 31`): the same for the 1-D blocks of every caller, right for any.
4. **The advection kernel takes the whole `StepLimitCounters` by value** (it carries `erased_level` and the trace) instead of a pointer
   and the trace; **`TraceFace(counters, tally)`** without `info`, `l_ijk` (the recount needs the counts only).
5. **`FluidEuler::mNfmChain[2]`** (not in the plan): the last NFM pass's chain, which the two march hooks read, rather than re-deriving
   the ring's indices in the hooks.
6. **The trace's layout**: 8 header words (the kinds' slot counters), then 5 x 2^22 slots; an item whose count is 0 is not written.
7. **`log_monitors(AeroSimulator&)`** not `const` (`stepper()` has no const overload); `t_end` is `sim.stepper().time()`.
8. **Line numbers moved** since the plan: `FluidEuler.h` `:491` -> `:590`, `:628` -> `:728`, `:714-794` -> `:819-900`; `FMParticles.cu`
   `:325-346` -> `:335-356`, `:1501-1521` -> `:1509-1530`, `:1566-1568` and `:1597-1599` as written, `:1614-1637` -> `:1631-1645`.
9. **Step 7's references** are this machine's (`output/s7/baseline/oracle_A`, `oracle_B`; the brief's ruling): no oracle_C.

## 4. Folded from Task 10's review (separate, named hunks; file:line in this commit)

- **M-1** - `src/air/robin.cu:587-589` (`RobinReadoutKernel`) and `:612` (`RobinReportKernel`): `J = __dadd_rn(__dadd_rn(jx,
  -J_prev[w]), -K[w])`. The kernel's SASS is the start commit's instruction for instruction (DMUL, then two DADD: no contraction either
  way), so the bits are unchanged (V4 byte for byte); the operand order is now the code's.
- **M-2** - `src/air/air_test_hooks.h:256-262`, `air_test_hooks.cu:1017-1041` (`RecentreFlagsMatchSkipped`: the groups, members, offsets,
  flags, group count, `any_flagged` and generation as they stand against what `SetRecentreFlags` without gammas writes) and
  `test/test_air_robin_device.cu:131-152`, case **(f)**: `after the labelling equal (skipped 1); after a solve with gammas differ
  (skipped 0); after the commit equal (skipped 1)`. The stale comment: `air_test_hooks.cu:1004-1013` - `ForceRecentring(false)` now
  clears `identity_flags`, so that "the next SetRecentreGroups decides again" is true again (before, `any_flagged` stayed true until a
  solve with gammas; Ruling 3).
- **M-3** - `test/test_air_robin_device.cu:153-209`, case **(g)**: the plate scene with the CG graph, a snapshot after the ring is full,
  (e)'s deferred throw at the commit, `discard()` and the same step redone with good inputs: `tol 1e-6: 13 iterations, residual 8.94e-07;
  tol 1e-3: 8, 0.000549; 62 at 1e-2: 6 each; the 65th: AirSolver::robin_solve_device: step 7's Robin solve 65 (a step holds at most 64:
  kMaxRobinSolves)`, the slots read through `record_solves`, the step committed.
- **M-4** - `doc/aero-s7-measurements.md`, the end of Task 10's paragraph in §2.2: what the untimed stage times resolve (nothing:
  `robin_ms` 51.27 / 51.85 / 51.74 / 51.29 over Tasks 7-10 with no Robin change before Task 10; `air_ms` +0.70, `commit_ms` +0.12,
  `components_ms` +0.21, `walls_ms` +0.11) and that Task 10's window is to be read stage by stage. The numbers recomputed from the four
  counting runs.
- **M-5** - measured: `ProbeSumsKernel` 84-125 µs a probe on E4's 3,528 walls (nsys, 8 probes in two untimed runs), about 0.25 % of a
  probe step and 5 µs a step amortized: no change (the same paragraph).
- **M-6** - `src/air/README.md`: "On the device" in The Robin solve and the commit, "The device calls" in The facade, and the step
  limit's paragraph after the ledger's columns.
- **M-8** - `test/test_air_facade_device.cu:12-13` (the comment) and the three definitions (`:37`, the two helpers before `main`): `kRingSteps`, `AllFinite`, `MaxAbs` removed (the copy's comment says so).

## 5. Build, tests and the measurement

**Build.** The whole tree after touching every source of `src/air`, `src/cirrus`, `src/couple`, `app`, `test` (headers and class
layouts changed: env.md's dependency hazard), `CMAKE_CUDA_ARCHITECTURES:STRING=89`; first build 01:08-01:11 (one error of mine: a most
vexing parse in `MarchTallyKernel`), then clean; one warning of mine (an unused overload) fixed; the final tree built from touched
sources 03:19-03:25, exit 0, no warning at a line this task wrote (the `#177-D` at `FMParticles.cu:1583` and `:700`, `FlowMap.cu:110`
are upstream's). No build while `TIMED_RUN_IN_PROGRESS` stood (it never stood during my builds; `build.sh` checks it). The runners of
the bisection (`aero_run_0143277.exe`, `air_run_0143277.exe`: the start commit's sources, built by setting my 25 files back to HEAD
and restoring them from a backup, the restored diff checked equal to the saved patch) stay in `build/win-release-double/Release/`; the
variants are deleted.

**Tests** (the final build): `test_air_advection_walls` as in section 1; the Step 6 set **38 of 38** (03:26-03:30), among them
`test_air_robin_device: OK` with (f) and (g) as in section 4, `test_air_facade_device`, `test_air_facade_cxx20`, `test_couple_step_policy`;
**the whole set 78 of 78** (03:33:42-03:38:31).

**Step 7.** The oracle: this tree's air_run on `smokesphere.json` (10 frames, a dump every 10, `output/s7/p1/t11/oracle`), `cmp` of
`fluid0000.airdump` against oracle_A's silent; frame 10:

```
             u         v         w         vor       dye
floor (A-B)  1.67e-06  1.68e-06  2.22e-07  2.31e-06  0
A - run      1.60e-06  1.57e-06  2.13e-07  2.18e-06  0     0.958 / 0.935 / 0.959 / 0.944 x the floor
B - run      1.70e-06  1.67e-06  2.14e-07  2.30e-06  0     1.018 / 0.994 / 0.964 / 0.996 x the floor
VERDICT: PASS against oracle_A (and against oracle_B)
```

Both tables are in the measurements' §2.3. This machine's A and B lie in one P2G state (a within-state floor, 1.7e-6), so the criterion
is tighter than on the old machine. `test_air_open_sides` (`AERO_RUN_HEAVY=1`, 02:04-02:26): **stopped, not failed** - its air_run needs
about 22 GB of the 24 and the owner's desktop holds GPU memory (23.9 GB in use), so the driver paged it: 53-66 s a step against about 1 s,
23 steps of frame 1 in 21 minutes, about 8 hours for the 5 frames; I stopped my own process tree by PID (`taskkill /PID 31308 /T`), so
ctest reports it failed after 1,299 s. Pending a machine without the desktop's GPU memory (Ruling 1).

**Step 8.** `p1/t11/e4_2f_counts` (untimed, 19 s): syncs **357.47**, launches **2,090.07**, graph launches **29.63**, allocations
**55.68** a step from the 10th - Task 10's to the digit, the same work. `p1/t11/e4_40f`: **refused** at 03:39:28, 03:41:30, 03:43:32
(launch 5.5, 5.6, 5.6 µs against the idle 7.7: -27 %, outside the band in the other direction; `tool/aero_s7.py` unmodified, three tries
by `run3.py`, Task 10's wrapper); the time cells are "window pending"; nothing frozen (the brief: the controller freezes the runner:
`build/win-release-double/Release/aero_run.exe` of 03:24:53, SHA-256 `5c6bc96c7789896fd0164bc8cf8ebec18d5a61c14ba4c110acb2ac1b5f35ec9e`).
The counters' cost, by nsys on E4's first 2 frames (untimed, the same 78 steps, the start commit's runner against this tree's): the NFM
pass 15.12 -> 15.31 ms a step (+0.20 ms, +1.3 %; median +0.19), the advection 1.176 -> 1.163 ms, the outside marking 19.3 -> 19.5 µs, all
kernels 36.79 -> 37.11 ms a step: the plan's "≤ 0.2 ms a step" at the kernel level; the window decides. The E4 counters (the counting
run, 2 frames, 0.01 s) and their legacy-step twin (`p1/t11/e4_2f_legacy`): erased at a level 10 (1,000 a simulated second; 6 and 4 at
steps 77 and 78) against 0; outside 0 and 0; at walls 63 (6,300/s) against 56 (5,600/s); NFM samples 8.06 M a step, unresolved 3.659 %
against 3.654 %, coarser 18.06 % against 17.90 %. V4 (3 frames, no particles): unresolved 6.73 % (s7) and 6.39 % (legacy), coarser 22.4 %
and 19.2 %. All in §2.3 with the reading; §2.2's row has the counts and "window pending".

## 6. Rulings (what - why - cost if wrong)

1. Ruling: `test_air_open_sides` stopped after 21 minutes and left pending - why: with the desktop's GPU memory the run pages (60 s a
   step, about 8 hours) and would have held the GPU and the night queue all night; its result does not depend on the speed, so it is
   worth running only on a machine with 24 GB free - cost if wrong: an open-side regression of Tasks 4-11 unseen until Task 18 runs it.
2. Ruling: the NFM tally after each RK4 stage's last update, and the boolean sampler unchanged (deviation 1) - why: the plan's placement
   changed the air's bits (V4 from its sixth step) though every test passed; the deferred tally keeps the start commit's bits and the
   counts - cost if wrong: none found (the same counts on V4 and E4; (d4)'s recount; V4 byte for byte under both profiles).
3. Ruling: `ForceRecentring(false)` clears `RobinState::identity_flags` - why: Task 10's skip made the hook's "off" leave `any_flagged`
   true; clearing the flag makes the next solve run `SetRecentreFlags` and decide again, as the comment says - cost if wrong: a test that
   switches it off pays four uploads once (test-only).
4. Ruling: (d3)'s band check on the box after 7 steps (deviation 2) - why: the plan's box's chain holds the unrefined initial grid, where
   coarser samples are correct - cost if wrong: none (the plan's assertions hold as written there; the other chain's count is asserted).
5. Ruling: `mNfmChain` recorded in `FluidEuler` for the hooks - why: the hooks must march "along the chain as the NFM pass takes them";
   re-deriving it from the ring and the step counter duplicates Cirrus's index logic - cost if wrong: two ints and an IMPORT.md clause.
6. Ruling: the counters' cost measured at the kernel level by nsys against a runner of the start commit - why: the window was refused and
   untimed stage times do not resolve 0.2 ms (M-4's lesson) - cost if wrong: the window may show another step cost; its row is pending.
7. Ruling: the A15 legacy look on E4 is a 2-frame legacy-profile run (`aero_run --profile legacy`, untimed) - why: §3.3 holds the counters
   to the legacy-step run's level, and the first look needs that twin - cost if wrong: none (an extra untimed run).
8. Ruling: §2.1's sentence on A15 at Task 3's glide corrected in §2.3 (the columns nothing counted before Task 11 were zero) - why: it
   reads as a passed invariant - cost if wrong: none; the glide's A15 comparison is Task 18's.
9. Ruling: the report, the code and the measurements rows are one commit - why: the brief's Step 9 and Task 10's precedent - cost if
   wrong: the controller amends the ledger only.

## 7. The hold protocol

`HOLD.t11` only around GPU runs: 01:16:15-01:50:34 (taken, then waited for the night queue's untimed demos and oracle references,
which do not check holds, to finish; the GPU free on two looks at 01:50:12; test_air_advection_walls failed at once and the round
released), 02:00:07-02:27:53 (the Step 6 set, Step 7 with the open-sides attempt, V4, nsys), then nine short rounds for the bisection and
the no-sheet check (02:38-02:39, 02:43-02:44, 02:46-02:46, 02:47-02:48, 03:04:53-03:05:32, 03:15-03:16, 03:16-03:16, 03:17-03:17) and the
final round 03:25:58-03:38:31; each after two looks 30 s apart with no `aero_run`/`cs_run`/`air_run` process and no marker. **One slip:**
the 03:04:53 round had been waiting on another hold (`HOLD.r16`) and took the hold while my compile of `FlowMap.cu` for a variant ran
(03:04:47-03:05:16): a 6-second V4 run beside my own CPU-only compile, no timed run affected. The window and the counting run went through
`aero_s7.py run` with no hold of mine. Builds never under a timed marker. The processes I stopped were my own (the open-sides test and
its air_run, by PID); nothing under `master`, `dev`, `.worktrees/` or a committed scene changed.

## 8. Concerns

1. **The window is pending**, and with it A15's time; this run's canary was 27 % *faster* than the idle values (5.5 against 7.7 µs) at
   03:39-03:43, where B6's had been 6-35 % slower at 02:34-03:20: the idle values may want re-measuring on a quiet machine (the controller's
   call; nothing changed by me).
2. **`test_air_open_sides` has not run on this machine** (section 5): 22 GB of the GPU's 24 do not fit beside the owner's desktop.
3. **The NFM's unresolved share is large and structural**: 3.7 % of E4's samples (6.4-6.7 % on V4) resolve at no level and take a zero
   velocity, at both step sizes; where they lie is not located (the faces near the open sides and the band's edges are the candidates). It
   is the stencil's limit the spec's §5.4 asks to see; §3.3 holds it to the legacy-step run, so a structural share cancels in the gate,
   but it is a fidelity question of its own for the owner.
4. **(d5) cannot see a change of the compiled march** (it compares two marches of one build); the V4 byte check against a runner of the
   start commit did. A later change to `FlowMap.cu` should repeat that check.
5. Task 16's device-path branch of `run_step` (in `.worktrees/s7-t16`) needs the one `add_step_limit` line after its commit too, or the
   summary's sums miss its steps.
