# Task 7 review: the CG as a device-stopped graph; the recentring skipped (A4, A5, P4)

Reviewer: sonnet, 2026-10-22, on `s7-perf` (Task 7 = `a79791b` on `b10b99a`, src equal to `47dbf7b` before it). I read the brief and `env.md`, the plan's
Task 7 (lines 4661-5217) with the Global Constraints and P-R4/R7/R8/R11/R12/R13, the spec's P3, P4, A4, A5, §3.4's rows, §4.6, §11.2, the report, the
whole diff of the commit (`git diff 47dbf7b..a79791b`, read from the commit, not the tree), `task-6-review.md` and the ledger. I fixed nothing and committed
nothing.

**Spec: ✅**  **Quality: Approved**  (0 Critical, 1 Important, 6 Minor). The Important is the gate's cause, for the controller's ruling, not a defect of the code.

## 1. What I verified by running

Binaries: `build/win-release-double/Release/*.exe` of 19:13-19:16, newer than every source of the commit (the last real edit 18:57, the 19:11 touch of all
`.cu`); `git diff a79791b -- src test app` was empty when I started (19:57, before Task 8 touched the tree), so they are a79791b's.

All under my hold `r7` (19:57:58-20:04:25 and 20:06:46-20:15:45), after `tasklist` showed no `aero_run`/`cs_run`/`air_run` process on two polls 30 s apart and no
marker. Queue 2's glide (`aero_run_q2.exe`) started at 20:19:51, after my second release; I did not touch it. Each test binary was started once first (all exit 0,
no 126).

- The brief's subset, `ctest ... -R "test_air_cg_graph|test_air_arena|test_air_step_errors|test_air_robin|test_air_solver_split|test_scene_config|test_aero_run_options|test_couple_facade_smoke" --output-on-failure -j 1`:
  `100% tests passed, 0 tests failed out of 8`, `Total Test time (real) = 34.82 sec` (aero_run_options 0.31 s, air_arena 5.79, air_cg_graph 8.49, air_robin 5.16,
  air_solver_split 6.52, air_step_errors 2.65, couple_facade_smoke 5.76, scene_config 0.12).
- `test_air_cg_graph` run directly:
  ```
  (a) the plate: probe, commit: 12 solves compared, 0 mismatches
  (a) the closed box's two pockets: 6 solves compared, 0 mismatches
  (a) the closed box without a sheet (the global recentring): the loop 15 iterations, the graph 15; x bit for bit; 2 recentring solve(s)
  (b) v6b's air, 20 steps: 32 solves compared, 0 mismatches
  (b) v6b's air, 20 steps: 24 graph builds (2 instantiations, 22 updates), 32 graph solves
  RefineRegion: 232 leaf tiles -> 32768 (37449 tiles in all), the all-tiles list in place (reserved at the hash capacity)
  (c) a replay at the stale generation threw "stale graph"
  (c) after the forced refine: 2 solves compared, 0 mismatches
  (c) after the forced refine: 2 graph builds (2 instantiations, 0 updates), 2 graph solves
  (d) tolerance 0: 50 iterations of 50, not converged, both paths
  (d) NaN: the graph 1 iteration(s), residual nan
  (d) b = 0: the graph 0 iterations, converged, x = 0
  (e) A5: the recentring launched by 0 solve(s) skipped, 1 forced; x bit for bit
  (f) the arena's epoch 3 -> 5; a growth inside a capture refused
  (f) after the slot's growth: 2 solves compared, 0 mismatches
  test_air_cg_graph: OK
  ```
  `test_air_arena`: `(a) ... 5 growths (5 noted), the cache holds 301.7 MB`, `(b) 20000 random operations ... no live block twice`, `(c) 100 rounds ... equal to the CPU's`,
  `(d) ... the epoch 0 -> 4; a growth inside a capture refused`, OK. `test_air_step_errors` (e): `the discard: air robin: the datum write: wall 7 (tile 48, cell 56,
  axis 2) has no wall bit or no block on the grid`, OK.
- `p1/t7/e4_2f_counts/ledger.csv`, rows `[10:]` (68 steps): `api_launches` mean **2700.18**, `api_graph_launches` **5.72** (4 to 8), `api_syncs` **766.35**, `api_allocs`
  **75.41** (max 222, median 65), `graphs` = 1 in every row. The report's 2,700 / 5.7 / 766 / 75.41 are exact.
- `p1/t7/e4_40f/run.json`: verdict `idle`, `why []`, exit 0, 564.4 s, pinned `0xffff`, canary before 7.6 / 21.64 / 55.15, after 7.6 / 21.88 / 56.71 against the idle
  7.7 / 21.77 / 57.45 (all within 5 %). Its ledger over the 1,560 steps: `total_ms` **360.60**, shell 189.07, air 83.30, `robin_ms` 66.57, `commit_ms` 20.04
  (Task 6's 394.6 / 191.1 / 85.0 / 91.3 / 25.7). `aero_s7.py items --task 7 --run p1/t7/e4_40f --counts p1/t7/e4_2f_counts --before p1/t6/e4_40f` prints the report's row
  exactly (`360.6 | 189.1 | 83.3 | 66.6 | 20.0 | 1.6 | 766 | 2700 | 6 | 75.41 | 1.09x`). The Poisson iterations from `air_ledger.csv` (steps >= 10): `poisson_iters`
  163.0 a step = 132.7 Robin + 30.3 commit; Robin 66.69 ms / 132.7 = **503 µs**, commit 20.01 / 30.3 = 660 µs; Task 6: 91.44 / 132.5 = 690 µs, 848 µs. The report's figures are exact.
- The profile, `output/s7/prof/p1/t7_e4*` (the brief names `.../t7/`; the tool wrote `t7_e4` files beside a `t7_e4` directory), recomputed from `t7_e4.sqlite` (section 5).
- The micro-benchmark of section 5 (my own scratch programs, not in the repository), run under the same hold.
- Not re-run: the 485-file baseline (`src/scene/` changed; the report's last line `485 identical, 0 differ, 0 missing` is not in the kept logs, only the cs_run logs of 19:23 are), the
  whole 70-test set, the pytest suites. The tree under test has no change in `app/`, `src/shell` or the legacy profile's kernels, so I judge their risk low.

## 2. Spec compliance, item by item (file:line in a79791b)

| item | verdict | where |
| --- | --- | --- |
| A4 prologue: scaling, x := 0, (r, r), start verdict, recentring, z := V(r), p := z, gamma | ✅ | `GMGSolver.cu:798-809`: `LeafAbsMaxAsync`, `ScaleExponentKernel`, the scaling of r, `Fill`, `DotAsync(rhs2)`, `CgStartKernel`, recentring, `VCycle`, `Copy`, `DotAsync(gamma)`: the loop's `solveLoop` (`:530-541`) and `solvePcg` set-up in their order |
| A4 body: the loop's statements in the loop's order, the stop test where `:600-609` has it | ✅ | `:811-817`: `iterationUpdate` (`:629`, the moved statements), `DotAsync(rr)`, `CgStopKernel`, recentring, `iterationTail` (`:670`); `solvePcg` calls the same two functions (`:598`, `:612`), so the two paths cannot drift |
| the stop the loop's test negated (P-R8): `isfinite(rr) && !(rr < thr) && it < max_iters`; start `rhs2 != 0` (and `max_iters > 0`, ruling 3); thr = max(rel² rhs2, DBL_MIN) with NaN kept | ✅ | `CgStartKernel :719-729`, `CgStopKernel :731-737`; `(t < DBL_MIN) ? DBL_MIN : t` is `std::max(t, DBL_MIN)`, `rel*rel*rhs2` has no FMA to contract |
| the epilogue's residual read after the last tail; the scale back | ✅ | `:818-825`: `DotAsync(rr)`, `CgEndKernel`, the two scalings; `CgResult :741-746` gives the three returns of `solvePcg` (b = 0; a stop at rr < thr with `sqrt(rr_stop / rhs2)`; after the loop with `sqrt(rr_final / rhs2)`) with the loop's expressions |
| the record and `CgResult`; one readback a solve | ✅ | `GMGSolver.h:47-54`; `:833-838` (one `cudaMemcpyAsync`, one `cudaStreamSynchronize` on the per-thread stream; the sync's error thrown). The loop did one synchronisation per iteration |
| the conditional handle's reset at every launch | ✅ | `air_graph.cu:121` (`cudaGraphCondAssignDefault`, default 0) and `CgStartKernel` sets it in every prologue |
| the cache per variant with the generation; `cudaGraphExecUpdate` or re-instantiation | ✅ | `:788-793` the key: variant (wall blocks x none/global/per-component), grid pointer, grid generation, components pointer and generation, arena epoch, `rel`, `max_iters`, `level_iters`, `coarsest_iters`; `InstantiateOrUpdate` (Task 4's) counted: 22 updates and 2 instantiations in (b); in the profile 80 `cudaGraphExecUpdate`, 2 `cudaGraphInstantiate`, 82 captures in 78 steps (one a step, plus the four probes) |
| `CalculateNeighborTiles` once per generation | ✅ | `FluidEuler.h:431-434`, `robin.cu:667-670`, the hook `air_test_hooks.cu:918-921`; `HAGrid.h:22` (counter), `:268-269` (members), `:577` (the bump in `syncHostAndDevice`). Every writer of a tile's type or of the tables goes through the host arrays and a sync (`PoissonGrid.h:123`, `:305`; `deepCopy` syncs); no device kernel writes `mType` |
| A5: the recentring skipped when no group is flagged; a pure-Neumann grid without components keeps the global one | ✅ | `recentres()` `:546` = `components ? components->any_flagged : is_pure_neumann` at both of `solvePcg`'s places and in the graph; `components.cu:477-478`, `:586`, `:699` (`any_flagged`); (a) third case: 2 solves recentre globally and equal the loop bit for bit; (e): skipped 0 / forced 1, x equal |
| P4: nothing allocates inside a capture | ✅ | `air_arena.cu:108-137` (`reserve`: the guard throws `std::logic_error "air arena: a growth inside a captured region (slot N)"`), `:145` (`epoch`), `:147` (`release`); `solvePcgGraph :783-784` reserves slot 0 (`LeafAbsMaxTempBytes :706`) and the recentring's arrays (`ReserveRecentring components.cu:730`) before the capture and reads the epoch and the components' generation after; the only raw slot a recorder touches is 0; `Scratch().scalar(3)`, `(4)` and the record are allocated before the capture (`:776-779`, `:785-786`); a cub reduction's storage is the reducer's (reserved at the hash capacity, `HAGrid.h:625-626`); an allocation inside the capture would fail it (thread-local mode), none does |
| the stale check throws | ✅ | `air_graph.cu` `CheckGeneration` via `v.graph.launch(gen)` `:833`; in production the key compares first, so it is a tripwire; (c) and `replay_stale_for_test :841-851` pin it |
| the setting through scene, facade, model, driver with the `graphs` bit | ✅ | `scene_desc.cpp:858`, `:1283`, `scene_desc.h`, `acceleration.cpp:42`, `:58`, `:72`, `acceleration.h`; `AirSolver::set_cg_graph air_solver.cu:784`, `air::Air` `air_facade.cu`, `AirModel` (default no-op), `FacadeAir`; `aero_simulator.cu:298` and `:541`; the crosscheck wiring `air_solver.cu:288-289`. `test_scene_config` and `test_aero_run_options` carry the key (defaults, both overrides, two refusals, banner, written block re-parsed) |
| Step 6 (block replay) rightly not built | ✅ | Task 4's result (WHILE node supported) was re-run green on CUDA 13.4 (report; `doc/aero-s7-measurements.md` §2.3) |

The deviations:

- **The process-wide generation counter** (`HAGrid.h:22`, one `std::atomic` used by every grid's sync and by the component index) captures every event the plan's three
  counters did, and one more. A grid freed and another created at its address: the new grid's first sync takes a value no earlier grid held (and an unsynced grid has 0, which a
  cached graph built on a synced grid cannot hold); the key also compares the grid's pointer and generation exactly. A components array moved or a count changed: `SizeArray
  components.cu:63-67`, `SetRecentreGroups :688-699` (the four arrays it writes, by pointer and size, and the group count), `LabelComponents :477`, the hook `air_test_hooks.cu:710`;
  the other writers of the recentring's arrays do not exist (grep). A raw slot grown or released: `epoch`. The wall-block array moved: the pointer is in the key (a pointer back at an
  old address is a live array again, so it reads valid memory). `ComponentIndex` is never copied (`unique_ptr`, `air_solver.h:377`), so a copy cannot carry a generation to other arrays.
  ✅.
- `CgStartKernel` also stops at `max_iters <= 0` (the loop runs no iteration then): ✅, matches `for (i = 0; i < max_iters ...)`.
- `ReserveRecentring` before every graph solve that recentres: ✅, required by P4 (the group count alternates, section 3).
- `solve` takes the graph only with `sync_stride == 1` and not `verbose` (`:926`): ✅, every caller passes 1 and false (`FluidEuler.h:443`).
- `reserve` keeps Task 6's quarter of headroom; `iterationUpdate`/`iterationTail` public for nvcc's extended lambdas; `replay_stale_for_test` returns a bool: ✅.

## 3. The acceptance and the correctness questions

- **(a)-(f) as the plan writes them.** The plan's "N >= 15" is wrong for the plate: `step_prescribed` runs a Robin solve only when `b.n_pockets > 0`
  (`air_solver.cu:911`), the open plate box has none, so 3 steps x (3 probe solves + the commit) = 12; the report is right. The plate's Robin solves are compared in (c) and run in
  (e); the pocket scene's Robin and commit solves (the recentring variant) are compared in (a) second case (6 solves). The crosscheck compares x over every cell of every LEAF tile
  bitwise and the `SolveResult` exactly (`compareWithLoop :895-922`, `FirstLeafDifferenceKernel`), after restoring b on the leaf tiles (the V-cycle writes the other tiles' r before
  it reads them). The deterministic air tests are bitwise by their own assertions and pass (`test_air_robin` (i), `test_air_solver_split`); (b) notes the 24 builds in 20 steps.
  (c)'s refine moves the levels' tile arrays (level 5 goes from 160 to 32,768 tiles) but not the all-tiles list (Task 6's reservation), which §11.2 mode 1 names: the spec's
  sentence predates P1; the generation, the rebuild (2 instantiations) and the stale throw are what is pinned, and they are. Not a finding.
- **A replay with a stale pointer anywhere.** The kernels the graph holds read: the grid's accessor (hash tables, tile arrays: sync), `dAllTiles`, the reducer (resized in the sync),
  the wall blocks (pointer in the key), the components' arrays (generation), the arena's slot 0 (epoch), the solver's `d_tmp` scalars, `Scratch()` scalars 3 and 4 and the record (never
  moved), the grid's tables after `syncHostAndDevice` (generation). I found no array a recorder reads that none of these covers. `RefineRegion`'s case is the proof for the tile arrays.
- **The NaN path**: one iteration, `converged` false, NaN residual (d); also +-inf stops after its iteration, where the loop would run on: same documented difference. **rhs2 == 0**: no
  body pass, `CgResult` returns `{0, 0, true}`, x = 0 (d). **The Robin solve's `tol`, `max_iters`, `level_iters`, `coarsest_iters`**: all in the key (`:790-793`); in E4 one build a step
  proves the Robin and commit solves share one key (82 captures in 78 steps).
- **The recentring variant rebuilt twice a step in a pocket scene** (the report's concern 5): a cost, not a correctness matter. The group count changes between the Robin solves (grouped
  pockets) and the commit (a group per pocket); `GroupMeansKernel`'s launch width is the count, so a graph captured at the other count must be rebuilt, and it is (M-5).
- **The per-thread stream as the capture origin**: `CaptureStream()` is `cudaStreamPerThread` (`air_graph.h`), the Cirrus sources are compiled into `air` with
  `--default-stream=per-thread` (`src/air/CMakeLists.txt:57`), the small kernels take the same `s`, the record's copy and the synchronisation use `cudaStreamPerThread`. ✅.
- After a graph solve r, z, p differ from the loop's (the tail runs once more); I grepped the readers: the commit and the Robin solve copy x into z (`air_solver.cu:572`, `:713`) before
  anything reads z, the gauge rewrites its channels, nothing reads r/p/Ap after a solve. ✅ (the report's concern 8).

## 4. The folded items of Task 6's review

1. The growth log and tally: `NoteGrowth`/`Growths` `air_arena.cu:60-68`, `air_arena.h`; the sites in `air_scratch.cuh` (`GrowthWatch`, `Grow`, `AtLeast`, `Zeroed`, `AssignGrown`, `ResizeGrown`),
   the arena (`air_arena.cu:95`, `:136`), the labelling's and the recentring's arrays (`components.cu`), `walls.cu`, `wall_block.cu:10`, `robin.cu`, `boundaries.cu`, the particles
   (`FluidEuler.cu:36`, `:179`), the histogram sort (`FMParticles.cu:880`, `:930`); the hooks `HighWaterGrowths`, `HighWaterGrowthCalls`. ✅, with M-2.
2. `test_air_arena.cu` (a)-(d), passes in 5.8 s. ✅ (it covers Task 6's three properties and the new reserve/epoch/release/capture guard).
3. `test_air_step_errors` (e): the datum error then `discard()` throws the full message, `restore()` throws nothing, the run goes on. ✅ `test/test_air_step_errors.cu:108-131`.
4. One definition of the helpers: `air_scratch.cuh`; the four files' copies are `using` declarations (`walls.cu`, `components.cu`, `robin.cu`, `boundaries.cu`). ✅ (`AtLeast`/`Zeroed`
   differ by the memset, as before).
5. `snapshot.cu:20-27`: `ArenaBlock` rethrows `CudaBadAlloc`'s text as `air snapshot: cudaMalloc of the compact buffer: air arena: cudaMalloc of N bytes for ...: <CUDA error>`. ✅
6. The arena's `cudaFree`s checked: `Free :48-51` logs on stderr, does not throw (a destructor path), leaves the sticky error for the next check. ✅

## 5. The gate (§4.6: the Poisson iteration's GPU-busy fraction >= 0.85)

**Judgement in one line: the measurement is sound and the gate is missed at 0.81; the cause the report and the ledger give ("the conditional node relaunching its body on this
driver under WDDM", so a phase-2 matter) is not established and my counter-measurement says it is not an intrinsic cost of a WHILE node here, so the ruling that no phase-1 remedy
is in hand should be reopened for one cheap experiment before phase 2.**

**Is the measurement sound? Yes.** From `t7_e4.sqlite` I recomputed, over the 4,602 iterations between two consecutive `CgStopKernel`s (<= 600 µs apart): median period **501.2 µs**,
median kernel time **405.3 µs** (73 kernels), busy fraction **0.809**; the largest gap of each iteration is **92.4 µs** (median), always between the same two kernels (the
`p := z + beta p` update and the next iteration's first kernel, the operator with the wall blocks); every other gap is 0.05-0.1 µs. The untraced window gives 503 µs a Robin
iteration (section 1), so the 501 µs under nsys is not nsys's doing. The 266 of 440 solves whose body kernels CUPTI did not record (174 do hold them) take as long as the others: median
CgStart-to-CgEnd span 13.20 ms (untraced) against 13.43 ms (traced, 26 iterations), so they are idle in the tool's count and busy in fact; the tool's `solve` line (0.336 in
`t7_e4_report.json`, 350 instances; the report and the doc say 0.341) is therefore understated, as the report says. The right fraction is the iterations' 0.81.

**Is the cause right? Not shown.** Three observations from the same trace and one measurement of mine:

1. The gap is at every *launch of the body graph*: prologue to first body kernel **100.5 µs** (median over the traced solves), body to body **92.4 µs**; the exit of the loop into the
   epilogue has **no** gap (the largest gap between the last stop and the end of the solve is 3.2 µs). So the cost is attached to starting the body, not to evaluating the condition.
2. I built the same shape in a stand-alone program (scratchpad, not in the repository: `C:\Users\bird_\AppData\Local\Temp\claude\d--Github-aero-solver\c1466563-ecaf-43c1-aa25-8fd328474b09\scratchpad\while_gap\while_gap.cu`
   and `while_gap4.cu`, nvcc 13.4, sm_89, driver 610.88, the idle GPU under my hold): a WHILE node (captured as `air::WhileGraph` does, `cudaGraphCondAssignDefault`, a start kernel in
   the prologue, a one-thread stop kernel with `cudaGraphSetConditional`) whose body is 73 spin kernels of 5.5 µs (256 x 128 threads), 50 to 100 iterations a launch, against the same
   73 x N kernels in a flat graph. Time a logical iteration, µs:

   | body | flat graph | WHILE |
   | --- | --- | --- |
   | 73 kernels, stop last | 440.7 | 437.4 (1 iteration a pass), 436.3 (2), 435.8 (4) |
   | the same with an IF node guarding a second iteration in the pass | 440.7 | 438.4 |
   | stop kernel in the middle of the body | 438.3 | 436.9 |
   | 3 KB of kernel parameters a node | 439.7 | 437.2 |
   | 3 cub reductions in the body | 431.4 | 431.4 |
   | 16 distinct kernel functions | 474.7 (the first launches of that run, clocks ramping; 438-440 in every other case) | 438.3 |
   | memory-heavy (two thirds of the kernels write a 48 MB working set, spin 3 µs) | 205.8 | 203.1 |
   | on `cudaStreamPerThread` (compiled `--default-stream per-thread`) | 430.1 | 430.2 |
   | the executable after `cudaGraphExecUpdate`, after `cudaGraphUpload`, or re-instantiated | | within 1.5 µs of the first instantiation |

   The WHILE iteration boundary costs nothing measurable (within 1 % of the flat graph, usually below it) in any of these; the host's `cudaGraphLaunch` call is 71 µs (the profile's: 177 µs
   for the whole solve graph). The 92 µs is something about the real body, not a property of conditional nodes on this driver or of WDDM in general.
3. Not isolated what: the real body's kernels are plain launches (launch type 0, no cooperative, no printf, no memcpy/memset in the window), carve-outs from 8 KB to 100 KB, about a dozen distinct
   kernels. A bisect is cheap and the repository has the vehicle: `test_air_graph_feasibility` case (g) already runs three real CG iterations as a WHILE body (60 nodes); profiling it
   (`nsys profile ... --cuda-graph-trace=node`) says at once whether the 90 µs reproduces outside the solve; then drop kernel families from that body (the V-cycle's smoother, the
   cub reductions, the `LaunchVoxels` pair) until it vanishes; and run the same iteration as a flat `SequenceGraph` launched back to back from the host (Step 6's shape) to see whether the
   gap is a per-graph-launch cost of this body.

**The ledger's "cost if wrong" understates it.** 92.4 µs x 163.0 iterations a step (132.7 Robin + 30.3 commit) = **15.1 ms a step: 4.2 % of the 360.6 ms step and 17 % of the 86.7 ms of
Robin and commit time**, not "3-4 % of the Robin time" (which would be about 2.5 ms). Reaching 0.85 needs the gap at or below 72 µs; removing the gap would take the iteration to about 410 µs.

**Is there a phase-1 remedy that keeps x bitwise?** The ledger's reason against it ("two iterations a body pass would run one past the stop") holds for an unguarded unrolling only. A
second iteration guarded by an IF node (the report's own suggestion, section "What would close it") does not run past the stop by construction: the first iteration's stop kernel sets
the IF's condition and the loop's, the second runs only if the first did not stop, so x and the iteration count are the loop's; the plan's `stop_k`/`stop2_k` machinery needs about
twenty lines beside `WhileGraph` (my `while_gap.cu` has it: `stop1_k`, `stop2_k`, a nested `cudaGraphAddNode` of type IF in a body capture, and the WHILE of (iteration; IF(iteration))
runs correctly, counter 100, 438 µs an iteration). What it would buy depends on the unexplained cause: if the 92 µs is paid per launch of this body graph, halving the body launches halves
it (0.81 to 0.90 on the iterations alone); if it is paid per child-graph launch, the IF node pays it too and nothing is gained. Both are one experiment. Measured and missed is the right
status for the gate today (§2.4 makes it a measurement; the plan allows "the measured value and its reason"); "phase 2's" is premature.

## 6. Boundaries and quality

- No header mix: `GMGSolver.h` (Cirrus, C++17) includes `air_crosscheck.h` and `air_graph.h` (the standard library and the CUDA runtime only); `air_scratch.cuh` is included by two
  Cirrus `.cu` files and includes thrust and `air_arena.h` only; `air_model.h`, `facade_air.*`, `scene/*` include no Cirrus header; `test_air_cg_graph.cu` and `test_air_arena.cu` are C++17.
- `src/cirrus/IMPORT.md`: a row for each of the seven Cirrus files touched (`HAGrid.h`, `FluidEuler.h`, `GMGSolver.h`, `GMGSolver.cu`, `FluidEuler.cu`, `FMParticles.cu`), the preamble
  names Task 7 and `b10b99a` (the commit it started from, src equal to 47dbf7b); I checked every anchor against `git show 47dbf7b:<file>`: `HAGrid.h :11/:13/:250/:557`,
  `FluidEuler.h :431`, `GMGSolver.h :3/:28/:36/:48/:63/:78/:89`, `GMGSolver.cu :4/:6/:518-538/:539/:565/:630/:583-617/:632-662/:676`, `FluidEuler.cu :2/:34/:177`,
  `FMParticles.cu :11/:879/:929` all land on the lines named.
- No committed scene or parameter changed (nothing under `app/config` or `asset`); nothing under `output/`, `build/` in the commit; the trailer is `env.md`'s; `git add` by name (39 files).
- The deviations are each stated with a ruling; the one the plan did not anticipate (the Smart App Control slip of four test binaries at once, 15 s, on its own hold) is harmless.
- Style: matches the neighbours; the duplication left (P-R11's `solveLoop` vs the graph) is intended.

## 7. Findings

1. **Important (for the controller's ruling on the gate, not a defect of the code): the gate's cause is asserted, not shown, and the ruling built on it understates the cost.**
   `doc/aero-s7-measurements.md` §2.6 (the new paragraph), `handoff/s7/task-7-report.md` concern 1 and the ledger's 20:00 entry say the ~92 µs is "the conditional node launching
   its body graph again" on this driver under WDDM and that it is "the device's, not the trace's". The second half is right (section 5). The first is contradicted by a
   synthetic WHILE body of the same size on the same machine (no boundary cost in any variant I tried) and the real trace places the cost at the *launch* of the body (also
   prologue to body, 100.5 µs) and not at the exit; the ledger's "cost if wrong: 3-4 % of the Robin time" is 15 ms a step (4.2 % of the step, 17 % of Robin plus commit). Fix: reword §2.6
   to "measured; cause not isolated", and spend one short experiment (section 5, observation 3: profile `test_air_graph_feasibility` (g); drop kernel families; a flat sequence
   launched back to back; an IF-guarded two-iteration body) before the gate is handed to phase 2. An IF-guarded second iteration keeps x and the iteration count bitwise by construction.
2. **Minor: the growth tally's "every site" is a claim with one test.** `test_air_arena` (a) asserts the arena's five growths are noted; no test asserts that a labelling, wall-build, Robin,
   particle or histogram-sort growth is (`air_scratch.cuh` `GrowthWatch`, `components.cu`, `walls.cu`, `FMParticles.cu:880`, `:930`, `FluidEuler.cu:36`, `:179`). The report says so and
   defers to Task 8's `api_allocs` against `HighWaterGrowthCalls()`; make that assertion name any site that allocates and is not in the tally (candidates not checked by me: `mAccsD`,
   `mTimeStepsD` in `FluidEuler.h:104-105`, assigned each advection).
3. **Minor: A5's skip drops a tripwire.** With `any_flagged` false `RecentrePerComponent` is no longer reached, so its `&grid != index.grid` check (`components.cu` `ComponentChannelSums`) no
   longer fires for a solver holding a stale `components` pointer; the graph variant without recentring never looks at `components` either. One line in `recentres()` or
   `solvePcgGraph` (`components->grid == &grid`) keeps it. No such call exists today.
4. **Minor: `CgRecord::go` is written by two kernels and read by nothing** (`GMGSolver.h:47-50`, `GMGSolver.cu:719-737`): the plan kept it for Step 6's host reader, which is not
   built. Drop it, or keep it with a comment saying the host does not read it.
5. **Minor: the recentring variant rebuilds twice a step in a pocket scene** (cost only, ~0.27 ms a rebuild under nsys, measured by the report; the E4 scene, whose one component is open,
   rebuilds once). Removing it needs the group means' launch independent of the group count (a grid-stride loop over `n_groups` read from a device word); not worth doing before pockets are
   in a measured scene. State in §2.3 that it is accepted.
6. **Minor: the profile command of the plan fails as written** (`aero_s7.py profile --tag p1/t7` raises `FileNotFoundError ... prof\p1\t7_e4_nsys.log`: the tool creates `output/s7/prof` but not
   `prof/p1`); the implementer made the directory by hand. A `mkdir(parents=True)` in the tool (Task 0's) saves Task 8 and Task 19 the same stop. The brief and the measurements name
   `output/s7/prof/p1/t7/`; the files are `output/s7/prof/p1/t7_e4*`.
7. **Minor: the numeric nit of the tool's `solve` line**: 0.336 in `t7_e4_report.json` (350 `solve` instances), 0.341 in the report and the document. It does not change the argument.

## 8. The implementer's concerns, weighed

1. The gate 0.81: finding 1 and section 5.
2. nsys/CUPTI dropping WHILE bodies' kernels (266 of 440): confirmed (174 of 440 have them). Every range holding a graph solve is understated until Task 19's trace report counts from the
   recorded iterations (or from a `--cuda-graph-trace=graph` span). Right place; add it to Task 19's brief.
3. `aero_s7.py profile --tag p1/t7`: finding 6.
4. Stale shell test objects after a `SceneDesc` layout change: environment (env.md hazard 2); the full touch fixed it; the tests I ran are the rebuilt ones.
5. The recentring variant rebuilt twice: finding 5.
6. The three empty files created by a `touch` glob: harmless, removed, not in the commit.
7. The tally covers Task 6's sites and the helpers': finding 2.
8. r, z, p after a graph solve: section 3.
9. Smart App Control on `test_air_folded`: environment.

C/I/M = 0/1/6
