# Final whole-branch review, src/air and src/cirrus (31eaf9e..3d540df)

Reader: read-only (git diff / git show / file reads). 44 files, +6,265 -667. Read: every added or changed file in src/air and src/cirrus
(air_solver.cu/.h, robin.cu/.h, components.cu/.h, walls.cu/.h, air_arena, air_graph, air_scratch, air_stage_events, air_tile_pool,
air_nvtx, air_step_record, air_types, air_ledger, air_facade, boundaries, snapshot, wall_block, GMGSolver, HAGrid, FluidEuler, FMParticles,
FlowMap, PoissonGrid, Common.h, CMakeLists, README, IMPORT.md) and air_test_hooks.h/.cu. Nothing run, built or started.

Counts: Critical 0, Important 2, Minor 14 (numbered below; items marked "unconfirmed" could not be shown from the diff alone).

## Findings

1. **Important (unconfirmed) - `AddWarpCount` feeds `__activemask()` to `__reduce_add_sync`.**
   `src/cirrus/src/FlowMap.h:55-65`; call sites `src/cirrus/src/FMParticles.cu:360`, `:1646`, `src/cirrus/src/FluidEuler.h:917-919`.
   `__reduce_add_sync(mask, v)` needs every lane named in `mask` to execute it with the same mask. `__activemask()` is the set of lanes
   executing the instruction at that moment; under independent thread scheduling it is not guaranteed to be the whole reconverged set
   (NVIDIA's guidance: do not use it as the mask of a `*_sync` call). The three sites sit after data-dependent branches
   (`if (info.empty()) ... else ...` in the marking lambda; the per-axis `if (tile(next_uw...) < 1-1e-3)` march loops in the NFM lambda, whose
   trip counts differ per lane). If two lanes of one warp compute different masks the result is undefined (a wrong or doubled count, in the
   worst case a hang). Evidence it works today: Task 11's trace recount equals the counters (`test_air_advection_walls` (d)) and V4 is
   byte-identical; that is evidence for the compiled code on this GPU, not for the construct. The counters are monitor columns (A15), so the
   damage is a wrong ledger column, unless the step limit is gated on them. Fix: `__syncwarp()` before `__activemask()` is not enough either;
   either take the mask as `__ballot_sync(0xFFFFFFFF, true)` at a point every lane of the warp reaches (the loop `iter` in
   OptimizedAdvect... does reach it for all 128 lanes; the marking lambda does not, because LaunchIndexFunc's idle lanes return), or use
   `cg::coalesced_threads()` / `cg::reduce`, or drop the warp reduction and `atomicAdd` per nonzero lane (these counters are rare events).

2. **Important - the tile pool's eager reservation has no ceiling and is sized from the first grid only.**
   `src/cirrus/src/FluidEuler.h:345` `mTilePool->reserve(4 * ringCapacity() * numTotalTiles())` (comment `:~330-340` quotes 0.4 MB per first-grid
   tile: 461 MB on v6b, 502 MB on E4, "6 GB for a first grid of 15,000 tiles"). A scene whose first grid is large reserves 12x that in one
   `cudaMalloc` at `init` before the first step, with no fallback to a smaller slab: it throws `CudaBadAlloc` (`air_tile_pool.h:grow`) and the
   run does not start, where upstream (a `cudaMalloc` per tile) would have run. Not wrong for the committed scenes. Fix: cap the reserve at a
   fraction of `cudaMemGetInfo` free memory (reserve what fits, let `acquire` grow the rest), or log the figure at init at Info level.

3. **Minor - constructor leaks the step record on a throw.** `src/air/air_solver.cu:361-362` allocate `mRecordDevice` / `mRecordHost`, `:379`
   `CheckSolids(...)` (which throws `std::runtime_error` when a solid's balance fails) and `:358`-`:376` (`set_sheet` is before; the second
   `cudaMallocHost` failure) can throw afterwards. A throwing constructor does not run `~AirSolver`, and the members are raw pointers, so both
   blocks (and `mCommitStage`, `mStepLimit.trace` are not yet set, fine) leak. The comment at `:~358` says the record is made "after the scene's
   checks, which may throw", but `CheckSolids` is after it. Fix: hold them in `unique_ptr` with `cudaFree`/`cudaFreeHost` deleters, or move the
   allocation below `CheckSolids`.

4. **Minor - `ClearErrorWord` clears the step-wide nu word, not only this solve's.** `src/air/air_solver.cu:812` (host `robin_solve`) ->
   `robin.cu:1092`: after this call's own nu failure it resets `error[kErrNuCheck]` to none. If an earlier `robin_solve_device` in the same step
   had already put its (deferred) nu failure in that word, that earlier failure is erased and the step's end does not throw it. Only a step
   mixing the host and device Robin calls is affected (the coupled driver uses the device calls only, air_run the host ones); the host call
   still throws its own. Fix: restore `error[kErrNuCheck]` to the value held before this solve (a one-thread kernel saving it in the sweep
   words), or document the no-mix rule at `robin_solve`.

5. **Minor - an interval left open when `robin_solve` throws.** `src/air/air_solver.cu:~808-820`: `mIntervals->close(interval)` is skipped on the
   nu throw (and on any `Check` throw above it). The step is failing anyway and `mIntervals->clear()` runs at the next `start_step`, so the effect
   is a missing `robin_ms` on a row that is never written. Fix: an RAII closer (as `OnFailure`). No test.

6. **Minor - `IntervalEvents` holds 64 intervals, `kMaxRobinSolves` is 64.** `src/air/air_stage_events.h:59`, `src/air/air_step_record.h` (64).
   A step with k Robin solves opens k + 6 or more intervals (walls, components, gauge-wall, probe, commit, gauge-cell); at k > 58 the pool is
   used up, `OpenInterval` logs once per process (`air_solver.cu:~80`) and the ledger's `robin_ms`/`commit_ms` miss the tail. Every committed scene
   has k <= 17, so only the documented extreme is affected. Fix: capacity `kMaxRobinSolves + 16`. No test for the exhaustion path.

7. **Minor - no capture guard on the thrust-temporary path of the arena.** `src/air/air_arena.cu:~100` `DeviceArena::allocate` calls `cudaMalloc` and
   `cudaFree` (the size-class release) with no `cudaStreamIsCapturing` check, where `reserve` (the raw slots) refuses a growth inside a capture.
   Today no recorder of a captured graph uses `ArenaPolicy()` (the recorders use `LeafAbsMaxAsync` slot 0, the kept `ComponentIndex` arrays and
   Cirrus's own kernels), so nothing is wrong. A later thrust call with `par_nosync(Arena())` inside a recorder that missed the cache would
   embed a block address that returns to the free list. Fix: the same check at the top of the growth branch of `allocate`.

8. **Minor - unchecked CUDA return values on the new asynchronous paths.** `HAGrid.h` `flagScratch` (`cudaMemsetAsync`) and `flagsToHost`
   (`cudaMemcpyAsync`, `cudaStreamSynchronize`), `GMGSolver.cu:~490` `LeafAbsMaxAsync` (`cudaMemsetAsync`), `GMGSolver.cu` `solvePcgGraph` (`cudaMemcpyAsync`),
   `PoissonGrid.cu` `MakeTiles` (`cudaMemcpyAsync`, `cudaEventRecord`), `air_stage_events.h` (`cudaEventCreate`/`Record` in every method),
   `ScratchStore` (`cudaMemset`). A failure shows at the next checked call (`CheckCudaError`, a later `Check`), with the wrong name. Not a defect
   while CUDA is healthy. Fix: wrap with the file's own check helper where one exists (`CheckCudaError`).

9. **Minor - the "CalculateNeighborTiles once per generation" block is copied six times.** `FluidEuler.h` `projectSolve` and `projectSolveAsync`,
   `robin.cu` `SolveWallsClosed` and `SolveWallsClosedAsync`, `air_test_hooks.cu` `SolveCg` and `CgSolvePeriod` (each `if (grid.mNeighborGeneration
   != grid.mGeneration) { CalculateNeighborTiles(grid); grid.mNeighborGeneration = grid.mGeneration; }`). One missed copy is a stale-neighbour
   bug. Fix: `HADeviceGrid::ensureNeighbors()` (or a free function in PoissonGrid.h) called from all six.

10. **Minor - dead code.** `AirSolver::last_dt_cfl()` / `mLastDtCfl` (`air_solver.cu:1148`, `:723`; no caller anywhere in src/test/app);
    `air::HighWaterGrowths()` / `HighWaterGrowthCalls()` (`air_test_hooks.cu:1186-1187`, `.h`; no test uses them, `test_air_growth_tally` reads
    `Growths()` through other hooks); `HADeviceGrid::maxHashEntries()` (`HAGrid.h:340`, superseded by `totalHashEntries()`); `AirSolver::layer_top_z()`
    (`air_solver.cu:415`) is `floor_z()`'s last line, the facade's `floor_z()` calls it, so `AirSolver::floor_z()` and `layer_top_z()` share a body.
    Fix: delete the first three; make `floor_z` call `layer_top_z`.

11. **Minor - stale comments and counts** (none changes behaviour):
    - `src/air/air_crosscheck.h:5-6` says the flags are set by a later task's hook, "none exists yet" (`air::SetCrosscheck`); the tests set
      `solver.crosscheck().flags` directly (`AirSolver::crosscheck()`).
    - `src/air/air_arena.h:~54` lists "3 the labelling's sort" as a raw slot; the labelling sorts with `ArenaPolicy()` and `raw(` is called
      with slots 0, 1, 2, 4 (and the test's 7) only (grep).
    - `src/air/air_graph.h:14-16` "On Step 5's branch (the per-thread stream not capturable) a blocking stream of the air's own, created once":
      `CaptureStream()` is `cudaStreamPerThread` unconditionally; the branch was not taken.
    - `src/air/air_solver.h:341-343` (`read_step_record`) says the first error is thrown "as std::logic_error"; `kErrLabellingCap` throws
      `std::runtime_error` (`air_solver.cu:113`) and `kErrRobinInput` throws `std::invalid_argument`.
    - `src/air/air_solver.cu:~358` "after the scene's checks, which may throw" (see 3).
    - `src/cirrus/IMPORT.md:115` still says `dFlagScratch` is "sized once at the largest level's hash"; row `:129` corrects it ("was
      `maxHashEntries()`"). Historic rows are by task, but a reader of `:115` alone is misled.
    - `src/air/README.md:802`: Task 11's review finding 5 (say the tally-after-update placement as a consequence, not "as the plan wrote it") is
      unchanged in the final tree.

12. **Minor - process-wide `static` device and pinned buffers in `ReseedParticles` and `MakeTiles`.** `FluidEuler.cu:~318` (`static
    thrust::device_vector<int> sel, sel_counts; static SeedReadback rb`), `PoissonGrid.cu` `MakeTiles` (`static h_jobs/d_jobs/cap/copied`),
    `air_arena.cu` (`Cache`, `ScratchStore`). Shared by every `AirSolver`/`FluidEuler` in the process (one host thread, as documented), never
    freed before exit; the `thrust::device_vector` statics are destroyed at static-destruction time, after the CUDA context may be gone. The same
    pattern existed for `cell_particle_num_d` upstream, so no new class of failure; a second solver in one process shares `rb.window` and the
    pinned selection, which only costs one regrow.

13. **Minor - the record handoff cannot be size-checked.** `AirSolver::finish_step(const void*)` and `record_solves(const void*, ...)`
    (`air_solver.cu:~764`, `:~1274`) `memcpy` `sizeof(StepRecord)` from a pointer with no length argument; the guard is the doc comment and the
    couple side's `static_assert`s. A stale mirror in `src/couple/air_model.h` would read past the driver's buffer. Fix: add `size_t bytes` and
    compare with `step_record_bytes()`.

14. **Minor - labelling with an invalid topology now runs the passes before the error is thrown.** `components.cu` `LabelComponents`: the link
    errors used to throw before the passes; now `LinksKernel` writes the step record's word and the `InitKeys`/pass kernels run on a `links` array
    that may be incomplete for the offending tile, with the throw at the step's end. Unconfirmed whether a bad tile can drive an out-of-range
    neighbour index in `LabelPass` (the links kernel presumably leaves -1 there, and `ThrowStepError` reports the smallest serial); I read no
    out-of-bounds path, but the kernels were not read in this diff. Fix (if the links carry a sentinel the pass kernel does not test): a one-line
    check in `LabelPass`, or note the invariant at `LinksKernel`.

15. **Minor - test gaps (symbol or path, grep over test/).** (a) `ForceRecentring(on=false)` (and its new `identity_flags = false` branch,
    `air_test_hooks.cu:1004`): no caller passes false (Task 11 review finding 4, still open). (b) `IntervalEvents` pool exhaustion / `OpenInterval`'s
    one-time warning. (c) `robin_solve`'s nu-throw state (open interval, cleared word; item 4, 5). (d) `commit_device`'s staging growth
    (`mCommitStageCap`). (e) `TilePool::hold_log/release_log` with more than one growth. (f) `finish_step(nullptr)`. (g) the arena `allocate`
    inside a capture (item 7). Everything else I looked for has a test (labelling cap, legacy labelling, dirty upload vs full, MakeTiles vs childTile,
    step-record errors and the late read at discard, 65th Robin solve, CG graph vs loop, stale graph, growth tally).

16. **Minor - the sorted sums in `ProbeSumsKernel` are serial per sum** (`robin.cu:~1119`, `<<<1,4>>>`, 3,528 dependent adds a thread). The order is the
    contract (bit for bit with the host), measured at 84-125 microseconds a probe (Task 10 review M-5), so this is not a defect, only the place to
    look if the probe stage grows with the wall count.

## What I checked and found sound (so the list above is not read as the whole)

- Graph-capture invariants: the recorders in `GMGSolver::solvePcgGraphAsync` allocate nothing inside the capture (slot 0 reserved by
  `LeafAbsMaxTempBytes` first, `ReserveRecentring` first, `Scratch()` scalars created first, `rec_d` created before the build); `DeviceArena::reserve`
  refuses a growth in a capture; every array a graph holds moves a generation (grid `mGeneration` per sync, `components->generation` per labelling /
  `SizeArray` / `SetRecentreGroups`, arena `epoch`), and the variant cache compares the grid, the generations, `wall_blocks`, `components`, `rel`,
  `max_iters`, `level_iters`, `coarsest_iters` exactly. `WhileGraph::build` keeps the previous generation on a throw and destroys a partial graph.
  The labelling graph's key (`LabelGraphKey`) holds every pointer its kernels capture plus `n_leaf` and `cap`.
- Per-thread default stream: `--default-stream=per-thread` is on the `air` target only (`CMakeLists.txt:57`), which holds all Cirrus sources and
  every air `.cu` except `air_facade.cu` (target `air_facade`, no CUDA calls of its own beyond forwarding). Explicit `cudaStreamPerThread` is used
  in the headers that other targets include (HAGrid.h, air_scratch.cuh, air_stage_events.h), so an include from a legacy-stream TU is still
  ordered (the per-thread stream is blocking against the legacy one).
- `RefineLeafsOneStep` / `CoarsenStep` reordering (A8): level i's kernels read and write only level i's tiles and read level i+1's ghost flags set
  before them; the host loops write only host tables until `MakeTiles` and the sync; parents are final when `MakeTiles` reads them. `MakeTiles`
  zero-fills then copies the same fields `childTile` copies; the crosscheck compares against a zero-filled reference with `childTile`'s fields.
- `gatherLevel`'s merge: slots ascending, dirty ascending and unique; correct for a slot emptied, filled, or swapped by `removeTileHost` (both slots
  marked). The only two host writes of `mType` outside the setters (`PoissonGrid.h:158`, `:352`) call `markDirty`.
- `SeedReadback` / `ReadSeedCells` window logic: `read(first)`, regrow only above `cap`, second `read(n)`; indices and counts copy `m + 1` and `m` ints
  from arrays of `n_cells + 1` and `n_cells`.
- Pinned staging hazards: `input_stage`, `output_stage`, `words_stage` are each followed by a stream synchronisation before the next write
  (`robin_solve`, `warm_start_J`, `probe`); `gauge_stage`, `walls_stage`, `comp_stage` are rewritten only after the wall build's synchronisation of the
  next step; `PinnedBuffer::reserve` frees with `cudaFreeHost` (synchronising). `mCommitStage` likewise.
- Ledger: `AIR_LEDGER_COLUMNS` has 51 `X(` rows and README says 51; `LedgerWriter` writes whole lines, header only for an empty file.

## 2. The hand-resolved merges (`git show --cc`, src/air and src/cirrus)

- **3286260** (s7-merge4 into s7-perf; 35 lines): three conflicted hunks, all kept both sides. `air_facade.h`: `step_limit_counts()` (Task 11) and
  `commit_device`/`finish_step` (Task 16) both present, once each. `air_solver.cu` destructor: the `mStepLimit.trace` `cudaFree` and the
  `mCommitStage` `cudaFreeHost` both present (final tree `:383-388`). `air_test_hooks.cu`: the adapt-pool hooks (`SetNextTilePoolCapacity`,
  `TilePoolGrowths`, `TilePoolAccount`, `ReleaseLabellingAndWallBuildScratch`) and the Task 7b gap-bench hooks both present, no duplicate definitions
  (grep: one each). No dropped branch, lost include or duplicated statement.
- **f01b348** (s7-cg into s7-perf; 396 lines): `air_test_hooks.cu` (the Task 7b bench hooks beside the Task 8 pool hooks) and `IMPORT.md` (the Task 7b rows
  `GMGSolver.h` `int it, go;` -> `int it;`, `checkComponentsGrid`, beside the Task 8 rows). Both sides kept in the final tree: `CgRecord` has no `go`,
  `checkComponentsGrid` is declared in GMGSolver.h and defined and called in GMGSolver.cu. One difference from the merged text: the merge result of
  `SolveWithOtherGridsComponentsThrows` restored the solver's members only on the non-throwing path; the final tree has the `put_back` lambda on every
  exit (the Task 7b review's Minor 4), so a later fix, not a merge loss.
- **e3ee552, 0f65a1e, 47dbf7b**: `git show --cc -- src/air src/cirrus` is empty for each (no conflicted hunk in my area; their hand resolutions are in
  the shell/couple files, outside this reader's scope).

## 3. IMPORT.md spot-check

Every Cirrus file in the diff has at least one row naming S7 and an item: Common.h (`:114`, P6), FMParticles.cu (5 S7 rows: A3, A8, A9?-adjacent A15),
FMParticles.h (`:122`, A3; `:134`, `:147`), FlowMap.cu/.h (`:145-146`, A15), FluidEuler.cu (`:137`, `:143`, A9, P1), FluidEuler.h (8 S7 rows), GMGSolver.cu/.h
(A3, A4, A5, Task 7b), HAGrid.h (`:115`, `:123`, `:129`, `:139`, `:144`: A3, P4, A6, A7, Task 8/9 reviews), PoissonGrid.cu/.h (A3, A7, A8, CUDA 13). Six rows
checked against the diff:
1. `:114` Common.h (`DebugLogOn` after `Info(const std::string&)`, `<cstdlib>`, `<utility>`): matches.
2. `:112` PoissonGrid.h (`#include <thrust/tuple.h>` after `<cfloat>`): matches the one-line diff.
3. `:122` FMParticles.h (`<thrust/type_traits/is_trivially_relocatable.h>`, `THRUST_PROCLAIM_TRIVIALLY_RELOCATABLE(Particle)`): matches.
4. `:146` FlowMap.cu (`KernelIntpVelocityAndJacobianMAC2Level` copy of the loop; four `levelK`; the tally after the last `F` update; `tally` through the
   two NFM marches): matches the diff, including "tallied after the step's arithmetic".
5. `:143` FluidEuler.cu (`window` in `SeedReadback`, first copy `min(window, cap, n_cells)`, regrow only above `cap`, next window): matches `ReadSeedCells`.
6. `:123` / `:129` HAGrid.h (`NextGridGeneration`, `mGeneration`, `mNeighborGeneration`; pool, dirty record, `gatherLevel`, `uploadDirty`, `checkDeviceTables`,
   `deepCopy` D2D copy, `removeTileHost` marking both slots of a swap): matches.
Defects in the record: `:115` says `dFlagScratch` is sized at the largest level's hash, superseded by `:129` (see item 11); otherwise no row missing and none
that describes something the diff does not do. `PoissonGrid.h` and `HAGrid.h` have no row for the `flagScratch` memset-before-use contract beyond `:115`.

## 4. Five "addressed" claims, confirmed in the final tree

1. Task 5 re-review N1 (the late read's message needs the walls before `drop_step` clears them): `air_solver.cu` `restore_snapshot` computes
   `late = step_record_error()` before `drop_step()` and rethrows last; the comment cites N1. (The re-review recorded N1 as new, not as addressed; the fix
   is in the tree.)
2. Task 10 review M-1 (`J = jx - J_prev - K` unfused only by the compiler's choice), marked addressed in Task 11's review: `robin.cu` `RobinReadoutKernel`
   and `RobinReportKernel` both use `__dadd_rn(__dadd_rn(jx, -J_prev[w]), -K[w])`.
3. Task 10 review M-8 (three unused verbatim copies in `test_air_facade_device.cu`): `kRingSteps`, `AllFinite`, `MaxAbs` appear only in the explanatory
   comment at `:13`; no definitions.
4. Task 10 review M-3 (the redo after the deferred throw, two tolerances, the 65th solve): `test_air_robin_device.cu:153-209` (g) asserts the
   "Robin solve 65 (a step holds at most 64: kMaxRobinSolves)" message.
5. Task 9 review M-3 (the labelling's fifth state word, `done`, removed): `components.cu` `loop_state` is 4 words (`ResizeGrown(index.loop_state, 4, ...)`,
   `LabelStartKernel` clears `[0..3]`, `LabelStopKernel` / `LabelResultKernel` read `[0..3]`); `components.h` comment says four.
Also seen: Task 9 M-5 (`use_graph` host-loop labelling with the cap and record words), Task 8 M-4 (`growth_calls`), Task 7 M-3 (`checkComponentsGrid`)
and M-5 (`n + 1` group offsets whatever `n_groups`): all in the tree. One not addressed: Task 11 review findings 4 and 5 (items 15a and 11).
