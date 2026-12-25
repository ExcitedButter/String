# Task 7 report: the CG as a device-stopped graph; the recentring skipped (A4, A5, P4)

Implementer: a fresh agent (Opus), 2026-10-22, on the new machine (`output/s7/briefs/env.md`: CUDA 13.4, VS 2026, driver 610.88, RTX 4090).
Started from `b10b99a` (the controller's ledger commit on the merge 47dbf7b = Task 6's fe41cea + the shell chain's Task 12; `src/` equal to
47dbf7b). Commit: **a79791b** (`a79791bc8a4bee535575d15169c6ed05141172ce`, 39 files, +1602 −214). This report is left uncommitted for the
controller. Hand-back: **DONE_WITH_CONCERNS** (the gate's GPU-busy fraction is 0.81, below 0.85, with its measured reason; below).

## Step 0 (the controller's addition)

The merged tree built as it was (`cmake --build --preset win-release-double -- -m:12`, 18:39–18:41, exit 0, incremental), `aero_run.exe`
started once without arguments (exit 2), copied to **`build/win-release-double/Release/aero_run_m1.exe`** (SHA-256
`6eb007f85e4da2deb18ec51b7f8ffaa20c234162e6e047494936d75f04d04a61`; started once, exit 2). That build recompiled every `.cu` under `src/`
that includes a header the shell merge changed (`stepper.h`, `contact_system.cuh`, `wall_term.cuh`, `device_arena.cuh`, `active_set.cuh`:
active_set, aero_simulator, contact_system, coupled_run, device_arena, run, stepper, wall_term), so `aero_run_m1.exe` is consistent with
the merged sources (see concern 4 for the test binaries).

## What was built, step by step (the plan's Task 7, lines 4661-5217)

**Step 1, the scenes and the failing test.** `test/air_test_scenes.h` as the plan writes it, plus `PlateScene()` (v2_plate_impulsive_l5
with its mesh and output paths absolute) and `ClosedBoxScene()` (pocket_landing's closed box without its sheet: the global recentring);
`test/test_air_cg_graph.cu` with the plan's cases (a)–(f) (deviations below). The red compile was not observed separately: Step 0's build
had to see the tree without my edits, so every file was written before the first build of Task 7 (as Task 4 did).

**Step 1b, the arena outside the capture.** `air::DeviceArena::reserve(bytes, slot)` (grows a raw slot outside a capture, a quarter more
as Task 6's `raw` did; throws `std::logic_error "air arena: a growth inside a captured region (slot N)"` when `CaptureStream()` is capturing),
`epoch()` (the raw slots' growths and releases), `release(slot)` (test-only), `raw = reserve + the address`; `LeafAbsMaxTempBytes(grid,
channel)` in `GMGSolver.cu` (cub's size query, no launch); the hooks `ReleaseArenaSlot`, `GrowArenaInsideCapture`.

**Step 2, the generation.** `HAGrid.h`: `mGeneration`, `mNeighborGeneration`; `syncHostAndDevice` begins with `mGeneration =
NextGridGeneration()` (a process-wide counter: Ruling 1). `FluidEuler.h` `projectSolve` and `robin.cu` `SolveWallsClosed`:
`CalculateNeighborTiles` once per generation.

**Step 3, A5.** `ComponentIndex` gains `any_flagged`, `force_any_flagged` (the test hook's) and `generation` (mutable);
`SetRecentreGroups` sets `any_flagged` and moves `generation` when an array it writes moves or changes size or the group count changes;
`LabelComponents` takes a new generation, sets `any_flagged = n_open < n` (its pockets) and sizes the recentring's arrays
(`ReserveRecentring`, new: Ruling 4). `GMGSolver::recentres(pure) = components ? components->any_flagged : pure` at both of `solvePcg`'s
recentrings and in the graph (both profiles; bitwise); `mRecentrings` counts the solves that launch it. Hooks `ForceRecentring`,
`SolveRecentrings`.

**Step 4, the graph path.** `GMGSolver.h/.cu`: `CgRecord`, `CgResult`, `use_graph`, `crosscheck`/`crosscheck_out`, `solveLoop` (Task 6's
`solve` body), `solvePcgGraph`, `iterationUpdate`/`iterationTail` (solvePcg's loop statements moved unchanged, called by both paths),
`CgStartKernel`/`CgStopKernel`/`CgEndKernel`, the cache of 6 variants (an `air::WhileGraph` each with what it was captured with), the record
(`cudaMalloc` + `cudaMallocHost` at the first graph solve), the crosscheck (`kCheckCgGraph`: b saved, the loop, x saved, b restored, the graph,
x and the SolveResult compared bit for bit), `solve` dispatching. A rebuild takes `cudaGraphExecUpdate` when the topology is unchanged
(Task 4's `InstantiateOrUpdate`).

**Step 5, the setting.** `AccelerationDesc::air_cg_graph` (parsed with `as_bool`, written back), `AccelerationSettings::air_cg_graph` (s7
true, legacy false), `acceleration_to_json` and the banner print it; `AirSolver::set_cg_graph` (and the row's `cg_graph`, set in every row by
`BeginRow`), `air::Air`, `AirModel` (default no-op), `FacadeAir`; `AeroSimulator::Impl::Impl` calls `air->set_cg_graph(acc.air_cg_graph)`,
`run_step` sets `row.graphs |= kGraphAirCg`; `AirSolver` hands its `GMGSolver` the crosscheck. `test_scene_config` (the key's round trip,
two refusals) and `test_aero_run_options` (e) (the defaults both ways, `--set` over the profile both ways, a non-boolean refused, the
banner) and (f) (the written block re-parses with the key).

**Step 6 is not built**: Task 4 found the WHILE node supported (re-confirmed below on CUDA 13.4), so the block replay is not needed.

## Task 6's review, folded (the coordinator's six items)

1. **The growth log and tally** (the controller's ruling of 18:45): `air::NoteGrowth(site, bytes, calls)` and `air::Growths()` (air_arena.h:
   growths, their cudaMalloc/cudaFree calls, bytes; logged `[air growth] site: N bytes` under `AIR_DEBUG_LOG=1`); hooks
   `HighWaterGrowths()`, `HighWaterGrowthCalls()`. Noted at: the arena's cache growth (the calls include the outgrown blocks it frees) and
   its raw slots; `AtLeast`, `Zeroed`, `AssignGrown`, `ResizeGrown` (air_scratch.cuh, `GrowthWatch` notes any thrust growth in its scope); the
   labelling's arrays (labels, keys, links, slot map, cell order, cell components, segment offsets, flags, chunk offsets, groups), the
   component table's walls and sides, the recentring's sums, chunk sums, group means and temporary storage; the wall build's ten scratch
   arrays and its pinned staging (`cudaMallocHost` is counted by the API counter); the wall blocks' side table (`WallBlockArray::reserve`);
   the triangle lists; the Robin state's walls, values, gammas, probe values, shifts, solid flags, sides and gauge sides; the particles
   (`SmartResizeParticlesForInsert`), the reseeding's per-cell counts, the histogram sort's tile offsets and particle records (FluidEuler.cu,
   FMParticles.cu: IMPORT.md rows). These are every site of Task 6's trace attribution (the labelling, the side tables, the reseeding counts,
   the particle records, the P2G offsets, the small arrays) and the helpers'; the created tiles are Task 8's. Not verified against
   `api_allocs` per step (that needs a debug-log run, whose `wait_ms` synchronisations would change the counts; Task 8's gate does it).
2. **`test/test_air_arena.cu`** (C++17, links air): (a) a request creeping 100 → 202 MB beside a steady 46 MB: 5 growths, 5 noted, the
   cache 301.7 MB (bounded at 1.3 x 248 MB); (b) 20,000 random allocations/releases of 16 B–16 MB, up to 40 live: no overlapping live
   ranges, every block's tags intact when given back; (c) 100 rounds of `exclusive_scan`, `stable_sort_by_key`, `remove_if` on
   `par_nosync(Arena())` on the per-thread stream, back to back: equal to the CPU's; (d) reserve/raw/release and the epoch, a growth inside
   a capture refused, a slot within its size served inside a capture. `test_air_arena: OK` (7 s).
3. **`test_air_step_errors` (e)**: 6 steps of the plate (the ring full), a snapshot, begin_prescribed, the datum error of (a), a Robin solve,
   then `discard()` throws `air robin: the datum write: wall 7 (tile 48, cell 56, axis 2) has no wall bit or no block on the grid` (the full
   message: N1's path), a `restore()` after it throws nothing, and the run goes on (`step_prescribed` again).
4. **One definition**: `src/air/air_scratch.cuh` holds `ArenaPolicy`, `AtLeast`, `Zeroed`, `AssignGrown`, `ResizeGrown`, `GrowthWatch`
   (the four files' copies replaced by `using`).
5. **`snapshot.cu`**: the arena throws `air::CudaBadAlloc` (a `std::bad_alloc` carrying "air arena: cudaMalloc of N bytes ...: <CUDA error>");
   `DeviceBuffer` rethrows it as `std::runtime_error("air snapshot: cudaMalloc of the compact buffer: " + what)`.
6. **`air_arena.cu`'s `cudaFree`s** checked: logged on stderr, not thrown (a destructor path), the sticky error left for the next check.

The reviewer's note (reserve every raw slot a recorder touches before the capture; one stream for the reuse): slot 0 is the only raw slot
a recorder touches (`LeafAbsMaxAsync`); `solvePcgGraph` reserves it before every capture, and the recentring's arrays are sized by
`ReserveRecentring`; no thrust call is inside a recorder.

## Deviations from the plan's text, each with its reason

- **The generation is process-wide** (`NextGridGeneration()`, not `++mGeneration`): the ring frees grids and deep-copies new ones every
  step; a new grid allocated at a freed one's address with the same number of syncs would match a cached graph's (grid pointer, generation)
  and replay freed memory. The component index takes its generation from the same counter. The cache compares the exact triple (grid,
  components, arena epoch) and the settings; the `WhileGraph`'s generation is their hashed mix (the stale check).
- **`CgStartKernel` also stops at `max_iters <= 0`** (solvePcg's loop runs no iteration then; the plan's kernel would run one body pass);
  its `use_handle` parameter is dropped (Step 6 not built).
- **`ReserveRecentring`** (components.h/.cu, new) sizes the recentring's arrays before every graph solve that recentres, not only at the
  labelling: `SetRecentreGroups` changes the group count between the Robin solves (grouped) and the commit (a group per pocket), and
  `ComponentSolidFlux` runs `SumsInFixedOrder` with another iterator; either could otherwise resize inside a capture. A new size moves the
  index's generation.
- **`solve` takes the graph only with `sync_stride == 1` and not `verbose`** (every caller of the air passes these); otherwise the loop.
- **`iterationUpdate`/`iterationTail` are public members** (nvcc's extended lambdas need a public enclosing member function; Task 4 met
  the same rule) and lower-case like the class's other members.
- **`replay_stale_for_test` returns whether it threw "stale graph"** (it launches nothing either way) instead of throwing; the hook reports.
- **Hooks beyond the plan's seven**: `CgGraphStats` (builds, instantiations, updates, graph solves), `HighWaterGrowths`,
  `HighWaterGrowthCalls`; `DeviceArena::cached_bytes()` for test_air_arena.
- **`reserve` keeps Task 6's growth policy** (a quarter more than asked, rounded to 256 B), not the plan's exact size.
- **The test**: the plate box has no pocket, so `step_prescribed` runs no Robin solve there: (a)'s plate compares 12 solves (3 x (3 probe
  solves + the commit)), not the plan's ≥ 15; the plate's Robin solves are compared in (c) (and run in (e)). Added: (a) the closed box
  without a sheet (the global pure-Neumann recentring, the loop and the graph on one b by hand); (b) asserts builds ≤ steps + probe steps
  and prints the counts; (c) asserts one rebuild after the refine; (f) asserts a rebuild after the slot's growth. The plate's paths made
  absolute (`PlateScene`): the config's relative mesh path does not resolve in ctest's working directory (Tasks 4 and 5 met the same).
- **(c)'s refine**: tiles are created in 2 x 2 x 2 blocks, so the region's 30 x 30 x 30 level-5 tiles come with their siblings: 232 → 32,768
  leaf tiles (37,449 tiles). P1's reservations (Task 6) keep the all-tiles list in place ("reserved at the hash capacity"), so the refine
  moves no array the spec's mode 1 names; it changes every level's tile count and the topology (the rebuild re-instantiates), and the
  generation check and the bitwise rebuild are what (c) proves.
- **The line numbers moved**: FluidEuler.h's `CalculateNeighborTiles` is `:431` (plan `:404`), robin.cu's `SolveWallsClosed` `:666`
  (`:663`), GMGSolver.cu's `solve` `:518-538` and `solvePcg` `:540-676` (`:501-656`).
- **Files beyond the plan's list** (the folded items and the growth notes): `src/air/air_scratch.cuh` (new), `snapshot.cu`, `walls.cu`,
  `wall_block.cu`, `boundaries.cu`, `robin.h` (a comment), `src/cirrus/src/FluidEuler.cu`, `FMParticles.cu`, `test/test_air_arena.cu`,
  `test/test_air_step_errors.cu`.
- **The banner prints `air_cg_graph`** (spec §9.3: the banner prints the block in force); the tests' banner assertions still hold.
- **The profile's directory**: `aero_s7.py profile --tag p1/t7` failed at once (`FileNotFoundError ... prof\p1\t7_e4_nsys.log`: the tool
  creates `output/s7/prof` but not `prof/p1`); I created `output/s7/prof/p1` and re-ran the plan's command unchanged (the tool untouched).
- **The RelWithDebInfo preset** was configured with `FETCHCONTENT_SOURCE_DIR_{EIGEN,JSON,FMT,SPDLOG,ZLIB}` pointing at the Release build's
  fetched sources (the same pinned versions, fmt already patched; no network fetch), then `--target aero_run` only.

## Build and tests (Step 7)

Built the whole tree three times (18:57 a stray-file reconfigure failure, see concern 6; 18:59–19:02 exit 0; after the first suite run's
stale objects every source touched and the whole tree rebuilt 19:11–19:16, exit 0); no warning in a touched line (GMGSolver.cu(109), (120)
are upstream's). Task 4's two tests re-run first on this machine's CUDA 13.4 (lines quoted in the measurements' §2.3 paragraph):

```
(a) WHILE node: counted to 100 (built in 0.945 ms)
(b) rebuild: cudaGraphExecUpdate (0.041 ms)
(c) NaN: 1 pass
(f) a rebuild with one more node in the body: re-instantiated (0.121 ms); the update refused: cudaErrorGraphExecUpdateFailure, cudaGraphExecUpdateErrorTopologyChanged; counted to 100, the last node's width 32
(e) a SequenceGraph: replayed (7), a stale replay refused
CaptureCgIterationMatches: 232 leaf tiles of 553; the captured iteration: 60 nodes (60 kernel nodes), captured in 0.107 ms, instantiated in 0.236 ms
(d) the CG iteration captured on the per-thread stream: bitwise equal
(g) three CG iterations as a WHILE node's body: bitwise equal
test_air_graph_feasibility: OK
(a) the replay: 9.6698417493854301, the direct launch: 9.6698417493854301
(b) the replay at 93 blocks: 9.6698417493854301, the direct launch: 9.6698417493854301; block 92's partial written, block 93's untouched
test_pcg_fused_capture: OK
```

`test_air_cg_graph` (11.4 s, first run green):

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

(b) builds once per step and variant: 20 commits (the walls variant) + 4 probe steps (the probe's) = 24; v6b's moving A4 has no pocket, so
no Robin solve runs there (the pocket scene's Robin solves are in (a)).

**The whole set**, `ctest -C Release -E test_air_open_sides -j 1` after the clean rebuild (19:16–19:22): 69 of 70 passed, the 70th
(`test_air_folded`) "Not Run (BAD_COMMAND)": Smart App Control blocked its first launch; started directly it ran (exit 0) and its ctest
re-run passed (12.2 s): **70 of 70** (the set includes `test_air_cg_graph`, `test_air_arena`, every `test_air_*` but the heavy one, the 7
`test_couple_*`, `test_aero_run_options`, `test_scene_config` and the shell's). The legacy profile's tests run the loop (`use_graph` false):
`test_air_robin` (i) (the scaled solves bitwise against upstream's PCG), `test_air_solver_split` (the Driver's equality),
`test_air_box_equals_smokesphere` pass unchanged with A5 and the neighbour caching.

**The 485-file baseline** (`src/scene/` changed): `aero_s7.py uncoupled --tag p1/t7 --cs-run build/win-release-double/Release/cs_run.exe` →
`TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells differ` (**485 of 485 identical**).

## The per-item measurement and the gate (Step 8)

`p1/t7/e4_40f`: **idle**, 564 s, 1,560 steps, pinned 0xffff, canary before 7.6 µs / 21.64 µs / 55.15 ms, after 7.6 / 21.88 / 56.71 (idle
7.7 / 21.77 / 57.45). `p1/t7/e4_2f_counts` untimed (78 steps). `items --task 7 --run p1/t7/e4_40f --counts p1/t7/e4_2f_counts --before
p1/t6/e4_40f`:

```
| 7 | idle | 360.6 | 189.1 | 83.3 | 66.6 | 20.0 | 1.6 | 766 | 2700 | 6 | 75.41 | 1.09× |
```

**394.6 → 360.6 ms a step (−34.0 ms, 1.09x)**: Robin 91.3 → 66.6, commit 25.7 → 20.0 (−30.4 ms: the plan's 30–60), at the same work (132.7
against 132.5 Robin iterations and 30.3 commit iterations a step); per Robin Poisson iteration 690 → 503 µs, per commit iteration 848 →
660 µs. **Launches a step 14,311 → 2,700; graph launches 0 → 5.7** (one a solve); syncs 949 → 766 and allocations 105.29 → 75.41, Task 12's
−29.5 each inside the change (`--before` is Task 6's window, before the merge: `p1/m1/e4_40f` separates it when the controller runs it).
Appended to `doc/aero-s7-measurements.md` §2.2 with its paragraph; §2.3 gains Task 7's paragraph.

**The gate, the Poisson iteration's GPU-busy fraction ≥ 0.85: measured 0.81, not met** (`aero_s7.py profile --tag p1/t7 --binary
build/win-relwithdebinfo-double/RelWithDebInfo/aero_run.exe --frames 2`, `output/s7/prof/p1/t7_e4*`; written into §2.6 with its reason):

- Inside the WHILE body the 73 kernels of an iteration run back to back (median gap 0.05 µs): **406.9 µs of kernels in a 503.4 µs
  iteration, 0.808**, over the 4,614 iterations whose kernels the trace holds. The idle 96.5 µs an iteration is **one ~92 µs gap at the
  body's boundary** (the last kernel, p := z + βp, to the next iteration's first): the conditional node launching its body graph again.
- Without the profiler the Release window's Robin solves take 503 µs a Poisson iteration (their datum, divergence and readout included):
  the gap is the device's on this driver (WDDM), not nsys's.
- The tool's per-range line for the `solve` ranges reads 0.341. That is not the iteration's fraction: CUPTI recorded the WHILE body's
  kernels for only 174 of the 440 graph launches. In the other 266 the trace holds the prologue's and epilogue's 83 kernels and a gap as
  long as the body, so their bodies count as idle. My scratch analyses `analyze.py`, `gaps.py`, `body.py`, `traced.py`, `iterbusy.py` are
  in my scratchpad (not committed).
- What would close it: two iterations a body pass (an IF node on the stop's verdict before the second, halving the boundaries) or fewer
  iterations (§7.3(iii)); §4.6.1 item 3, phase 2's.

## Rulings (what — why — cost if wrong)

1. Ruling: the grid's and the components' generations come from one process-wide counter — why: the ring frees and creates grids every
   step, and a grid at a freed one's address with the same sync count would replay a stale graph (failure mode 1) — cost if wrong: none (a
   64-bit atomic per sync).
2. Ruling: the graph path only for `sync_stride == 1` and not `verbose` — why: the device stop reproduces the loop's per-iteration test; the
   verbose line reads the host every iteration — cost if wrong: a caller with another stride runs the loop (none exists).
3. Ruling: `CgStartKernel`'s go also needs `max_iters > 0` — why: the loop runs no iteration at 0 — cost if wrong: none.
4. Ruling: `ReserveRecentring` before every graph solve that recentres — why: P4 (no allocation inside a capture) while the group count
   alternates between the Robin solves and the commit — cost if wrong: a rebuild by update when the group count changes (2 a step in a
   pocket scene for the recentring variant).
5. Ruling: the crosscheck saves and restores b on the LEAF tiles only — why: the solve reads r on the leaf tiles (and NONLEAF r, which the
   loop never writes) — cost if wrong: a reported mismatch, never a hidden one (none seen in 54 compared solves).
6. Ruling: the gate's value is 0.808 from the iterations the trace recorded, cross-checked by the untraced window's 503 µs an iteration,
   not the tool's 0.341 — why: the trace drops most WHILE bodies' kernels — cost if wrong: the true fraction is between 0.81 and 0.85
   (the window's 503 µs include the Robin solve's datum, divergence and readout).
7. Ruling: the growth tally counts the allocation calls beside the growths — why: the arena's cache growth frees every outgrown block it
   holds (calls ≠ 2 x growths), so Task 8's gate can compare `api_allocs` with the calls exactly — cost if wrong: none.
8. Ruling: the labelling's and the histogram sort's arrays grow with half again the size as headroom (`ResizeGrown`) — why: fewer
   high-water growths after step 10 for Task 8's gate — cost if wrong: a few MB of device memory.
9. Ruling: the plate's Robin solves are compared in (c), not (a) — why: the plate box has no pocket, so `step_prescribed` runs none — cost
   if wrong: none (the variant is the same as the commit's; the walls' factors are read at run time).
10. Ruling: the report is left uncommitted for the controller, as Tasks 5 and 6's.

## The hold protocol

- `HOLD.t7` 18:39:06–18:41:35: Step 0's build and the probes. My first `hold` command waited with the tool's default 600 s poll; I stopped
  it (my own background task) and re-took the hold with `--poll-s 15`.
- 18:57:31–19:24:17: the builds, the RelWithDebInfo configure and build, every test, the 485-file run. No other simulation process ran; the
  queue's glide was held by `HOLD.t7` (logged 18:59, 19:09, 19:19).
- **One slip, 19:02**: to clear Smart App Control I started four freshly built test binaries at once
  (`test_air_graph_feasibility`, `test_pcg_fused_capture`, `test_air_cg_graph`, `test_air_arena`). They ran their tests concurrently for
  about 15 s on my own hold, with no other GPU process.
- Released at 19:24:17 and the window started in the same command (`aero_s7.py run` raised and lowered the marker itself, 19:24–19:33).
  The counting run then waited on Task 13's `HOLD.t13` until 19:44; the profile ran 19:44:52 to about 19:47. I hold nothing now.
- The 19:55 rule change (a build needs no hold, only the absence of the marker; GPU tests keep the hold) came after my last build and
  test.

No process of another owner was touched.

## Concerns

1. **The gate is 0.81, not 0.85.** The WHILE node's body relaunch costs about 92 µs of device idle per Poisson iteration on driver
   610.88 under WDDM. The kernels themselves are back to back. Measured and explained in §2.6; the fix is phase 2's decision (two iterations
   per body pass, or fewer iterations).
2. **nsys/CUPTI drops most WHILE bodies' kernels** under `--cuda-graph-trace=node` (266 of 440 launches here). Every per-range GPU-busy
   fraction of a range that holds a graph solve is now understated: `solve` 0.341, `air.robin`, `commit.air`, `air.probe`. `trace_report`
   (Tasks 19/18, or the controller) should count those ranges from the recorded iterations, or from a `--cuda-graph-trace=graph` span.
3. **`aero_s7.py profile --tag p1/t7`** fails until `output/s7/prof/p1/` exists (the tool mkdirs `prof` only); I created the directory.
4. **Stale objects after a header's layout change.** `SceneDesc` gained a member. My first suite run then had 24 failures (shell tests:
   0xC0000409, segfaults) from objects the VS generator did not recompile. Touching every `.cu`/`.cpp` and rebuilding fixed it (70 of 70).
   Any build of this tree from an earlier build directory needs the same full touch. Step 0's `aero_run_m1.exe` recompiled every `src/`
   includer of the merge's changed headers (checked against its build log), but the test binaries of that build were stale.
5. **A pocket scene rebuilds the recentring variant twice a step.** The Robin solves' grouped pockets and the commit's group per pocket
   differ in the group count, so the variant rebuilds at each switch. These rebuilds go by `cudaGraphExecUpdate`, about 0.27 ms each under nsys (the recapture with it);
   making the group means' launch independent of the count would remove them.
6. **My `touch test/test_couple_*.cpp` glob created three empty files**: `app/aero_run/?.cu`, `src/couple/?.cpp` and
   `test/test_couple_?.cpp`, named with U+F02A. The next build's reconfigure failed on them; I removed them and rebuilt. Nothing reached
   the commit.
7. The growth tally covers the sites of Task 6's trace and the helpers. A growth site outside them would be uncounted; Task 8's gate,
   `api_allocs` after step 10 against the tally's calls, is the check.
8. After a graph solve, r, z and p differ from the loop's: the tail runs once more after the stop. This is documented in the spec; nothing
   reads them (the commit copies x into z after its solve).
9. Smart App Control blocked `test_air_folded`'s first launch in the suite; it ran when started again.
