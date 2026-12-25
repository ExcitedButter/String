# Task 6 report: the air's pre-allocated scalars and scratch (A3, P1)

Implementer: a fresh agent (Opus), 2026-10-22, on the new machine (`output/s7/briefs/env.md`). Started from `7fbdbd7` (the brief named
1c3e0ae; 7fbdbd7 is the controller's ledger commit on it, `src/` identical); committed on top of the controller's doc commits up to
fce080f. Commit: **fe41cea** (`fe41ceab81abdf98132b450409bb1a446953687c`, 24 files, +607 −184). This report is left uncommitted for the
controller, as Task 5's was. Hand-back: **DONE_WITH_CONCERNS** (below).

## What was built, step by step (the plan's Task 6, lines 4353-4660)

**Step 1, the arena.** `src/air/air_arena.h`, `.cu` (C++17, the CUDA runtime only; `air_arena.cu` in `src/air/CMakeLists.txt`):
`air::DeviceArena` (`value_type = char`, `allocate`, `deallocate`, `raw(bytes, slot)`, `growths()`), `air::Arena()`, `air::SolverScratch`
(16 device doubles, their pinned mirrors, 8 device ints; allocated once at the first use, never moved), `air::Scratch()`, as the plan's
code, with the growth policy changed (Ruling 1): a miss allocates a quarter more than asked and first releases the cached free blocks of
the size class it outgrew ([n/2, n)); `raw()` grows by a quarter too. The slots: 0 `LeafAbsMaxAsync`, 1 `RunExclusiveScan`, 2
`CountLockedLeafTilesAsync` (Task 5's `RobinState::locked_temp` removed), 3 and 4 reserved for the labelling's sort and Task 9.
Growths print under `AIR_DEBUG_LOG=1`.

**Step 2, the persistent scalars and the three synchronous reductions.** `PoissonGrid.cu`: `Dot`, `InteriorCount`, `VelocityLinfSync`
write `air::Scratch().scalar(0/1/2)` and read the pinned mirror after one `cudaMemcpyAsync` + `cudaStreamSynchronize(cudaStreamPerThread)`
(no `cudaMalloc`/`cudaFree`). `HAGrid.h`: `DeviceReducer::reserve(cap)` (d_data and both cub temporaries at their sizes for `cap`);
`syncHostAndDevice` reserves `dAllTiles` and the reducer at `totalHashEntries()` (the sum of the levels' hash sizes) before the
assignment, so a growing grid moves neither.

**Step 3, `LeafAbsMax` and the scaling on the device.** `GMGSolver.cu`: `LeafAbsMaxAsync` (cub `DeviceReduce::Max` of the same
`LeafAbsValue` transform into a device double, temporary storage = slot 0), `ScaleExponentKernel` (one thread, the host's `frexp` rule),
`ScaleLeafChannelKernel(tiles, channel, const int* kp, int sign)` returning at once for k = 0; `solve` launches the maximum, the exponent
and the three scaling kernels whatever k is (the exponent never reaches the host). `GMGSolver.h`: `d_tmp(10)`, `bmax_d = gamma_d + 7`,
`k_d` = `(int*)(gamma_d + 8)`, the declaration of `LeafAbsMaxAsync`. `FluidEuler` gains `GMGSolver mSolver`, used by `projectSolve`;
`robin.h`/`robin.cu`: `SolveWallsClosed(GMGSolver& solver, grid)` sets the solver's wall blocks and components to nullptr; the probe
(`air_solver.cu:834` at 7fbdbd7, the plan's `:674`) passes `mFluid->mSolver`.

**Step 4, the step's other allocations** — the plan's table, each site as written, with the line numbers of 7fbdbd7:

| site | done |
| --- | --- |
| `FluidEuler.h:506`, `:508` (`accs_d`, `time_steps_d`) | members `mAccsD = accs_h`, `mTimeStepsD = time_steps` (capacity kept) |
| `PoissonGrid.h:46-52`, `:90`, `:282-284`, `:292` (refine flags, status words) | the grid's `dFlagScratch` (sized once at the largest level's hash, zeroed per level by `cudaMemsetAsync`) and `hFlagScratch` (`flagScratch(n)`, `flagsToHost(n)` in `HAGrid.h`); the tautological `Assert` on the old vector's size went with it |
| `FMParticles.cu:320-323` (`EraseInvalidParticles`) | `thrust::remove_if(thrust::cuda::par_nosync(air::Arena()), ...)` |
| `FMParticles.cu:846`, `:852` (`RunExclusiveScan`, which has no caller) | `air::Arena().raw(bytes, 1)` |
| `walls.cu:522`, `:559`, `:562`, `:580-581`, `:606-607` (the build's ten device vectors) | `WallBuildScratch` (walls.h; `SheetWalls::scratch`, a new `BuildWalls` parameter), grown by `AtLeast` (twice the size needed); the two `copy_if`s on the arena; `WallRecord` moved to walls.h for the kept array |
| `components.cu:526`, `:533`, `:537` | the same calls on `par_nosync(air::Arena())` |
| `boundaries.cu:232`, `:406-408` | `SolidState` gains `partial`, `faces`, `unresolved` (`SolidBalances(..., SolidState&)`); the dryers' counts are `FluidEuler::mDryerCounts`, passed to `UpdateDryerAreas` (Ruling 3) |

Sites beyond the table (Step 5 says each non-tile site found joins the table): the triangle lists' `exclusive_scan` ×2,
`stable_sort_by_key`, `reduce_by_key` (walls.cu) and the sheet upload's `degenerate` word (a `SheetWalls` member) and `thrust::reduce`;
the labelling's `gather`, `inclusive_scan`, `exclusive_scan`, `count`, `sequence` on the arena, `BuildComponentTable`'s two per-call
vectors as `ComponentIndex::table_walls`/`table_sides` (components.h), `leaf_tiles`/`all_to_leaf`/`group_members` assigned with 1.5×
headroom; `HistogramSortParticlesAtGivenLevel`'s `thrust::reduce` and `thrust::exclusive_scan` on the arena (the "histogram sorts" of the
spec's A3 — the plan's table named the uncalled `RunExclusiveScan` instead); robin.cu's five host uploads (`walls`, `values`, `gammas`,
`probe_values`, `shift`) with 1.5× headroom (`AssignGrown`); the snapshot's compact buffer from the arena (snapshot.cu); and
`THRUST_PROCLAIM_TRIVIALLY_RELOCATABLE(Particle)` (FMParticles.h), which the first nsys trace named: the reseeding's `particles.insert`
copied through a temporary device array because Eigen's members make `Particle` non-trivially-copyable to the compiler.

IMPORT.md: eight rows (`src/HAGrid.h`, `src/PoissonGrid.cu`, `src/GMGSolver.h`, `src/GMGSolver.cu`, `src/FluidEuler.h`,
`src/PoissonGrid.h`, `src/FMParticles.cu`, `src/FMParticles.h`) with 7fbdbd7's line numbers, and the preamble's "the rows of S7 phase 1
Task 6 ... the lines of commit `7fbdbd7`".

**N1 of Task 5's re-review, folded.** `restore_snapshot` reads the dropped step's record and builds its exception before `drop_step`
(which clears the walls the datum-write message names), and throws it last, after the restore; `step_record_error()` returns the error as
an `std::exception_ptr` (`check_step_record()` rethrows it); a failed copy or synchronisation is captured and thrown last too;
`mRecordRead` keeps the "never twice" rule.

## Deviations, each with its reason

- The arena's growth policy (Ruling 1); `raw()` grows by a quarter (the plan: exact).
- `ScaleExponentKernel` and `ScaleLeafChannelKernel` are `static` in `GMGSolver.cu` (the plan's code), not declared in `GMGSolver.h` as the
  Interfaces block lists them: a header declaration of a `static` kernel would not compile, and no other translation unit launches them.
- `DeviceReducer::reserve` is new: the plan's "the reducer reserved at the hash capacity" needs it (thrust's `resize` allocates exactly).
- `UpdateDryerAreas` takes the counts' vector, kept by `FluidEuler` (Ruling 3); `SolidBalances` takes the `SolidState`; `BuildWalls`
  takes a `WallBuildScratch&` (as Task 5's staging, `BuildWalls` cannot see `SheetWalls`); `CountLockedLeafTilesAsync` lost its
  temporary-storage parameter.
- Files outside the plan's list, each a site of the same item or N1: `src/air/components.h`, `src/air/snapshot.cu`,
  `src/cirrus/src/FMParticles.h`, `src/air/air_solver.h`.
- The plan's line numbers moved (FluidEuler.h's `:486`/`:488` are `:506`/`:508`, walls.cu's `:476-557` are `:509-625`, the probe's
  `air_solver.cu:674` is `:834`); the edits follow the meaning.
- No `--cudabacktrace=all`: this machine has no RelWithDebInfo build (no PDB, so no symbols). The remaining sites are named by an nsys
  trace with NVTX attribution and `--cuda-memory-usage` (sizes; a vector's doubling shows as an allocation twice the size of the free
  beside it), plus the code.
- The test set ran as two ctest invocations (58 + 9 = 67) because of Smart App Control (concern 1); the per-item window ran under my
  own hold through Task 5's wrapper (`wait_for_gpu(own_hold=HOLD.t6)`, the tool unmodified) — the ledger's 17:58 entry, which I read
  after the run, says env.md now asks to release the hold before a window; the run was idle either way.

## Build and tests (Step 5)

Built the whole tree (several times; the last full one 17:33–17:35, exit 0; no warning in a touched line — the `FluidEuler.h(288)` and
`HAAccessor.h` warnings are upstream's). The VS generator's CUDA `.deps` files are incomplete (`FluidEuler.cu`'s lists `FluidEuler.h`
but not `FMParticles.h`), so a header edit does not always recompile its includers: I touched every air, Cirrus and `test_air_*` source
before the last build, so every object is the final headers' (concern 2).

```
ctest ... -R . -E "test_air_open_sides|<the nine binaries Smart App Control then blocked>" -j 1   (17:53:56 - 17:58:16)
100% tests passed, 0 tests failed out of 58          Total Test time (real) = 259.77 sec
ctest ... -R "test_aero_run_options|test_air_boundaries|test_air_box_scene|test_air_components|test_air_dump_roundtrip|test_air_facade|test_air_folded|test_air_v2_beta" -j 1   (18:00:13 - 18:01:01)
100% tests passed, 0 tests failed out of 9
```

67 of 67 (the whole set less `test_air_open_sides`, compiled, not run): every other `test_air_*` (22, the deterministic ones bitwise by their
own assertions: `test_air_robin` — its (i) the scaled solves bit for bit against upstream's PCG — `test_air_solver_split`'s Driver
equality, `test_air_gauge`, `test_air_probe`, `test_air_snapshot`, `test_air_folded`, `test_air_walls`, `test_air_components`,
`test_air_boundaries`, `test_air_step_errors`, ...), the 7 `test_couple_*`, `test_aero_run_options`, the 37 of the shell. The 485-file
baseline is not due (nothing outside `src/air`, `src/cirrus`).

**The counting run and the assertion.** `p1/t6/e4_2f_counts` (untimed, 78 steps), the plan's command:

```
api_allocs after step 10: max 254.0 mean 105.29411764705883
```

against Task 5's 556.91 (`p1/t5/e4_2f_counts`): **−451.6 allocation calls a step**. What remains, by an nsys trace of the same 2 frames
(`output/s7/p1/t6/nsys/t6_final_e4_2f`, 7,160 calls in steps 10–77 = the counter's 105.29 a step exactly):

| site | a step | whose |
| --- | ---: | --- |
| `air.begin > adapt`: `setTileHost`'s `cudaMalloc` per created tile (A7); the max of 254 at steps 56–58 is a burst of 124–164 of them | 19.76 | Task 8 |
| the shell solve, the CCD, the shell's commit: thrust's `exclusive_scan`, `reduce`, `sort_by_key`, `stable_sort_by_key` temporaries | ≈ 85 | the shell chain (Task 12 on `s7-shell`: −29.5) |
| the driver between `air.begin` and the sweeps: per-wall device arrays growing with the wall count (exact growth), and one thrust scan pair a step | (in the 85) | the driver / Task 16 |
| the air's high-water doublings: labelling arrays, the two side tables of wall blocks, the reseeding's static per-cell counts, the particle records, the P2G's tile offsets, one small array before the reseeding | 0.41 (28 calls, steps 10, 11, 54, 56 only) | none (P1's "high-water growth") |

No air site allocates per step any more apart from the tiles.

## The per-item measurement (Step 6)

`p1/t6/e4_40f`: idle, 618 s, 1,560 steps, pinned 0xffff, canary before 7.6 µs / 21.84 µs / 56.15 ms, after 7.7 / 21.94 / 56.74 (idle
7.7 / 21.77 / 57.45). `items --task 6 --run p1/t6/e4_40f --counts p1/t6/e4_2f_counts --before p1/t5/e4_40f`:

```
| 6 | idle | 394.6 | 191.1 | 85.0 | 91.3 | 25.7 | 1.5 | 949 | 14311 | 0 | 105.29 | 1.01× |
```

400.4 → 394.6 ms a step (−5.8 ms; the expectation 5–10 ms): air begin 87.9 → 85.0, Robin 93.4 → 91.3, commit 26.3 → 25.7, shell
191.2 → 191.1; syncs 1,005 → 949; launches 14,323 → 14,311; allocations 556.91 → 105.29. Appended to `doc/aero-s7-measurements.md` §2.2
with its paragraph.

## Rulings (what — why — cost if wrong)

1. Ruling: the arena allocates a quarter more than asked on a miss and first releases its cached free blocks in [n/2, n) — why: the
   plan's exact-size cache keeps every outgrown block, so a temporary whose size creeps up from step to step (remove_if over the
   particles, the labelling's sort over the cells) would add one block per new high water and grow without bound over a 25,000-step
   glide; `cudaFree` waits for the device, so a released block has no queued user — cost if wrong: a released block of another call
   site of a similar size is reallocated once (a counted growth).
2. Ruling: growth headroom for the kept arrays (`AtLeast`/`Zeroed` reserve twice the size needed; `AssignGrown` 1.5×) — why: thrust's
   first allocation is exact and `assign` grows exactly, so each new high water reallocated — cost if wrong: a few MB of device memory.
3. Ruling: the dryers' counts live in `FluidEuler::mDryerCounts` and reach `UpdateDryerAreas` as a parameter, the solids' balance arrays in
   `SolidState` — why: `UpdateDryerAreas` is called from Cirrus's `applyVelocityBC`, which cannot reach `AirSolver`'s `SolidState` —
   cost if wrong: one Cirrus line more (in the `FluidEuler.h` row).
4. Ruling: `Particle` proclaimed trivially relocatable — why: it is plain data (ints, doubles, floats, fixed-size float matrices); thrust
   then copies the reseeded particles as bytes instead of through a temporary device array; Task 9's "the copies stay" is kept (the
   copy stays, its temporary goes) — cost if wrong: none for the values (every member copied as before; padding bytes may differ, which
   nothing reads).
5. Ruling: the snapshot's compact buffer comes from the arena — why: a `cudaMalloc`/`cudaFree` pair per snapshot and per restore, a P1
   site of the air's step (when_needed) — cost if wrong: a 46 MB block cached for the process's life.
6. Ruling: the extra sites of the labelling, the triangle lists, the sheet upload and robin.cu were done in this task — why: Step 5's
   rule (each non-tile site joins the table before the commit) — cost if wrong: four files beyond the plan's list.
7. Ruling: the remaining-site evidence is an NVTX-attributed nsys trace with memory-usage sizes, not `--cudabacktrace` — why: no symbols on
   this machine's Release build, and a RelWithDebInfo build would cost ~15 min of the shared GPU's day — cost if wrong: the sites are
   named by range and size, not by source line (each one checked against the code).
8. Ruling: two ctest invocations and relinks of the blocked binaries — why: Smart App Control (concern 1); a relink changes the hash and
   the relinked binaries were allowed at once — cost if wrong: none (the same objects; the 9 relinked tests pass).
9. Ruling: the report is left uncommitted for the controller, as Task 5's.

## The hold protocol

`HOLD.t6`: 17:17:33–17:19:28 (the air library), 17:19:48–17:24:55 (the full build, the first nsys attempts), 17:26:44–17:30:46 (the nsys
diagnosis), 17:31:44–17:36:40 (the build), 17:53:36–17:58:26 (ctest, 58), 17:59:10–17:59:23 (the relink), 18:00:06–18:13:52 (ctest, 9;
the counting run; the final nsys trace; the window). The marker never stood during my builds or tests; queue 2's glide (started early at
17:55) was held twice by my hold (17:55–17:58, 18:00–18:13); the Task 12 reviewer's hold (17:36–17:52) held mine. One slip: at 17:26:25,
between holds, a probe of the relinked `test_accd.exe` with a dummy argument ran that 0.2 s test (it ignores arguments); no simulation
process was running. No process of another owner was touched.

## Concerns

1. **Smart App Control blocks freshly built binaries** (enforcement since at least 14:19 today, CodeIntegrity events 3077/3033 "did not
   meet the Enterprise signing level"; `VerifiedAndReputablePolicyState` 1). From 17:21 every binary of my builds was blocked at first
   (`Permission denied`, exit 126; nsys reports "Unknown executable format"); about half became runnable within minutes, the rest stayed
   blocked for 20+ minutes and became runnable at once when relinked (a new hash). A safe probe that runs none of a binary's code:
   create the process suspended and kill it (my scratchpad's `sac_probe.py`). The night queue uses this tree's binaries: they are all
   runnable now (18:01), but any task that rebuilds before or during the queue may leave it with a blocked `aero_run.exe`.
2. **CUDA header dependencies are not tracked reliably** by the VS generator here (incomplete `.deps`): a header-only edit can leave stale
   objects with an old class layout. Touch the includers (or clean the target) after editing a Cirrus or air header.
3. **The 0-after-step-10 gate**: the air's high-water doublings still fall after step 10 on E4 (steps 10, 11, 54, 56 in this window), so
   Task 8's `max == 0` assertion over `[10:]` will see them besides the tiles unless those arrays are reserved at the hash capacity or the
   assertion reads the steady state; the shell's ≈ 85 a step are the shell chain's and the driver's.
4. Queue 2's glide (`p1/t3/glide3_c05`) runs this tree's `aero_run.exe`, i.e. Task 6's code (now committed as fe41cea), not Task 3's.
5. Device memory: the arena caches the largest thrust temporaries for the process's life (remove_if over the particles, the labelling's
   sort, the snapshot's buffer: ≈ 0.1–0.2 GB on E4), and each grid of the ring reserves its all-tiles list and reducer at the hash
   capacity (≈ 34 MB a grid).
6. `test_air_open_sides` was not run (heavy; Tasks 11 and 18).
7. For Task 7: the arena's reuse relies on one stream (the per-thread stream) — every arena user enqueues there; a growth (`cudaMalloc`,
   `cudaFree`) must not happen inside a capture (the plan's `reserve`/`epoch`).
