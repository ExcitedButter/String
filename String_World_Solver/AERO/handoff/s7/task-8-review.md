# Task 8 review: the hash tables' dirty uploads, the tile pool, the per-pass readback (A6, A7, A8)

Reviewer: sonnet, 2026-10-23, in the worktree `.worktrees/s7-r8` (detached at `dc26d3e`, its own configure and build, `output/` a junction to the main checkout's). Task 8 = `dc26d3e` on `4498dc8`
(21 files, +935 -55); its report `handoff/s7/task-8-report.md`. I read the brief, `env.md`, the plan's Task 8 (lines 5219-5538) with the Global Constraints and P-R11 to P-R14, the spec's
P1-P6, A6-A8, §3.4's A6/A7 row, §4.6 and §9.6, the ledger (the 18:45 allocation-gate ruling), Task 7's review, `output/s7/briefs/task-8.md`, the report and the whole diff
(`git diff 4498dc8..dc26d3e`, read from the commit and, for line numbers, from the worktree, which is the commit). I fixed nothing and committed nothing; my scratch code (below) lived
only as untracked files in my own worktree, plus a one-line CMake entry, and is removed.

**Spec: ✅**  **Quality: Approved**  (C/I/M = 0/1/6). The Important is a hole in the acceptance, not a defect I could find in the code: the new compress (`gatherLevel`) is not compared with
the full scan by `test_air_adapt_pool`. I closed it myself with two throwaway checks (section 1), both clean. It is a ~15-line addition for whoever next touches `HAGrid.h`.

## 1. What I verified by running

Binaries: `build/win-release-double/Release/*.exe` of 2026-10-22 23:42-23:45, built from the clean worktree at `dc26d3e` (7 test targets and `test_couple_facade_smoke`; exit 0; the only
warnings are upstream's: `HAAccessor.h`, `FluidEuler.h(315)`, `PoissonTile.h(198)`, none in a line the commit adds). Configure 82 s.

Hold protocol: `HOLD.r8` taken 23:53:48 while `glide3_legacy` (queue 2, `aero_run_q2.exe`, started 23:52:25) ran, released 00:06:33 (an idle wait: no GPU work, nothing built under it); asked for again 00:15 behind the controller's `HOLD.ctl` and taken 02:27:16, four seconds after `yield_to_t14.sh` released that file at the glide's end (a marker, Task 14's window I presume, stood at 02:27:17 and was gone at 02:28:20); two polls 02:28:30 and 02:29:01 showed no `aero_run*`/`cs_run`/`air_run` process and no marker; every GPU run 02:28:30-02:30:03; released 02:30:10. No binary was blocked (no exit 126, one try each). I touched no process I did not start.

- The brief's command, `ctest ... -R "test_air_adapt_pool|test_air_growth_tally|test_air_cg_graph|test_air_arena|test_air_step_errors|test_air_robin|test_air_solver_split" -j 1`:
  `100% tests passed, 0 tests failed out of 7`, `Total Test time (real) = 31.09 sec` (adapt_pool 5.14 s, arena 7.21, cg_graph 5.76, growth_tally 2.79, robin 3.41, solver_split 4.25,
  step_errors 2.51). `test_couple_facade_smoke`: Passed (5.71 s).
- `test_air_adapt_pool` run directly:
  ```
  (a) v6b's air, 20 steps: 8083 comparisons, 0 mismatches; pool growths 0
  (a) v6b's air, 20 steps: the pool 14592 tiles, 9192 in use, the ring's grids 9192
  (b) a pool of 64 tiles: 11 growths, 2597 comparisons, 0 mismatches
  (b) the pool 7380 tiles, 6563 in use, the ring's grids 6563
  test_air_adapt_pool: OK
  ```
  `test_air_growth_tally`: `(a) v6b's air, steps 3-15: 0 allocation calls, the tally's 0, in 0 sites`; `(b) 3 arrays freed, one step: 3 allocation calls, the tally's 3, 3 notes: [the wall build's
  band_key ...] [the labelling's keys ...] [the labelling's slot map ...]`; OK. The report's lines are exact.
- **Two throwaway checks of the compress, which the acceptance does not make** (finding 1). (i) A scratch test (an untracked `test/test_air_zz_review8.cu` and a hook TU in `src/air`, both
  deleted) ran v6b's air with the report's flags and, after every step, scanned every level of every grid of the ring: the full scan of the host hash table (upstream's `copy_if`, slot order)
  against `hTileArrays[l][0, hNumTiles)` field by field, the all-tiles list against the levels' concatenation, and every tile pointer of the ring unique: **(a) 20 steps, 649 scans, 0 bad;
  (b) a pool of 64, 3 steps, 88 scans, 0 bad** (12 growths); the crosscheck on the same runs: 8,083 and 5,004 comparisons, 0 mismatches. The ring's grids took **3 full and 127 dirty uploads** in
  (a) (so the dirty path is the one that ran) and 12 full and 36 dirty in (b) (the three first uploads plus nine growth-triggered ones). (ii) A line-for-line Python port of `removeTileHost`,
  `setTileHostNoData`, the dirty marks and `gatherLevel`, and a device table updated only at the dirty slots, on 18,000 random insert/remove passes over tables of 16 to 128 slots with a clustered hash
  (many collisions, wrap-around, backward shifts): gather equal to the full scan and the scattered device table equal to the host's in every pass, 0 differences.
- The numbers of section 5, recomputed from `p1/t8/e4_40f`, `p1/t7/e4_40f`, `p1/t8/e4_2f_counts` and `p1/t7/e4_2f_counts`; the nsys trace re-attributed from its sqlite with my own script.
- Not run: the 485-file uncoupled check (the commit touches `src/air`, `src/cirrus`, `test/` and `doc/` only: `git show --stat dc26d3e`; neither `src/scene/` nor the shell nor `app/`, and `cs_run`'s
  legacy profile links no air code), the whole 72-test set, the pytest suites, a poison test of the bytes the device now zeroes (section 4: by reading only), a window of my own (the
  implementer's `aero_run.exe` was overwritten by Task 9's rebuilds; I judge the kept logs).

## 2. Spec compliance, item by item (file:line in `dc26d3e`)

| item | verdict | where |
| --- | --- | --- |
| A6 the grid's dirty record: every host write of a slot marked | ✅ | `HAGrid.h:368` `markDirty`; `setTileHostNoData :586-597` (mark `:596`); `removeTileHost :600-622` (both slots of each backward-shift swap `:613`, the emptied slot `:619`); the two direct type writes `PoissonGrid.h:158-159` (`NONLEAF`) and `:351-353` (`LEAF`). No other writer of `hHashTables` or `mType` exists in `src/`, `app/`, `test/` (grep); `setTilesFromHolder` (unused) goes through `setTileHost`. Marking `j` at a swap is redundant (the chain re-marks it as the next `i`); harmless |
| A6 `setTileHostNoData` | ✅ | `:586`: the slot by `tileIdx`, a pool tile when the slot is empty, the existing tile otherwise (upstream's `setTileHost` semantics, a ghost slot refined to a leaf keeps its tile), `setTileHost` is it plus the H2D `:574-581` |
| A6 the two upload paths and the table check | ✅ | `syncHostAndDevice :712-731` (generation bump `:714`; full upload at the grid's first synchronisation, after a pool growth since its last, or when the layer count differs `:716-722`; dirty upload otherwise; record cleared; `checkDeviceTables` under `kCheckAdaptUpload`); `syncHostAndDeviceFull :733-784` (upstream's statements); `uploadDirty :795-860` (dirty slots of dirty levels staged pinned, one H2D, `ScatterSlotsKernel :27` per level as 8-byte words so the padding is the host's, tile arrays and counts D2D, the all-tiles list from the first dirty level on); `checkDeviceTables :885-` (every level's whole table, each tile array `[0, hNumTiles)`, counts, all-tiles list, `memcmp`) |
| A6 the occupied-slot compress in the host's scan order, no reduction's order moves | ✅ | `gatherLevel :383-415`, used for dirty levels only `:691`: the first time a full scan recording the slots, then a merge of the recorded slots (none written since) with the sorted unique dirty slots that are occupied now; slot order by construction. This is the spec's text ("gathers the occupied slots of the touched levels in slot order"), closer to it than the plan's `copy_if`. Checked by my scratch ring scan and the Python port (section 1) |
| A6 the reducer resizes only on growth | ✅ | `HAGrid.h:77-90` (`DeviceReducer::resize`), `uploadDirty :858` |
| A7 the pool: slabs appended, no tile moved, the growth logged and tallied | ✅ | `air_tile_pool.h:37-47` (`acquire`: a growth of half the capacity, at least 64 tiles, a stderr line), `:62-76` (`grow`: one `cudaMalloc`, a slab, `NoteGrowth` `:75`), `:51-58` (`reserve`: not a growth), `:59` `growths()`; capacity arithmetic at a slab boundary: `free_` empty exactly when `capacity_` is reached, the new slab's entries pushed on top, `p` handed out first; an out-of-memory throws `CudaBadAlloc` before any state changes |
| A7 the children and ghosts written on the device, each `childTile` applied to a zero-filled tile byte for byte | ✅ | `PoissonGrid.cu:75-100` (`MakeTilesKernel`: zero fill, `mWallBlock` -1, `childTile`'s loops a cell a thread, `mIsInterestArea`, `mStatus`), `:142-173` (`MakeTiles`: jobs through a pinned buffer guarded by an event, one launch on `cudaStreamPerThread`), `:104-140` (`CheckChildren`: P-R14's reference, byte compare over `sizeof(Tile)`); jobs from `PoissonGrid.h:171` (children) and `PoissonGrid.cu:55` (ghosts); `FluidEuler.h:244-257, 265-266, 335` (pool made before the first grid, handed to every grid; `deepCopy` `HAGrid.h:516-535`) |
| A8 one readback a refine or coarsen pass | ✅ (see finding 2) | `PoissonGrid.h:70-72, 135` (all levels' flag kernels from `mMaxLevel` down into one scratch, one `flagsToHost`, then the host loops in the same order), `:321-335` (coarsen). From the nsys trace: 136 of 167 passes in steps >= 10 hold exactly one `cudaStreamSynchronize`; 30 hold five (finding 2) |
| the ledger's `adapt_passes` | ✅ | `FMParticles.cu:264, 285` (`passes`), `FluidEuler.h:731, 736, 967`, `air_solver.cu:779`, `air_ledger.h:110`; 2.476 passes a step over the window (Task 7's profile: 2.46) |
| the two test hooks | ✅ | `air_test_hooks.cu:1010-1016` (`SetNextTilePoolCapacity`, `TilePoolGrowths`), plus `TilePoolAccount` and `ReleaseLabellingAndWallBuildScratch` |
| P1 nothing allocates per tile | ✅ | the per-tile `cudaMalloc` is gone: 75.41 -> 55.68 allocation calls a step is 19.73, Task 6's 19.76; nothing under `adapt` allocates after step 10 but the staging growth |
| P3 one stream | ✅ | every new copy and kernel is on `cudaStreamPerThread`; the air library compiles `--default-stream=per-thread` (`src/air/CMakeLists.txt:58`) |
| P4 nothing allocates inside a capture; the generation bump on every full upload | ✅ | none of the new code runs in a captured region; `mGeneration = NextGridGeneration()` on every synchronisation (`:714`), so a growth-triggered full upload bumps it a fortiori |

The deviations, each against the spec's text:
- **The pool reserved after `init` to 4 x ring x the first grid's tiles** (Ruling 2): holds. A7's capacity formula is a sizing heuristic with a stated growth path; the data (E4: first slab 1,260 tiles, grown once inside `init`, then reserved to
  15,888 tiles = 501.6 MB; v6b: 14,592 tiles = 460.7 MB against 9,192 in use) show the formula far short, and the reserve changes no semantics (no tile moves, a growth stays logged). Cost: finding 4.
- **`compressHost` by occupied slots**: holds, and is the spec's own wording (A6).
- **The upload code as `HADeviceGrid` members**: holds (the spec says where, not as what).
- **`deepCopy` copies tiles device to device** (`HAGrid.h:526-530`): holds; the same bytes, on the air's stream, ordered after the work that wrote the source (a blocking stream, as the legacy `cudaMemcpy` was).
- **`test_air_probe` 50 columns**: needed and correct (`air_ledger.h` appends the column last; the CSV is read by name).
- **The plan's literal `api_allocs == 0`**: read under the ruling, see section 5.
- **New ghosts and children's node tails and `mSerialIdx` zero where the host path left them uninitialised** (concern 3): see section 4.
- **One thrust synchronisation per growing pass** (concern 4): understated, finding 2.

## 3. The acceptance

`test_air_adapt_pool` (a), (b) and the pool account reproduce the report exactly (section 1). (c), "the tile sets per level equal the host's at every step", is as the plan writes it ("part of
(a)'s check, counted per step"): the device tables, tile arrays, counts and all-tiles list equal the host's after every synchronisation, so the tile sets do. From its structure the test fails
without the change in the ways that matter: a missed `markDirty` leaves a device slot stale (every slot of every level is compared), a wrong child fails `CheckChildren` byte for byte, a
pool that cannot grow fails `TilePoolGrowths >= 1` in (b), a leak fails `in_use == ring_tiles`. It does **not** fail if the compress itself is wrong, because host and device are built from the same
`hTileArrays` (finding 1). It also cannot tell a growth-triggered full upload from a dirty one (finding 3).

The other tests: the seven of the brief and `test_couple_facade_smoke` pass here; `test_air_cg_graph`, `test_air_robin`, `test_air_solver_split` assert their own bitwise equalities, which hold;
`test_air_step_errors` passes. The report's 72 of 72 I did not re-run.

## 4. Correctness

- **A stale device table after a growth.** A slab is appended, no tile moves, so the other ring grids' tables stay valid; a grid whose pass grew the pool (or any grid at its next synchronisation:
  `mPoolGrowthsSeen` is per grid, `:716`) takes the full upload, and every synchronisation takes a new generation, so Task 7's cached graphs re-record. (b) grows the pool 11 times and the tables stay equal.
- **A dirty record missed.** Section 2, row 1; the Python port with the marks as in the code reproduces the device table in 18,000 passes. A writer outside the record would be seen by `checkDeviceTables`, which compares every slot.
- **The compress's order.** Slot order by construction; scratch ring scan 737 scans, 0 differences; no reduction over the leaves sees a different order. This covers the deterministic tests' scenes and v6b's moving sheet, not every scene,
  but the argument is structural, not statistical.
- **The per-pass readback against the stream that wrote the flags.** Flags are written by kernels on the per-thread stream (compiled so) and read by `cudaMemcpyAsync` + `cudaStreamSynchronize` on the same stream
  (`HAGrid.h:324-331`). The reordering is exact as the comments say, and I checked it against the kernels: the refine kernel of level i writes only level i's flags and `mStatus`, reads level i+1's ghosts' `mStatus`, which
  level i+1's ghost kernel set earlier in the same descending loop; the ghost kernel does not write the flag array, so reading it after both is the same read; a refined parent's data is final once its level's kernels ran, and no kernel of a lower level writes a
  level-i leaf, so `MakeTilesKernel` (after all kernels) reads what the upstream download read. The coarsen status kernel reads its own tile's `mStatus` only; the host loops touch no device byte.
- **The ghosts' and children's writes racing a concurrent pass.** `MakeTilesKernel` is queued on the stream of the work that read the tiles it overwrites (a tile released by `removeTileHost` is zero-filled only by work queued after the kernels that read it,
  `air_tile_pool.h` header comment); the jobs' pinned buffer is guarded by an event; a child slot that already holds a ghost is overwritten in place, as upstream's `setTileHost` did. One host thread runs the air. What I could not examine: the implicit device-wide
  synchronisations that `cudaMalloc`, `cudaFree` and the pageable `cudaMemcpy` gave the adaptation are gone, so any ordering between the air's stream and the shell's streams that those happened to provide is now only as good as Task 4's I-3 argument (the
  coupled tests and the 1,560-step window ran clean, and the window's K, Newton and PCG counts and leaf-cell count match Task 7's within the usual spread: 1.0787 M against 1.0742-1.0853 M across t5 to t13).
- **The pool's capacity arithmetic at a slab boundary**: section 2.
- **Host readers of the tables** (`getHostTileHolder`, `numTotalTiles`, `maxProbeLength`, `walls.cu:415, 537`, the test hooks): all read `hTileArrays`/`hNumTiles`, equal to the scan's (section 1).
- **Concern 3 (zeros where the host path left bytes uninitialised).** Nothing reads those bytes before it writes them, by the code: `mSerialIdx` is assigned to every tile of a level at the start of `HistogramSortParticlesAtGivenLevel`
  (`FMParticles.cu:865-869`) before the kernel that reads it (`:827`); the node values (entries 512-728 of a channel) come from `CalcLeafNodeValuesFromFaceCenters/CellCenters` (`FlowMap.cu:398`, `robin.cu:861`, `FluidEuler.h:767`) over all leaves; a ghost's cell types are
  written by `CalcCellTypesFromLeafs` step 2 (`PoissonSolver.cu:50-62`) at the end of the advection, its values by `PropagateToChildren`/`PropagateValuesToGhostTiles` before they are read, and the solves fill their channels first;
  `mNeighbors` is `HATileInfo()` (all zero fields) on the host and zero on the device; the dumps write leaf tiles only. A read-before-write would have read stack garbage upstream, so any such reader was already nondeterministic. I did not run a poison test (it
  needs the kernel edited; not done). The IMPORT.md row states this as a fact; it is a checked-by-reading fact.

## 5. The gates

**The adaptation <= 12 ms a step (§4.6): met.** From the air ledgers of the two idle 40-frame windows (1,560 steps each), `adaptive_ms`: **Task 7 37.322 mean / 33.562 median / 102.31 max; Task 8 5.937 mean / 5.830 median / 9.53 max** (steps >= 10: 37.275 -> 5.934), at
2.476 passes a step (2.40 ms a pass). `run.json` of `p1/t8/e4_40f`: verdict `idle`, `why []`, exit 0, 521.8 s, pinned `0xffff`, canary before 7.7 / 21.93 / 57.56, after 7.9 / 21.89 / 56.94 against the idle 7.7 / 21.77 / 57.45 (all within 5 %).
`aero_s7.py report p1/t7/e4_40f p1/t8/e4_40f --baseline baseline/b2_e4_40f` prints 360.6 -> 333.4 ms a step (median 372.2 -> 345.8), air begin 83.3 -> 52.3, Robin 66.6 -> 67.7, commit 20.0 -> 20.4, shell 189.1 -> 191.4, the baseline ratio 1.32x -> 1.43x,
syncs 766.4 -> 606.8, launches 2700.2 -> 2704.1, graph launches 5.7 -> 5.7, allocations 75.4 -> 55.7: the report's row, exactly. The air ledgers of the two windows agree on every counted quantity within run-to-run spread (n_leaf_cells, n_band_tiles, poisson_iters, commit_iters, probe_iters), so the adaptation
did the same work faster. The window is the implementer's run of a tree equal to the commit's source list (`run.json`'s `status`: the same 16 `src` files); the binary itself I could not recover.

**The allocation gate, as ruled (18:45): met for the air, open for the process.** From `p1/t8/e4_2f_counts/ledger.csv`, rows [10:] (68 steps): `api_allocs` mean 55.68, **sum 3,786**, max 76, median 58 (Task 7: 75.41, sum 5,128, max 222). The plan's literal command prints
`api_allocs after step 10: max 76.0` and exits 1; I reproduced it. The debug run's `api_allocs` (`p1/t8/e4_2f_debug`) equal the counting run's step for step (78 of 78). The growth tally from `e4_2f_debug.log`: the only growths after `time step counter 10` are growths 79-82, **4 growths, 6 calls**:
a grid's upload staging, pinned (377,344 bytes, 1 call) and device (377,344, 1), and the two side tables of wall blocks (7,471,104 bytes, 2 calls each; they were 3,735,552). No site grew twice at one size (the staging sizes 297,984, 338,432, 377,344 are three grids'; each side table
doubled once). The per-tile `cudaMalloc` is gone (19.73 a step removed against Task 6's 19.76). **The air's share is 6 calls = the tally's 6**, and 3,780 calls (55.6 a step) are not the air's.
- *The attribution, re-derived.* I rebuilt it from `t8_e4_2f.sqlite` with my own script (alloc/free runtime calls in steps >= 10, innermost NVTX range on the calling thread): 3,786 calls again, of which **6 under `air.begin` (`walls` 4: 2 `cudaMalloc` + 2 `cudaFree`; `adapt` 2: `cudaMallocHost` + `cudaMalloc`)**, 3,312 under `sweep k > shell.solve > ccd`
  (thrust `reduce`, `sort_by_key`, `stable_sort_by_key`) and `commit.shell`, 408 in thrust `exclusive_scan` directly under `step` (6 a step, three non-arena scans per step, matching `src/couple/wall_ops.cu:321, 330, 351`; the air's scans use `ArenaPolicy`, `walls.cu:431, 448`, `components.cu:570`), and 60 directly under `step`,
  whose neighbouring launches in the trace are `couple::k_wall_triangles`, `k_tri_count`, `k_tri_fill`, `k_sort_rows`: the driver's per-wall arrays. The nsys total equals the CUPTI count of the official run.
- *The method's one limit.* Attribution is by the innermost NVTX range, so an air allocation made outside every `air.*` range would land in the bare `step` bucket; here the 60 bare calls resolve to `couple::` kernels by their neighbours, and `test_air_growth_tally (a)` shows an air-only step allocates nothing. The two together make the attribution sound for this window; a
  `--cudabacktrace` run (the plan's own recipe) would make it a proof. 
- *Two things to correct in the wording.* The brief's and the ruling's "twice the growths" does not hold literally: the tally's unit is `calls` (6 for 4 growths: the staging notes are one call each, the side tables two), so the gate's air-side equation is "the air's allocation calls = the tally's calls"; and the process-level equation cannot be asserted until Tasks 14-16 move the shell's
  and the driver's thrust temporaries onto an arena (the controller's 23:35 ruling). Finding 5.

## 6. The boundaries and quality

- No translation unit includes both a contact_solver (C++20) and a Cirrus (C++17) header: the new includes of `HAGrid.h` (`air_tile_pool.h`, `air_crosscheck.h`) are C++17/standard-library headers, and every includer of the `air_*` headers is under `src/air`, `src/cirrus` or `test_air_*`; `test_air_growth_tally` compiles `app/aero_run/api_counts.cpp` (CUPTI, std only) at C++17: clean.
- IMPORT.md: six rows (`HAGrid.h`, `PoissonGrid.h`, `PoissonGrid.cu`, `FluidEuler.h`, `FMParticles.cu`, `FMParticles.h`) with the line numbers of the file before the change and the preamble's "the rows of S7 phase 1 Task 8 ... the lines of commit `7e53b7a`"; `git diff 7e53b7a 4498dc8 -- src test` is empty, so the anchors
  are those of the parent, and I spot-checked about 65 anchors against `4498dc8` (all exact), plus the added include sentence. Every touched Cirrus file has its row.
- No committed scene, config or parameter changed (no `app/` file in the list); nothing under `output/` or `build/` is committed; the trailer is `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>`. The file list is the plan's Step 7 plus what the report names: `FMParticles.h` (the `passes` parameter), `test_air_probe.cu`, and M-2's `test_air_growth_tally.cu`,
  `test/CMakeLists.txt`, `air_arena.h/.cu`, `wall_block.cu/.cuh` (the growth tally's notes, the two side tables as two sites) - the ledger routed M-2 to Task 8. Each is small and explained.
- Style and duplication: the commit follows the file's conventions (the `//aero_solver (S7 ...)` markers, the commented-out upstream lines kept); `uploadDirty` is long but linear and commented; the intended duplication of P-R11 is not flagged. No dead code of substance (`mFullUploads`/`mDirtyUploads` are diagnostics that only the mismatch text reads).

## Findings

1. **Important: the acceptance cannot see a wrong compress, and the report's "cost if wrong" is mistaken.** `test_air_adapt_pool` (c) compares the device tables with the host's (`HAGrid.h:885-`), but `hTileArrays`, `hNumTiles` and `hAllTiles` that `gatherLevel` (`:383-415`) writes are on both sides of
   that comparison; nothing compares them with upstream's full scan of the hash table, which is the spec's own statement of what must hold ("the order the full scan gives ... every reduction's order is unchanged", A6) and the only part of Task 8 the plan did not prescribe (Ruling 4 replaced the plan's `copy_if`). Ruling 4 says a wrong tile array "the 8,083 + 2,597 comparisons would have shown": they
   would not. I checked the property myself (scratch ring scan, 737 scans, 0 differences; the Python port, 18,000 passes, 0 differences), so I judge the code right, but the permanent test should hold it. Fix: under `kCheckAdaptUpload`, in `checkDeviceTables` (or `compressHost`), scan each level's `hHashTables[l]`
   (host only, cheap) and compare field by field with `hTileArrays[l][0, hNumTiles)`; count it as a check and a mismatch; and say so in the IMPORT.md row. Not blocking Task 9.
2. **Minor: concern 4 is understated; A8's "one a pass" holds in 82 % of passes.** In the nsys trace, steps >= 10: 167 adaptation passes, 289 stream synchronisations inside the `adapt` ranges (1.73 a pass, 4.25 a step); 136 passes hold one, 30 hold five (one has three). The five are a pass in which the ring grid's tile count reaches a new high-water mark: both its synchronisations
   (`RefineLeafsOneStep`'s and `SpawnGhostTiles`') run thrust's value-initialising `resize` of `dAllTiles` (`HAGrid.h:806`, a fill kernel and a sync) and of the reducer's `d_data` (`:81`), not "one a growing pass". Cost 4.25 - 2.46 = 1.8 syncs a step of 607, so small; the fix is to size both with a raw
   `cudaMemsetAsync`-free path (a plain device buffer, or the `reserve`d capacity grown through `thrust::uninitialized` storage) so a growth inside the reservation never synchronises.
3. **Minor: the test cannot show which upload path ran.** `mFullUploads`/`mDirtyUploads` (`HAGrid.h:360`) exist but no hook returns them and nothing asserts them; (a) would pass if every synchronisation were a full upload, and (b) would pass if a growth were served by the dirty path (P-R13's "full upload on growth" is invisible). My scratch run shows what they should read: (a) 3 full, 127 dirty;
   (b) 12 full, 36 dirty. Fix: a hook `UploadCounts(solver)` and `assert(dirty > 0)` in (a), `assert(full > 3)` in (b).
4. **Minor: the pool's two sizes.** The first slab (`FluidEuler.h:255`) is 1.5 x ring x 1.25 x the box estimate, which is 1,553 tiles for v6b against a ring of 9,192 and 1,260 for E4 (grown once inside `init`, logged as growth 1), so the plan's formula is dead weight and the reserve (`:335`, 4 x ring x the first grid's tiles) is what sizes the pool: 12 first-grid
   tiles x 33 KB = 0.4 MB per first-grid tile, 461 MB (v6b), 502 MB (E4), 5-6 GB for a scene whose first grid holds 15,000 tiles; v6b's pool is 1.59 x its ring's steady state. Acceptable on a 24 GB card and recorded by the report; the controller should know the figure before the teaser scenes, and a single formula
   (the reserve alone, the first slab small) would be clearer than two.
5. **Minor: the gate needs its tally inside the counting run.** The air-side equation was checked from an `AIR_DEBUG_LOG=1` log of a second run (the debug run's `api_allocs` equal the official one step for step, which makes this sound); the ledger carries no tally column, so Tasks 9-18 cannot assert the air's share from `ledger.csv`. Fix: a `growth_calls` column (or the tally in `run.json`) and the equation
   written as calls, not "twice the growths" (section 5).
6. **Minor: `test_air_growth_tally` is weaker than it reads.** (a) is vacuous for growths (0 calls, 0 notes, 0 sites over steps 3-15: it proves the air-only step allocates nothing, which is worth having, but the equality has teeth only in (b)); the "no site noted twice at one size" assertion (`test_air_growth_tally.cu:68`) keys on the site's name, while the upload staging is per grid, so two ring grids that reach the
   same staging size (`2 x bytes + 256 KB`) would fail it spuriously and, in a longer scene, the gate's identical rule would misfire. Fix: include the grid's pointer in the staging site, or key the rule on (site, size, owner).
7. **Minor: small leftovers.** `src/air/README.md`'s ledger list still lacks `adapt_passes` (it lacked Task 2's six already; one pass over it will do); the pool prints an unconditional stderr line at every `init` ("the tile pool reserved to N tiles") and at every growth, in `aero_run`'s `--quiet` log too (`p1/t8/e4_40f/aero_run.log` lines 2 and 52), where Task 5 moved the per-step lines to the debug level
   (P6): the growth line is the spec's, the reserve line is not; `uploadDirty` sorts the dirty vectors that `gatherLevel` already sorted (`:813` after `:385`, harmless).

C/I/M = 0/1/6
