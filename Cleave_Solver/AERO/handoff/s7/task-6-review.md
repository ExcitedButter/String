# Task 6 review: the air's pre-allocated scalars and scratch (A3, P1)

Reviewer: sonnet, 2026-10-22, on `s7-perf` (Task 6 = `fe41cea` on `fce080f`; the tree has since been merged with Task 12, `47dbf7b`, which touches
no file of this task). I read the brief and `env.md`, the plan's Task 6 (lines 4353-4660), the Global Constraints and P-R11/13/19/20, the spec's
§6.0 P1/P4, §6.1 A3, §3.4's first row, §4.6's gate, the report, the whole diff (`git diff fce080f..fe41cea`, 24 files), Task 5's re-review
(N1) and the ledger. I fixed nothing and committed nothing.

**Spec: ✅**  **Quality: Approved**  (0 Critical, 1 Important, 5 Minor)

## 1. What I verified by running

All under `HOLD.r6` (taken 18:27:58, released 18:36:33), after Task 13's `aero_run_pre_t12.exe` run had ended and two polls 37 s apart showed no
`aero_run`/`cs_run`/`air_run`/`aero_run_83a5db6`/`aero_run_q2` process and no `TIMED_RUN_IN_PROGRESS`. No build: the binaries are the
implementer's final build, and I checked that it is clean (section 4, concern 2).

- The brief's subset, `ctest ... -R "test_air_robin|test_air_solver_split|test_air_box_equals_smokesphere|test_air_components|test_air_snapshot|test_air_step_errors|test_couple_facade_smoke" -j 1`:
  `100% tests passed, 0 tests failed out of 7`, `Total Test time (real) = 27.91 sec` (box_equals_smokesphere 1.54 s, components 2.17, robin 5.29,
  snapshot 4.84, solver_split 6.60, step_errors 1.72, couple_facade_smoke 5.75). No first-launch block (no 126) on any binary.
- The whole air, couple and aero set, `-R "test_air|test_couple|test_aero" -E test_air_open_sides`: `100% tests passed, 0 tests failed out of 30`,
  `Total Test time (real) = 238.70 sec` (every `test_air_*` but the heavy one, the 7 `test_couple_*`, `test_aero_run_options`).
  Bitwise by their own assertions: `test_air_robin` (i) (a random b of order 1, 1e-3, 1e3 gives the same x bit for bit through `solve`, which scales
  by 2^±10, and through upstream's `solvePcg`: both signs of k), `test_air_solver_split` (the Driver's equality), `test_air_box_equals_smokesphere`
  (the smoke-sphere oracle, §3.4's named test for A1-A3), `test_air_snapshot`, `test_air_components`, `test_air_gauge`, `test_air_probe`,
  `test_air_walls`, `test_air_step_errors`.
- The counting run `p1/t6/e4_2f_counts/ledger.csv`, recomputed (rows `[10:]`, 68 steps): `api_allocs` **max 254.0, mean 105.294, min 76, median 94**;
  Task 5's `p1/t5/e4_2f_counts` the same way: mean 556.912, max 756. Steps above 150: 11, 12, 25, 56, 57, 58. The report's numbers are exact.
- The report's split, recomputed from the nsys trace it kept (`output/s7/p1/t6/nsys/t6_final_e4_2f.sqlite`, 78 `step` ranges): in steps 10-77 the
  1,344 allocations inside `air.begin > adapt` are all **33,104 B**, one `Tile` each (19.76 a step, Task 8's); the other air ranges hold 14
  allocations and their 14 frees (label 8 allocations: 5.56 MB x3, 5.37 MB x2, 0.54 MB, 2.6 KB, 1.3 KB; walls 7.47 MB x2; reseed 11.6 MB; particles 5.3 MB;
  p2g 8 KB; air.begin 1.9 KB) = 28 calls = 0.41 a step; the rest (5,788 calls = 85.1 a step) is `shell.solve`, `ccd`, `commit.shell`,
  `sweep 1` and the bare `step` range, all thrust temporaries of the shell and the driver (Tasks 12 and 16). **No air range other than the tiles
  allocates every step**: `robin`, `probe`, `commit.air`, `sweep N` outside `shell.solve` hold none.
- `p1/t6/e4_40f/run.json`: `verdict idle`, `why []`, pinned 0xffff, 617.5 s, exit 0, canary before 7.6 / 21.84 / 56.15, after 7.7 / 21.94 / 56.74
  (idle 7.7 / 21.77 / 57.45). `aero_s7.py items --task 6 --run p1/t6/e4_40f --counts p1/t6/e4_2f_counts --before p1/t5/e4_40f` reprints the report's
  row exactly: `394.6 | 191.1 | 85.0 | 91.3 | 25.7 | 1.5 | 949 | 14311 | 0 | 105.29 | 1.01x`; Task 5's window `400.4 | 191.2 | 87.9 | 93.4 | 26.3`, also
  `idle`. -5.8 ms a step against the expected 5-10 (the low end).
- The device `frexp` rule against the host's (the scratch program `scratchpad/frexp_check.cu`, `ScaleExponentKernel`'s body against the removed host
  code): 216,896 values (every binary exponent from -1080 to 1030 with eight mantissas each, subnormals, `DBL_MIN`/`DBL_MAX`, 200,000 random bit
  patterns, 0, -0, inf, NaN, -1): **0 mismatches**.
- The arena on its own (scratch program `scratchpad/arena_check.cu`, `air_arena.cu` compiled with `--default-stream per-thread`): (1) 20,000
  random allocate/deallocate operations with up to 40 live blocks of 16 B to 64 MB, each block filled with a tag and probed before it is given back:
  no live block was ever overwritten, no two live ranges overlap; (2) a request creeping 100 MB -> 202 MB in 4 KB steps over 25,000 steps beside a
  steady 46 MB one: **5 growths**, device memory held did not rise over the level before (the growth released the cache it outgrew); (3) 300 rounds of
  `exclusive_scan`, `stable_sort_by_key` and `remove_if` on `par_nosync(Arena())` back to back, sizes 1e3 to 2e6, with no synchronisation between
  the calls (so each reuses the previous call's block): all results equal the CPU's; (4) `raw()` keeps its pointer while the size fits the quarter
  of headroom. Nothing of these is committed (none was asked).

## 2. Spec compliance (item by item)

| item | verdict | where |
| --- | --- | --- |
| `air::DeviceArena`: `allocate`/`deallocate`/`raw`, the cache, growth logged and counted | ✅ | `src/air/air_arena.h`, `air_arena.cu:38-92`; log under `AIR_DEBUG_LOG`, `growths()` (see I-1: nothing reads it) |
| `air::SolverScratch`: allocated once, never moved, pinned mirrors | ✅ | `air_arena.cu:101-124` (function-local static, `cudaMalloc`/`cudaMallocHost` once; no destructor frees) |
| `Dot`, `InteriorCount`, `VelocityLinfSync` through scalars 0/1/2, one pinned readback each | ✅ | `PoissonGrid.cu:218-226`, `:311-322`, `:467-476`; each synchronous and done before return: no two users of a slot in flight; slots 3 and 4 untouched |
| `LeafAbsMaxAsync` (cub max, slot 0), the exponent on the device, the same kernels in the same order | ✅ | `GMGSolver.cu:481-492`, `:495-504`, `:509-516`, `solve` `:525-538`; `d_tmp(10)`, `bmax_d`, `k_d` `GMGSolver.h`; the frexp rule verified bitwise above; `ldexpf(float, int)` unchanged, `k = sign * *kp`, an early return for k = 0 leaves the bits as the skipped launch did |
| one `GMGSolver` per solver | ✅ | `FluidEuler.h:94` (`mSolver`), `projectSolve` sets both pointers before each solve; `SolveWallsClosed(GMGSolver&, grid)` `robin.cu:670` sets both to nullptr; the probe passes `mFluid->mSolver` `air_solver.cu:846`. Every scalar is written before it is read in a solve (`gamma_d` by `DotAsync`, `alpha_d`/`beta_d`/`gamma_old_d` by `TernaryOnArray`, `fp_d` by `DotAsync`, `mean_d`/`count_d` by `MeanAsync`, `bmax_d`/`k_d` by the max and the exponent kernel), so a reused solver carries nothing into a solve; no two solves overlap (one host thread, one stream) |
| the flag and build vectors as members | ✅ | `HAGrid.h` (`dFlagScratch`, `hFlagScratch`, `flagScratch`, `flagsToHost`, `reserve` of `dAllTiles` and the reducer at the hash capacity); `PoissonGrid.h:46-52`, `:90`, `:282-292`; `FluidEuler.h:517-519`; `walls.h` `WallBuildScratch`, `walls.cu:568-634`; `boundaries.h` `SolidState`; `components.h` `table_walls`/`table_sides` |
| every thrust and cub call of the step on the arena | ✅ | the plan's table (`EraseInvalidParticles` `FMParticles.cu:325`, `RunExclusiveScan` slot 1, `copy_if`s `walls.cu:577,580`, `components.cu` `copy_if`/`stable_sort_by_key`/`copy_if`) and the sites beyond it (`walls.cu:436-453`, `:571`, `:756`; `components.cu` gather/scans/count/sequence; `FMParticles.cu:909,915`; `snapshot.cu:24`); the trace shows none left in the air except the tiles' `cudaMalloc` |
| arena growth by a quarter, freeing of the outgrown size class (Ruling 1) | ✅ | `air_arena.cu:34,38-63,73-89`. Keeps the arithmetic (it only moves temporary storage) and the plan's intent (P1's "high-water growth"); tested above (bounded over 25,000 steps; a freed block is idle because `cudaFree` waits for the device). No oscillation between two call sites: a site's growth frees only blocks smaller than its own request, and a smaller site is then served by the larger block or grows once |
| `mDryerCounts` in `FluidEuler` (Ruling 3) | ✅ | `FluidEuler.h:97,140`, `boundaries.cu:240-251`: `UpdateDryerAreas` is called from Cirrus's `applyVelocityBC`, which cannot reach `AirSolver`'s `SolidState`; zeroed per call by `Zeroed(counts, m, 0)` on the stream, read back by a synchronous copy after the kernel |
| `Particle` trivially relocatable (Ruling 4) | ✅ | `FMParticles.h:49`: ints, `uint64_t`, `double`, `Vec`, two `Eigen::Matrix3<float>`: plain data, no pointer, no member with a non-trivial move (Eigen's fixed-size matrix owns an inline array); thrust then copies the reseeded particles as bytes; only the padding bytes (4 after `idx_in_voxel`) can differ and nothing reads them (`p.pos == Vec(NODATA...)` compares members) |
| the extra sites (labelling, triangle lists, sheet upload, histogram sort, robin uploads, snapshot buffer) | ✅ | each keeps the kernels and the order; the integer scans, the stable sort, the max and the `copy_if`s are deterministic and exact |
| `air_arena.h` includes no Cirrus header | ✅ | `<cstddef>`, `<cuda_runtime.h>` only; no TU includes both a contact_solver and a Cirrus header |
| N1 of Task 5's re-review, folded | ✅ | `air_solver.cu:734-750` (`step_record_error()` returns the exception, `check_step_record()` rethrows) and `:960-985`: the copy, the synchronisation and `ThrowStepError` run after `RestoreFluidSnapshot` and **before** `drop_step`, so `mSheet->host_walls` still names the wall; the throw is last. It cannot throw twice: `mRecordRead` is set first (`:735`, also on a failed copy), `late` is rethrown once, and a commit that threw at its read leaves `mRecordRead` set so the discard skips the read. A discarded or failed `begin_step` is read (`dropped && !mRecordRead`): its first error is not lost. A failed copy or synchronisation is caught into `late` and thrown last too |
| the boundaries: IMPORT.md, scenes, `output/`, trailer | ✅ | the eight Cirrus files touched (`HAGrid.h`, `PoissonGrid.cu`, `PoissonGrid.h`, `GMGSolver.h`, `GMGSolver.cu`, `FluidEuler.h`, `FMParticles.cu`, `FMParticles.h`) each have a row with the line numbers of the file before the change (I spot-checked every anchor against the diff hunks: all agree; `git diff 7fbdbd7 fce080f -- src` is empty, so 7fbdbd7's numbers are fce080f's) and the preamble names Task 6 and `7fbdbd7`; no file under `app/config`, `asset` or `output/` in the commit; the trailer is the one `env.md` gives |

## 3. Findings

1. **Important (for the controller's ruling on Tasks 8 and 19, not a defect of the code): the "0 allocations after step 10" gate cannot be met
   by the tiles alone, and the air's high-water growths are neither logged nor counted outside the arena.** `p1/t6/e4_2f_counts` shows 14
   allocations + 14 frees in the air at steps 10, 11, 54 and 56 (by size and range: the labelling's arrays, 8 allocations of 5.56 MB x3, 5.37 MB x2, 0.54 MB and two small ones; the wall blocks' two side tables, 7.47 MB x2; the reseeding's per-cell counts, 11.6 MB; the particle records, 5.3 MB; the P2G's tile offsets, 8 KB; one small array; the names are the report's, the trace gives ranges and sizes, not vector names): thrust vectors and `WallBlockArray`s doubling as the grid and the band grow. P1 allows
   them ("at a high-water growth (logged; the only allocation)"), but §4.6's gate and Task 8's Step 6 assertion (`a.max() == 0` over `[10:]`, plan
   line 5523, "a non-zero names its site ... and the site is fixed in this task") will read them as failures: Task 8's run would end with max 14
   at steps 54 and 56 even with the tiles gone. And the "logged" part holds only for `air::DeviceArena` (`AIR_DEBUG_LOG`); the growth of
   `AtLeast`/`Zeroed` (`walls.cu:75`, `boundaries.cu:29`), `AssignGrown` (`robin.cu:44`, `components.cu:60`) and the labelling's `resize`s
   prints nothing, and `DeviceArena::growths()` (`air_arena.cu:91`) has no reader. Fix, one of two: reserve those arrays once at the hash capacity (as
   `dAllTiles` is, `HAGrid.h:605`) or with a generous first-use headroom, so that E4 and the glide never double after step 10; or have the gate
   count what it means (allocations per step excluding logged growths: a growth counter in the ledger or the debug log read by the assertion) and
   say so in P1/§4.6/Task 8. The first costs memory and an upper bound per array; the second is a text and a counter. I recommend the second
   for the labelling's and the particles' arrays (their size follows the scene) and the first where a bound exists (the side tables, the P2G offsets).
   The implementer raised this as concern 3 and measured it correctly.
2. **Minor: no test of `air::DeviceArena` itself.** The plan asks only for the existing suite and the counting run, so this is not a miss, but the
   cache's three properties (no block handed out twice, a bounded cache under a creeping size, correct results with unsynchronised reuse on
   `par_nosync`) are exercised only through the coupled runs. My scratch checks (section 1) are 120 lines; a `test_air_arena` along those lines
   would pin them for Task 7, which will rely on the pointer stability (see the notes).
3. **Minor: N1 has no test.** `test_air_step_errors` (a)-(b) inject through the commit's read; no case discards or restores a step whose
   record carries an error (the datum-write message with `(tile, cell, axis)` is the one N1 is about). The re-review already noted the same gap
   for M-1. A case with `discard()` after an injected datum error, asserting the full message and that a second `discard`/`restore` does not throw,
   would close it.
4. **Minor: duplicated helpers.** `ArenaPolicy()` is the same one-liner in `walls.cu:82` and `components.cu:55`; `AssignGrown` is the same function in
   `robin.cu:47-51` (`std::distance`) and `components.cu:60-64` (`last - first`); `AtLeast` (`walls.cu:75`) and `Zeroed` (`boundaries.cu:29`) differ by
   the memset. P-R11 does not cover these (they are not reference paths). A small `air_scratch.cuh` (thrust included; `air_arena.h` itself must stay
   thrust-free) would hold the three.
5. **Minor: `snapshot.cu:24` loses the CUDA error text.** The `DeviceBuffer` that was `CheckCuda(cudaMalloc(...), "cudaMalloc of the compact buffer")`
   now gets its block from `Arena().allocate`, which throws a bare `std::bad_alloc` on an out-of-memory; the message
   `air snapshot: cudaMalloc of the compact buffer: <cuda error>` is gone. Wrap the call or have `allocate` throw `std::runtime_error` with
   `cudaGetErrorString`.
6. **Minor: the unchecked `cudaFree`s in `air_arena.cu:53,79`** drop an asynchronous error that `cudaFree` returns (it synchronises the device
   first). The error is sticky and the next `CheckCuda` reports it, so nothing is lost today; a `(void)` and a comment, or a check, would say
   so.

## 4. The implementer's concerns, weighed

1. **Smart App Control.** An environment matter (`env.md`). My 30 test binaries (some relinked at 17:59, the rest from 17:35) all started at once.
   The night queue's binary is a copy, `aero_run_q2.exe` (18:19), which the controller made; I did not touch it.
2. **Stale objects.** The final build was clean: every `air` object (`PoissonTile.obj` 17:33:44 to `air_test_hooks.obj` 17:34:52, `air.lib`
   17:34:54) and every `test_air_*` object (17:35:03-17:35:30) is newer than the touch of every air and Cirrus source (17:33:35), and no source of the
   commit is newer than that (the headers 17:08-17:30, the sources 17:33:35). Nothing outside `src/air` and `src/cirrus` includes a header that
   changed layout (`aero_simulator.cu` and `app/aero_run` see the air through `air_facade.h`; `app/air_run` and the `test_air_*` were rebuilt).
3. **The 0-after-step-10 gate against the doublings.** Finding 1.
4. **Queue 2's glide on this tree's binary.** Arithmetic-neutral by the tests, and I found no reason to doubt it: the max is exact in any order and
   the exponent is bit-equal on 216,896 values; the scalars are written before read; `Particle`'s relocation copies every member; the other changes
   move temporaries and allocations only. What the glide adds is the first 25,000-step run of the arena and the grown-array paths: watch the
   device memory (`nvidia-smi`) over the first hours; my 25,000-step arena simulation holds it flat, and E4's cache is about 0.1-0.2 GB.
5. **A test probe outside the hold.** A protocol slip with no effect (the 0.2 s `test_accd.exe`, no simulation process running); no finding.

## 5. Notes for Task 7 (not findings)

The arena's `allocate` frees cached blocks and `cudaMalloc`s on a growth, and `raw()` replaces a slot's block when it grows: both are illegal inside
a stream capture and move the addresses a captured graph holds. Task 7 must reserve (the plan's `reserve`/`epoch`) before it captures anything that
calls `LeafAbsMaxAsync`, `CountLockedLeafTilesAsync` or a `par_nosync(Arena())` thrust call, or keep those outside the captured region. The reuse of
a freed block without synchronisation holds because every user is on the per-thread default stream (the air library's flag); a user on another
stream (the second-stream probe, §7.5) needs its own slot or a sync.

C/I/M = 0/1/5
