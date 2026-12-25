# Task 12 report: the shell's synchronisations (the solve's end, the occupancy query, the targets once a step, `set_walls`, the temporaries)

Implementer: a fresh agent, 2026-10-22, on the new machine (CUDA 13.4, VS 2026, driver 610.88,
RTX 4090), in the worktree `.worktrees/s7-shell` (branch `s7-shell`, base 4e87239 = Task 5's code). Code commit: **693f1a8** (15 files,
+473 −139). Hand-back: DONE_WITH_CONCERNS (below). Plan: Task 12, `doc/aero-s7-phase1-plan.md` lines 6625-6885.

## What was built, step by step

**Step 0, the binary before the task.** `build/win-release-double/Release/aero_run_pre_t12.exe` (SHA-256
`bc549ea4e387477a93cd00e4362a25bc9ec8d8c8f2909c7207284168da95f595`), built from the tree at 4e87239 (`git status` clean at the build; the
Task 12 edits, written while the hold was awaited, had been copied byte-exact aside and `git checkout`-ed away for the build, then
copied back and compared: the script `t12_phase1.sh` of the session's scratchpad). Only the `aero_run` target (3 min). It is Task 5's
code, Task 13's reference for the coupled V4 σ_s 55 k8 scene.

**Step 1, the tests.** `test/test_device_arena.cu` as the plan writes it (the includes through the tree's `CCCL_VERSION_GREATER_EQUAL_13_0`
pattern, plus `thrust/equal.h` and the CUDA execution policy header); `test/test_wall_term.cu` (e): `set_walls` stands outside the `try`
(it must not throw), then `throw_if_bad()` inside it must throw `std::invalid_argument` with `set_walls`' message (stricter than the plan:
a throw from `set_walls` fails the test); the header comment of (e) says so. The red compile of the plan's Step 1 was not run as a build
of its own (see deviations).

**Step 2, `cs::DeviceArena`** (S9, P1, P-R20). `src/core/device_arena.cuh/.cu`: `DevicePool` moved unchanged (the same four member
functions) and renamed, plus `std::uint64_t mallocs()` counted at the overflow `cudaMalloc` and at the pool's growth in `reset()`.
`active_set.cuh` includes it and keeps `using DevicePool = DeviceArena;` (the union's own instance, reset per union; `compact_friction`
and `test_active_set_union` are unchanged). The stepper owns `cs::DeviceArena arena_` (declared before the contact system and the wall
term), hands it to the contact system (`set_arena`, at construction) and the wall term (`set_arena`, at `enable_wall_term`), and resets
it in `solve_impl` when `!later` (so in `step()` too). `ContactSystem::Impl::build_incidence`'s scan and `WallTerm::set_walls`' scan are
`thrust::cuda::par_nosync(*arena)` (the `thrust/system/cuda/execution_policy.h` header added to both files). Neither resets the arena.

**Step 3, S8.** `k_fill_incidence` takes `n_vertices` and skips a triangle with an id outside `[0, n_vertices)` (the count kernel's
test); `set_walls` has no `bad.get()` and no throw (the count stays on the device); `WallTerm::throw_if_bad()` (the plan's body),
`d_bad()`, `set_arena()`. `test_wall_term` passes.

**Step 4, S1.** `Stepper::Impl`: a start and an end `GpuEvent` per solve of the open step (`solve_events_`, created on first use, kept;
`n_solve_events_` reset at a step's first solve), `ev_commit_start_/end_`, `step_ms_`, `final_parts_` (kParts doubles) and a pinned
`StepEnd` (`cudaMallocHost` once; the parts and the wall term's bad count). `solve_impl` records the start event; `solve()` and `step()`
record the end (no `cudaDeviceSynchronize`); `cudaMemGetInfo` only when `!later` (kept in `gpu_mem_mb_`, copied into every solve's
`stats`); the final energy is launched (`launch_positional_to(x, base)`, `launch_positional(x, slot)` calls it; `contact->energy_to` into
the same slot layout) and `stats.energy = NaN` until the commit. `commit()`: the event at its first statement, then (after the debug
sweep, which stays) `ev_commit_end_`, two `cudaMemcpyAsync` into the pinned record, one `cudaStreamSynchronize(0)`,
`wall->throw_if_bad()` when the count is non-zero, `stats.energy = e + combine_contact_parts(...)` (`combine_positional_parts` /
`combine_contact_parts` are `combine_positional/contact` on a given array: the same statements in the same order), `stats.time_ms` = the
last solve's interval plus the commit's, `step_ms_` = every solve plus the commit; a `step()` fills `stage_ms` here. `discard()` has no
`cudaDeviceSynchronize`.

**Step 5, S7.** `Stepper::prepare_targets()` (key `(t + h, h)` on the time-based path, `(frame, h)` on the frame-indexed one; cleared by
`commit()`, `set_step()` and `set_time_based()`), `device_targets()`, `held_host()`; `solve_impl` calls it. The driver (`run_step`'s
sheet state) calls `prepare_targets()`, copies `held_host()` into its `held`, builds `known` from it and runs `k_sheet_state` on
`device_targets()` (`k_sheet_state` takes `const real3*` and converts with `to_d3`). The driver's own `target`/`target_d` members and its
`cudaMemcpy` of the targets are gone, and so is `run_step`'s now unused `t_end`.

**Step 6, S4.** `pcg_fused.cu`: the occupancy per kernel variant and the SM count cached in function-local statics, as the plan writes it.

**Step 7, the driver's statistics.** `add_shell_stats` no longer adds `time_ms` or copies `energy`; after `stepper->commit()`:
`shell_sum.energy = last_stats().energy; shell_sum.time_ms = step_time_ms();` (`max_penetration` as before). `shell_ms` is
GPU-event milliseconds (§9.4).

## Deviations from the plan's text, each with its reason

- **`held_host()` returns `const std::vector<int>&`** (the plan writes `std::vector<uint8_t>`): the stepper's mask is `std::vector<int>`
  (`Scene::held_mask_at` fills an int vector and `SceneBuffers::upload_held` takes one), as is the driver's `held`. The driver copies it
  (`held = stepper->held_host()`, n_free ints once a step; empty without held regions, which makes `known`'s test and the `released` loop
  what the all-zero mask gave).
- **The sphere radii are not in `prepare_targets()`**; the block stays in `solve_impl`, run by every solve. A solve blends the anchor
  radii toward the targets (`sphere_ra += alpha (sphere_rt - sphere_ra)`), and a later solve of the same step starts from the radii of
  x^n again (it recomputes them today); caching them would hand the second solve the first one's blended radii. The targets and the
  held mask are what the cache covers.
- **The key is also cleared by `set_step()` and `set_time_based()`** (the plan: by `commit()` and by a change of h; `set_step` is the
  change of h, and the key's first part means `t + h` or the frame depending on the path).
- `GpuEvent` and `PinnedStepEnd` are RAII types (the plan: raw `cudaEvent_t` arrays and a raw `cudaMallocHost`): same behaviour, no leak
  when the stepper's constructor throws.
- **Without an arena the scans stay `thrust::device`**: a `ContactSystem` or a `WallTerm` used on its own (the tests) has a null arena,
  and the scan is the synchronous one it was.
- `set_walls` zeroes `bad` for every call (also `n_tri == 0`), so that a stale count of an earlier call never survives a call without walls.
- **The plan's build command `--target contact_solver ...` fails here**: `contact_solver` is not an MSBuild target of the VS generator
  (`MSB1009: contact_solver.vcxproj does not exist`); built `cs_device cs_host aero_couple cs_run aero_run test_device_arena
  test_wall_term`, then the whole tree. The first build with a new test file also needs a second invocation: the glob re-configures at
  the first and the target list was fixed before.
- **Step 1's "FAIL to compile" build was not run**: the tests and the code were written together; the tree at 4e87239 has neither
  `core/device_arena.cuh` nor `throw_if_bad`, so the red is trivial. The first build with the edits was green.
- `t_start` (the stepper's host clock of a solve) is removed with its last readers.

## Test results (under HOLD.t12, 2026-10-22)

- Build: `cs_device cs_host aero_couple cs_run aero_run test_device_arena test_wall_term` 1 min, the whole tree 3 min, both green.
- The two new tests: `(a, b) cycle 0: 1 cudaMalloc(s), capacity 0 bytes`, `(a, b) cycle 1: 0 cudaMalloc(s), capacity 6400 bytes`,
  **`test_device_arena: OK`**; `test_wall_term`: `(e) refused: WallTerm::set_walls: a vertex id outside [0, 19) in 1 of 20 triangles`
  (from `throw_if_bad()`), `(e) ... the walls again: energy bit for bit`, **`test_wall_term: OK`**.
- `ctest -E test_air_open_sides -j 1 --timeout 1800`: **100 % tests passed, 0 tests failed out of 68** (370 s; 69 tests with the heavy one).
- `aero_s7.py uncoupled --tag p1/t12 --cs-run <the worktree's cs_run>`: card_shuffle_20 21/21, card_shuffle_probe2 61/61, cube_on_slope 151/151,
  sphere_in_sphere 151/151, two_cubes_momentum 101/101; last line **`TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing;
  stats.csv: 0 cells differ`** (so `energy` and the 23 other non-timing columns are bit for bit; `time_ms` changed basis).

## The measurement (Step 9; `doc/aero-s7-measurements.md` §2.2, the row and its paragraph)

`p1/t12/e4_40f` idle (631 s) and `p1/t12/e4_2f_counts` (untimed); `--before p1/t5/e4_40f`:

| | Task 5 (`p1/t5`) | Task 12 (`p1/t12`) |
| --- | ---: | ---: |
| ms a step / shell / air / Robin / commit / driver | 400.4 / 191.2 / 87.9 / 93.4 / 26.3 / 1.5 | 402.8 / 191.7 / 88.9 / 94.1 / 26.4 / 1.6 |
| syncs a step (CUPTI) | 1,004.57 | **975.04** (−29.5) |
| allocations a step (CUPTI) | 556.91 | **527.38** (−29.5) |
| launches a step | 14,323.07 | 14,323.07 |

The counting runs are the same 78 steps with the same work (4.59 solves, 9.18 outer iterations, 22.94 Newton steps, 14,323 launches),
so the counts compare directly. The accounting (the counter lists `cudaDeviceSynchronize`, `cudaStreamSynchronize`, `cudaEventSynchronize`,
`cudaMemcpy`, `cudaMemset` as syncs; `cudaMalloc`, `cudaFree` and their variants as allocations): allocations −29.5 = 14.77 scans a step
(13.77 incidence scans, 9.18 outer iterations' + 4.59 solves' `linearize`, and the wall term's 0.995) at their `cudaMalloc`/`cudaFree`
pair; syncs −29.5 = 14.77 scan `cudaStreamSynchronize` + 4.59 solve-end `cudaDeviceSynchronize` + 4.59 final-energy `cudaMemcpy` + 3.59
repeated target uploads + 1 driver target upload + 0.995 wall bad-count `cudaMemcpy`; the commit's `cudaDeviceSynchronize` became the
step-end `cudaStreamSynchronize` (net 0). The sum closes with the measurement to 0.01. Not in either number: the occupancy queries (S4,
3 API calls a PCG solve, about 69 a step) and `cudaMemGetInfo` (S1, 4.59 → 1 a step); the counter does not list them.

Before/after of a step, by the item: solve end `cudaDeviceSynchronize` 4.59 → 0; final energy `cudaMemcpy` 4.59 → 0 (one
`cudaMemcpyAsync` pair and one `cudaStreamSynchronize` at the commit, as the commit's old sync); `cudaMemGetInfo` 4.59 → 1; target
evaluation and upload 4.59 + 1 (driver) → 1; occupancy/`cudaGetDevice`/`cudaDeviceGetAttribute` per PCG solve → once per run; scans:
`cudaMalloc` + `cudaFree` + `cudaStreamSynchronize` × 14.8 → 0 in the steady state (the arena grows at a step's first solve when the
last step's demand exceeded it).

**The time gain is not resolved.** `shell_ms` 191.7 against 191.2 (the ledger, steps after the 10th: 192.2 against 191.8), the shell's
work the same to 0.07 %; the step is 0.6 % longer, and the air (+1.1 %) and the Robin solves (+0.8 %), which this task does not touch,
move more than the shell: the window-to-window spread is of the order of 1 %, the plan's 0.5-1.5 ms a step is 0.1-0.4 % of the step.
The task's measured gain is the counts.

## Rulings

- Ruling: the sphere radii stay per solve outside the targets' cache — a solve blends the anchor radii, a later solve must start them
  at x^n's — cost if wrong: none in the committed scenes (the coupled scenes have no spheres); a spheres scene with a cached radius
  would read the blended anchor on its second solve.
- Ruling: `held_host()` is an int vector and the driver copies it — the stepper's and the driver's masks are int vectors, converting to
  bytes would add a pass — cost if wrong: a 32 KB copy a step.
- Ruling: a null arena keeps the synchronous scan — the tests drive `ContactSystem`/`WallTerm` without a stepper, and an arena nobody
  resets would grow into overflow blocks for ever — cost if wrong: a test's scan synchronises, as at 83a5db6.
- Ruling: Step 0's binary is the `aero_run` target built from the clean 4e87239 tree with the edits set aside (byte-compared copies),
  not built before writing the edits — the edits were written while the hold was awaited and the tree is the same — cost if wrong: none
  (the tree was clean at the build, `git status` empty in the log).
- Ruling: the commit's own interval ends at `ev_commit_end_`, recorded before the readback's copies (the plan's order) — the interval is
  then the commit's work, not the wait for the step-end copy — cost if wrong: `step_time_ms()` is short by the readback's copy time.
- Ruling: the window was not repeated although its canary after read +4.9 % on the air step (the neighbouring Task 5 fix round's build
  ran from 16:47 inside the window; the tool's verdict is idle) — the result is "no resolved time change" either way, the controller
  re-measures at the merge — cost if wrong: a rerun of 11 minutes.
- Ruling: the report is committed apart from the code commit — the code commit is the plan's Step 10 list exactly — cost if wrong: none.

## Concerns

- The shell's time gain is below the 40-frame window's resolution (above); the plan's "≈ 0.5-1.5 ms" is an estimate that the window
  cannot confirm or deny. The counts moved as the plan expects (more than its "≈ 5 per shell solve").
- **The wall term's bad-vertex check now fires at the shell's commit** (`Stepper::commit()` throws `WallTerm::throw_if_bad()`'s message
  after the shell has closed its step and before the air's commit), not at sweep 1's `set_walls` with the step still open. The coupled
  runner treats it as fatal; a caller that caught it and `discard()`ed would find the shell committed. The plan accepts it ("the step is
  lost anyway"); the coupled driver's ids are the shell mesh's own triangles. The wall term's other kernels read `x[id]` per triangle
  without a check, so a caller that cannot vouch for its ids must call `throw_if_bad()` before use (the test does).
- `last_stats().energy` is NaN and `time_ms` 0 between `solve()` and `commit()`; nothing in the tree reads them there (checked: the
  driver and the tests read after `step()`/`commit()`), but a new reader must know (stated in `stepper.h`).
- `discard()` no longer synchronises: an asynchronous error of its restore kernels surfaces at the next synchronisation.
- The step-end `cudaStreamSynchronize(0)` waits for the legacy stream and the blocking streams (the PCG's, the air's per-thread default
  stream) but not for a non-blocking stream; none is used in the tree. Tasks 13/14, which move the Newton step to the PCG's stream,
  keep the same property if that stream stays blocking.
- The occupancy cache is process-static per kernel variant and assumes one device for the run.
- The coupled path's equivalence (the shell's states bit for bit, `energy`) is covered here by the 68 ctest cases (the `test_couple_*`
  family included) and, for the legacy profile's shell, the 485-file check; the deterministic coupled V4 comparison against
  `aero_run_pre_t12.exe` is Task 13's.
- `HOLD.t12` periods: 16:23:10-16:26:16 (the baseline build), 16:26:41-16:27:46 (the failed target list), 16:28:07-16:38:55 (build, tests,
  the 485-file check), 16:39:25-16:39:26 (the tests' key lines); the measurement ran without a hold of mine (the tool waits for the
  others' holds: HOLD.t5 and HOLD.rr5 delayed the counting run by 20 minutes).
