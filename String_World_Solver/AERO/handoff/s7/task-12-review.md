# Task 12 review: the shell's synchronisations (S1, S4, S7, S8, S9, P1)

Reviewer: a fresh sonnet reviewer, 2026-10-22, worktree `.worktrees/s7-shell` (branch `s7-shell`), code commit 693f1a8 on 4e87239, report 234f4db.
Read in full: the review brief, `env.md`, plan Task 12 (lines 6625-6885) with the Global Constraints and P-R20/P-R24, spec §6.0 P1 and
§6.2 S1/S4/S7/S8/S9, §9.4, the report, the whole diff `4e87239..693f1a8`, and the touched files as they stand (stepper.cu, stepper.h,
aero_simulator.cu, wall_term.cu/.cuh, pcg_fused.cu, contact_system.cu, device_arena.cu/.cuh, the tests).

**Spec: ✅**
**Quality: Approved**

No Critical and no Important finding. Four Minor findings (a test gap, an over-promising comment, one duplication, two nits) and
notes for Tasks 13/14.

## What I verified by running (under HOLD.r12, 17:36:42-17:52:16; no `aero_run`/`cs_run` process and no `TIMED_RUN_IN_PROGRESS` on two polls)

- `ctest --test-dir .../s7-shell/build/win-release-double -C Release -R "test_device_arena|test_wall_term|test_stepper|test_couple_sweeps|test_couple_redo" --output-on-failure -j 1`:
  `100% tests passed, 0 tests failed out of 7` (test_couple_redo 3.70 s, test_couple_sweeps 1.90 s, test_device_arena 0.11 s,
  test_stepper_elastic 0.16 s, test_stepper_impulse 0.14 s, test_stepper_solve_commit 0.80 s, test_wall_term 0.16 s).
- The two new tests' own lines: `(a, b) cycle 0: 1 cudaMalloc(s), capacity 0 bytes` / `(a, b) cycle 1: 0 cudaMalloc(s), capacity 6400 bytes` /
  `test_device_arena: OK`; `(e) refused: WallTerm::set_walls: a vertex id outside [0, 19) in 1 of 20 triangles` (thrown by
  `throw_if_bad()`, `set_walls` itself outside the `try`) / `(e) ... the walls again: energy bit for bit` / `test_wall_term: OK`.
- `aero_s7.py uncoupled --tag p1/t12_review --cs-run <the worktree's cs_run>`: card_shuffle_20 21/21, card_shuffle_probe2 61/61,
  cube_on_slope 151/151, sphere_in_sphere 151/151, two_cubes_momentum 101/101; last line `TOTAL 485 reference bgeo files: 485 identical, 0 differ,
  0 missing; stats.csv: 0 cells differ`.
- **Beyond the brief (closes the report's concern 6 for the V4 scene): the coupled V4 σ_s 55 k8 check of Task 13's Step 4b, run now.**
  `aero_run_pre_t12.exe` (the build at 4e87239, sha256 bc549ea4...) against the worktree's `aero_run.exe`, `app/config/aero/v4_sigma_55_k8.json`,
  `--frames 3`, `--profile s7` (30 ledger rows) and `--profile legacy` (309 rows), run directly (see the process note below), outputs in
  `output/s7/p1/t12_review/v4_55_k8_{s7,legacy}_{before,after}`: for both profiles `ref_files 4, identical 4, differ 0, missing 0,
  stats_cells_differ 0` and `sheet.csv identical: True`; and the ledger's 53 non-timing columns (every column but `*_ms` and `api_*`) are
  equal as text in every row of both profiles. So the shell's states, the final `energy` of the `solve()`+`commit()` path, the held/known
  logic and the driver's sheet state on the stepper's targets are bit for bit those of Task 5's build on this scene. (This does not
  replace Task 13's formal Step 4b, which also covers the later tasks' edits.)
- The report's counts, recomputed from `output/s7/p1/t12/e4_2f_counts/ledger.csv` and `.../p1/t5/e4_2f_counts/ledger.csv`, rows from step 10 on
  (68 rows): Task 12 syncs 975.04 / allocations 527.38 / launches 14,323.07; Task 5 1,004.57 / 556.91 / 14,323.07; the difference is
  29.53 on both counts and 0 on launches. The same 78-step runs (4.61 solves, 9.22 outer iterations, 23.06 Newton steps over steps > 10).
  The report's accounting (14.77 scans + 4.59 solve-end syncs + 4.59 final-energy readbacks + 3.59 repeated target uploads + 1 driver
  upload + 1 wall bad-count read = 29.54) closes against the code: each of those calls is gone in the diff.
- `git diff --check 4e87239..693f1a8` clean; the sources in the diff all predate the binaries (mtimes 16:26:15-16 against the builds at
  16:27-16:30), so the binaries I ran are 693f1a8's.

## 1. Spec compliance, item by item

| Item | | Where | Note |
| --- | --- | --- | --- |
| S1 the solve ends on an event | ✅ | `stepper.cu:624-632` (`solve()`: `end_solve_event()`, no `cudaDeviceSynchronize`), `:618-623` (`step()`), `:343-351` (the pair per solve), `:795-798` (`n_solve_events_` reset at `!later`, start recorded) | events are `GpuEvent` members created on first use and kept (vector of pairs; the pair count grows only when a step has more solves than any before) |
| S1 final energy launched, read with the step-end readback | ✅ | launch `:977-983`; readback `:661-668`; combine `:372-388` | see §2 for the bit-for-bit argument |
| S1 `cudaMemGetInfo` once a step | ✅ | `:961-966` (`!later`, kept in `gpu_mem_mb_`) | |
| S1 commit's and discard's synchronisations gone | ✅ | commit: `cudaStreamSynchronize(0)` at `:665` is the step-end readback itself (net 0, as the plan says); discard: `:683-713`, none | |
| S4 occupancy once per variant | ✅ | `pcg_fused.cu:257-269` as the plan writes it | no other occupancy/`cudaGetDevice`/`cudaDeviceGetAttribute` query remains in the shell (grep) |
| S7 targets and held mask once a step, shared with the driver | ✅ | `stepper.cu:749-768` (`prepare_targets`, key `(t_end or frame, h)`), `:810-827` (solve calls it), accessors `stepper.h:174-176`, driver `aero_simulator.cu:553-562` | the driver's own `target`, `target_d` and `cudaMemcpy` are gone; `k_sheet_state` reads the stepper's `x_target` |
| S8 `set_walls` check deferred, fill skipping a bad triangle | ✅ | `wall_term.cu:152-170` (fill skips with the count kernel's predicate), `:245-292` (no `bad.get()`), `:294-305` (`throw_if_bad`, the plan's body), `d_bad()` `:306` | `set_walls` now also zeroes `bad` for `n_tri == 0` (harmless, named in the report) |
| S9/P1 `cs::DeviceArena` in `src/core`, moved unchanged + counter | ✅ | `core/device_arena.cuh/.cu` (the four members identical to `active_set.cu:111-142` of 4e87239 apart from `++mallocs_` at the overflow `cudaMalloc` and in `reset()`'s growth), `active_set.cuh:29-33` (`using DevicePool = DeviceArena;`) | |
| S9/P1 the stepper's arena reset per step, handed to both consumers | ✅ | owned `stepper.cu:196-199` (declared before `contact` and `wall`, so destroyed after them), set `:282` and `:1014`, reset `:801` (`!later`, before any scan of the step) | |
| S9/P1 the two scans on it through `par_nosync` | ✅ | `contact_system.cu:1137-1142`, `wall_term.cu:277-282` | null arena keeps `thrust::device` (named deviation, justified: the tests drive both classes without a stepper) |
| Driver statistics (Step 7) | ✅ | `aero_simulator.cu:140-152` (`add_shell_stats`: no `time_ms`, no `energy`), `:719-721` (after `commit()`) | |
| §3.6 / both profiles | ✅ | 485 of 485 and the V4 check above | |
| Boundaries | ✅ | no Cirrus header in any touched TU (`device_arena.cuh` includes only `core/device_buffer.cuh`); no config, scene or parameter changed; nothing under `output/` or `build/` in the commit; the trailer is `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>`; the commit's 15 files are the plan's Step 10 list (the three new files plus the twelve modified ones), the report a separate commit | |

The report's named deviations all hold:

- `held_host()` is an `std::vector<int>`: the stepper's mask and the driver's `held` are int vectors (`Scene::held_mask_at`,
  `SceneBuffers::upload_held` take ints); a byte vector would add a conversion for nothing. `held` empty when the scene has no held
  region is equivalent to the old all-zero mask: `Scene::has_held_regions()` (`scene.cpp:203`) is exactly "some region has a release",
  otherwise `held_mask_at` returned zeros; `known_h` and the `released` loop (`aero_simulator.cu:557, 565`) test emptiness / size.
- The sphere radii stay per solve: verified at `stepper.cu:900-905` that a solve blends `sphere_ra` toward `sphere_rt`, and `:819-825`
  recomputes them from x^n at every solve, so caching them in the key would hand a later solve the blended radii. The plan's interface
  comment ("targets, sphere radii and held mask") over-reaches; the spec's S7 names only the targets and the mask.
- The key is also cleared by `set_step` (`:742`) and `set_time_based` (`:1006`): the plan's "a change of h"; the first part of the key
  changes meaning with the path, so clearing there is required. Every path that moves the key's inputs is covered: `commit()` (`:652`,
  `sim_time` and `frame` advance), `set_step` (the driver calls it at the step's start `aero_simulator.cu:400` and for a redo's h/2
  `:416`, and `set_step` throws while a step is open), `set_time_based` (throws while open), and `discard()` keeps the key on purpose
  (same t, same h; the next solve re-reads the same step). `sim_time` and `frame` are written only at `:647-648`.
- A null arena keeping the synchronous scan; the key cleared by `set_step`/`set_time_based`; the build target names (`contact_solver` is
  not an MSBuild target): all fine.

## 2. The acceptance

- `test_device_arena` (a)-(c) are the plan's text (includes through the tree's `CCCL_VERSION_GREATER_EQUAL_13_0` pattern plus
  `thrust/equal.h`); `test_wall_term` (e) is stricter than the plan (a throw from `set_walls` fails the test) and passes.
- 485 of 485 and `stats.csv`'s 24 non-timing columns: reproduced above.
- **`energy` bit for bit: the code, not only the test.** The old `model_energy_at_x_hat()` (`stepper.cu:398-407`, still in the file)
  computed `launch_positional(x_hat, 0)` when `!e_pos_valid`, `launch_contact(x_hat, 0)`, then `e_pos_cache (or combine_positional(0)) +
  combine_contact(0)`. The new path launches the same kernels (`launch_positional_to(x_hat, final_parts_)`, `contact->energy_to(x_hat,
  x_anchor, final_parts_ + 3, + 4)`, `:977-983`) into the same slot layout, and `commit()` evaluates `e = final_from_cache_ ?
  final_pos_cache_ : combine_positional_parts(parts)` and `e + combine_contact_parts(parts)` (`:667-668`). `combine_positional_parts` /
  `combine_contact_parts` (`:372-388`) are the old `combine_*` bodies on a pointer, statement for statement and in the same order
  (`e = h[0]; e += h2*h[1]; bending; wall`, and `e = 0; e += h[3]; e += h[4]`), with `h2`, `bending`, `wall`, `contact` unchanged between
  the solve and the commit (`set_step` throws while a step is open). The cache case (`e_pos_valid`) takes the same cached value. The
  one non-reproduced side effect of the old function (`e_pos_valid = true` after the call) is dead: `e_pos_valid` is reset at the next
  solve's start (`:840`) and by `discard()`, and nothing reads it in between.

## 3. Correctness with the synchronisations gone

- **Stream scope of the step-end readback.** Everything the readback reads is written on the legacy default stream or the PCG's stream
  (`pcg.cu:341`, `cudaStreamDefault`, i.e. blocking): no `cudaStreamNonBlocking` stream and no `cudaStreamPerThread` use exists in `src/`
  outside `src/air` (grep), and `src/air` is the only target compiled `--default-stream per-thread` (`air/CMakeLists.txt:56`), a blocking
  stream that orders with the legacy stream both ways. The copies at `:662-664` are issued on stream 0 after the energy kernels and the
  debug sweep, then `cudaStreamSynchronize(0)`. Sound.
- **`prepare_targets`' key.** `(by_time ? sim_time + h : frame, h)`; see §1 for the paths. The driver's call comes after
  `set_step(h)` (`aero_simulator.cu:400` / `:416`, then `run_step`'s `:553`), so its evaluation is at the same `t_n + h` the old driver
  computed (`t_end = t_n + h`, the stepper's `sim_time + double(h)`: equal in the double build). The V4 comparison above exercises it.
- **Held mask pointer lifetime.** `held_ptr` is set only inside `prepare_targets` (`:759-766`) and points into `sb.held`, whose size
  (`n_free`) never changes; a key hit leaves the earlier pointer valid; `device_held()` returns it as before.
- **Events created once and reused.** Members; the vector of pairs grows by `emplace_back` of a move-only `GpuEvent` with a `noexcept`
  move. A solve that throws after `begin_solve_event()` leaves `n_solve_events_` unchanged and the next solve re-records the same pair;
  `commit()` requires `solved`, so a failed second solve cannot make it read an unrecorded pair.
- **Arena reset.** Only at a step's first solve, before `ContactSystem::begin_step` and the scans (`:801` against `:856`); no scan and
  its consumer straddle a reset (the consumers are kernels on the same stream). A reset that frees an overflow block or grows the pool
  does it with `cudaFree`, which synchronises, and the step before has ended on the commit's stream synchronisation or on a `discard()`
  whose queued work is on the same ordered stream. Destruction order is right (`arena_` is declared before `contact` and `wall`).
- **`throw_if_bad`'s state after a throw.** `n_tri = 0` and `vt_ptr` zeroed (`wall_term.cu:300-301`), as the synchronous refusal left
  it; a second call returns at once. When `set_walls` was never called the pinned `wall_bad` word is a read of uninitialised
  `DeviceVar` memory, but `throw_if_bad()` returns at `n_tri == 0` before it matters, so there is no spurious throw. After a throw in
  `commit()` the step is already closed and `stats.energy` stays NaN; the driver's catch (`aero_simulator.cu:418-442`) already handles
  "the shell committed" (`shell_committed`), so the run ends as it does for the debug sweep's throw.
- **`discard()` without its synchronisation.** The restore kernels and the `linearize`/`update_slack` it queues are on the legacy
  stream; the next consumer is a `cudaMemcpy` upload (`upload_targets`) or a readback on the same stream. An asynchronous fault would
  surface there, attributed to the later call; `CS_SYNC_KERNELS=1` / `CS_DEBUG_SYNC` (`cuda_check.h:71-84`) remain the way to place it.
  Not a finding (the spec removes this synchronisation by name).

## 4. The implementer's concerns, weighed

1. *Time gain unresolved:* not a finding. The counts are the task's measurable output (reproduced), the window cannot resolve 0.1-0.4 % of
   a step, and the report/measurements say so without claiming a gain. The controller's re-measurement at the merge stands. (`shell_ms`
   is also a different quantity now: GPU-event milliseconds, §9.4.)
2. *Wall check throwing at `commit()` instead of sweep 1:* accepted by the plan (P-R24, "the step is lost anyway"), the driver's ids are
   the mesh's own triangles. Not a finding by itself; one wording point is Minor finding M-2.
3. *NaN/0 between `solve()` and `commit()`:* documented at `stepper.h:46-47, 146-149`. I grepped every reader of `last_stats()`: the
   driver copies counts only (`add_shell_stats` no longer takes energy or time), the tests read `energy` after `step()`
   (`test_newton_tolerance.cu`, `test_stepper_elastic.cu`). Not a finding. The gap that no test pins the new `solve()`+`commit()` energy is M-1.
4. *`discard()` without its synchronisation:* see §3. Not a finding.
5. *Step-end sync's stream scope:* confirmed benign today (§3); it is a standing constraint on Tasks 13/14 (note below). Not a finding.
6. *Coupled equivalence left to Task 13:* I ran the V4 σ_s 55 k8 comparison for both profiles now and it is bit-identical (above). Not a
   finding; Task 13's Step 4b still has to run for the whole series.

## Findings

1. **Minor — M-1, a test gap: nothing pins the new `solve()`+`commit()` readback path.** `test_stepper_solve_commit.cu` case (a)
   already runs 20 x `step()` on one stepper and 20 x `solve(); commit();` on a second one from the same scene and compares positions
   and velocities, but not `last_stats().energy`; no test asserts that `last_stats().energy` is NaN after `solve()` and finite after
   `commit()`, that `step_time_ms()` is positive after it, that a `prepare_targets()`/`solve()` pair evaluates once (or that `set_step`
   forces a re-evaluation), or that `commit()` throws `throw_if_bad`'s message (`stepper.cu:665-666`). The 485-file check covers `step()`'s
   energy and my V4 run covers the coupled path, but only by running a scene. Fix: in case (a) add `assert(bits(A.last_stats().energy) ==
   bits(B.last_stats().energy))` after each step and a `step_time_ms() > 0` check; optionally a case of `test_wall_term` (f) that builds a
   stepper with a wall whose id is bad but in readable range and expects the `commit()` throw (or drops the claim, M-2).
2. **Minor — M-2, `wall_term.cuh:44-52` and `stepper.cu:666` promise more than the design can deliver.** The header says the stepper's
   step-end readback "throws the same message", and the report's concern 2 reads as a delayed but certain refusal. For a genuinely bad
   id the term's per-triangle kernels (energy, gradient, product, diagonal) read `x[id]` out of range during the solve, before the
   commit, so the commit-time throw fires only if that read happened not to fault (a fault is a sticky `cudaErrorIllegalAddress`, not the
   nice message). The plan accepted this (P-R24: the caller vouches for its ids or calls `throw_if_bad()`); the comment should say
   "diagnostic for ids the caller vouches for" rather than "refuses". No code change.
3. **Minor — M-3, duplicated branch.** `contact_system.cu:1137-1142` and `wall_term.cu:277-282` each carry the same `if (arena)
   par_nosync(...) else thrust::device` pair of calls with identical ranges. A three-line helper (a template `scan_int(DeviceArena*, in_begin,
   in_end, out)` beside the arena, or the null case mapped to a local policy) would drop six lines. The null-arena branch itself is
   necessary (justified deviation); P-R11 does not cover this duplication.
4. **Minor — M-4, two nits.** (a) `test_device_arena.cu:34-35`: `before` is sampled after `reset()`, so the growth malloc of cycle 1's
   `reset()` is outside the assertion window (the plan's text, followed as written); a third cycle would assert that a second `reset()` allocates
   nothing, which is the steady state P1 wants. (b) `active_set.cuh:29-33`: the doc comment above `using DevicePool = DeviceArena;` still
   describes the class ("one device pool handed out bump-style, reset once per union") although the class now lives in `device_arena.cuh`.

## Notes for Tasks 13/14 (not findings)

- The step-end `cudaStreamSynchronize(0)` waits for the legacy stream and every blocking stream (the PCG's, the air's per-thread default
  stream) and for nothing else: a stream created non-blocking, or a launch on `cudaStreamPerThread` from a TU compiled without
  `--default-stream per-thread`, would not be ordered before the readback. Task 14's move of the Newton step onto the PCG's stream keeps the
  property only while that stream stays `cudaStreamDefault`.
- `DeviceArena` blocks are valid until the next `reset()` and move when the pool grows: a CUDA graph captured around a `par_nosync(arena)`
  call (Task 14) would replay stale addresses after a growth; the scans stay outside the captures in this task.
- `couple/wall_ops.cu:224` still has a synchronous `thrust::exclusive_scan(thrust::device, ...)` per `ops->build`, and `set_walls` itself
  still does five `cudaMemcpy`/`cudaMemset` calls; neither is in this task's list (they stay in the ~975 syncs a step).
- In the `release-float` preset `device_targets()` is `float3`, so the driver's scripted velocities of known vertices would use
  float-rounded targets where 83a5db6 used the double ones; the coupled driver is built and tested in double only on this machine, and the plan
  prescribes `const real3*` with `to_d3`.
- Process note: `aero_s7.py run` waits for every `HOLD*` file including the caller's own (`wait_for_gpu(..., own_hold=None)` in `run_one`),
  so a run launched under one's own hold waits for ever; I lost ten minutes of HOLD.r12 to it and ran `aero_run` directly with the command
  line `run_one` builds (`<scene> --output s7/<name> --quiet --frames N --profile P`). The first hold request of mine polled every
  600 s (the tool's default); a second one with `--poll-s 2` took the hold, and the first exited with "exists already" at its next look.
  No process of mine remains; HOLD.r12 released at 17:52:16.

C/I/M = 0/0/4
