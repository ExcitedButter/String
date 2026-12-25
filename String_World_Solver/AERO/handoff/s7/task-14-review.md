# Task 14 review (S7 phase 1): the Newton step's decisions on the device and its launches as a graph

Reviewer (sonnet), worktree `.worktrees/s7-r14` (detached at f95a979 = the code 96aa402 + the measurements 75625db + the report), written
2026-10-23 05:40 MDT from the diff, the plan, the spec and the kept outputs. **No build and no GPU run was made** (see "What I did not
run" for why); everything recomputed below was recomputed from the kept CSVs and byte files.

Spec: ✅
Quality: Approved (one Important, to be folded into Task 15 or a small fix commit; nothing blocks the merge)

## What I verified, and how

By running (CPU only, read-only on `output/`):
- `output/s7/p1/t14/e4_2f_counts/ledger.csv`, steps 10-77 (68 steps): syncs **758.87**, launch calls **13,695.10**, graph launches **22.91**,
  allocations **75.76** a step: the report's four numbers, to the hundredth. The same script over `p1/t13`, `p1/t6`, `p1/t5` counting runs:
  Task 14's "before" = t13 + (t6 - t5): syncs 951.69 + 949.40 - 1004.57 = 896.51, launches 14,324.07 + 14,311.31 - 14,323.07 = 14,312.31,
  allocations 527.38 + 105.29 - 556.91 = 75.76 (reproduced exactly; graph launches 0). Changes -137.65 syncs (-6.00 a Newton step at 22.94),
  -617.21 launches (-26.9 a Newton step), +22.91 graph launches (+1.00 a Newton step), allocations 0: all as the report and doc 2.3 state.
  The arithmetic is sound because the four counting runs are step for step the same work (9.18 outer iterations and 22.94 Newton steps a
  step in all four; their PCG iterations differ by 0.1 % from the air's float atomics, which does not touch the counts).
- `p1/t14/e4_40f/run.json`: verdict `idle`, 608.1 s, `head` 96aa402 `clean`, canary before 7.8 / 21.73 / 58.09 and after 7.8 / 21.95 / 58.46
  against the idle 7.7 / 21.77 / 57.45 (+1.1 % and +1.8 % on the air figure, inside 5 %). `aero_s7.py report p1/t5 p1/t6 p1/t13 p1/t14
  --baseline baseline/b2_e4_40f` (read-only): the shell is **191.2 (t5), 191.1 (t6), 191.1 (t13), 183.1 (t14)** ms a step, so Task 6 did not move
  the shell and the -8.0 ms is Task 14's (the plan's 5-9); the air/Robin/commit moves (89.8 -> 85.6 etc.) are Task 6's, as the report says.
  Newton steps a step 28.59 -> 28.58 (the same work).
- Over the 1,560 rows of `e4_40f`, 78 of `e4_2f_counts`, 30 of `v4_55_k8_device`: `graphs` = 4 on every row, `pcg_unfused_solves` 0 and
  `pcg_fused_solves` = `shell_newton` on every row, `redo` 0, `capped` 0 on E4 (V4 k8 is `capped` 1 on both paths by its sweep cap). The
  logs of the four runs carry no "line search exhausted", no "PCG hit the cap".
- The coupled V4 sigma_s 55 k8 pair, `p1/t14/v4_55_k8_{host,device}`: 4 of 4 `surface_*.bgeo` byte-identical, `sheet.csv` byte-identical, the
  ledger's 52 non-timing columns equal in all 30 rows (0 cells differ), `stats.csv`'s non-timing cells equal (0 differ).
- `p1/t14/uncoupled` and `p1/t14a/uncoupled` against `baseline/uncoupled` through `aero_s7.compare_run_dirs`: **TOTAL 485 reference bgeo
  files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells differ**, both tags (21/61/151/151/101).
- Commits: the trailer `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` on 96aa402, 75625db and f95a979; `git diff --check` clean;
  the code commit's 27 files are the plan's Step 8 list less the measurements document (committed separately, a recorded ruling); nothing under
  `output/` or `build/`; no committed scene or parameter changed; no `src/cirrus` change (so no IMPORT.md row is due).

By reading (the judgements below): the whole of `newton_device.cu/.cuh`, `stepper.cu` (`newton_step*`, `apply_newton_record`,
`solve_subproblem`, `solve_impl`), the `pcg_fused.cu` split, every launch function's stream plumbing, the scene/driver additions and the three
test files, against the plan's text.

## 1. Spec compliance (S2, P3, P4, §3.4, §3.3, §9.3, §9.4, §10)

- ✅ **The decisions on the device in the host's order.** `combine_positional_dev`/`combine_contact_dev`/`accepts_dev` use `__dadd_rn`/`__dmul_rn`
  at every product-meets-sum (`newton_device.cu:14-34`) and match `combine_positional_parts`/`combine_contact_parts` and the `accepts` lambda
  (`stepper.cu:448-461`, `:652`): `std::max(1.0, |E0|)` as `(1.0 < a) ? a : 1.0`, `std::min(r, t_inv)` as `(t < r) ? t : r`. `k_newton_E0` (`:46`),
  `k_newton_batched` (`:68`), `k_newton_restore` (`:83`), the fallback (`:90-107`), the PCG outcome (`:110`), the velocity test (`:119`).
  I walked the batched and fallback bookkeeping against `newton_step_host` (`stepper.cu:640-709`): halvings += k on an accepted slot, += 3 and
  `it = 3`, `r = r/8` on none; the fallback's `it <= max_halvings` loop, `r *= 0.5; ++halvings` on a failed trial, the cap (31 halvings at
  `max_halvings` 30, 3 batched + 28 fallback), the NaN case (`accepted` stays 0; `std::max` pick keeps the same bits), `r != 1` -> no stop. Equal.
- ✅ **One readback a Newton step.** `cudaStreamSynchronize(s)` + one pinned `NewtonRecord` copy (`stepper.cu:793-807`); `apply_newton_record`
  (`:825-851`) replays the host path's bookkeeping in its order (counts, debug line, the two PCG error paths, cache, halvings, "line search
  exhausted", `last_rms_v_`, stop). The error path is a flag thrown at the readback, as the plan's text says.
- ✅ **`NewtonSequence`'s three branches** all built (`newton_device.cu:134-170`): one graph with the cooperative PCG inside (the branch taken:
  `cooperative_in_graph`/`while_in_graph` default true, Task 4's recorded YES, `newton_device.cuh:100-111`), two graphs around a directly launched PCG,
  and the direct run; the WHILE node via `capture_while` (`:225-262`, CUDA 13 signatures under `#if CUDART_VERSION >= 13000` as `air_graph.cu`;
  `cudaGraphCondAssignDefault`, the capture-still-active check after `start`). Capture order (parent graph, then each body into its node's graph)
  is Task 4's. The capture is once per outer iteration and pair-count generation, refreshed by `cudaGraphExecUpdate` and re-instantiated if
  refused (`:207-222`); a failed instantiation leaves `exec` null before throwing.
- ✅ **P4.** `newton_generation` (`stepper.cu:561-572`) hashes the outer serial (`++outer_serial_` per `solve_subproblem`, `:855`), the six counts, the
  held pointer, `batched`, h's bits and `g_device_alloc_epoch`; `DeviceArray::reallocate` bumps the epoch and throws `std::logic_error` while
  `g_stream_capture_depth > 0` (`device_buffer.cuh:217-218`); `record()` raises the depth (`:181`) so `CS_CUDA_KERNEL_CHECK` does not synchronise;
  a generation outside `sized_` runs its first Newton step directly (`stepper.cu:732-733`, `:793`). The spec's "throws stale graph on a mismatch" has
  no counterpart: a mismatch re-captures instead (a replay is launched only at the generation it was captured at), which is stronger.
- ✅ **P3.** The Newton step runs on `Pcg::stream()` (`pcg.cu:341`, `cudaStreamDefault`, blocking). I checked every launch of the recorders' callee
  tree for a missing stream: the contact (`update_slack`, `update_hessian` x3, `add_gradient` x4, `energy_to` x3), bending (4), fem (`fem_element_cache`,
  `fem_elastic_energy_to`, `fem_add_gradient`, `fem_assemble_bsr`/`assemble_two_phase`, `fem_inversion_toi_to`), bsr (3), reduce (`reduce_impl_to` x2),
  the wall term (already took one), `A.zero(stream)`, the memcpy and memset nodes: all carry `q`. Nothing in the device path touches the legacy stream.
- ✅ **The setting.** `AccelerationDesc` (`scene_desc.h:276`), parse with `as_bool` (`scene_desc.cpp:858`), write-back (`:1283`),
  `AccelerationSettings` + `value_or(s7)` (`acceleration.cpp:42`), `acceleration_to_json` (`:58`), the banner (`:73`),
  `stepper->set_newton_on_device` (`aero_simulator.cu:255`), `row.graphs |= kGraphNewton` (`:541`); `cs_run` never sets it.
- ✅ **The legacy profile untouched.** Every changed launch function defaults `stream = 0`; the host path is 83a5db6's body with `pcg_options()` and
  `batched_line_search()` factored out (same conditions); `k_axpy_free` goes through `axpy_free_value` (the same expression, contracted alike);
  `assemble_matrix`'s two copies become `cudaMemcpyAsync/MemsetAsync` on stream 0 (same bytes, same order). Evidence: 485 of 485 (recomputed above).
  The `DeviceArray::reallocate` throw can only fire inside `Pcg::capture_block`'s capture and inside `record()`; `capture_block` allocates nothing.
- ✅ **§3.4 S2 row, §3.3, §9.3, §9.4.** The test asserts the same accepted trials, Newton counts, PCG iterations, halvings, the energy bit for bit, the
  states bit for bit, the RMS within one ulp (equal bit for bit in (b)); `pcg_unfused_solves` 0 on every row; the key and bit as above.
- ✅ **§10 "cooperative-launch residency".** `prepare_async` runs outside any capture on every Newton step (`stepper.cu:722`), re-asking
  `fused_blocks` (the occupancy and SM count are cached device properties, S4); `blocks` is in the generation, so a replay can never launch a grid
  other than the one `prepare_async` has just validated. Not co-resident -> `prepare_async` false -> `newton_step_host`, which counts the solve
  `pcg_unfused_solves` (`stepper.cu:622`): not silent. A residency that vanished after the check (not an event on a single-process 4090) would
  surface as `cudaErrorCooperativeLaunchTooLarge` at `cudaGraphLaunch`/the synchronise, a thrown `cuda_error`, never a wrong answer.

## 2. The acceptance

- `test_stepper_device_newton` (a)-(d) are the plan's cases (`test_stepper_device_newton.cu:41-87`), plus `updates() > 0` in (a) and the printed RMS/capture
  times, with a try/catch that reports the exception. Recorded results (report, ledger): all four "bit for bit", replays > 0 in (a), 124 halvings at the cap
  in (c) (>= 2 x 30). **I could not re-run it** (see below). Two gaps in what it can show are finding I-1 and M-1.
- `test_pcg_fused_capture` (c): the plan's text with the helpers copied verbatim (P-R11) and the `size_t(rows)` most-vexing-parse fix; recorded "the
  iterate bit for bit (500 rows, 5 iterations, 32 blocks)".
- The two 485-file checks: **recomputed from the kept outputs, 485 of 485 (both tags)**; the coupled V4 scene: **4/4 + sheet.csv + 52 columns, recomputed**.
- `test_scene_config` and `test_aero_run_options` carry the key (parse, refusal as a number and as a string, both defaults, banner both ways, the key
  over each profile, `--set ...=1` refused with "boolean", the resolved config and its re-parse): read, not re-run.

## 3. Correctness

- **A stale replay the hash does not see.** I looked for anything the captured kernels read whose address, size or by-value argument can change
  without the hash moving. Between two Newton steps of one `solve_subproblem` nothing outside the recorders runs (it is a loop of `newton_step`), and the
  serial moves at every `solve_subproblem`, so the by-value constants (mu, d_hat and the stall adaptation, h and `wall->set_h`, `params.eps_v * sb.dt`,
  the sphere radii, the held mask and the walls of the step), and every pointer swap (the union's `swap` at `active_set.cu:179`, `linearize`'s
  incidence rebuilds, the CCD's merges, `restore_set`) lie between graphs. Within an outer iteration the only pointer events are `DeviceArray` growth
  (the epoch). The wall term's `loose_resize`/`set_walls`/`set_targets` run between solves. The PCG's own arrays are sized by `prepare_async` outside.
  **I found no stale-replay path.** (The serial makes the hash coarser than P4 needs, a cost not a hazard: below.)
- **No growth inside a capture.** Every `resize` in the recorders' callees is sized by one of the six counts or is constant (`scratch_r`/`scratch_d` by n
  and n_tets, the contact's `scratch_r`/`scratch_d` by pairs and friction, `assembly_stage` by n_tets, `cache` by n_tets); the fallback body adds no buffer
  beyond the E0 evaluation's (same functions at slot 0). `sized_` takes the maximum over direct runs. A buffer outside that list would throw in `record()`
  (which restores the stream and the depth) rather than corrupt; see M-6.
- **The WHILE node against the host loop.** Order, the `it <= max_halvings` entry, the per-trial update and the cap are the host's (section 1); the handle is
  re-defaulted at every launch (`cudaGraphCondAssignDefault`) and set by the start kernel and each trial's kernel; with NaN energies the loop is capped
  by `it`, so no TDR. Task 4's review M-3 (handle values coincide, one conditional node a graph) applies here too: Task 14's graphs have exactly one
  conditional node each, so the update has no handle to remap. **Whether the node actually runs in a replayed or updated graph is not shown by any test:
  I-1.**
- **I-3 (the air-to-PCG-stream ordering): sound at this commit, not tested.** The argument holds on CUDA's documented semantics: the air's work is on the
  per-thread default stream (`src/air/CMakeLists.txt:55-57` only; `cs_device` is not per-thread), a blocking stream that orders with the legacy stream
  both ways, as does the PCG's `cudaStreamDefault` stream; every path by which the air's data reach the shell crosses a legacy-stream operation first
  (`aero_simulator.cu:638` `k_to_real3` "on the default stream, as set_impulse copies", `set_impulse`/`set_walls`/`set_targets` `cudaMemcpy`), and every
  solve opens with `k_predict` and `prepare_targets` on the legacy stream before its first Newton step; the other direction is the commit's legacy `k_finish`
  after the Newton step and the host `cudaStreamSynchronize` that ends it. No event is needed today. What it relies on is structural (cs_device never
  compiled per-thread; a legacy operation between the air and the shell), so a later task that moves the air's output straight to the PCG stream (Task 16)
  would break it silently; the coupled V4 identity is no evidence of ordering, since a race would be intermittent. See M-2. I prepared a probe
  (`scratchpad/r14/order_probe/order_probe.cu`: a slow write on `cudaStreamPerThread`, then a blocking stream alone, against a legacy hop in between)
  but could not run it.
- **The capture guard, exceptions.** `record()`'s catch ends a half-open capture, destroys the partial graph and decrements the depth (the WHILE-body phase
  frees nothing twice: the body graph is owned by the parent). On the hot path the only throws are `CS_CUDA_CHECK`s and the PCG-no-iterate error. No
  `ScopedTimer` sits inside a recorder.
- **`pcg_unfused_solves` 0 and `graphs` 4 on every row:** verified (above). The device path cannot itself count an unfused solve (the record's `pcg_fused` is
  the constant 1): only the host fallback inside `newton_step_device` counts one, and it does.
- **The capture's host cost:** 1.18 ms a step on E4 (0.103 ms x 11.43), 4.1 ms on the coupled V4 scene (0.076 ms x 54, 1.25 Newton steps an outer iteration:
  the graph is launched by 25 % of V4's Newton steps beyond the one that captured it); a cost against the gain, not a correctness matter. No capture happens
  where a replay should: the serial is in the hash by S2's text ("a graph per outer iteration").

## 4. The numbers

Recomputed above and equal to the report's: 758.87 / 13,695.10 / 22.91 / 75.76; the split t13 + (t6 - t5) is valid (additivity on a deterministic count,
reproduces the allocations to the hundredth, and the shell time shows Task 6 left the shell untouched); the window 191.1 -> 183.1 ms, verdict idle.
Doc 2.3's table (direct runs 7, captures 17,832 (17,831 updated), replays 44,573 in 1,560 steps) is consistent with the ledger's 28.58 Newton steps a
step (44,573 + 7 = 44,580 against 28.58 x 1,560 = 44,585).

## 5. Boundaries and quality

`acceleration.*`, `scene_desc.*`, the two option tests and `aero_simulator.cu`: small additions beside the existing keys. No TU includes both a
contact_solver and a Cirrus header (`stepper.cu` adds only `solver/newton_device.cuh`; `air/air_nvtx.h` is the shared header). No dead code worth the
name (`NewtonSequence::enabled` is the plan's declared test switch and no test sets it). Style consistent; duplication (the host path kept, the helper
copies) is P-R11's.

## Findings

**Critical: none.**

**I-1 (Important). The acceptance cannot tell the WHILE node from the host-driven fallback, so Task 4's M-7 (i) and §11.2 mode 2 are pinned only
structurally.** `test_stepper_device_newton.cu:41-87`; `stepper.cu:793-807`; `newton_device.cu:225-262`. A halving can happen only in (c); there the
result is identical whether the fallback ran in the graph's WHILE node (3 replays after a capture or update) or was driven by the host loop that
follows the record's readback whenever `accepted == 0 && it <= max_halvings`: the same kernels, the same bits, only the synchronisations differ. (a), (b)
and (d) have 0 halvings (the recorded lines say so), so the WHILE body never executes there, and (d) therefore never exercises the host-driven fallback
after a replayed graph either. (a)'s `updates() > 0` shows that an update of a graph holding both node kinds is accepted, not that the updated graph's
WHILE node loops: a dead node would pass every assertion and cost only the synchronisations the node is there to remove. The report's sentence "the three
later steps' inside the graph's WHILE node" is an inference. Fix (small, test plus one counter): count the host-driven fallback trials
(`NewtonSequence` or a `Stepper` stat, incremented in the do/while at `stepper.cu:796-808`) and assert 0 after the first direct step in (c), > 0 in (d)
once (d) is given `debug_poison_energy` (so that it has halvings to drive); with `inner_max_iters` >= 2 in one poisoned case so that the WHILE runs
in a graph replayed rather than freshly captured. (An nsys trace of the test with `--cuda-graph-trace=node` showing `k_newton_halving` inside a graph
would also settle it; I could not make one.)

**M-1 (Minor). Coverage the recorded lines overstate.** (a) has `inner_max_iters` 1 (`twisting_cloth_easy.json:49`), so each Newton step is the first of
its outer iteration: its "119 replayed" are 119 launches straight after a capture or update, never a replay of an earlier capture, and the test header
(":5") attributes the captures to "the pair counts changing" (the report concedes they do not); the replay of an unchanged generation is exercised by
(b) (39 replays beyond the captures) and the coupled V4 run (2,017 replays against 1,620 captures). No test forces a generation change that only the
epoch or the held pointer would detect (a `DeviceArray` growth between two replays), the shell analogue of §11.2 mode 1's forced reallocation; and none of
(a)-(d) is shown to run with friction pairs active (twisting cloth: friction off; V4 and E4: enabled by default, count not asserted), so the five friction
kernels' stream plumbing rests on my reading of the diff (all carry `stream`). Suggest: a growth between two replays in (b) (e.g. `Pcg`'s
`part_a_` forced larger) asserting a re-capture and the same bits; `contact.friction` asserted active in one case.

**M-2 (Minor). I-3 is closed by an argument, not a test or a guard** (section 3). Suggest a one-line guard that cannot regress silently: a CMake/static
check that `cs_device` carries no `--default-stream per-thread`, and a comment at `Pcg::stream()` and `aero_simulator.cu:638` naming the legacy hop as
load-bearing; a test of the contrast (`order_probe.cu`) when a build slot allows. Carry to Task 16, where the driver's packing could remove the hop.

**M-3 (Minor). `CS_PCG_VERIFY` is silently inert on the device path.** `Pcg::solve` (`pcg.cu:386-388`) wraps the plain-loop cross-check; `prepare_async`/
`solve_async` bypass it, so the opt-in diagnostic does nothing under the s7 default (Task 15's `CS_PCG_CROSSCHECK` will have the same problem unless it
hooks `solve_async`). Say so in `Pcg::solve_async`'s comment or refuse the combination with a warning.

**M-4 (Minor). Count words that go stale at the merge or already are.** `test_aero_run_options.cpp:148` still says "five keys" over an assertion of
six; at the merge with Task 7 the comments "its six keys" (`acceleration.cpp:55`) and "of the six keys" (`acceleration.h:58`) become seven
(`air_cg_graph` + `newton_on_device`), the `acceleration_to_json` initialiser (`:58`), the banner (`:73`), `resolve_acceleration` (`:42`) and the
`scene_desc` lines are adjacent-line conflicts to resolve by keeping both keys (`air_cg_graph` first, as Task 7 put it).

**M-5 (Minor). The new test depends on gitignored generated assets.** `twisting_cloth_easy.json` needs `asset/twisting_cloth/grip_easy_{left,right}.npy`
(`.gitignore:29`; generated by `tool/gen_twisting_cloth.py`, absent on this machine): a fresh checkout, the merged main tree and any CI stop at
`build_scene`'s "cannot load keyframes" (the test now prints it instead of aborting). The controller already knows; make the failure actionable in the
test's own message (name the generator) or have the test refuse early with that instruction.

**M-6 (Minor). A capture refused at run time aborts the run.** `NewtonSequence::run` has no degrade path: a `cudaErrorStreamCapture*`, an
instantiation failure or a "growth inside a captured region" (a buffer outside the six counts, none found) propagates out of the step. The refused
branches exist only as test switches (`cooperative_in_graph`, `while_in_graph`, `enabled`). Task 4's YES on this driver makes it unlikely, but the s7
default would degrade more gracefully by catching in `run()`, logging once, setting `enabled = false` and taking the direct run (bitwise the same
answer) for the rest of the stepper's life.

## What I did not run, and why

I built nothing and ran nothing on the GPU. The night queue's `TIMED_RUN_IN_PROGRESS` marker stood from before 02:47 (B1) through 05:24, when B1's
9,425 s run was judged `shared` (canary launch 8.1 against 7.7 µs, +5.2 %) and repeated ("1 of 2", `queue2.log`, 05:24:10); that repeat runs to about 08:00,
then B6 (1.5 h) and Task 3's three timed windows: the queue reaches its untimed items (`START demos_baseline`) not before about 10:00, after the
09:30 limit the controller set, and the controller's instruction was to build only after `END b6` with the marker absent. So **not run**: the configure
and build of `test_stepper_device_newton test_pcg_fused_capture test_scene_config test_aero_run_options cs_run aero_run`; the four ctest lines; the
reviewer's `aero_s7.py uncoupled --tag p1/t14_review` (485 of 485: re-compared instead from the implementer's kept outputs, both tags, above); the coupled V4
device/host pair (re-compared from the kept outputs, not re-run); the nsys check of I-1; the order probe of M-2. Ready for whoever gets the first slot:
`ctest --test-dir .worktrees/s7-r14/build/win-release-double -C Release -R "test_stepper_device_newton|test_pcg_fused_capture|test_scene_config|test_aero_run_options" --output-on-failure -j 1`
and `order_probe.cu` in the scratchpad's `r14/order_probe/`.

C/I/M = 0/1/6
