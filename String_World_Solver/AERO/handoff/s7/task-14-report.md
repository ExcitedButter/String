# Task 14 report: the Newton step's decisions on the device and its launches as a graph (S2)

Implementer: a fresh agent (opus), 2026-10-22/23, on the new machine (CUDA 13.4, VS 2026, driver 610.88, RTX 4090), in the worktree
`.worktrees/s7-shell` (branch `s7-shell`, base ac9fd7e = the merge of `s7-perf` into `s7-shell` on Task 13's fix cfac051: Tasks 5, 6, 12
and 13 in; Task 7's `air_cg_graph` not yet — `newton_on_device` sits where Task 7 put its key on `s7-perf`, a79791b, so the controller's
merge meets adjacent lines). Plan: Task 14, `doc/aero-s7-phase1-plan.md` lines 7149-7850. Code commit: **96aa402** (exactly the plan's
Step 8 list but the measurements document); the measurements row and §2.3: **75625db**; this report a separate commit. Hand-back:
DONE_WITH_CONCERNS (below).

## What was built, step by step

**Before building on Task 4 (the brief's).** The merged tree built whole (3 min, green); `test_pcg_fused_capture` re-run on it under
`HOLD.t14` (20:04:26-20:04:57; CUDA runtime and driver API 13030):

```
(a) a cooperative launch inside a capture: captured
(a) the replay: 9.6698417493854301, the direct launch: 9.6698417493854301
(b) the cooperative node's grid changed by cudaGraphExecUpdate: updated
(b) the replay at 93 blocks: 9.6698417493854301, the direct launch: 9.6698417493854301; block 92's partial written, block 93's untouched
test_pcg_fused_capture: OK
```

**Step 1, the tests.** `test/test_stepper_device_newton.cu` is the plan's text, cases (a)-(d), with these additions: (a) also asserts an
update (`updates() > 0`, Task 4's review M-7 (i): one graph holding the cooperative PCG node and the WHILE node, refreshed by
`cudaGraphExecUpdate`); the printed line adds the captures' host time and the velocity test's RMS (how many steps evaluated it, the last
value on both steppers); `main` prints unbuffered and reports an exception's message before returning 1 (an exception otherwise ends in
`abort`, 0xC0000409, with nothing printed: see the deviations). `test/test_pcg_fused_capture.cu` gains case (c) as the plan writes it,
with `make_random_scene` and `make_spd_blocks` copied verbatim from `test/test_bsr_pcg.cu:52-76` and `:222-260` (P-R11) and one compile fix.

**Step 2, the streams (P3 v0.4, P-R25).** A trailing `cudaStream_t stream = 0` on every launch function the Newton step calls, passed to
each launch and callee: `fem_element_cache`, `fem_elastic_energy_to`, `fem_add_gradient`, `fem_assemble_bsr` (and `assemble_two_phase`,
the one form it dispatches to on this tree; its timed and chunked test variants keep stream 0), `BendingSystem::cache`, `energy_to`,
`add_gradient`, `add_diagonal_blocks`, `ContactSystem::update_slack`, `update_hessian`, `add_gradient`, `energy_to` (the public members
and the Impl's), `bsr_add_scaled_identity`, `bsr_build_block_jacobi`, `reduce_sum_to` (`reduce_impl_to`); new: `reduce_sum_sq_to`
(`reduce_impl_to<SumOp>` with `LoadSumSq`: `reduce_sum_sq`'s kernels and layout, so its bits), `fem_inversion_toi_to`
(`fem_inversion_toi`'s kernel, `reduce_doubles_to<OpMin>` = `reduce_doubles`' two kernels without the copy, then `k_toi_finish`),
`DeviceArray::zero(cudaStream_t)`, `BsrMatrix::zero(cudaStream_t)`. The stepper's `launch_positional(_to)`, `launch_contact`, `gradient`
and `assemble_matrix` take a stream; `assemble_matrix`'s two copies are `cudaMemcpyAsync`/`cudaMemsetAsync` on it (the plan's text; on
the host path stream 0: the same bytes in the same order on the legacy stream). `Pcg::stream()` returns `stream_` (created
`cudaStreamDefault`: blocking). `k_axpy_free` evaluates `axpy_free_value(r, x0, p)`. Every existing caller passes no stream.

**Step 3, the decisions.** `src/solver/newton_device.cu` holds the plan's kernels as written (`combine_positional_dev`,
`combine_contact_dev`, `accepts_dev` with `__dadd_rn`/`__dmul_rn`; `k_newton_E0`, `k_axpy_free_dev`, `k_newton_batched`,
`k_newton_restore`, `k_newton_fallback_start`, `k_newton_halving`, `k_newton_pcg_outcome`, `k_newton_stop`, `k_poison`), declared in
`newton_device.cuh` and launched from `stepper.cu`. `Pcg::solve_fused` is split into `fused_blocks`, `reserve_fused` and `launch_fused`
(its statements moved unchanged and called in turn), and `prepare_async`, `solve_async`, `device_state()`, `async_blocks()`,
`async_views()` are the plan's. In `stepper.cu`, `newton_step` (the `newton` NVTX range at its top, covering both paths) dispatches to
`newton_step_host` (83a5db6's body; its `PcgOptions` block is now `pcg_options()` and its batched condition `batched_line_search()`, both
shared with the device path) or `newton_step_device` (the plan's code), with `fallback_trial`, `apply_newton_record`,
`newton_constants()` and `newton_counts()`; `solve_subproblem` counts `outer_serial_` and, after a device-decided Newton step, breaks on
the record's stop and continues otherwise. `launch_positional` ends with `k_poison` under `debug_poison_energy` (both paths).
`last_rms_v()` is set where the host path computes its `rms_v` and, on the device path, from the record when r = 1, vtol > 0, n > 0.

**Step 4, the graph.** `NewtonSequence` (`newton_device.cu`) is the plan's code, with the CUDA 13 signatures of
`cudaStreamGetCaptureInfo`, `cudaGraphAddNode` and `cudaStreamUpdateCaptureDependencies` under `#if CUDART_VERSION >= 13000` as
`src/air/air_graph.cu` has them. `newton_generation()` is FNV-1a over the outer serial, the six counts, the held mask's pointer,
`batched`, h's bits and `detail::g_device_alloc_epoch`. `DeviceArray::reallocate` throws `std::logic_error("DeviceArray: an allocation
inside a captured region")` while `detail::g_stream_capture_depth > 0`, and bumps the epoch. The three branches are all built; the
header cites Task 4's JSON keys and §2.3 for the defaults (`cooperative_in_graph`, `while_in_graph` true).

**Step 5, the setting.** `AccelerationDesc::newton_on_device` (`as_bool`; written back by `scene_desc_to_json`),
`AccelerationSettings::newton_on_device` (`value_or(s7)`), `acceleration_to_json` writes it, and the banner names it (", newton_on_device
true|false", where Task 7's ", air_cg_graph ..." goes). `AeroSimulator::Impl` calls `stepper->set_newton_on_device(acc.newton_on_device)`,
`run_step` sets `row.graphs |= kGraphNewton` under it; `cs_run` never sets it. `test_scene_config` (the key in the round trip; refused as a
number and as a string) and `test_aero_run_options` (both defaults, the banner both ways, the key over each profile, `--set
acceleration.newton_on_device=1` refused with "expected a boolean", the resolved config's key and its re-parse).

**Step 6** and **Step 7**: below. **Step 8**: `git status` before the commit showed exactly the plan's files (27, the three new ones
among them); nothing under `output/` or `build/`.

## Test results

GPU work under `HOLD.t14` only (each behind the gate: the hold, then no `aero_run`/`cs_run`/`air_run` process on two looks 30 s apart and
no `TIMED_RUN_IN_PROGRESS`), builds without a hold (the marker checked first, env.md's rule of 19:55), the coupled runs and the window
through `aero_s7.py run` without a hold. `HOLD.t14`: 20:04:26-20:04:57 (Task 4's test re-run); 22:57:27-23:14:07 (taken at 20:23 behind
`HOLD.t8` and the C = 0.5 glide; idle: every binary of the round refused, see the concerns); 23:27:31-23:28:35, 23:29:20-23:29:52,
23:30:34-23:31:05 and 23:31:30-23:32:05 (the new test's failure to start traced to a missing asset, below); 23:32:17-23:39:47 (the
round: the four tests, both 485-file checks, ctest).

`test_stepper_device_newton` (23:31-23:32, then again in the round):

```
(a) twisting cloth: 60 steps, 120 Newton steps, 0 halvings, bit for bit; 1 direct, 119 captured, 118 updated, 119 replayed (captures 9.5 ms in all; the velocity test's RMS evaluated on 0 steps, the last nan host, nan device)
(b) the V4 sheet's shell: 40 steps, 280 Newton steps, 0 halvings, bit for bit; 1 direct, 240 captured, 239 updated, 279 replayed (captures 18.4 ms in all; the velocity test's RMS evaluated on 40 steps, the last 4.6563422704817443e-09 host, 4.6563422704817443e-09 device)
(c) NaN energies, the halving cap: 2 steps, 4 Newton steps, 124 halvings, bit for bit; 1 direct, 3 captured, 2 updated, 3 replayed (captures 0.3 ms in all; ...)
(d) the refused branches: 20 steps, 40 Newton steps, 0 halvings, bit for bit; 1 direct, 78 captured, 76 updated, 39 replayed (captures 2.6 ms in all; ...)
test_stepper_device_newton: OK
```

(c): every Newton step runs to the cap, 31 halvings each (3 batched + 28 fallback trials, `max_halvings` 30), the first step's on the host
(its generation's direct run) and the three later steps' inside the graph's WHILE node; both steppers log "line search exhausted; keeping
r = 4.657e-10" at the same steps. The RMS of the velocity test is bit for bit on every evaluation of (b) (within one ulp is the bound).

`test_pcg_fused_capture` (a), (b) as above and `(c) the fused PCG inside a capture: the iterate bit for bit (500 rows, 5 iterations, 32
blocks)`; `test_scene_config: OK`; `test_aero_run_options: OK`.

The whole set: `ctest --test-dir build/win-release-double -C Release -E "test_air_open_sides" --output-on-failure -j 1 --timeout 1800`:
**100% tests passed, 0 tests failed out of 70** (405 s; Task 13's 69 and the new one).

The 485-file checks with the worktree's `cs_run`: `aero_s7.py uncoupled --tag p1/t14a` and `--tag p1/t14`, both **`TOTAL 485 reference
bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells differ`** (card_shuffle_20 21/21, card_shuffle_probe2 61/61,
cube_on_slope 151/151, sphere_in_sphere 151/151, two_cubes_momentum 101/101).

**The coupled V4 σ_s 55 k8 scene** (`aero_s7.py run p1/t14/v4_55_k8_device ... --frames 3 --profile s7 --untimed` and
`p1/t14/v4_55_k8_host` with `--set acceleration.newton_on_device=false`, the worktree's `aero_run`), then the plan's comparison (a script
file with its statements, plus an informative ledger comparison):

```
{'ref_files': 4, 'identical': 4, 'differ': 0, 'missing': 0, 'stats_cells_differ': 0} sheet.csv identical: True
ledger.csv: 30 vs 30 rows, 52 non-timing columns (graphs aside), 0 cells differ; graphs host ['0'], device ['4']
compare exit 0
```

The wall term's energies are inside the decisions there (the coupled stepper's `wall` part, slot 5): the device path's states, energies,
Newton counts and PCG iterations equal the host's at all 30 steps (54.0 outer iterations, 67.3 Newton steps and 67.3 fused PCG solves a
step on both; `pcg_unfused_solves` 0). The device run's last log line: `newton graph (S7 S2): 2 direct runs, 1620 captures (1619
refreshed by cudaGraphExecUpdate), 2017 replays; captures with their updates or instantiations 123.7 ms in all`.

## Step 7: the per-item measurement

`aero_s7.py run p1/t14/e4_40f --scene app/config/aero/launch_e4.json --frames 40 --binary <the worktree's aero_run> --poll-s 15` (timed;
it waited 157 min behind the queue's legacy-step glide and the controller's and the Task 8 reviewer's holds, then ran 02:30-02:40, **idle**,
608 s; the canary before 7.8 µs / 21.73 µs / 58.09 ms and after 7.8 / 21.95 / 58.46 against the idle 7.7 / 21.77 / 57.45; `head` 96aa402,
clean), `p1/t14/e4_2f_counts` (2 frames, `--api-counts`, untimed) and `aero_s7.py items --task 14 --run p1/t14/e4_40f --counts
p1/t14/e4_2f_counts --before p1/t13/e4_40f`:

```
| 14 | idle | 388.6 | 183.1 | 85.6 | 92.4 | 25.9 | 1.7 | 759 | 13695 | 23 | 75.76 | 1.04× |
```

The `--before` window (`p1/t13`) is the shell chain's last; this tree also has Task 6 (the air's arena) from the merge, which `p1/t13`
lacks, so the row's change mixes the two. Separated (the four counting runs are step for step the same 78 steps of work: 9.18 outer
iterations, 22.94 Newton steps and 22.94 fused solves a step from the 10th; Task 14's "before" = `t13` + (`t6` − `t5`), which reproduces
the allocations to the hundredth, 527.38 + 105.29 − 556.91 = 75.76):

| a step (steps from the 10th) | before Task 14 | after (`p1/t14`) | change | a Newton step |
| --- | ---: | ---: | ---: | ---: |
| synchronisations (CUPTI) | 896.51 | 758.87 | **−137.65** | −6.00 |
| kernel launch calls | 14,312.31 | 13,695.10 | **−617.21** | −26.90 |
| graph launches | 0 | 22.91 | **+22.91** | +1.00 |
| allocations | 75.76 | 75.76 | 0 | 0 |

The six synchronisations a Newton step close against the code: the host path's PCG readback (`cudaStreamSynchronize`), E0's and the
batched trials' `read_parts`, the velocity test's `reduce_sum_sq`, `x_ls0`'s `copy_from`, `assemble_matrix`'s `A.zero` and diagonal copy
(seven; E4 has `inversion_free` off, so no guard readback) against the record's one `cudaStreamSynchronize`. The plan expected about 3 a
Newton step (≈ 86 a step): it counted the readbacks, not the copies and memsets that the counter also lists. The launches fall by 26.9 a
Newton step, not by the step's every launch, because a capture issues the launches it records (once an outer iteration). The window's
`shell_ms`: **191.1 → 183.1 ms a step (−8.0; the plan's 5-9 ms [E])**, the shell's work the same (28.58 against 28.59 Newton steps a
step); the air (89.8 → 85.6), Robin (95.6 → 92.4) and commit (26.7 → 25.9) moves are Task 6's (its own window moved them alike) and the
windows' spread. `pcg_unfused_solves` 0 and `graphs` 4 on all 1,560 rows; `redo` and `capped` 0.

§2.3's record (the branch taken and the graph's numbers a step): one graph a generation with the cooperative PCG node and the WHILE node
inside (Task 4's first branch); on the window, 7 direct runs, 17,832 captures (17,831 refreshed by `cudaGraphExecUpdate`, the first an
instantiation), 44,573 graph launches in 1,560 steps — 11.43 captures and 28.57 launches a step, one capture an outer iteration (the pair
counts never change within one: nothing between its Newton steps moves them), the direct runs only where the counts reach a new high —
and 1,840 ms of capture and update host time (1.18 ms a step, 0.103 ms a capture) inside the shell's 8.0 ms gain. The counting run: 7 /
700 (699) / 1,743 and 96.6 ms in 78 steps.

The syncs, launches and graph launches a step before and after (the brief's line): 896.5 → 758.9, 14,312 → 13,695, 0 → 22.9.

## Deviations from the plan's text, each with its reason

- **The decision kernels are declared in `newton_device.cuh`** and launched from `stepper.cu` across translation units (the plan writes the
  launches in `newton_step_device` and the definitions in `newton_device.cu`; `cs_device` is built with separable compilation, which
  allows it). `k_toi_finish` lives in `fem.cu`'s anonymous namespace instead of `newton_device.cu`: `fem_inversion_toi_to`, its only
  caller, is in `fem.cu` (the kernel is `fem_inversion_toi`'s last line).
- **The WHILE node's condition handle is created with `cudaGraphCondAssignDefault` (default 0)**, not flags 0: Task 4's choice
  (`air_graph.cu`), so that a launch whose start kernel did not set it runs no pass instead of an undefined count. `capture_while`
  also checks that the capture is still active after `start`'s kernel before adding the node.
- **`NewtonSequence::record`** leaves `exec` null when the instantiation fails (before throwing), and counts its host time
  (`capture_ms()`, beyond the plan, with the stepper's run-end "newton graph" info line, for §2.3's per-step numbers: aero_run has no
  other channel for them).
- **`x_ls0`**: `copy_from`'s `resize` is done before the run (outside any capture; it never grows: `x_ls0` is sized at the upload), and
  the recorder's `cudaMemcpyAsync` is skipped only for an empty `x_hat` (the bytes of `copy_from`).
- **The plan's test (c) does not compile as written**: `cs::DeviceArray<real3> d_b(b), d_x1(size_t(rows)), ...` declares functions (the
  most vexing parse, as Task 13 met); `static_cast<size_t>(rows)`.
- **The plan's build command names `contact_solver`**, an interface target that is not an MSBuild project (Task 12's finding): the whole
  tree was built (twice per build: the first invocation re-globs for a new test), every shell-side `.cu`/`.cpp` touched first (env.md's
  header hazard: `device_buffer.cuh`, `fem.cuh`, `contact_system.cuh` and others changed).
- **Both 485-file checks ran on the final binary**: all five steps were written before the first build, so there is no Step-2-only build;
  the legacy path (no stream passed) is the same code at Step 2 and at Step 6, and the device path is off under legacy.
- **The plan's single Step 8 commit is two**: the code (96aa402, the plan's message) before the measurements document, whose row waited
  behind the night queue's glide; then the document.
- **`test_stepper_device_newton` additions** (above): the M-7 (i) update assertion, the printed RMS and capture time, the exception
  report and unbuffered output.
- **`twisting_cloth_easy.json` needs `asset/twisting_cloth/grip_easy_{left,right}.npy`**, gitignored and absent on this machine (they did
  not travel; the first run of the test stopped at `build_scene`'s "cannot load keyframes" — through `abort`, exit 0xC0000409 with no
  message, which bash reported as 127). I ran `tool/gen_twisting_cloth.py` from a scratch copy (it writes next to itself), checked its
  `sheet_50x50.obj` byte-identical to the committed one, and copied the two easy `.npy` files into the worktree's `asset/twisting_cloth/`
  (ignored by `.gitignore:29`; not committed). The test's header says so.
- Line numbers of the plan (`pcg_fused.cu:247-317`, `contact_system.cu:1183-1270`, `stepper.cu:356-505`) have moved since 83a5db6 and
  Tasks 12-13: the statements named were found and changed as the steps mean.

## Rulings

- Ruling: the code is committed before the per-item window — the window waited for the night queue's untimed legacy glide (and after it
  possibly the timed B1), while the code, its tests, both 485-file checks and the coupled check were complete — cost if wrong: the plan's
  one commit is two (the measurements row in its own).
- Ruling: the twisting cloth's grip keyframes are generated in the worktree from a scratch copy of the repository's generator and not
  committed — they are gitignored, regenerable assets; regenerating in place would also rewrite the committed OBJ (byte-identical, but a
  committed asset is not to be touched) — cost if wrong: the main checkout must run the generator before its ctest, or
  `test_stepper_device_newton` stops at `build_scene` (told to the controller).
- Ruling: `row.graphs`' bit 4 follows the setting, as the plan writes it, not a replay having happened — a step whose Newton steps all
  fell to the host path (a system off the fused path) keeps the bit — cost if wrong: the column overstates there, and
  `pcg_unfused_solves` counts those solves.
- Ruling: a Newton step that is not on the fused path (too many rows, the grid not co-resident, `linear_solver.fused` off) takes the host
  path inside the device setting (the plan's `prepare_async` false branch), counted unfused (F3) — cost if wrong: none on the committed
  scenes (every E4, V4 and twisting-cloth solve is fused).
- Ruling: the stepper's graph counts are logged once, at its destruction, at info level — §2.3 asks for direct runs, captures, updates
  and replays a step and the captures' cost; the ledger has no column for them — cost if wrong: one log line a run.
- Ruling: `test_stepper_device_newton` (a) asserts `updates() > 0` — the review of Task 4 asked Task 14 to cover the update of a graph
  that holds both node kinds; it holds (118 of 119 captures updated) — cost if wrong: a red test where re-instantiation would still be
  correct (the code takes either).

## Concerns

- **Smart App Control** (for the controller to carry to the owner; Code Integrity events 3077/3033, exit 126). Of the binaries of the
  20:16-20:21 rebuild that I launched, four were refused: `test_scene_config.exe`, `test_aero_run_options.exe` and
  `test_pcg_fused_capture.exe` (first launched 23:07-23:14, three tries each, a minute apart), each cleared by one relink (23:15);
  `aero_run.exe` refused at its no-argument usage check (23:14), still refused after one relink (nine tries over nine minutes, and a
  byte-identical copy under another name: the verdict follows the bytes), cleared by a second relink (23:25, SHA-256 57ac4ab650b5...).
  `cs_run.exe` and `test_stepper_device_newton.exe` were not refused, nor any binary of the 70-test ctest run. The refusals cost an idle
  hold, 22:57-23:14 (17 min, every test of the round refused; released on the controller's word); after that each GPU round took its own
  short hold and a refusal ended the round.
- **The captures' cost against the replays' saving.** A graph is captured once an outer iteration (S2's rule), at 0.08-0.10 ms of host
  time a capture with its update. On E4 that is 1.18 ms a step against the shell's 8.0 ms gain (2.5 Newton steps an outer iteration). On
  the coupled V4 scene (1.25 Newton steps an outer iteration) it is 4.1 ms a step against shell_ms 157.5 → 141.0 ms a step (untimed, one run
  each: indicative). A generation that dropped the outer serial where the recorders' by-value arguments are proven unchanged (mu, the
  contact arrays' pointers after the union's swaps, the walls) would capture less; a later item.
- **The merge's ctest needs the twisting cloth's keyframes** (above): without `asset/twisting_cloth/grip_easy_{left,right}.npy` the new
  test stops at `build_scene`.
- **I-3 of Task 4's review (the air-to-PCG-stream ordering)**: the Newton step now runs on the PCG's blocking stream; every solve opens
  with legacy-stream work (the prediction, `begin_step`, `linearize`) before its first Newton step, which orders the air's per-thread
  stream (blocking) before it, and the Newton step's end is a host `cudaStreamSynchronize`. The coupled V4 identity is the test evidence;
  no dedicated ordering test was added.
- The step-end readback's scope (Task 12's review note) holds: the PCG's stream stays `cudaStreamDefault`.
- The plan's (a) comment says the pair counts change in the twisting cloth's 60 steps; they do not reach a new high after the first step
  there (1 direct run), but the graph is re-captured and updated at every outer iteration all the same.
