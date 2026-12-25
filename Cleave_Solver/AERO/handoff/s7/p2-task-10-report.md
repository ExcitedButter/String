# S7 phase 2, Task 10 report - the air's commit on the device (the hand-off's addition, H §2.7; P-RB14, P-RB15, P-RB21)

**Status:** DONE_WITH_CONCERNS. Branch `s7-p2-t10`, from s7-perf 6ce7072 (Task 2's merge and review). Four commits:
- 9aeef1d: the code and the tests;
- 7c28a53: the controller's ruling of 2026-10-27 06:45 (the launch band one-sided before a run) in the tool, with its pytest and §1.9;
- 8b92d0b: the ledger sums' per-wall terms moved into the readout kernel (the first windows' finding below);
- the commit after it: the measurements' rows and this report.

The concerns: `commit_ms` fell 0.26 ms a step, not the expected 1–3 ms. One synchronisation stays in the commit's range (the dryer's
face counts, outside the commit's statements). And the first windows found P-RB15's serial sums at 2 ms a step, fixed in 8b92d0b.

## What changed (file:line at 8b92d0b)

- **The record** `src/air/air_step_record.h`:
  - `:36-38`: the kinds `kErrCommitInput = 9` and `kErrCommitTriangle = 10`; `kNumStepErrors` 11 (`error[]` grew by two words: built
    `--clean-first`).
  - `:54-60`: the members `commit` (SolveSlot), `commit_J_norm`, `commit_mom[3]`, `commit_bad`, `commit_on_device` and `commit_pad`.
- **`src/air/air_solver.cu`, the record's reset and errors.**
  - `ResetStepRecordKernel` (`:59-79`) zeroes the new members.
  - `ThrowStepError` throws the input check after the Robin input check (`:119-120`: "AirSolver::commit: wall N: w_c V (must be
    finite)", commit's message) and `kErrCommitTriangle` after the gauge's (`:132-133`, MomTan's message).
- **The RAII interval closer** `IntervalCloser` (`:94-104`, P-RB21, Minor 5). It replaces the explicit opens and closes of
  `commit_body()` (`:748`), `commit_device_body` (`:865`, its gauge interval `:880`), `robin_solve` (`:958`), `robin_solve_device`
  (`:1004`) and `commit_body(w_c, J_c)` (`:1172`, its gauge interval `:1198`). `close()` keeps each end event where the explicit
  close stood.
- **The pool** `src/air/air_stage_events.h:62`: `IntervalEvents(int capacity = kMaxRobinSolves + 16)` (Minor 6; `air_step_record.h`
  included).
- **`commit_device`** (`air_solver.cu:788-826`).
  - A step without a pocket (`mHasComponents && n_open == n && !mForceHostCommit`, `:800`) takes `commit_device_body`, the device
    path. Otherwise the host path runs as before (w_c downloaded).
  - `mCommitOnDevice` records the path. `finish_step` (`:828-849`) refuses a record whose `commit_on_device` is not the path taken
    (std::logic_error: a record copied before the commit's work). For a device commit it takes the CommitInfo's solve from
    `r.commit`, the leak 0, 0.
- **`commit_device_body`** (`:859-909`). It runs `commit_body(w_c, J_c)`'s statements on device arrays, in their order:
  1. the gauge terms' sizes; the kCommit interval;
  2. `CommitDatumAsync`;
  3. `projectDivergence`; the identity flags as commit_body's;
  4. `projectSolveAsync(…, 1e-6)` and `WriteSolveSlot(…, &rec->commit)`;
  5. `WriteGaugeField` (its interval); `projectGradient`;
  6. `CommitReadoutAsync`; J_c's device-to-device copy into `d_J_c`; `CommitSumsAsync`;
  7. the crosscheck when on; `CopyLeafChannel(x → z)`;
  8. `q_pending`/`q_source` 1, `last_J_host_valid` false, `last_J_walls`;
  9. `AdvanceCommitEnd`, the time, `VelocityLinfAsync`.

  There is no synchronisation and no host read on this path.
- **`crosscheck_commit`** (`:912-951`, `kCheckCommitDevice`). It compares u_f, gamma_f, J_x, J_c, D, J_norm and mom's three sums
  against the host statements on downloads of the same w_c and sides: ReadQ + CorrectPockets + WriteDatum's kCommit line, ReadJ's
  loop, commit_body's loop, and `MomTanSums`.
- **Computed on demand.**
  - `components_on_demand` (`:1131-…`) with `q_source` 1: Q from `w_c_d` and the means from channel 4.
  - `fill_row_from_record` (`:1299-1306`): a device commit's `poisson_iters`/`residual` (AddSolve), `commit_iters`, `J_norm`, `mom_tan`
    (MomTan's last line on the record's sums), the leak 0, and the not-converged warning.
  - `last_commit_J` (`:1438-…`) downloads `J_c_d` and `commit_J_x_d` once when `!last_J_host_valid`. `snapshot` calls it first
    (`:1630`) and `restore_snapshot` sets the flag (`:1662`).
  - `set_force_host_commit` (`:1337`).
- **`src/air/robin.h`.**
  - `RobinState`: `last_J_host_valid`, `last_J_walls` (`:75-76`); `gauge_jump_d, w_c_d, commit_J_x_d, J_c_d, jumps_d, commit_mom_d`
    (`:109`); `q_source` (`:122`).
  - The declarations of `CommitDatumAsync`, `CommitReadoutAsync` and `CommitSumsAsync`, and of `MomTanSums`.
- **`src/air/robin.cu`** (the kernels `:689-753`, `MomTanSums` `:834`, the three calls `:1222-1252`).
  - The kernels: `CommitDatumKernel`, `CommitBadKernel`, `CommitReadoutKernel` (J_x, J_c, D and the per-wall mom terms) and
    `CommitSumsKernel` (four sums over contiguous arrays), each expression the host's (`__dmul_rn`/`__dadd_rn`).
  - `MomTanSums` (MomTan's loop, its sums returned; `MomTan` is their norm, the same statements).
  - `SizeDeviceArrays` (the six arrays) and `UploadGaugeTerms` (gauge_jump too, a 3 n stage).
  - `CommitDatumAsync`, `CommitReadoutAsync` and `CommitSumsAsync`.
- **`src/air/air_crosscheck.h:20`** `kCheckCommitDevice = 64`.
- **`src/air/air_test_hooks.h:195-197`, `.cu:870`** `ForceHostCommit`. `LastGauge` (`.cu:859`) downloads a device commit's J_x first.
- **`src/air/air_solver.h`**: commit_device's contract (`:222-231`), `set_force_host_commit` (`:233`), last_commit_J's note, the two
  private members' declarations (`:458-459`) and `mCommitOnDevice`, `mForceHostCommit` (`:510-511`).
- **The tests** (below). No `src/cirrus` change.
- **The protocol** (7c28a53, the controller's ruling of 06:45).
  - `tool/aero_v7.py`: `CANARY_ONE_SIDED_BEFORE`, `CANARY_FAST_BEFORE_RULING`, `one_sided`, `canary_in_band` one-sided before and
    after, `canary_fast_before`, `canary_fast_notes`; `canary_within`'s messages.
  - `tool/aero_s7.py`: the gate logs a fast-mode pass, and the verdict note joins the before and after notes.
  - `tool/plane/test_aero_s7.py`: `test_the_launch_band_is_one_sided_before_and_after_a_run`.
  - `doc/aero-s7-measurements.md` §1.9 (the amendment and its evidence); `doc/aero-s7-phase2-plan.md:1207`.

## The tests (test first)

Step 1, at 05:57, built the two tests alone (`-p:BuildProjectReferences=false`) before any other change. They failed to compile
(`output/s7/p2/t10/tests/step1_fail_to_compile.txt`):
- `test_air_commit_device.cu(215)`: namespace "air" has no member "ForceHostCommit";
- (225): class "air::StepRecord" has no member "commit_on_device";
- (322): no member "kErrCommitInput"; (352): no member "kCheckCommitDevice";
- `test_air_facade_device.cu(229)`: no member "commit_on_device".

After the change the tests ran under `HOLD.p2t10`, on 9aeef1d at 06:13 and on 8b92d0b at 07:22, the same lines both times
(`output/s7/p2/t10/tests/test_air_commit_device.txt`, `_a.txt`):

- (a) The flat plate, 4 steps on the CG graph, 676 walls. The device commit and commit_device's host path (ForceHostCommit) match the
  host commit bit for bit: J_c, channels 4–8, last_commit_J, the CommitInfo, the ledger's J_norm 1.582323e-07, mom_tan 0,
  commit_iters 15, the components' Q and mean_x. The record's commit_on_device is 1 and 0.
- (b) The tilted plate, 4 steps on the loop CG, 1,052 walls: the device commit matches the host commit bit for bit (J_norm
  1.873259e-07, mom_tan 1.653951e-09, commit_iters 22).
- (c) The closed box's two pockets: commit_device took the host path (commit_on_device 0). The leak is 7.656250e-05 m³ = h A v per
  pocket (sum 1.531250e-04 for two), and the step's end is clean.
- (d) The deferred input check: "AirSolver::commit: wall 3: w_c nan (must be finite)". The step stayed in progress, the discard threw
  nothing more, and the redo committed (15 iterations).
- (e) v6b's air, 20 steps, 20 on the device path: 140 comparisons, 0 mismatches.
- `test_air_facade_device` (vi): step 2's commit_device; the record's commit slot is 16 iterations, residual 7.539697e-07, the
  CommitInfo's; the leak 0.
- **A mutation.** The J_norm sum in reverse order (`J_c[n - 1 - w]`) fails (a) at line 198: J_norm 1.4312883299361101e-05 against
  …096 (`tests/test_air_commit_device_mutation_jnorm_reversed.txt`). Reverted and rebuilt, it passes.
- `ctest -E test_air_open_sides -j 1`: 82 of 82 on 9aeef1d (279.5 s, `tests/ctest_a.log`) and on 8b92d0b (277.9 s, `tests/ctest.log`).
  That is Task 2's 81 + 1. `test_couple_sweeps`, `test_couple_redo` and `test_couple_facade_smoke` pass (the driver's real-air cases
  now commit on the device path).
- The tool's tests after 7c28a53: `test_aero_s7.py test_aero_v7.py test_compare_glide.py` 130 passed. The new pytest failed first on
  its note's exact text (the in-run check's fallback note follows it) and was corrected to a prefix.

## The checks

The coupled V4 σ_s 55 k8, 3 frames, untimed, on each runner (`output/s7/p2/t10/checks/`). Every step is on the device path (0 pocket
steps; the graph CG under s7, the loop under legacy):
- `p2/t10/v4_55_k8_s7` against Task 2's `p2/t2/v4_55_k8_s7`: **V4 VERDICT: IDENTICAL** (4 of 4 bgeo, stats.csv 0 cells, sheet.csv
  identical, the coupled ledger's non-clock columns none differing).
- `p2/t10/v4_55_k8_legacy` against `p2/ref/v4_55_k8_legacy`: **IDENTICAL** (309 rows).
- **The air ledgers** (P-RB15): the 38 columns but the clocks and `growth_calls` are equal in both (**AIR LEDGER VERDICT: EQUAL**,
  `output/s7/scripts/p2/t10_air_ledger_compare.py`, not committed).
- The runs of 9aeef1d's runner are kept as `p2/t10/v4_55_k8_*_a`, also IDENTICAL and EQUAL.

## The windows (measurements §3.2)

All on 8b92d0b's frozen runner `aero_run_p2t10b.exe` (SHA-256 `90ebc26f…203881`), 07:30–07:55. Each was idle at its first attempt,
in the 8 µs launch state (no fast-mode note).

| | E4 | the glide window | the teaser |
| --- | --- | --- | --- |
| `commit_ms` | 20.351 → **20.096** | 18.306 → 18.051 | 10.202 → 9.955 |
| the step (ms) | 225.175 → 224.651 | 180.505 → 180.466 | 214.418 → 214.316 |
| `api_syncs` a step (counting runs) | 228.265 → **218.941** | 198.221 → 189.912 | 183.767 → 175.767 |
| steps with a pocket | 0 | 0 | 0 |

**The synchronisations' classes** (graph-level traces of E4, 68 steps). Task 2's runner (`p2/t10/sync_rel_t2`) → Task 10's
(`p2/t10/sync_rel`):
- `commit.air`: 10.32 counted / 10.32 round trips / 2.43 blocking → **1.00 / 1.00 / 0**;
- the step: 228.25 / 189.47 / 40.62 → 218.93 / 180.15 / 38.04.

The one left is `UpdateDryerAreas`' counts readback (`boundaries.cu:233-256`) inside `projectGradient`'s boundary conditions.

**Expected [E] against measured:**
- The round trips: 10.32 → 0 expected, 1.00 measured (the dryer's).
- `api_syncs`: −8.3 expected, −9.3 measured (the plan kept two counted copies; the copies are asynchronous).
- `commit_ms` on E4: 17.5–19.5 expected, 20.10 measured: **not reached**. The bubbles were short; the commit's time is its GPU work.

## The first windows, and the fix (8b92d0b)

The first windows ran on 9aeef1d's runner `aero_run_p2t10.exe` (SHA-256 003c09e6…bc6e), 06:46–07:10, all idle; they are kept as
`p2/t10/<w>_40f_a` with `<w>_2f_counts_a`. They read:
- `commit_ms` 21.886 / 19.852 / 10.471 ms, +1.5 ms on E4 and the glide window and +0.27 on the teaser, scaling with the walls
  (3,431 / 3,277 / 822);
- the step 225.893 / 182.333 / 214.623.

The trace `p2/t10/sync_rel_a` timed `CommitSumsKernel` at 2.018 ms a step. That kernel was P-RB15's single-thread sums with the
per-wall work in the loop: each thread loaded the wall and then its triangle's normal (a dependent load) at every step of a serial
loop, and thread 0's J_norm path diverged beside it in the same warp. 8b92d0b moves the per-wall terms into `CommitReadoutKernel`
(parallel, each product rounded once as the host's). `CommitSumsKernel` now sums four contiguous arrays, as `ProbeSumsKernel` does:
0.099 ms a step. The bits are unchanged: the tests, the crosscheck and both V4 checks pass on both runners.

## The two refusals and the ruling of 2026-10-27 06:45

**The refusals.** The first queue (06:23, `output/s7/scripts/p2/t10_windows_run1.log`) had E4's window refused three times by the
before-gate, on the launch alone. The medians were 5.5 µs at 06:26:00, 06:30:05 and 06:34:11 against the idle 8.1 (−32.1 %), 3–11 min
after this task's ctest and V4 runs (ended 06:23). The gate logs only the medians, and only the first measure outside its band.

**What I did.** As the brief says, I stopped my own queue: the script and its glide3_40f waiter, before that waiter's first canary
(no marker or hold left). I ran the two remaining counting runs untimed and handed back BLOCKED.

**The ruling.** The controller ruled at 06:45: the launch band is one-sided before a run too. Its own canary at 06:38 (cold GPU, no
user input for 4.3 h) read 8.6, 5.5, 5.5 µs, which makes the fast mode the idle machine's own state. The bound: about 230 round trips
× 3.1 µs ≈ 0.7 ms, 0.3 % of a step. I implemented it as 7c28a53 (above; §1.9's paragraph with the evidence, its bound recomputed from
this task's counting runs: 0.25–0.33 %).

**After the ruling.** Both later queues (06:44 with 9aeef1d's runner, 07:28 with 8b92d0b's) passed every gate in the 8 µs state. No
window of this task needed the one-sided band.

## Rulings

- **The device commit's J_x goes into an array of its own, `commit_J_x_d`, not the Robin solves' `J_x_d`** (the plan's interface).
  Why: the next step's Robin solves rewrite `J_x_d`, while last_commit_J's J_x (LastGauge, the snapshot) is the last commit's until
  the next commit. Cost if wrong: n doubles.
- **`RobinState::last_J_walls`** records the device commit's wall count, which `last_commit_J` downloads. Why: a call after the next
  begin_step would otherwise read the new step's count; `J_c_d` and `commit_J_x_d` are written only by the device commit, and a growth
  keeps their contents. Cost if wrong: none.
- **`finish_step` checks the record's `commit_on_device` against the path the commit took** (std::logic_error on a mismatch). Why: a
  record copied before the commit's kernels ran would give a device commit a zero solve silently. Cost if wrong: a throw on a misuse
  only.
- **`StepRecord::commit_pad`**, an explicit int after `commit_on_device`, zeroed at the reset. Why: the record's tail bytes are
  defined (the driver copies the record by size). Cost if wrong: none (the size is unchanged).
- **The two device-to-device copies are `cudaMemcpyAsync` on the air's stream**: w_c into `w_c_d` in `CommitDatumAsync`, J_c into
  the caller's `d_J_c`. Why: no wait; the CUPTI counter does not count them, so the plan's "≈ 2 counted" are 0. Cost if wrong: none.
- **`MomTan` split into `MomTanSums` and its norm**, the same statements. Why: the crosscheck compares the device's three sums with
  MomTan's own loop, not with a copy of it. Cost if wrong: none (the host path's bits are unchanged: V4, tests (a) and (b)).
- **The device path under both profiles.** The legacy profile's loop CG is `projectSolveAsync`'s synchronous fallback, its slot
  written by `HostSlotKernel`. Why: the plan's condition (a step without a pocket) has no profile clause. The legacy V4 is byte for
  byte `p2/ref`'s, so "the host path is the legacy path" holds in its bits. Cost if wrong: a legacy commit not in 83a5db6's host
  statements (its bits are the same).
- **Test (a) runs on the CG graph** with a third solver under ForceHostCommit, and **(b) on the loop CG**. Why: both slot kernels
  (`CgSlotKernel`, `HostSlotKernel`) and the hook are exercised. Cost if wrong: none.
- **The RAII closer also on `commit()`'s and the gauge cell's intervals** (beyond the plan's `:811`/`:847`/`:1016`). Why: the same
  pattern in the same paths. The probe's and begin_step's intervals are unchanged. Cost if wrong: none.
- **8b92d0b: the mom terms per wall in `CommitReadoutKernel`, the sums over contiguous arrays** (P-RB15's "ProbeSumsKernel's form"
  read as the plan's text asks, not as the plan's kernel body). Why: the body given cost 2.0 ms a step on E4 (measured, above). Its
  bad-triangle check now runs per wall (atomicMin: the same smallest wall). Cost if wrong: none for the bits (the tests and V4 are
  unchanged); one more 3 n array.
- **The synchronisations' before is a new trace of Task 2's frozen runner** (`p2/t10/sync_rel_t2`), not Task 19's phase-1 trace.
  Why: like for like (Task 19's `commit.air` 10.32 reads the same). Cost if wrong: none.
- **The first runner's windows and checks are kept under `_a` names**, and the plain names are 8b92d0b's: `p2/t10/<w>_40f`, `p2/t10/
  v4_55_k8_s7` (the next task's s7 reference), `prof/p2/t10/sync_rel`. Cost if wrong: a name.

## Concerns

1. **`commit_ms` fell only 0.26 ms a step** (E4 20.35 → 20.10), not to the expected 17.5–19.5. The bubbles of the host path's ten
   round trips were short. The commit's time is its GPU work, mostly the CG's about 12 ms.
2. **One synchronisation a step stays in `commit.air`**: the dryer's face counts in the boundary conditions (`UpdateDryerAreas`).
   It is a host decision of Cirrus's `applyVelocityBC`, outside the commit's statements, and only for a scene with a dryer: a later
   task's or phase 3a's.
3. **P-RB15's kernel body as the plan gave it cost 2.0 ms a step.** It was fixed in 8b92d0b (0.10 ms). The first windows (`_a`)
   record the cost; the reviewer may want to confirm the second form's equivalence (the tests and the crosscheck assert it bit for
   bit).
4. **`kErrCommitTriangle`, the deferred mom_tan triangle check, has no test.** No build produces a wall without a triangle of its
   sheet; it is MomTan's check carried as is.
5. **The 485-file uncoupled baseline and the demos were not run.** Task 10 touches no shell code, scene schema or demo path (the
   Global Constraints' triggers).

## Holds and runs

- **Builds**: the worktree's own, 06:05–06:12 (`--clean-first`, then a second pass) and 07:14–07:21 (the same for 8b92d0b).
- **`HOLD.p2t10`**, each released at once:
  - 06:12:48–06:13:23: the new tests;
  - 06:13:47–06:18:57: ctest;
  - 06:21:22–06:21:53: the mutation;
  - 06:22:33–06:23:08: the tests after the revert;
  - 07:21:37–07:26:51: the tests and ctest on 8b92d0b.
- **The untimed V4 runs**: 06:19–06:20 and 07:27–07:28.
- **The windows queues** (`output/s7/scripts/p2/t10_windows.sh`; logs `t10_windows_run1.log`, `t10_windows_run2.log` and
  `t10_windows.log`): 06:23 (stopped after the three refusals), 06:44–07:11 (9aeef1d's runner) and 07:28–07:56 (8b92d0b's).
- **The processes I stopped** were my own only (the first queue's bash and its glide3_40f waiter's uv and python, by PID).
- **The frozen runners**:
  - `.worktrees/s7-p2-t10/build/win-release-double/Release/aero_run_p2t10.exe` (9aeef1d, 003c09e6…bc6e);
  - `aero_run_p2t10b.exe` (8b92d0b, 90ebc26f…203881).
