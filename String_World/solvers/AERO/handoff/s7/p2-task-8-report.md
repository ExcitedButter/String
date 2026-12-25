# S7 phase 2, Task 8: the factor gate — the measurement and the decision — report

Status: DONE_WITH_CONCERNS. The concerns are at the end: the owner's desktop was active during the night, block-Jacobi's denominator
on the factor's trajectory is 110 iterations against [E]'s 238, and the sweep-0 factor's waits went unlogged on the measured binary.

- **The decision: the gate missed.** The factor path (b1) is not adopted, and `kShellFactorAdopted` stays false. Under s7 "auto"
  stays block-Jacobi; the factor path stays the option "factor" (§7.2); Task 9 builds (b2).
- **The paired ratio.** On E4's first 0.2 s, in process and timed under the protocol (P2-RA14), R = T_r / T_j = **3.8213 and 3.8172**
  against 0.67. Both runs were idle.
  - T_r is 10.0895 and 10.0721 ms a Newton step: 3.22 iterations at 3.13 ms, one pair of `SpSV` an iteration.
  - T_j is 2.6403 and 2.6386 ms: 110.0 iterations at 24.0 µs.
  - T_r against 3.42 ms (the hand-off's) and 3.83 ms (E4's own): miss and miss.
- **(b1) cannot pass on E4.** One pass costs about 3.1–3.4 ms, already above 0.67 T_j = 1.77 ms.
- **Step 2: the sweep-0 factor (P2-RA24) is adopted and hard-wired.** T_r falls to 8.8601 and 8.8547 ms, a fall of 1.223 ms against
  Step 1's spread of 0.017 ms. Sweep 0's iterations go from 3.66 to 2.36. R with it is 3.365 and 3.358: still a miss.
- **Step 3: the end-to-end windows.** The shell takes 176.9 ms a step on the factor against 94.8 on block-Jacobi; the step 261.0
  against 178.9 ms. The invariants hold on the factor run.
- **Step 4: the lag.** 0 waits at 40 swaps, so L = 3 stays.
- **Steps 6 and 7 did not run.** They run on a pass only: the per-item rows, the s7 V4 reference, Task 5b's re-read and the glide for
  co-rotation.
- **The fold M5** is in: (d)'s twist half calls its generator through `uv`, and when the generator cannot run the test exits 77
  (ctest's SKIP), never 0.
- **Branch `s7-p2-t8`** from `s7-perf` 5aa67a3. One commit holds the constant's comment, the sweep-0 hard-wiring, the fold, §3 of the
  measurements and this report.

## The controller's instruction during the task (acknowledged)
- 03:35: the owner's standing instruction in this session is to stop the experiment while they use the computer. While the owner is
  active, nothing of Task 8's runs on the GPU, timed or untimed. "Active" means input within the last 600 s, or Style3D.exe (or
  another GPU app of theirs) above idle load. The report and the hand-back record the owner's window, the shared attempts, the
  idle-wait policy and when the gate ran idle.
- **Applied.** The M5 test running at that moment was stopped (my own processes; its hold released at 03:35:36). The queue was
  replaced by `t8_gate2.sh`, whose quiet wait and owner watcher are described below.

## The owner's desktop, the attempts and the policy
- **02:50:37** the post-merge queue of Task 7 logged its DONE line. My queue (`t8_gate.sh`) started at 02:50:49. Before that my only
  GPU work was the runner's first launch, under `HOLD.p2t8` 02:46:05–02:46:36 (exit 2).
- **The owner's activity.** Style3D.exe started at 03:03:41. By 03:27 the GPU stood at 96 % with my run stopped, Style3D had used
  2,050 s of CPU, and the console's last input was 0 s old. Style3D closed at about 03:41. After that the owner's input came back
  every few minutes until about 05:00.
- **The shared attempts** of `p2/t8/e4_xcheck_1`, judged by the tool and not read:
  - 02:52:55–03:03:43: shared, the PCG canary after the run +9.8 % (24.14 against 22.0 µs);
  - 03:06:19: the before-gate refused, the PCG +14.3 %;
  - 03:10:24–03:22:38: shared, the PCG after the run +13.7 %.
  - They are kept as `e4_xcheck_1_shared1` and `_shared2`.
- **03:23** I stopped my own queue while it waited between attempts (`taskkill /PID … /T` on its bash and its waiting `aero_s7.py`;
  no marker, hold or GPU process left) and told the controller. At 03:40 I relaunched it as `t8_gate2.sh` with the controller's
  policy.
- **The policy** (stricter than the protocol, never wider; the tool's own waits and the canary still decide):
  - **The quiet wait** before every GPU step: no input for 600 s (`GetLastInputInfo`, `owner_state.ps1`), Style3D.exe's CPU up by at
    most 1 s in 30 s, and the GPU at most 5 %, on two looks 30 s apart.
  - **The owner watcher** (`watch_owner.ps1`, on the E-cores) during every GPU step. When input came within 60 s, or Style3D.exe's CPU
    rose by more than 2 s in 15 s, it stopped the step at once. For a timed run that meant `guard_stop.txt`, then the tool's own
    process tree by PID and the run's marker.
  - A stopped step was not counted and ran again on a quiet desktop. Each attempt was one tool run (`--repeats 0`), up to three
    completed attempts a run, which is the protocol's `--repeats 2`.
- **The stops.** The watcher stopped three runs: `e4_xcheck_1` at 03:57:30 and 04:11:29, and `e4_xcheck_sw0_1` at 04:54:19, each
  within 8–19 s of an input. Its log is `output/s7/scripts/p2/t8/watch_owner.log`; the first stop's note there was added from
  `guard_stop.txt` because the queue log was held open. The stopped runs are kept as `e4_xcheck_1_old3`, `_old4` and
  `e4_xcheck_sw0_1_old1`, and are not read.
- **The gate ran idle** from 04:25:16 (`e4_xcheck_1`) to 05:53:02 (the end of `e4_40f_jacobi`'s canary). Every kept run's verdict is
  "idle". Most name the fast launch mode on one side or both (the rulings of 2026-10-27), and the PCG and air canaries are within
  their bands.

## What changed (file:line at the commit)
- **`src/scene/acceleration.h:74-80`.** The constant's comment carries the decision and its numbers. `kShellFactorAdopted = false` is
  unchanged. The comment's swap count (40) was corrected after the hard-wired build; that edit is comment-only.
- **`src/solver/stepper.cu`: the sweep-0 factor, adopted (P2-RA24, Step 2).**
  - `:1737-1753` build it whenever the factor path has a wall term. `CS_FACTOR_SWEEP0=0`, read once, turns it off; that is Task 7's
    switch, now the off-switch for tests.
  - `:1588-1598` the sweep-0 factor's swap line gives the worker's and the factorize ms and the wait, like the first factor's.
  - `:1780-1789` the end-of-run statistics line appends the sweep-0 factor's jobs, failures, waits and factorize times. This is for
    the lag's reading, which the measured binary could not log.
  - `:449, :452` the members' comments.
- **`src/solver/stepper.h:158-161`** the interface's comment.
- **`test/test_shell_factor_pcg.cu`: the fold M5.**
  - `:403-407` the generator call's comment and `g_skipped`.
  - `:417` the call: `uv run --frozen --project "<asset>/../tool/plane" python "<asset>/../tool/gen_twisting_cloth.py"`.
  - `:454` a skipped twist half is counted.
  - `:783-787` `main` exits 77 with "SKIPPED" when the twist half did not run.
- **`test/CMakeLists.txt:85-88`.** `SKIP_RETURN_CODE 77` now covers `test_shell_factor_pcg` too, so ctest reports the 77 as a skip
  (ctest's property list shows `SKIP_RETURN_CODE 77` for it).
- **`test/test_aero_run_options.cpp:279`.** The comment: "Task 8: not adopted (the gate missed, R = 3.82)". The expectation is
  unchanged.
- **`doc/aero-s7-measurements.md` §3.1.4:** "Task 8: the factor gate", with the decision's table.
- **Untouched.** `src/linsys/shell_factor.h` (L = 3 stays), the tool, every committed config.

## The measurements
The numbers and the decision's table are in the measurements' §3.1.4, "Task 8: the factor gate".

- **Step 1: the paired crosscheck** (`CS_FACTOR_CROSSCHECK=1`, `--set acceleration.shell_preconditioner=factor`, E4's 40 frames).
  - **The two kept runs:** `p2/t8/e4_xcheck_1` (04:25:16–04:33:26, 489 s) and `_2` (04:38:19–04:46:29, 490 s).
  - **The newton steps:** 25,324 and 25,315; 98.5 % on a fresh factor, 1.4 % stale, 0.2 % absent (the 39 of steps 0–2).
  - **The run's iterations a Newton step:** I_r 3.222 and 3.223. Fresh 2.98, stale 3.83; 3.66 in sweep 0's solve, 2.73 in the later
    solves. By `factor_age` they rise from 2.33 at ages 3–10 to 3.59 at ages 150–203.
  - **The times:** μ_r 3,131.5 and 3,125.5 µs; T_r 10.0895 and 10.0721 ms.
  - **Block-Jacobi:** I_j 109.99 and 110.01, μ_j 24.01 and 23.98 µs, T_j 2.6403 and 2.6386 ms.
  - **R = 3.8213 and 3.8172: miss and miss.** No third run was needed. R is not within ±10 % of 0.67, so no cold run (P2-RA19).
  - **Convergence:** every solve converged on both sides; the largest rd ratio is 1.000e-4, the tolerance.
  - **The log** of each run: 8 jobs, 0 failures, 0 waits; the worker's factorize 89.6 / 93.1 / 99.6 and 91.0 / 92.9 / 97.2 ms (min /
    median / max); requests: first 1, age 7.
  - **[E] against measured.** I_r 1–3 fresh and 3–8 stale: measured 2.98 and 3.83, inside. μ_r 250–2,100 µs: **measured 3,130**, above
    the range by the ND pair's 3.28 ms (Task 7). I_j ≈ 238: **measured 110**; see the concerns.
- **The swap step's first factor Newton step (folds-t8.md M6).**
  - **The plain runs:** 1 iteration in 3.377 and 3.305 ms, against medians of 3,365 and 3,362 µs an iteration. Not an outlier.
  - **The sweep-0 runs:** 3.290 ms in `sw0_1`; 3.912 ms in `sw0_2`, +16 % once, 2e-5 ms on T_r.
  - **Why no load shows:** under the crosscheck the operator's apply kernels load at step 0, in the crosscheck's own r = b − A x on the
    host. The production run's one-time load at step 3 is not in the crosscheck's T_r.
- **Step 2.** The kept runs are `p2/t8/e4_xcheck_sw0_1` (05:10:08–05:17:42, 454 s) and `_2` (05:22:26–05:30:01, 455 s).
  - **The times:** T_r 8.8601 and 8.8547 ms; I_r 2.857 and 2.858, of which sweep 0's 2.365 and 2.362.
  - **The rule:** the mean T_r 8.8574 against 10.0808 is a fall of 1.2234 ms, against the spread |T_r,1 − T_r,2| of 0.0174 ms:
    **adopted.**
  - **The gate:** R 3.3649 and 3.3584.
- **Step 3.** The kept windows are `p2/t8/e4_40f_factor` (05:34:44–05:41:33, 409 s) and `p2/t8/e4_40f_jacobi` (05:46:17–05:50:58, 281
  s), both on the frozen runner. `report`:

  | run | ms a step | shell | Newton steps a step (a solve) | PCG a Newton step | min per sim. s |
  | --- | ---: | ---: | ---: | ---: | ---: |
  | block-Jacobi | 178.9 | 94.8 | 17.58 (3.4765) | 194.38 | 23.26 |
  | factor | 261.0 | 176.9 | 16.24 (3.2135) | 3.22 | 33.93 |

  - **The invariants** on the factor run all hold: 0 capped steps, no PCG cap, `pcg_unfused_solves` 0, the largest CFL 0.478.
  - **`factor_age`:** −1 on steps 0–2, then 3 … 202, reset to 3 at the 8 swaps.
  - **This window ran without the sweep-0 factor**, as the plan's command was queued before Step 2's verdict.
- **Step 4.** 0 waits in 40 swaps (5 runs × 8), 0 ms, 0 % of `total_ms`: the 1 % rule is not reached, so **L = 3 stays**.
  - **The worker:** its job takes 99.2–113.4 ms; L × the median step is 786 ms (the factor window) and 943 ms (the crosschecks).
    ⌈max / median⌉ + 1 = 2.
  - **The sweep-0 factor's swaps:** the measured binary did not log their waits. The interval from sample to swap was 0.6–1.2 s of
    wall time, and the factor's own worker never waited. The hard-wired binary logs both.

## The fold M5 (folds-t8.md)
`test_shell_factor_pcg d` runs in the worktree (`CS_TEST_OUTPUT_DIR` = `output/s7/p2/t8/test_out/`; the logs are
`output/s7/scripts/p2/t8/m5_tests.log`, `m5_RUN2.log`, `m5_RUN3.log`, `m5_RUN4.log`):

| run | when (hold) | condition | result |
| --- | --- | --- | --- |
| RUN 1 | 03:25:48–03:34:22 (`HOLD.p2t8` 03:25:18–03:35:36) | the `.npy` absent (a fresh worktree), uv on the PATH | "the twisting cloth's keyframes are absent: uv run --frozen --project "…/asset/../tool/plane" python "…/asset/../tool/gen_twisting_cloth.py"" → the twist half ran ("rule (2)'s first Iterations request at step 23, its factor in use from step 26 at the latest, the frozen factor's first cap at step 76"), `test_shell_factor_pcg: OK`, exit 0; the two `.npy` byte for byte the main checkout's (808b299f…, 6cfecd9b…), `sheet_50x50.obj` unchanged |
| RUN 2 | 05:54:16–06:02:53 (05:53:45–06:02:53) | the `.npy` present | no generation, the twist half ran (the same line), OK, exit 0 (a first RUN 2 at 03:34 was stopped under the controller's instruction) |
| RUN 3 | 06:04:03–06:12:33 (06:03:33–06:12:34) | the `.npy` aside, `~/.local/bin` off the PATH | a second uv on the PATH (the WinGet package's) generated them: OK, exit 0 — a repeat of RUN 1, not the skip; the `.npy` put back |
| RUN 4 | 06:38:55–06:39:04 (06:38:25–06:39:04) | the `.npy` aside, every uv directory off the PATH (checked empty), on the final test binary (2c91d1fb…) | "'uv' is not recognized …", "the generator exited with 1", "(d) twisting_cloth_easy.json: SKIPPED (…)", "test_shell_factor_pcg: SKIPPED 1 clause(s): …", **exit 77**; the `.npy` put back |

## The sweep-0 hard-wiring's checks
On the hard-wired build: `aero_run_p2t8b.exe` `2e280545…85ca88`, `cs_run` `a10f7a1b…4861a4`. The edited headers' `.cu` files were
touched before the build (env.md); `b2_build.log` has 0 errors. The checks ran on a quiet desktop under `HOLD.p2t8`, with the owner
watched (`output/s7/scripts/p2/t8/t8_post.sh`, `t8_post.log`, `post/`):

- **The first launches:** `aero_run_p2t8b` exit 2, `cs_run` exit 2.
- **The tests:**
  - `test_shell_factor_pcg` (whole, 06:17:16–06:27:14) passes: "test_shell_factor_pcg: OK", (a)–(h) as Task 7's. Every case with walls
    logs "a second factor without K_wall … (P2-RA24, adopted by Task 8)"; (f) and (g) are bit for bit.
  - `test_aero_run_options` exit 0; `test_scene_config: OK`.
- **The V4 σ_s 55 k8 scene** (3 frames, untimed, `p2/t8/…`; `p2_v4_compare.py` and the air ledger's comparer):
  - `v4_factor_b` against `v4_factor_a` (the factor path, the new default): **IDENTICAL**, air ledger EQUAL. The factor path with the
    sweep-0 factor is bitwise run to run.
  - `v4_factor_a` against Task 7's `p2/t7/v4_factor_sweep0` (the same source with `CS_FACTOR_SWEEP0=1`): **IDENTICAL**, EQUAL. The
    hard-wiring is the measured option, bit for bit.
  - `v4_factor_off` (`CS_FACTOR_SWEEP0=0`) against Task 7's plain `p2/t7/v4_factor_a`: **IDENTICAL**, EQUAL. The off-switch restores
    the plain factor path.
  - `v4_55_k8_s7` against `p2/t7/v4_55_k8_s7` (= `p2/t4/v4_55_k8_s7_adopted`'s bits): **IDENTICAL**, EQUAL.
  - `v4_55_k8_legacy` against `p2/ref/v4_55_k8_legacy`: **IDENTICAL**, EQUAL.
- **The 485 files** (`aero_s7.py uncoupled --tag p2/t8`): `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing;
  stats.csv: 0 cells differ`.
- **The new log lines.** The new binary logs the sweep-0 factor's swaps with their figures ("the sweep-0 factor swapped at step 3
  (sampled at step 0; the worker 3.5 ms, factorize 2.8 ms; no wait)"). The statistics line appends "; the sweep-0 factor: 3 jobs, 0
  failures, 0 waits (0.0 ms), its factorize 2.8 / 2.8 / 3.0 ms" on V4.

## Rulings
- Ruling: `SKIP_RETURN_CODE 77` is extended to `test_shell_factor_pcg` in `test/CMakeLists.txt` — why: the fold's "exit 77 (ctest's
  SKIP)" needs the property, or ctest reads 77 as a failure — cost if wrong: one line of the test build file.
- Ruling: the owner's quiet wait and watcher are applied to every GPU step of mine, and a stopped step is not counted — why: the
  controller's instruction of 03:35; it is stricter than §4.1, which the canary still decides — cost if wrong: wall time (three stopped
  runs, about 7 minutes of GPU lost before the stops).
- Ruling: each timed attempt is one tool run (`--repeats 0`), up to three completed attempts a run — why: the tool's internal repeats
  would start a second attempt while the owner is active; three completed attempts are the protocol's `--repeats 2` — cost if wrong:
  none (the same gate, the same verdicts).
- Ruling: P2-RA24's adoption is hard-wired after the measurement, on the switch's own code path (`CS_FACTOR_SWEEP0=1` measured;
  "not 0" built) — why: the plan's "then hard-wired under the factor path", with the switch kept as the off-switch; the V4 identity
  against Task 7's switch run checks the equivalence — cost if wrong: one more factorization a refactor and 2 × nnz × 8 B of device
  memory on the option "factor" only (the s7 default and legacy untouched).
- Ruling: Step 3's factor window stands without the sweep-0 factor, and no extra window was run — why: the plan's command, queued
  before Step 2's verdict; the paired runs give the option's effect a Newton step (−1.22 ms, about −20 ms a step at 16.0 Newton steps);
  the owner's night left little quiet time — cost if wrong: the factor path's end-to-end row is about 20 ms a step above the shipped
  option's (still about +62 ms against block-Jacobi).
- Ruling: the sweep-0 factor's swap line and the statistics line gain its worker, factorize and wait figures — why: P2-RA8's lag
  reading needs the waits of every factor swapped at the lag, and the measured binary could not log them — cost if wrong: two log
  lines' text.
- Ruling: the constant's comment carries the miss's numbers — why: "false until then" no longer described the state after Task 8 —
  cost if wrong: a comment.
- The ledger entry in its form: "Ruling: the factor path (b1) not adopted — R = 3.821, 3.817 on E4's first 0.2 s, paired in process
  under the protocol (T_r 10.09 / 10.07 ms: 3.22 iterations at 3.13 ms, against T_j 2.640 / 2.639 ms: 110.0 at 24.0 µs); T_r against
  3.42 and 3.83 ms both missed; one pass alone exceeds 0.67 T_j; with the adopted sweep-0 factor R = 3.365, 3.358 — cost if wrong: the
  shell stays on block-Jacobi (94.8 ms a step on E4's window against the factor's 176.9), and (b2) is built in Task 9."

## The consequences (the plan's Task 8 section)
- **Task 9 builds (b2)** with the same crosscheck; the sweep-0 factor is now part of the factor path. With it the factor takes 2.86
  iterations a Newton step on E4's paired runs (2.61 fresh). The paired gate then needs **μ_r ≤ 0.67 × 2.64 / 2.86 = 0.62 ms an
  iteration**, so the pair of triangular solves must come under about 0.55 ms with the operator's 0.05–0.08 ms. §7.2's (b2) estimate of
  0.09–0.2 ms an iteration would give R ≈ 0.1–0.2. The (b1) miss's numbers are the decision's table in §3.1.4.
- **Co-rotation (P2-RA21, Step 7)** is not decided here. It runs on an adopted factor path, so it is Task 9's last step after a (b2)
  pass.
- **Task 12's gate** runs with "auto" = block-Jacobi. **Task 13's cost table** reads the block-Jacobi column (§2.7: 17.1–24.1 min per
  simulated second; E4's window here 23.26 min per simulated second).
- **Task 5b's `probe_stream` decision** is not re-read: Step 6 runs on a pass only.

## GPU time, the holds and the marker
- **The timed runs, from launch to the end of the canary after** (the marker stood over each, raised by the tool):

  | run | marker periods |
  | --- | --- |
  | `e4_xcheck_1` | 02:52:55–03:03:43 and 03:10:24–03:22:38 (shared); 03:54:19–03:57:30 and 04:11:18–04:11:29 (stopped by the watcher, the marker removed with it); 04:25:16–04:35:30 (kept) |
  | `e4_xcheck_2` | 04:38:19–04:48:34 |
  | `e4_xcheck_sw0_1` | about 04:51–04:54:19 (stopped); 05:10:08–05:19:47 |
  | `e4_xcheck_sw0_2` | 05:22:26–05:32:06 |
  | `e4_40f_factor` | 05:34:44–05:43:38 |
  | `e4_40f_jacobi` | 05:46:17–05:53:02 |

  Each start was preceded by about 2 minutes of the before-canary.
- **The GPU time:** about 1.8 h of timed runs with their canaries, of which 1.1 h was the six kept runs and about 40 minutes the
  shared and stopped attempts. The tests took about 30 minutes (M5's runs 27 minutes, (d)'s twist half 8.5 of each) and the post
  checks about 14 minutes.
- **`HOLD.p2t8`:** 02:46:05–02:46:36 (the first launch); 03:25:18–03:35:36 (M5 RUN 1; released by hand after the stop);
  05:53:45–06:02:53 (RUN 2); 06:03:33–06:12:34 (RUN 3); the post checks 06:15:29–06:16:00, 06:16:45–06:27:14, 06:27:48–06:28:20,
  06:29:05–06:29:46, 06:30:21–06:31:02, 06:31:38–06:32:20, 06:32:54–06:33:31, 06:34:11–06:35:48 and 06:36:27–06:37:03; RUN 4
  06:38:25–06:39:04. No hold was held across a build or an edit.
- **Builds** never ran while a marker stood: the first build 02:27–02:32, before any run; the hard-wired build 06:13–06:15, after the
  gate queue.
- **Provenance.** `e4_xcheck_sw0_1` and `_2`'s `run.json` "status" reads "M src/scene/acceleration.h". That is the constant's comment,
  edited in the worktree at 05:07 after the frozen runner was built at 02:31. The binary is the frozen one (`binary_sha256` b94bea4e…
  in every kept run). I set the source edits aside from 05:33 until the gate queue ended, so the later runs read "clean".

## Concerns
1. **The owner's desktop was active through much of the night.**
   - Two attempts were shared and three runs were stopped: about 40 minutes of GPU lost with the canaries.
   - The gate itself ran idle and the policy held after 03:35. Every step started on a quiet desktop, and the watcher stopped every run
     the owner's input reached.
   - The watcher covers a run's process only. The tool's canaries before and after a run, about 2 minutes each, are not watched. An
     input during one of them was not stopped; the canary's own bands judge it.
   - The canary's launch measure sat in the fast mode on most runs, as ruled on 2026-10-27.
2. **The denominator on the factor's trajectory is 110 iterations a Newton step, not [E]'s 238.** Block-Jacobi takes 194.38 on its own
   window (237.4 on `p2/ref`). On the factor's Newton systems it takes 173, 101 and 62 at a solve's first, second and third Newton
   step: the near-exact steps of the factor leave later systems that block-Jacobi finds easy. The paired gate reads exactly this, as
   P2-RA14 defines it. T_r misses every other reading too: 3.42, 3.83, and 0.67 × 4.67 = 3.13 ms (block-Jacobi's own window). The
   decision does not depend on which denominator is used. Task 9's (b2) gate should be read the same way, and its budget above uses
   the paired T_j.
3. **The sweep-0 factor's waits are not in the measured binary's log.** Its swaps' timing (0.6–1.2 s from sample to swap, against a
   job of about 0.1 s) and the first factor's 0 waits make a wait unlikely. The hard-wired build logs them, and its V4 runs read them
   (above).
