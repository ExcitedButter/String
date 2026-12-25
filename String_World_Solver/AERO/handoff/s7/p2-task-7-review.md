# S7 phase 2, Task 7: review (the device triangular solve (b1), the PCG with P, the refactor rule, the key)

Reviewed: branch `s7-p2-t7`, one commit `d941c0d` on `e87d865`, in the detached worktree `.worktrees/s7-r-p2t7` (own build, arch 89). Brief:
`output/s7/briefs/p2/review-p2t7.md`. Reviewer's outputs: `output/s7/p2/t7/review/` (`logs/`, `out/` = my `CS_TEST_OUTPUT_DIR`).

**Spec: ✅**
**Quality: Approved**

C/I/M = 0/0/9 (see the end).

## Findings

No Critical, no Important. The factor path is built as the plan, the controller's five rulings and the ledger describe it, it is off by
default, and the four identities (485, the demos' 7,006, V4 s7, V4 legacy, the `probe_stream` run) are in the files and consistent with
the report. Everything below is a Minor: tests that do not discriminate, one reading in the ledger that does not hold exactly, small
record inconsistencies.

1. **Minor, the condition written "on every pass, also when it entered done" is not pinned by any test** (`pcg.cu` `k_finish_factor`, the
   `use_handle` line; `test_shell_factor_pcg.cu` (e)). My mutation 4 (`!(entered_done)` added to the `cudaGraphSetConditional` guard)
   passes (e): the NaN-in-b and b = 0 cases end in `k_init_factor` (the start kernel writes the condition 0 and the node is never
   entered), so a pass that enters `done` after a breakdown inside the pass (`k_finish_rz` on r.z <= 0, `k_finish_pAp` on pAp <= 0) is
   never run. With the mutation such a solve would loop in the WHILE node for ever (the condition keeps its last 1). The code as written is
   right; a case would pin it: an indefinite or inconsistent operator in the captured WHILE graph, expected to stop with `breakdown`.
2. **Minor, the held rows of the factor kernels are not pinned.** Mutations 1 (the prologue copies b on held rows, not 0) and 5 (`k_gather_z`
   leaves z unzeroed on held rows) pass (c) and (a): (c) asserts the held vertex's solved position bit for bit, which holds trivially
   because `k_update_xr_factor` never updates x on a held row. Mutation 5 changes p on held rows (so p.Ap, alpha) and mutation 1 changes
   rd0 / rd_tol if b is non-zero on a held row (whether the stepper's b is already 0 there I did not establish). Mutation 2 (the held
   branch of `k_update_xr_factor` not zeroing r) is equivalent (r is 0 there from the prologue). A (c) assertion that the held rows of z, p and
   r are 0 (the device state after the solve) would catch 1 and 5.
3. **Minor, the generation's serial is untested past the first swap, and the unfused counting, the superseded selectors in the stepper and
   the crosscheck's alternation are untested.** Mutation 7 (`mix(serial)` dropped; the 0 / 1 / 2 selector still re-captures at the first
   swap) passes (f), (g): one swap in 20 steps; it is also benign today (`kSpsvUpdateKeepsGraph` true, so a stale graph still reads the
   updated matrix). Mutation 8 (P2-RA16's "meant for the factor, ran without it" not counted in `pcg_unfused_solves`) passes everything: no
   test asserts `pcg_unfused_solves` on the factor path (only the first look's invariants do). Mutation 9 (`selectors_superseded_` ignored in
   `pcg_options`) passes `test_stepper_device_newton`: no committed scene differs from the superseded values, and the options test pins only
   the resolver's list. Mutation 12 (the crosscheck always runs the run's solve first, P2-RA14's alternation) passes (a). The sweep-0
   option (P2-RA24), including the late re-sample fix, is pinned by no test, only by the one exercise run `v4_factor_sweep0`.
4. **Minor, `RefactorRule::begin_solve`'s `first_solve_of_step` in `p.swap` cannot matter.** Mutation 10 (swap allowed at any solve) is
   equivalent: a job is sampled in the step's own solves, and `step >= job_step + lag` is constant within a step, so the first solve of the
   step has already swapped it. (h) cannot pin a condition that has no effect; it is dead logic in the contract, harmless.
5. **Minor, (d)'s twist clause is silently skipped when the generator cannot run, with exit 0** (`test_shell_factor_pcg.cu:481-486`,
   `generate_keyframes` calling bare `python`). On this machine `python` is the Microsoft Store stub (exit "Python was not found"), so on a
   fresh checkout (`asset/twisting_cloth/grip_easy_*.npy` are gitignored) (d)'s twist half prints "SKIPPED" and the test passes: the
   controller's ruling named "the plan's skip line", but `test_stepper_device_newton` exits 77 (ctest SKIP) in the same situation and this
   test does not, so a ctest on a fresh tree reports a pass for a clause that did not run. The generator itself is hermetic and agrees: I ran it by
   `uv run --frozen --project tool/plane python tool/gen_twisting_cloth.py` in my worktree: the two `.npy` equal the main checkout's byte
   for byte, `sheet_50x50.obj` unchanged (`git status` clean). Fix: exit 77 when skipped (or call the generator through `uv`).
6. **Minor, the apply kernels' preload reading does not hold for the s7 default path.** The controller's ruling (5) of the hand-back
   accepts "the operator's apply kernels load at step 0 of every run, before any timed window". Under s7 the block-Jacobi steps 0-2 use
   the fused kernel (`opt.use_fused`, n <= 65536), which never launches `LinearOperator::apply` (`pcg.cu:589`, `:1024` are the only
   launch sites on the graph and factor paths). The BSR / contact / bending / wall apply kernels are therefore first launched at the first
   factor Newton step (step 3, a direct run: a new generation). I did not measure the stall (lazy module loading, a one-time cost); the first
   look shows no symptom. Fix: `cudaFuncGetAttributes` on the apply kernels in `preload_factor_kernels`, or Task 8's windows start after
   step 3 (they do not include step 3 if they start at a frame boundary, not verified).
7. **Minor, the record of the P2-RA10 comparison is inconsistent.** The report and `doc/aero-s7-measurements.md` §3.1.4 give the final run's
   (01:12) transposed / explicit pair ratios as 0.990-0.997; the record JSON on disk (`output/test/s7_shell_factor_times.json`, 01:48)
   holds 0.9933 (AMD) and 0.9871 (ND). Mine (`review/out`): 0.993 and 0.997. The transposed `SpSV` is 0.3-1.3 % faster in the ratios of
   the record files, and the runs span 0.987-1.005: the P2-RA10 text says "replaces the explicit L only if it is faster"; the ruling to keep
   the explicit L is sound as noise and the memory saving (128 MB) is not a gate, but the quoted range should read 0.987-1.005.
8. **Minor, `test_aero_run_options` case (g) writes under the compile-time `output/test/s7_options/run_factor`**, not `$CS_TEST_OUTPUT_DIR`
   (the macro is the build's; only `test_spsv_capture` and `test_shell_factor` read the variable). The directory is that file's own, not a
   shared record.
9. **Minor, the `run.json`s of the evidence runs record `status` "M src/..." (the binary `446bf64b…` built from the worktree before the
   commit)**: the sha256 cannot be re-derived from `d941c0d` without rebuilding `aero_run`, which I did not do (no byte check of my own).
   The report says every check reran on the final binary; the `binary_sha256` is the same `446bf64b…` in `e4_40f_factor`, `v4_55_k8_s7`
   and `v4_factor_a`, so the runs at least share one binary.

## The factor PCG's stop and the WHILE node

The stop is right and in the block-Jacobi norm: `k_factor_start` forms r0'(D r0) and `k_init_factor` stores rd0 and `rd_tol = rel * rd0`
(the same linear `rel` the graph path's `rz_tol = rel * rz0` uses, `pcg.cu:202`), `k_update_xr_factor` forms r'(D r) per pass with the
graph path's fixed partial layout and folds, and `k_finish_factor` stops on `rd <= rd_tol`, on a non-finite rd (breakdown) and at
`max_iters`. The rotated body is as ruled: the prologue runs no solve (x = 0, r = b, the scatter), a pass is `solve_permuted`, `k_gather_z`
(z from `y_out` through `iperm`, the held rows 0, r.z, `passes += 1`), `k_finish_rz` (breakdown and zero tests, beta 0 on the first pass),
`k_update_p_factor`, the operator, p.Ap and alpha (`k_partials`, `k_finish_pAp`, the graph path's own kernels), `k_update_xr_factor` (the
same double expressions as `k_update_xrz_g`, r scattered for the next pass) and the tests last; pairs = iterations (asserted in (e), 9 =
9, 50 = 50, 0 for NaN and b = 0). The condition is written on every pass in `k_finish_factor`, the `entered_done` read before the folds'
barriers so no thread sees thread 0's write (the code is right; it is not pinned, finding 1), and `k_factor_cond_start` writes it before
the node. The captured form (`solve_factor_async` -> `GraphWhileHost::capture_while`) is the Newton graph's own pattern: the node added
after the prologue and the start kernel, the body captured into the node's graph after the main capture ends (`NewtonSequence::record`'s
`pending_`), the body's launch parameters by value (`L` copied into the lambda; the operator `op` outlives the capture since it is a
local of `newton_step_device` around `seq_.run`), every array sized outside a capture by `prepare_factor_async`, kernels preloaded (all ten
of the factor path, with `k_partials` and `k_finish_pAp`, against the list in `pcg.cu`). `solve_factor` builds its own WHILE graph per
generation with `cudaGraphExecUpdate`, re-instantiating on a refusal; one launch and one readback. The deviation is sound: a refused node
(`kSpsvInWhileBody` false or `while_in_graph` off) makes `force_direct` run the factor Newton step directly (one readback a pass, legal
outside a capture only), reached only on a refusal (the probe's constants are both true; (f)'s third stepper forces it and matches the host
bit for bit); the unrolled branch of `solve_factor_async` is unreachable from the stepper and is the plan's text. Evidence it runs: (e) on the
host path and a captured WHILE graph, (f) the device decisions bit for bit equal to the host's with `inner_newton`, `pcg_iters_total` and
`pcg_factor_solves` equal over 20 steps (127 factor Newton steps), (g) the swap step re-captures (2 captures over 2 outer iterations).

## The evidence (what I recomputed)

- **Step 1** (the JSON, `output/test/s7_shell_factor_times.json`, and my own `review/out/s7_shell_factor_times.json`): the pairs AMD 3.930 /
  ND 3.278 ms (mine 3.925 / 3.283); L + U sums 3.950 / 3.296 against the measured pairs (the pair is shorter than the sum, as a back-to-back
  pair overlaps the launch). ND / AMD 0.834 (mine 0.836); AMD / ND = 1.199 so "the other is >= 10 % faster" is false for AMD against ND's
  choice and true the other way, which is what the rule's 25 % window encodes. The gate's budget 0.67 x 5.72 = 3.832 ms: AMD's pair
  exceeds it, ND's is within it by 0.55 ms. The controller was told at 21:05-21:06 (ledger 21:06), as the report and ledger show.
- **Q2 read in the code** (`shell_factor.cpp:298`, `choose_ordering`): the eligible set is `4 nnz[o] <= 5 min nnz` in integers (exactly
  within 25 %), the shorter tree wins among the eligible, ties by fill then AMD; the cap tested first; the symbolic line names the
  reading. The plane: ND by height 999 against 1,353 (fill 1.15x). The V4 sheet: ND's fill 117,621 / 94,122 = 1.2497x <= 1.25, so within
  the 25 % exactly as written: ND by height 327 against 498 (my `test_shell_factor` log). `Config::ordering` is test-only (and the sweep-0
  factor's).
- **The first look** (`p2/t7/e4_40f_factor/ledger.csv`, read by me): 1,560 rows; `factor_age` -1 on steps 0-2, 3 at step 3, then +1 a step
  to 202, and 3 again at steps 203, 403, 603, 803, 1003, 1203, 1403 (the only places the sequence is not previous + 1); `pcg_unfused_solves`
  0 on every row. PCG iterations a Newton step on the factor rows (`shell_pcg_iters / shell_newton`): 2.9957 over the 1,557 rows (the largest
  row 4.353), 16.255 Newton steps a step, 149.08 on the three block-Jacobi rows. The log: 8 samples (first at step 0, then "age" at 200, 400,
  ..., 1,400), 8 swaps at +3 steps each with "no wait", factorize 89.9 / 94.5 / 95.3 ms, and the end line "8 refactor requests by reason
  (first 1, held 0, iterations 0, age 7)".
- **The rule's silence is what the definition gives.** T = max(t_min = 10, t_factor 3 x the median of the first 10 Newton steps on the
  factor ~ 3) = 10, two consecutive Newton steps above it are needed; at about 3 iterations on average (largest step average 4.35) that is
  not reached in 1,560 steps (the end line counts 0 Iterations requests, counted even while a request is pending). The Age requests at
  200-step intervals are the only refactors; so no swap ever served a stale factor on E4's first 0.2 s. For Task 8: about 3 pairs x 3.28 ms
  = 9.8 ms a Newton step against block-Jacobi's 5.72 is R of about 1.7 against the gate's 0.67, a factor of 2.6 above it, and the uncoupled
  plane's crosscheck gives 7.3 (my run: 3,313 iterations in 1,567 ms against 7,901 in 214 ms). The path is correct and the gate is Task 8's.
  A frozen factor under rotation degrades past block-Jacobi within tens of steps (my run of (d): 84.5 / 193.5 / 1,228.5 / 1,809 / the cap at
  step 76 against 42 / 40 / 109 / 104 / 102); rule (2) would fire at step 23 and the requested factor would be in use at 26.
- **Byte checks** (their `checks/*.txt`, read by me): the 485 files identical; the demos 7,006 identical; V4 s7 IDENTICAL to Task 6's
  `p2/t6/v4_55_k8_s7` with the air ledger EQUAL (38 columns); V4 legacy IDENTICAL to `p2/ref/v4_55_k8_legacy`; the `probe_stream` run
  IDENTICAL to the s7 run; `v4_factor_a` and `_b` IDENTICAL, air ledger EQUAL; the `factorcheck` summary 4.98 (a miss, as an exercise).
  The "key-true run to the s7 run" of the brief is the `probe_stream` key's run (the factor-key run differs from s7 by design).
- **Sweep-0 fix** (`stepper.cu` `begin_factor_solve`): a request owes the sweep-0 factor one sample only when pending now and not at the
  previous solve (`prev_reason_`), the sample taken at the first wall-off solve with no sweep-0 job in flight, swapped together with the
  first, `factor_age` reading the first; read as the brief describes. The exercise run's log (`v4_factor_sweep0`) is the only pin (finding 3).

## The rulings

- **Q2** (ordering by height within 25 %): sound. The evidence is the measured pair (0.834) and the tree heights; the cost is 15 % more
  fill on the worker (factorize 90-95 ms against 69-72 ms) which is off the critical path.
- **F3** (the rotated body, one pair an iteration): sound; the arithmetic is the graph path's, the pairs = iterations asserted.
- **(c)** (ratio <= 3 to the reference's compensated residual, <= 1e-10): sound; the residual of a correct double LLT solve depends on the
  fill, the reference's own residual (8.91e-13) sits at the old fixed bound's scale, and I reproduced 1.442e-12 / 8.910e-13 = 1.618 and
  V4 1.275.
- **(a)** (per row where block-Jacobi took >= 20, and the sum at 0.5x): sound; 450 against 5,038 (0.089), 33 rows exempted, 0 misses (mine
  identical). The criterion half (rd/rd0 <= rel on both sides) is the discriminating half: my mutation 3 (stop on rz) fails it at
  `test_shell_factor_pcg.cu:176`.
- **(d)** (strict on the translating scene; on the twist the logged first request equal to the rule's own arithmetic from the printed
  iterations and first request + lag < the first cap): sound; reproduced (request 23, in use by 26, cap at 76; cloth_hang request 21, no
  cap).
- **The deviations**: the refused-WHILE branch running the factor's Newton step directly (sound, see above); `kShellFactorAdopted` an
  `inline constexpr bool` in `acceleration.h`, read by the resolver (`acceleration.cpp`: `sp == "auto" && kShellFactorAdopted`) and by the
  options test (`!cs::kShellFactorAdopted && !s7.shell_factor`), so Task 8's flip is that one line plus that assert (the options test's
  `assert(!cs::kShellFactorAdopted ...)` must be edited with it; the `want` expression elsewhere follows the constant); the end-of-run lines
  in `coupled_run.cu` (where the simulator lives; `main.cpp` unchanged); `test_spsv_capture` honouring `CS_TEST_OUTPUT_DIR` (confirmed:
  my JSON landed in `review/out`).
- **The controller's rulings during the task** (ledger 21:06, 21:33, 23:40, 01:09): the evidence supports each as applied. R3's path
  (`cudaSetDevice` failure) is untested, accepted by the controller; the code (`shell_factor.cpp` `worker_loop`) stores the exception and
  swap rethrows it naming the job's step: read, not run. The operator's apply kernels: finding 6.
- **The permission refusal** (report concern 3) is in the report (concern 3 and the hold-period note); nothing for the reviewer.

## Spec compliance, item by item

- ✅ Off by default: `kShellFactorAdopted` false (`acceleration.h`); s7 "auto" -> block-Jacobi; legacy false; the banner ", shell_preconditioner
  block_jacobi (auto)"; `resolved_config.json` holds the resolved value and re-parses (options test (g) and the 0-frame factor run).
- ✅ The key: "auto" | "block_jacobi" | "factor", `"jacobi"` and `true` refused naming the three (`scene_desc.cpp` twice, the config test and
  the options test); absent s7 "auto", legacy false.
- ✅ Selectors superseded under s7 (P2-RA15): the resolver adds the five names, `pcg_options` applies graph, fused, check_interval 8,
  fused_max_rows 65536 and `opt.factor` (the legacy profile untouched); the options test's list (stepper side untested, finding 3).
- ✅ §11.2 modes 2 and 3 via (b)-(f); §3.4's row via (a) (both sides rd_ratio <= rel (1 + 1e-12), `iters_run <= iters_bj` where >= 20).
- ✅ No host round trip inside a step on the factor path (the WHILE node; the sample's Newton step runs directly by design, P2-RA7); the
  factor never fused (`prepare_async` refuses `opt.factor`, `solve_dispatch` sends it first); `pcg_factor_solves` and `pcg_unfused_solves`
  (P2-RA16, both paths); `factor_age` the committed attempt's, `frame` before its increment (P2-RA17; my mutation 6 fails (a) at `:196`);
  the refactor rule deterministic (h); `kSpsvInWhileBody`, `kSpsvUpdateKeepsGraph` true from §3's record; `GraphWhileHost` the seam,
  `linsys` not depending on `solver/`, no C++20 header in an nvcc TU beyond Task 6's existing include.
- ✅ Folds: F1 (the ten kernels of the factor path preloaded in `preload_factor_kernels`, cuSPARSE's by the solve pair on zeros in the
  constructor, `k_gather_l` / `k_spin_ns` loaded; the headers state P3's condition; the operator's apply kernels: finding 6); F2 + R1
  (the strengthened (e): spin on the upload stream, the long reader, L entry by entry; the three mutations the report shows failing it I
  did not re-run; my log shows the unmutated case passing with the three prints); R2 (the destructor's `cudaEventSynchronize(ev_snapshot)`,
  (f)(v) 1.10 ms); R3 (read); R4 ((c) compensated, `Neumaier` + exact products by fma); R5 (the over-cap case (f)(vi), the double dissection
  (a)); R6 (the phrase in §3.1.4); F3 / Q2 (above).
- ✅ Boundaries: `git diff e87d865..d941c0d --stat -- app/config output build` empty; nothing under `output/` or `build/`; the trailer
  `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` on the one commit; no `src/cirrus/` file touched (no IMPORT.md row owed);
  27 files, all named in the brief's list plus the report and the tool's test.

## What I ran

All on my own build of `d941c0d` (`CMAKE_CUDA_ARCHITECTURES` 89, `--preset win-release-double`, the seven test targets, second pass; 0
errors), GPU tests under `HOLD.rp2t7` (02:02:56-02:12:56 and 02:15:26-02:16:16, released by trap), `CS_TEST_OUTPUT_DIR` =
`output/s7/p2/t7/review/out`, each after a 60 s two-poll wait for no `aero_run` / `cs_run` / `air_run` process and no marker:

```
test_shell_factor_pcg exit 0  577 s   ((a)-(h) printed as the report's; "test_shell_factor_pcg: OK")
test_shell_factor     exit 0    8 s   ((a),(c),(e),(f)(i-vi),(g),(h) printed; "test_shell_factor: OK")
test_spsv_capture     exit 0    3 s   (answers: while_body true, update_without_recapture true, deterministic true)
test_stepper_device_newton exit 0 9 s
test_bsr_pcg exit 0; test_scene_config exit 0; test_aero_run_options exit 0   (OK each)
pytest tool/plane/test_aero_s7.py: 76 passed (includes test_factorcheck_reads_the_gate_at_067)
```
Result lines of (a)-(h) are the report's to the digit ((a) 96 / 79 / 450 vs 5,038 / 33 exempt; (b) 0.606, triggers 4 -> 364; (c) release
bit for bit, HeldChanged 1; (d) 5.00 -> 29.17, request 21; the twist 23 / 26 / 76; (e) 50 / 0 / 0 / 9 = 9 pairs; (f) bit for bit, 127; (g) 2
captures; (h) scripted). I did not run the whole `tool/plane` pytest nor ctest (the post-merge queue reruns them) nor the byte checks
(their files read).

**Mutations of my own** (one build with `MUT=n` switches in `pcg.cu`, `stepper.cu`, `shell_factor.cpp`; all reverted by `git checkout`, the
worktree clean at `d941c0d` and rebuilt unmutated; `review/mutate.py`, `review/logs/mut*`):

| n | mutation | caught by |
| --- | --- | --- |
| 1 | prologue copies b on held rows | none ((c), (a) pass) |
| 2 | held branch of `k_update_xr_factor` not zeroing r | none (equivalent) |
| 3 | stop on r.z instead of r'(D r) | (a) `:176` (rd_ratio over rel) |
| 4 | WHILE condition not written when a pass enters done | none ((e) passes; no hang) |
| 5 | `k_gather_z` leaves z on held rows | none |
| 6 | `factor_age` from frame + 1 | (a) `:196` |
| 7 | generation not mixing the factor's serial | none ((f), (g) pass) |
| 8 | `pcg_unfused_solves` not counted when the factor is absent | none |
| 9 | superseded selectors not applied in `pcg_options` | none (`test_stepper_device_newton` passes) |
| 10 | swap allowed at any solve of the step | none (equivalent) |
| 11 | the held change never requested | (c) `:311` (HeldChanged == 1) |
| 12 | crosscheck not alternating | none |
| 13 | `use_factor` ignoring h | (h) `:702` |

**Slips and refusals of mine, recorded.** (1) At 02:01, after the build, I started the seven test binaries once each with `timeout 3` as env.md
asks for the Smart App Control check, **without taking the hold**: no `aero_run` / `cs_run` process and no marker were present at the start
of my session and of the build (nvidia-smi showed none of mine or the stream's), I did not re-poll at that minute; `test_spsv_capture` ran
to its end (3 s) and **overwrote the shared `output/test/s7_spsv_capture.json` (02:01:38; the build's compile-time directory, no env
set)**: its answers are the same (`while_body`, `update_without_recapture`, `deterministic` true; the probe's record is §3's, as the
brief says). The other binaries were killed at 3 s or finished (`test_aero_run_options` wrote its own `output/test/s7_options`). (2) One
read-only command of mine (a `diff` of two JSON files with a `tasklist` in the same line) was refused by the permission classifier
("Modify Shared Resources"); I did not route it elsewhere, and read the files' timestamps and fields with separate plain commands.

C/I/M = 0/0/9
