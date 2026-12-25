# Task 19 re-review: fix round 1 (63b0a86, 113cf68)

Reviewer: sonnet, 2026-10-25, in `D:\Github\aero_solver\.worktrees\s7-r19` (detached at 113cf68). Reference: the controller's rulings in the
ledger's 20:05 entry (the bands stand; the canary before and after a run each the median of three 60 s apart, at most three tries
before; the whole-run check from step 1,000 for runs of 2,000 steps or more on two non-negative regressors with a well-conditioned fit,
else the marked median fallback; the glides' reading; the stale lines). Reading and the tool's tests only; nothing built or run on
the GPU; no fix, no commit.

**Spec: ✅**
**Quality: Approved** (the five Importants are fixed as ruled; five Minors remain, none in a measurement)

## 1. The five Importants of the review (its numbering)

| item | verdict | evidence |
| --- | --- | --- |
| **I-1** the blocking count with its Newton-step dependence; "met on the blocking calls" removed | **fixed** | `doc:1331` (gate row), `doc:1404-1409`, `doc:1508-1509`, `doc:1265-1266`; grep finds no "met on the blocking" left in the document (only the report's §15 table naming the item). The arithmetic is reproduced in section 4. "Missed on every reading" is the ledger's ruling and is what the row says. |
| **I-2** the whole-run check | **fixed as ruled**, two residuals (R-1, R-2) | `tool/aero_v7.py:155-160, 215-278`; the doc's §1.9 rule at `doc:442-453` names what it cannot see: the first 1,000 steps, the 15 % tolerance, a sharer over half the steps, the 40-frame windows keeping the median check, the fits' range 0.63-1.86 ms and 22.1-25.5 µs |
| **I-3** the bands and the medians of three | **fixed as ruled**, one wording residual (R-4) and one side effect (R-5) | `tool/aero_v7.py:143, 199`; `tool/aero_s7.py:110-113, 1876-1920, 2027`; `doc:427-441`: the bands, the median of three before and after, three tries before (ten single canaries before), the idle values stay and are re-taken at phase 2's start, the canary's power stated, the guards named (the process list and the in-run check) |
| **I-4** the glides cannot be re-judged | **fixed** | `doc:1086-1090` (§2.4), the cost-table cells `doc:1277-1278` ("shared at the time; undetermined under the final rules; idle by the controller's reading"), the headline `doc:1286-1292`: the controller's reading quoted as ruled (no process in 1,191 and 1,207 polls; the two causes measured; both runs within the whole-run check; the wall times consistent with the 40-frame window's 1.55x). The sentence "a single after-run canary decides nothing" is gone. |
| **I-5** the 21 stale places and the merge conflict | **fixed**, one remnant (R-5b) | A15: `doc:1174, 1189, 1246, 1338, 1491` all read eef37ef's reading (0.96x and 0.99x at equal time; 3.1x/3.8x named as the earlier landing's floor time); allocation: `doc:528, 530-531, 818-823, 858, 1266, 1330` carry "before any landing" / "met over the flight, missed on the floor until Task 16b"; "the gate closed" and "0 but 6 logged growths" are gone from the document; the tree is named "the phase-1 tree at 1f38d69, before Task 16b's fix" (`doc:269, 465, 531, 1251, 1478`). |

Tally: **5 of 5 fixed**. The review's Minors M-1 (43.82), M-2 (h^0.76, no 0.81/0.82, the sentence reworded), M-3 ("below this table's
374.4-475.5 ms, which are for a step 1.95 times as long"), M-4 (per-second columns), M-5 (the legacy-step glide: 296.9 ms, 51.46 min,
1.27x; the step's 1.17x) were checked in passing and read as the report's §15 says (`doc:269-272, 1279, 1292`); the rest of §15's
table I did not re-review.

## 2. The tool's changes

**`whole_run_check` (aero_v7.py:215).** Correct against the ruling: runs of `WHOLE_RUN_STEPS` = 2,000 steps or more are judged from
`START_UP_STEPS` = 1,000 on `robin_ms` per Poisson iteration and `shell_ms` over a no-intercept least-squares fit on the Newton steps
and the PCG iterations (the solves dropped), windows of 1,000 steps against the median of the quantity over the steps from 1,000, the
15 % tolerance both sides. The fit is refused (rank below 2, scaled condition at or above `FIT_COND_MAX` = 1,000, a negative
coefficient, no Newton column) and the shell's quantity then becomes `shell_ms` per PCG iteration with `rule` = "median after
start-up (the fit ill-conditioned)" and the cause in `why_fallback`; a shorter run keeps `window_check` with `rule` = "median". The
scaling, the rank test and the window arithmetic are right; the first-out step is reported in run steps (`start + a`). My independent
recomputation (own code, same definition) reproduces the fits and the worst windows of all eleven runs (section 3): the scaled
condition of this machine's whole runs is 3.2-11.3, far under 1,000. Two residuals:
 - **R-1 (Minor). For 2,000 <= n < 2,500 steps the check cannot fire.** The windows are taken from step 1,000 with the stub rule of
 `window_check` (a last window shorter than 500 steps joins the one before), so n - 1,000 in [1,000, 1,500) leaves one window, tested
 against its own median (deviation 0 by construction). Run on a synthetic ledger: a 50 % sharer from step 1,500 to the end of a run
 of 2,000, 2,200 and 2,499 steps gives `first_out` None and worst windows 0.0 / 0.0; at 2,500 it fires. No run of this phase lies in
 the range (the cost windows have 800-1,560 steps, the whole runs 8,000 and more), and nothing pins it in the tests. Fix: require
 n >= 2,500 (one and a half windows after the start-up) or keep the median check below it; say so in §1.9.
 - **R-2 (Minor). The fallback is marked in the record, not on the verdict.** `run.json`'s `window_check.rule` says it, but an idle
 verdict carries no mark (`run_one` adds the rule to `why` only when a window is off; `rejudge`'s "idle under the final rules" omits
 it). The ruling says "the verdict marked". No re-judged run used the fallback, so nothing in the document is affected.

**`canary_median` (aero_v7.py:199) and the three measures.** The median is taken per measure over the samples
(`{k: median(c[k])}` for the three `CANARY_KEYS`); `None` when there is no sample or any is `None`. The three measures are judged
independently afterwards (`canary_within` per key with its band), so a median can be in band on each measure and no sample be.
Correct and tested (`test_canary_median_of_three_per_measure`: per-measure medians, None cases).

**`canary_samples` and `canary_gate` (aero_s7.py:1876, 1889).** Three samples 60 s apart (`CANARY_SAMPLES`, `CANARY_SAMPLE_GAP_S`),
their per-measure median; a try passes when the median is within the bands (before-table, now equal to the after-table); up to
`CANARY_TRIES` = 3 tries, a failed try logged and repeated after 120 s and the start condition; **on a refused third try** the gate
logs "not started (try 3 of 3)" and then "did not pass in 3 tries: the run is not started", returns `None`, and `run_one` returns 6
with nothing launched (pinned by `test_no_run_without_a_passing_canary`, which now asserts `CANARY_TRIES == 3`). One failed sample
(None) fails the try. Correct. A side effect worth knowing (R-5a below): `cmd_canary --write-idle` takes its agreement test from
`canary_tol`, so the air band's change also loosens it.

**The after-run median (aero_s7.py:2027).** `after, after_samples = canary_samples()` inside the `try` whose `finally` removes the
timed marker, so the marker stands through the two minutes of the three samples; both sample lists are recorded in `run.json`
(`canary_before_samples`, `canary_after_samples`); `canary_within(before, after, idle)` judges the medians. Correct.

**`rejudge` (aero_s7.py:1821, 1866).** It reads `run.json`, never touches `verdict`, `why` or `shared_from_step` (I compared the four
runs I had read before the fix round: unchanged), adds `rejudged` and rewrites the file in the tool's own format. Untimed runs are
judged by the window check only ("untimed (the window check within / off from step N)"). A run with a process-list sharer is
"shared (...)", one with a window off "shared (the in-run window check, rule, from step N)", a canary outside its band with the rule
needing three "undetermined", else "idle under the final rules". Correct on the eleven runs. Residual:
 - **R-3 (Minor). The leniency is asymmetric.** A single canary outside its band reads "undetermined"; a single canary inside reads
 "within its bands (one canary: ...)" and the run "idle under the final rules", although the final rule needs a median of three and a
 single in-band canary does not establish it (against a persistent +5 % sharer a single canary passes 29 % of the time, the median of
 three 21 %). It matters for the near-edge ones: the legacy-step glide's canary after is +9.2 % on the air, the teaser's +9.1 %, E4's
 `launch_e4` passed its gate on a retry after three refusals under the old band. Also: a run without a `ledger.csv` is printed as "the
 window check within" (`wc` empty). Fix: label the single-canary runs "idle under the final rules (one canary each side)" and "no
 ledger" explicitly.

**Tests.** `test_aero_s7.py`, `test_aero_v7.py`, `test_compare_glide.py`: **117 passed** in 2.1 s (no timed marker, no hold of mine).
The 8 new cases: `test_the_canaries_before_and_after_are_medians_of_three` (a bad first sample out-voted before and after; four 60 s
gaps), `test_rejudge_records_the_final_rule_beside_the_verdict_at_the_time` (verdict and why kept; "undetermined" with a single
canary outside; "idle under the final rules"; the untimed branch), `test_poisson_report_compares_the_trace_with_an_untraced_run`,
`test_items_prints_the_frame_clock`, `test_profile_and_ncu_take_the_callers_hold`, `test_canary_median_of_three_per_measure`,
`test_whole_run_check_from_the_start_up_with_the_work_mix` (the start-up and the landing do not fire; a sharer window fires at 3,000
and the shell at 4,000; a 1,560-step run keeps the median rule), `test_whole_run_check_marks_an_ill_conditioned_fit` (negative
coefficient, rank 1, no Newton column, and the fallback still judges). The 6 updated: `test_run_shared_by_the_canary_...`,
`test_run_shared_by_the_window_check`, `test_a_timed_run_starts_only_after_a_passing_canary`, `test_no_run_without_a_passing_canary`,
and the two band cases of `test_aero_v7.py`. They cover the rulings; not covered: the 2,000-2,499 range (R-1), the condition-number
threshold itself (only rank 1 and the sign), `rejudge`'s shared-by-another-process and single-canary-before branches, and the
idle-value agreement test under the new air band (R-5a).

## 3. The re-judgement table (doc:1069-1085) against each run.json

The table has eleven runs (Task 3's two diagnostics share a row). For every run I recomputed the fit (a / b), the scaled condition and
the worst windows from its `ledger.csv` with my own code and read `run.json`'s `rejudged` field and `verdict`:

| run | at the time (run.json, untouched) | my fit a ms / b µs, cond | worst windows Poisson; shell | `rejudged` | table |
| --- | --- | --- | --- | --- | --- |
| glide3_s7_1 | shared (+ window from step 0) | 1.136 / 22.76, 7.8 | -5.7 / +5.4; -3.7 / +6.2 | undetermined (one canary after: air +13.3 %) | equal |
| glide3_s7_2 | shared | 1.100 / 22.95, 6.4 | -5.7 / +5.4; -3.4 / +6.7 | undetermined (launch +18.2 %) | equal |
| glide3_legacy_step | shared | 0.757 / 24.46, 11.3 | -7.2 / +4.3; -1.9 / +1.7 | idle under the final rules | equal |
| teaser | idle | 0.630 / 24.07, 3.2 | -6.8 / +5.8; -1.1 / +0.5 | idle | equal |
| launch_e4 | shared (window from 9,000) | 1.013 / 23.35, 5.6 | -9.6 / +3.3; -0.6 / +6.6 | idle under the final rules | equal |
| B1 b1_glide3 | idle | 1.036 / 24.44, 10.8 | -7.0 / +3.7; -1.6 / +2.3 | idle | equal |
| B1 shared1 | shared | 1.138 / 23.93, 10.6 | -5.9 / +3.5; -1.9 / +3.7 | idle under the final rules | equal |
| B6 shared1 (the row) | shared (window from 8,000) | 1.025 / 25.46, 4.0 | -5.4 / +3.8; -2.3 / +10.3 | idle under the final rules | equal |
| B6 repeat (killed) | idle | 1.863 / 22.36, 9.0 | -6.8 / +3.3; -3.4 / +10.8 | idle (incomplete) | equal |
| Task 3 glide3_legacy | untimed | 1.055 / 24.47, 10.5 | -7.0 / +3.1; -2.0 / +1.7 | untimed (within) | equal |
| Task 3 glide3_c05 | untimed | 1.629 / 22.12, 7.2 | -3.8 / +2.8; -3.3 / +5.8 | untimed (within) | equal |

All eleven entries agree with `rejudged` and with my recomputation; the verdicts at the time and their `why` lists are untouched
(`verdict_at_the_time` equals `verdict` in every file). No run needed the fallback. Two observations for the reader, not defects: the
two B6 samples of one scene have fits a = 1.03 and 1.86 ms a Newton step (the fit is a per-run normaliser, as the review said), and
B6's shell windows reach +10.3 and +10.8 % against the 15 % tolerance. The "undetermined" for the two glides and the controller's
reading beside it are as ruled; the reading rests on the window check (reproduced: within), the polls (1,191 and 1,207 `none` lines
in the two `procs.log`) and the wall times (the glide whole 1.49x against the window's 1.55x, 4 % apart).

## 4. I-1's arithmetic

From `p1/cost/b2_e4_40f_counts/ledger.csv` (steps 10-77, n = 68): `api_syncs` regressed on the Newton steps and the solves with an
intercept gives **102.45 + 5.81 a Newton step + 1.16 a solve** (the document: 102.4, 5.81, 1.16). The traced window's Newton steps a
step are 22.94 (the table's "newton" row: 22.94 counted, 22.94 blocking, the record of one call a Newton step). The Newton steps a step
of the runs, from their ledgers: cost window 28.57, glide 1 30.17, glide 2 31.49, teaser whole 37.13, E4 whole 45.46. Blocking
at least 51.26 + (Newton - 22.94): **56.9 (the document: at least 57), 58.5 and 59.8 (58.5-59.8), 65.5 (65), 73.8 (about 74)**:
reproduced. The counted formula is E4's (the glide's counting run fits 2.4 a Newton step and 20 a solve), which the document applies to
nothing but E4; the blocking "at least" holds if the other blocking calls do not fall with the Newton steps.

## 5. The merge commit's resolution of §2.6

`63b0a86` is the merge of `061814b` into `b178e9e`. Against `061814b` the document differs only where Task 19 wrote (my line-set test:
the 328 changed lines of `4f01bef..b178e9e` and of `061814b..63b0a86` are equal but for the allocation row), and `phase1-ledger.md`,
`task-18-report.md`, `task-18-review.md`, `task-19-review.md`, `compare_glide.py` and `test_compare_glide.py` are byte-identical to
`061814b`. **The A15 row is eef37ef's byte for byte.** **The allocation row is eef37ef's text** ("over the flight 0; on the floor
every step ... met over the flight and missed on the floor until Task 16b; re-read after it", the `friction_snapshot` find) **plus one
inserted sentence** on the counting runs' sites and the cost windows' growths; the fix commit leaves the row unchanged. The sentence's
numbers reproduce from the ledgers: the air ledger from step 10 gives E4 54 calls on 16 steps, the glide window 46 on 12, the teaser
window 48 on 9; the coupled ledger from step 10 gives E4 6 at steps 165-166, the glide 110 at steps 28-29, 77 and 1,200-1,201, the
teaser 94 at steps 72-73 and 456-457. Two nits in that sentence: it runs on from the previous one without a full stop ("most in the
first 0.2 s The counting runs' calls ..."), and it attributes the coupled-ledger calls to "the launch's and the release's contact
pairs, `friction_snapshot`'s", an inference the ledgers do not show (70 and 18 calls at steps 28-29 look like logged growths of a
shell array rather than eight calls a step of per-step temporaries).

## Findings of this re-review

**Critical: none. Important: none.**

- **R-1 (Minor)** the whole-run check cannot fire for 2,000-2,499 steps (`aero_v7.py:155, 215`; section 2).
- **R-2 (Minor)** the fallback marks `window_check.rule` but not the verdict (`aero_s7.py:2038`, `1866`).
- **R-3 (Minor)** `rejudge` is lenient on single in-band canaries and on a missing ledger (`aero_s7.py:1821-1863`; the table's "idle
  under the final rules" for the legacy-step glide, `launch_e4`, B1's first attempt, B6's row rests on one canary each side).
- **R-4 (Minor)** the canary's power (`doc:434-440`): "about a third of the time under either rule" is the empirical 14 of 42
  overlapping sixty-second triples (a binomial error of about 7 points); the pooled estimate for the rule as implemented (always
  three) from the 68 is 21 % (18 % from the 48 post-run ones), against the single canary's 29 %: the unconditional median
  of three is stricter than one canary, not equal; three tries then start a +5 % sharer 51 % of the time, not "about 70 %" (that is the
  33 % figure cubed). State both and the error.
- **R-5 (Minor)** (a) `cmd_canary --write-idle` takes its five-repeat agreement test from `canary_tol`, now 10 % on the air step: the
  re-take the ruling schedules for phase 2's start would accept a window with up to 10 % spread (the 68 canaries span 23 %); keep a
  separate 5 % agreement tolerance for the idle values. (b) The report's §12 (`task-19-report.md:251`) still reads "the allocation
  gate '0 but 6 logged growths at steps 10-11'" as history of stage 4; §15 supersedes it, but a sentence "(superseded: §15)" would
  stop it being quoted.

## What I ran

- The three tool test files from the worktree (`uv run --frozen --project tool/plane python -m pytest tool/plane/test_aero_s7.py
  tool/plane/test_aero_v7.py tool/plane/test_compare_glide.py -q`): **117 passed** in 2.1 s.
- My own read-only scripts over the ledgers and run.json files: the fits and windows of the eleven runs, the counting run's regression
  and the Newton-step counts, the growth-call sums, the canary triples (empirical and pooled, the 68 and the 48), a synthetic probe of
  `whole_run_check` at 2,000-3,000 steps (importing `tool/aero_v7.py`; no file written outside the scratchpad); `git diff` of the two
  commits, the line-set test of the merge and the row comparison of §2.6 against `061814b`.
- Not run: any build, GPU run, profiler, ctest, `aero_s7.py rejudge` or any command that writes a run.json.

C/I/M = 0/0/5
