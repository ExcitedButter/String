# Re-check of S7 phase 2 Task 13's fix commit 8e765fc (diff bb38f11..8e765fc)

Reviewer worktree `.worktrees/s7-r-p2t13` detached at 8e765fc. CPU only; nothing run on the GPU, nothing built, no commit.

**Verdict: Approved, C/I/M = 0/0/0. All four Minors of `handoff/s7/p2-task-13-review.md` are fixed; no number is re-measured.**

## The four Minors
1. **begin_step reading (was Minor 1): fixed.** The row now reads "above, by 0.13 ms (0.2 %; run 1 55.95 above, run 2 55.70 within; 0.08 ms above the
   range's unrounded top, 56.69 x 59 / 60 = 55.75)". 56.69 x 59/60 = 55.75: true; the report's table row says the same in short.
2. **Robin and commit rows (was Minor 2): fixed, parts sum to the measured.** Robin: 5.26 x 0.486 = 2.56, plus 2.61 outside = 5.17 ms a solve; the E4 fit
   (2.149 + 0.486 I) beside, labelled: 2.15 outside, 4.70 a solve, 22.8 ms a step, 91 %. Commit: 1.608 x 0.281 = 0.45, plus 8.36 of its own work = 8.81;
   the fit (7.38 + 0.281 C): 7.83, 89 %. I recomputed both from the ledgers (5.166 ms a solve; 8.81 ms): equal. Readings unchanged (within / below).
3. **Item 6's probe pair (was Minor 3): fixed.** Labelled Task 5's tree and window (`p2/t5/e4_40f`, against `p2/t10/e4_40f`): I read the air ledgers, 35.65 ms on a
   probed step, 1.78 ms a step (78 of 1,560 probed), and 48.90 at `p2/t10`; the final window `p2/cost/e4_40f`: 27.86 ms on a probed step, 1.39 ms a step. The new
   sentence on the probe's iterations: `p2/t3/e4_40f` 78.99 -> `p2/t4/e4_40f_2V10` 42.41 (the final window 42.38): the document's 79.0 -> 42.4 is true; `output/s7/scripts/p2/t5/probe_ms.py` exists.
   The report's concern line follows.
4. **Empty flight (was Minor 4): fixed; the ruling is sound.** `check_invariants` with a landing in `check_glide.json` and no ledger step over [t_from, end_t_run)
   now reads "capped steps" ok False ("NO"), naming "no step over the flight ... the bound unread" with the whole run's share, the landing row still recorded (ok None).
   Fail closed is right against 3.3 as amended: the bound is defined over the flight; "not recorded" (ok None) is for a column the run lacks, and an unread bound
   must not pass as 0 of 0. The new test `test_invariants_an_empty_flight_does_not_pass_the_capped_bound` covers the touchdown equal to and before the release.
   Suite: **80 passed** (79 + 1). `invariants` on the gate's five runs: exit 0 on all five and the output byte-identical to before the fix on the glide, E4 and
   diagnostic runs I compared (E4 still "0 of 8307 over the flight", 89 of 2,849 recorded; the A15 "finding" lines unchanged on the glides).

## Shape
Four files (`doc/aero-s7-measurements.md`, `handoff/s7/p2-task-13-report.md`, `tool/aero_s7.py`, `tool/plane/test_aero_s7.py`); nothing under `src/`, `test/`, `app/config`,
`output/`, `build/`; trailer `Co-Authored-By: Claude Fable 5.1`; the tool diff touches only the M1 branch of `check_invariants` and its docstring.

C/I/M = 0/0/0
