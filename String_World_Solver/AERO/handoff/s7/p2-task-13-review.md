# Review of S7 phase 2 Task 13 (the cost table 3.5, the hand-off 3.7, report --baseline-of / --phase2, the folds M1-M4)

Reviewer worktree `.worktrees/s7-r-p2t13` at bb38f11 (commits dd290ba, bb38f11 over 0f43b54). 2026-10-29.

**Spec: ✅**
**Quality: Approved**

C/I/M = 0/0/4

## Headline
18.74 min per simulated second (18.40, 19.08; step clock) = 2.34x over phase 1's 43.82, 3.48x over B1's 65.21; the target 8.76-14.61 and the
absolute "about 2 min" MISSED (9.4x), as the document says (a finding, not a merge criterion, said where the target is read); the factor-path
budget 13.0-21.5 MET at 68 % of its range (block-Jacobi 17.1-24.1 within as well). All reproduced by my own scripts.

## Steps 1-6 (plan lines 5167-5272)
1. Step 1 ✅ `tool/aero_s7.py` cmd_report (parses `--baseline-of RUN=BASE` into a dict, malformed -> exit 2 naming it; per-run base else `--baseline`;
   `--phase2` = `v7.table(PHASE2_HEAD, items_counts_cells(run, run)[:-1])`; `items_counts_row` is the join of `items_counts_cells`, existing callers
   unchanged). The test `test_report_takes_a_baseline_per_run_and_the_phase2_table` FAILS on 0f43b54's tool (I ran the new test file against the old
   tool from `git archive` in scratch: the 3 new tests fail; a 4th failure there is a repo-layout test of my scratch copy, not the task's). Pytest in the
   worktree: **79 passed** (76 before + 3).
2. Step 2 ✅ both `report` commands rerun into my scratch: byte-identical to `output/s7/p2/cost/table_vs_base.md` and `table_vs_p1.md`
   (uncommitted, as the plan allows; the document quotes them).
3. Step 3 ✅ section 3.5 (lines 3624-3760): seven rows with both factors, the headline, target, budget, the per-stage table with every column, the
   floor, the split at the touchdown (M3).
4. Step 4 ✅ section 3.7 (3836-3950): nine numbered paragraphs, each with its run.
5. Step 5 ✅ consistency pass: the 42 existing rows equal their run directories (the author's `t13_consistency.py` rerun read-only on the worktree
   doc: "0 rows differ"); Task 5's six rows recomputed by `aero_s7.py items --task 5 ...`: equal cell for cell; 3.0 (g) cells true to 3.1;
   `grep -n "\[E\]"` after line 1600 lists only estimates named as the plan's / spec's; no "repeat pending" left; the opening sentence true.
6. Step 6 ✅ commit file list = the plan's three files (+ the report in its own commit); trailer `Co-Authored-By: Claude Fable 5.1` on both; nothing
   under `src/`, `test/`, `app/config`, `output/`, `build/`; `git diff 0f43b54..bb38f11 -- tool/` is the report options and the two invariants
   readings only (no existing option's default changed).
- M1 ✅ (flight reading + landing recorded, test first), M2 ✅ (floor 1e-4 x mean n_particles per simulated second, NFM per sample, test first),
  M3 ✅ (split in 3.5), M4 ✅ (the three windows' `run.json`: "idle under the final rules", rejudged 2026-10-29T16:13:34; the task ran no GPU:
  `output/s7/p2/gate` untouched since 12:03, `p2/cost` written 16:23 = the tables).

## Findings (all Minor; none changes a number)
1. **Minor** `doc/aero-s7-measurements.md:3735` (per-stage table, begin_step): "at the top (+0.1 ms; run 2 within)". The budget is 55.4-55.7; the
   mean 55.83 (run 1 55.95) is above it by 0.13 ms (0.2 %); "above, by 0.1 ms" is the table's own vocabulary (within / below / above). Honest
   number, soft word. Fix: "above by 0.13 ms (0.2 %), run 2 within".
2. **Minor** `:3734`/`:3736` (Robin row): "5.17 ms: 5.26 iterations at 0.486 ms an iteration and about 2.1 ms a solve outside them" does not sum
   (2.56 + 2.1 = 4.66 against 5.17; the measured residue is 2.61). 2.1 is the E4 fit's intercept (2.149), disclosed in the same cell (22.8 ms, 91 %).
   Fix: say "2.6 ms outside them as measured, 2.1 in the E4 fit (91 %)". The same for the commit row (fit 7.8 against measured 8.8).
3. **Minor** `:3908-3909` (3.7 item 6): the probe's "35.65 ms on a probed step ... 1.78 ms a step over every step" are Task 5's tree's numbers (`p2/t5/e4_40f`,
   78 of 1,560 probed), while item 2's table quotes E4's final window at 1.39 ms a step (27.86 ms on a probed step; `p2/cost/e4_40f`).
   Both true; an unlabelled pair of E4 probe values. Fix: label item 6's pair "at Task 5's tree" and add the final window's.
4. **Minor** `tool/aero_s7.py` (check_invariants, M1 branch): a `check_glide.json` landing with no flight steps (mf = 0) reads share 0.0 and passes
   silently; unreachable on the gate's runs, no test. Fix: ok False (or None) when the flight mask is empty.

## The evidence (scripts under the scratchpad `r13/`: lib.py, a.py, b.py, c.py, d.py, e.py)
- a.py: the seven rows' min per simulated second and every factor, from `ledger.csv` (E4 w 14.316, glide w 12.019, teaser w 5.535, glides 18.400 / 19.077,
  teaser 15.270, diagnostic 21.309; B2 61.99, B1w 49.13, B5 29.75, B1 65.21, B6 41.37; phase 1 43.529 / 44.120, mean 43.825; refs 41.68 / 31.26 / 22.16;
  p1 teaser 29.12, p1 diagnostic 51.46; E4 whole 71.97 / 52.35 (shared)); factors 4.33/2.91, 4.09/2.60, 5.38/4.00, 3.54/2.38, 3.42/2.30, 2.71/1.91,
  3.06/2.42 = the tables'. The glide whole's phase-1 factor is over the mean 43.82 (not 43.53) as the plan says. Headline: 18.7386, x2.339, x3.480; target
  8.765-14.608; 18.74/2 = 9.37; 0.675 of the budget range; wall 2,663.4 / 2,761.9 s -> 18.84. 43.82 and 65.21 are on the same clock as the
  headline (cost_row's sum of total_ms over the simulated span 2.4 s, the baseline included).
- b.py: the split at `end_t_run`: before 118.2 / 117.3 ms (shell 27.2 / 26.7, 15.37 / 15.25 min, 80.8 / 77.0 %, PCG a Newton step 2.77 / 2.66), after 817.1 / 901.4
  (shell 722.0 / 806.9, 106.2 / 117.2 min, 19.2 / 23.0 %, PCG 41.53 / 40.76; 624 / 702 steps = 80 / 90 ms); E4 whole 122.1 / 1,811.8, 83.6 %, PCG 57.15;
  phase 1's same parts 328.6 / 544.2 (shell 389.6), 328.3 / 624.1 (465.7), E4 465.5: all equal the document. Fall-back arithmetic 16.96 / 17.41, mean 17.19
  (2.55x, 3.79x), 207 / 240 s: equal; labelled "arithmetic, not a measurement" and a lower bound (3.5 and 3.7 item 1); sweeps in the landing 3.44 / 3.41
  against 4.12 / 4.30 true.
- c.py: per-stage means (B1 149.4/95.3/101.9/28.1/1.5 = 376.2; phase 1 183.1/56.7/73.3/22.3/1.6 = 337.1, equal to 2.5's; phase 2 53.12/55.83/25.03/8.81/1.36 = 144.14),
  min per simulated second per stage (23.8/7.4/9.5/2.9/0.21 and 6.9/7.3/3.3/1.1/0.18), 4.845 solves, 3.54 Newton a solve, 17.16 Newton a step, 127.5 PCG a step,
  40.2 ms at 315 us, K 3.84, 5.26 Poisson a solve, 1.61 commit iterations; the air-ledger parts on the glide whole and E4's window (31.43 / 27.62, 6.34 / 5.99,
  5.19 / 5.10, 3.02 / 2.76, 2.66 / 2.35, 2.46 / 2.11, 1.99 / 1.91, 1.75 / 1.39, rest 1.00 / 0.19, begin_step 55.83 / 49.42) and phase 1's (31.32, 27.12 ...): all equal.
  The within / below / above readings are true to the numbers but for Finding 1.
- d.py: floor 31.43 + 3.02 + 1.99 + 1.608 x 0.486 = 37.23 ms, 4.84 min (with 0.281: 36.90; with 0.397: 37.08, so ruling 5's spread is 0.33 ms); at the gate 10.79-13.79 ms;
  NFM 22 % / 4.09 min; air share 62.2 % (phase 1 45.2 %, its floor 47.8 ms reproduced); Task 11 windows vs Task 12's 1.005 / 1.000 / 0.996, K 4.0519 / 4.0513.
- Item 5 from `output/s7/scripts/p2/t11/items/classes.txt`: 121.15 = 93.21 (33.71 + 13.44 + 24.06 + 22.00) + 1.00 + 4.31 + 1.00 + 21.63; the sums check. Item 6: `snapshot_ms` max 0 on all
  eight phase-2 runs. Item 7: Task 10b's 2.661 / 3.362 %, 98.59 / 99.36 % are in 3.3; the A15 lines re-run (below). Item 9: 88.32; 15.06-20.56; 103.38-108.88;
  13.44-14.15 min; 1.32-1.39x, 4.61-4.85x; 16.88-17.20, 1.09-1.11x, 3.79-3.86x; 81-85 %; 11.89-12.60: all recomputed equal. The spec rows quoted in item 9 (2.4-8.9 / 5.2-11.1; 4.7-13.0 / 7.3-15.0) are the spec's 2.5 (lines 270, 304).
- `aero_s7.py invariants` rerun read-only on the five runs: exit 0 on all; glides: capped 0 of 9,906 / 9,828 over the flight, 5 of 624 / 6 of 702 recorded; E4 0 of 8,307, 89 of 2,849;
  A15 erased_outside 4.77x / 4.46x printed as "a finding" with 782 / 732 against 164, the other four within (0.80/0.87, 0.95/0.92, 1.01/1.02, 1.00).
- Verdicts of quoted denominators (run.json): phase 1's glides and diagnostic originally shared, teaser idle, B6 shared1 shared, all re-judged undetermined; B1 idle / undetermined; E4 whole of
  both phases shared. Each carries its verdict beside it in 3.5 and 3.7. Not run: `rejudge`, anything on the GPU, any build.

## The rulings
1. **`invariants`: an A15 counter above 1.2x is "a finding", the exit code not counting it: sound.** It is the 3.3 amendment of 2026-10-24 ("a finding ... ruled by the controller, not a FAIL by itself")
   made literal. Before the task the tool read all five gate runs "yes" (exit 0) on the summed-particle-step floor; with M2's honest floor the glides' erased_outside would have exited 1 on a counter the
   controller had already ruled within at equal exposure. No queue gates on the code: `t12_gate.sh:193,196`, `t12_analyse.sh:77-99`, `t18_gate.sh`, `t18_analyse.sh`, the `t7/t8/t9` scripts and `p2_merge_t13.sh`
   only echo "invariants ... exit $?" or tail the text; none uses `set -e` or an `&&` chain on it. The "holds" cell prints "a finding (A15 above 1.2x: the controller's to rule, not a FAIL by itself)" and
   the detail both runs' absolute totals, the floor and the ratio, so nothing is hidden. A visible side effect, M1-mandated: E4 whole's capped reading moves NO -> yes (exit 1 -> 0); the whole-run 0.798 % stays in the detail.
   Observation for Task 14: a future queue that gates on the code must read the "finding" word as well.
2. M1's flight [t_from, end_t_run) with Task 12's masks, the hold named not bounded; a run without a landing read whole: sound (reproduces 3.4's splits to the step).
3. `report`'s cell form kept, an `against:` line added: sound (the plan's test reads "2.00x faster").
4. M3's "before" includes the 1.05 s hold: sound (the cost table divides the run's step clock; reproduces Task 12's 27.2 / 26.7). Phase 1's comparison parts end at its own touchdown (2.33 s for run 1 against 2.32), so "the same span" in 3.5's prose holds to within 10 ms.
5. Floor's commit projection at the Robin fit 0.486: sound (spread 0.33 ms a step, shown above).
6. The fall-back size as arithmetic, labelled and as a lower bound: sound; the document says "not a measurement" twice.
7. Task 5's rows and 3.0 (g) filled: sound (recomputed equal). 8. Scripts under `output/s7/scripts/p2/t13/` uncommitted: consistent with Tasks 11-12. 9. Headline on the step clock with the wall clock beside: sound, B1's and phase 1's figures are step-clock too. 10. Report in its own commit: sound.

## What I ran
CPU only: pytest `tool/plane/test_aero_s7.py` (79 passed; and the new test file against 0f43b54's tool from `git archive`: the new tests fail); both `report` commands to scratch (identical to the task's files);
`items --task 5` x3; `invariants` x5 (read-only); `t13_consistency.py` on the worktree doc (read-only); my scripts a-e. No GPU, no build, no `rejudge`, no process of anyone's touched; no permission refused; `TIMED_RUN_IN_PROGRESS` absent throughout.

C/I/M = 0/0/4
