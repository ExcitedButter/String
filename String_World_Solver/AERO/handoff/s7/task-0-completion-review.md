# Task 0 completion review: e8a8e9c (149b0c9..e8a8e9c, doc/aero-s7-measurements.md section 1 on driver 610.88)

Scope: the one commit (doc only). Recomputed from the files under `output/s7/`; read-only; no GPU, no builds. File:line below are lines
of `doc/aero-s7-measurements.md` as committed at e8a8e9c unless a path says otherwise.

## Verified numbers (mine, recomputed)

| item | doc | recomputed | ok |
| --- | --- | --- | --- |
| B1 steps, sum of total_ms, mean | 24,960; 388.3 | 24,960; 9,692,537 ms; 388.32 | yes |
| B1 min per simulated second (x10,400 steps/s) | 67.31 | 67.31 | yes |
| B1 median / p95 (whole) | 404.3 / 479.0 | 404.3 / 479.0 | yes |
| B1 steps 0-14,999 mean / median / p95 | 357.2 / 364.5 / 440.4 | 357.2 / 364.5 / 440.4 | yes |
| B1 steps 15,000-24,959 | 435.2 | 435.2 | yes |
| 357.2 against the 596.21 attempt's idle part 359.9 | within 0.8 % | -0.75 % (shared1's first 15,000 steps: 359.9, 62.38 min/s) | yes |
| B6 mean; min per sim. s | 470.2; 40.75 | 470.2; 470.2 x 5,200 / 60,000 = 40.75 (teaser: 5,200 steps/s) | yes |
| B2 / B1w / B5 ms a step | 375.1 / 296.4 / 356.9 | 375.14 / 296.37 / 356.88 | yes |
| 596.21 windows against these | +0.8 / +0.4 / +0.5 % | 372.1, 295.3, 355.1 give +0.8 / +0.37 / +0.50 % | yes |
| run.json of B2, B1w, B5, B1, B6 | idle, 0xffff0000, 610.88 | all five: verdict idle, why [], pinned 0xffff0000, "RTX 4090, driver 610.88", idle canary 8.9 us | yes |
| polls | 145, 116, 70, 1,818, 916 | identical | yes |
| canary before/after launch | 9.1-9.3 us, +2.2 to +4.5 % | 9.1-9.3 against 8.9 | yes |
| PCG / air margins | 1.6 % / 4.8 % | max 1.52 % (B5 after 22.23 us); max 4.8 % (B1w before 54.77 ms against 57.52) | yes |
| B6's first canary refused | 9.4 us, +5.6 % | driver5.log 15:29:58 "9.4 against idle 8.9 (+5.6 %): not started (try 1 of 10)"; B6 started 15:32:00 | yes |
| B2 shared1 | cs_run 43048; after +11.2 %, PCG 38.46, air 123.0 | run.json why and canary_after identical | yes |
| delta_base (18 quantities) | every quantity under half its tolerance, max 0.30 | delta_base.json = b1_vs_rec.txt; centre at touchdown 0.06017/0.2 = 0.30 (max); v 0.00077/0.005 = 0.15; lost@0.4 0.0020/0.01 = 0.20; pitch@0.4 0.15/1.5 = 0.10; ratio 0.23 %/5 % = 0.05; dev 0.158/2 = 0.08; pitch_release 0.04 | yes |
| every cell of 1.3's table | as printed | matches b1_vs_rec.txt to the digits shown | yes |
| same-binary spread (b1_vs_b1s.txt) | v 0.0031 (0.61), pitch@0.4 0.43 (0.29), lost@0.4 0.0038 (0.38), td 0.01 s, xy 0.011 m, ratio 0.32 %, dev 0.02 | 0.003068 (0.614), 0.43 (0.287), 0.003825 (0.38), 0.01, 0.01138, 0.3193 %, 0.024 | yes |
| 4x B1's delta_base; 2 delta | 4x; 0.0061 > 0.005 | 0.003068 / 0.000767 = 4.0; 0.006136 | yes |
| unknown 1 (b3r_e4_report.json, trace.ranges.solve) | 0.429; 995 ranges; 18.71 s; 10.69 s busy | gpu_busy 0.5714 so 0.4286; 995; 18,713.6 ms; 10,693.2 ms | yes |
| unknown 2 (trace.ranges.pcg) | 0.021; kernel 0.961 (20.68 s); queued 0.46 s; idle 0.38 s (0.018); 21.52 s | queued_other 459.1 / 21,521.6 = 0.0213; kernel 0.9608; idle (21,521.6 - 21,140.6) = 381 ms = 0.0177 | yes |
| the other range fractions in 1.4 | step .685 ... commit.air .600 | all match trace.ranges | yes |
| B3 against B3r | API counts and kernel instances equal; PCG iterations 860,156 against 859,471 (+0.08 %) | against.api_equal and kernels_equal true; ledger_counts 859,471 / 860,156 | yes |
| in-step API (B3r) | 14,613.7 / 1,179.9 / 594.9 | 14,613.75 / 1,179.94 / 594.92 | yes |
| B3 totals | 14,614.5; 1,206.2; 653.3 a step; GPU busy 0.681 of 71.3 s | 14,614.53; 1,206.18; 653.34; 0.6811 of 71,331 ms (b3: 0.6815 of 71,292) | yes |
| 610.88 unit kernels (B3) | 15.88, 1.58, 1.22; pcg 99.5; smoother 43.06 (6,235.6 x 6.91 us); R&R 5.90; walls 4.53; within 0.3 % of 596.21 | identical; 596.21: 15.86, 1.56, 1.22, 99.41, 42.95, 5.88, 4.52 | yes |
| NFM range's kernel | 3,306 of 3,420 ms | 3,305.97 of 3,419.81 (the adaptAndAdvect lambda's helper) | yes |
| budget redone from 2.5's basis with B1's inputs | shell 247.4-323.2; begin 47.8-59.1; Robin 60.2-70.8; commit 17.8-20.7; snapshot 0.6-0.7; driver 0.5-1.0; total 374.4-475.5; 25.0-31.7 min; 2.12-2.70x | my arithmetic: PCG 124.9 x 0.9608 x (2.55 x 0.75 ... 2.9 x 0.85) = 229.5 ... 295.8, + 0.039 x 124.9 = 4.9 at the top -> 300.7; per Newton (13.8+1.3+0.9+0.3)/28.91 = 0.564 x 28.91 x 0.4-0.6 = 6.5-9.8; per solve CCD 9.7/5.509 x 0.75/0.82 + (0.9+0.1+5.4)/5.509 x 0.4-0.6 -> 11.4-12.7; shell 247.4-323.2; begin: 35.5 + items scaled by B1/spec (36.5/35.3 x 5-12 ...) + rest 3.3/3.5 x 1-2 = 47.8-59.1; Robin 105.5 x 0.571-0.671; commit 29.6 x 0.600-0.700; total 374.3-475.5 on the rounded cells (374.4 unrounded); 24.95-31.7 min; 67.31/31.7 = 2.12, 67.31/24.95 = 2.70 | yes |
| 11.9 % over 60.2; ms_pcg 18 % over the fast mode | 11.9 %; 18 % | 388.3/347.1 = 11.9 % (67.31/60.2 = 11.8 %, 60.2 being 60.16 rounded); 124.9/106.1 = 17.7 % | yes |
| minutes rise 2.7-3.5 | 2.7-3.5 | 31.7-29.0 = 2.7; 25.0-21.5 = 3.5 | yes |

No number in 1's tables or prose differs from report.md, stages.md, delta_base.json or the report JSONs, and the tables agree with the
prose (67.3 in 1.6 is 67.31 rounded). The status paragraph's figures (queue end 16:53:54, B1 12:47:51-15:29:54, B6 15:32:00) agree with
run.json and driver5.log.

## Findings

Counts: Critical 0, Important 2, Minor 4, Nit 1.

**I-1 (Important) The doc says the gate's tolerances stand; the controller's ruling already sent to Task 3 says they widen.**
`doc/aero-s7-measurements.md:155-156` ("the tolerances from Task 3 on are 3.2's table") and `:168` ("the gate's tolerances stand"), against
`.superpowers/sdd/aero-s7-phase1-plan/progress.md:36` (ruling: delta_base per quantity = the larger of |B1 - recorded| and
|B1 - B1_shared1|; tolerance = max(table, 2 delta_base)). Under the ruling v_release's tolerance is max(0.005, 2 x 0.003068) = 0.0061; the
other quantities stay inside their table values (pitch@0.4 s 2 x 0.43 = 0.86 < 1.5; lost@0.4 s 2 x 0.003825 = 0.0077 < 0.010). The only file
`compare_glide --delta-base` reads (plan 3255, 8750) is `delta_base.json`, which holds the B1-against-recorded differences only, so Task 3's
gate runs on the unwidened v tolerance unless the ruling is written into a file or the plan. Fix: state the ruling in 1.3 and name the file
that carries it (for example a `delta_base_gate.json` of the per-quantity maxima), or record that the ruling is not yet taken; do not leave
"stand" in the doc and the opposite in the ledger.

**I-2 (Important) Task 19's denominator is fixed only in progress.md; the doc names no consumer and the plan still reads 60.2.**
`doc/aero-s7-phase1-plan.md:8924` ("against the baseline's 60.2 ... B1's own measured value beside it") and `:8995` ("the baseline 60.2")
are unchanged; the spec's 1.2, 2.4 and 2.5 keep 60.2 by design. The doc's `:121` ("the glide's honest denominator is 67.31") is right
but says nothing about what divides by it. Task 19 (and every factor in the cost tables of 2.5 and 4.3) must use B1's 67.31 (610.88,
CCD1), with 60.2 only as the spec's fast-mode figure beside it. Fix: edit the two plan lines (or Task 19's brief) and add one sentence in 1.2
("every factor in section 2 is over 67.31; 60.2 is the fast mode's"). Until then a later task can read 60.2 from the plan and report a
factor 11.9 % too small.

**M-1 (Minor) "run-to-run spread" is confounded.** `:163-170`. B1 and `b1_glide3_shared1` are the same binary, but they also differ in driver
(610.88 against 596.21), CPU affinity (CCD1 against unpinned), and shared1 ran shared from step 15,000 (9,960 of its 24,960 steps). The doc
says "the same binary, 596.21; sharing changes the timing, not the arithmetic" but then presents 0.0031 m/s as the process's own spread; it is
an upper bound that includes the driver and affinity change. One clause saying so, or noting that a second idle B1 (about 2.7 h) would give
the clean figure, would settle it.

**M-2 (Minor) The profile numbers carry no canary or idle statement.** `:179-202`. B3 and B3r have no `run.json`, no canary before/after and no
process-poll record (`output/s7/prof/b3_e4/` holds only ledgers and the sheet); the driver (610.88) and the mask (CCD1) are in the report
JSON. The two unknowns drive the budget, and the preamble (`:3-7`) says every number states driver, CCD and canary. Add one line: "profiled
under nsys, start condition only (the profile is not a timed run), no canary after".

**M-3 (Minor) The two shares are one 4-frame window of E4 (208 steps) under nsys tracing, and 1.6 applies them to B1's whole-glide anatomy.**
`:197-202`, `:227-241`. The doc says the unknowns come from E4's first 4 frames, but 1.6 does not say that B1's flight (the sheet moving,
K differing) may carry other shares. Mention it in 1.6, or leave it to the phase-1 re-derivation of spec 4.6.1, which already carries the
third unknown.

**M-4 (Minor) 1.6's printed cells do not sum to the printed total.** `:244-252`: the printed low cells sum to 374.3, the total says 374.4
(the unrounded sum). Print 374.3 or add "sums of unrounded cells". 25.0, 31.7, 2.12 and 2.70 are unaffected.

**N-1 (Nit) `:14` "Status (2026-10-16 20:50)" opens a block that mixes the 10-15 history (the unpinned canary try "20:50-21:55" is on
2026-10-15) with the 10-16 completion**; date the 10-15 times once. Also the derivation's inputs (`budget_p1.py` under the ignored
`.superpowers/` path, `budget.txt` under `output/`) are named "not committed" at `:258`; fine under the output policy, but the budget is
reproducible only on this machine.

## Other checks (pass)

- Side tables labelled: CCD0 (1.1's table, each column headed CCD0 or CCD1; the prose says CCD1 is the measurement CCD), 596.21 (1.8
  heading "not denominators"; 1.2's last two bullets; 1.5's kernel table "B3 on 596.21"; 1.7 "596.21" and "On 610.88"). B1's first attempt
  (489.6 ms) is called a 596.21 shared run. The first-attempt killed1 driver is stated as unrecorded.
- Driver, CCD and canary stated for the five timed rows (the 1.2 table header and its per-row canary column; the lead paragraph).
- The ncu gap is stated three times (status `:16-17`, 1.1 `:98-103`, 1.5 `:206-211`) with the inheriting step (phase 3's profile).
- No placeholder, "pending" or `{T3_HOLD_END}` in the committed section 1 (section 2's headings are empty by design). I read the e8a8e9c blob,
  not the working copy, which carries Task 3's uncommitted hunks.

## Verdict

**Approved** with I-1 and I-2 to be closed (by the controller or the implementer) before Task 3 runs its gate and before Task 19; no
measured number changes. Counts: Critical 0, Important 2, Minor 4, Nit 1.
