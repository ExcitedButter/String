# Task 19 review: S7 phase 1, the measurements (the gates' readings, the cost table, the headline, the canary study, the hand-off)

Reviewer: sonnet, 2026-10-25, in `D:\Github\aero_solver\.worktrees\s7-r19` (detached at b178e9e; `output/` the main checkout's junction).
Brief: `output/s7/briefs/review-19.md`. Read: the plan's Task 19 (lines 8862-8966), the spec §4.6/§2.4-§2.6, the implementer's report, the
diffs `4f01bef..b178e9e` and `3e4657a..b178e9e -- tool/`, the ledger on `s7-perf`, `4f01bef..s7-perf` (the document's changes of
eef37ef), and the data under `output/s7/p1/{cost,gate,t19,t9..t17,t15_review}`, `output/s7/baseline/*`, `output/s7/prof/p1/t19`.
Every number below marked "reproduced" I recomputed from the run files with my own scripts (not the tool's functions); what I could
not reproduce is named.

**Spec: ✅**
**Quality: Needs fixes** (no Critical; 5 Important, all in the document's wording or in the two adopted proposals' evidence, none in a
measurement; the numbers of the cost table, the headline, §2.2's cells, the gates' counts and phase 2's budget are right)

## Spec compliance, item by item (the evidence file)

| item | | evidence |
| --- | --- | --- |
| Step 1: `cost_row(L, dt, A=None)`, the report's "adaptation passes" cell after "Poisson a commit", the plan's case verbatim | ✅ | `tool/aero_s7.py:375`, `REPORT_HEAD`; `test_cost_row_reads_the_adaptation_passes` passes (107 of 107) |
| Step 2: the three windows (idle, shared first attempts repeated), `_counts`, `table.md`, the counts line above the table | ✅ | `output/s7/p1/cost/{b2_e4_40f,b1w_glide3_40f,b5_teaser_40f,*_shared1,b2_e4_40f_counts,table.md}` (M-12: the shared attempts' rows are not kept beside the idle ones) |
| Step 3: §2.5 table with targets and budget, headline, target/budget verdicts, per-stage within/below/above, floor | ✅ | doc:1177-1239 (M-1 to M-5) |
| Step 4: §2.7, the seven §4.6.1 items with run directories, the brief's additions, phase 2's budget re-derived | ✅ | doc:1344-1448; item 7 (ncu) is reported as not measured with the probe's log `output/s7/prof/ncu_nfm_2_ncu.log` (line 60: `ERR_NVGPUCTRPERM`), a gap of the machine's setting, not of the task |
| Step 5: §2.1-§2.3 read against the run directories, §2.3's heading, `[E]` audit | ✅ | spot-checked §2.1 (capped steps 1 / 13 / 1, ratio Δ 0.036, touchdown Δ 0.055: reproduced), §2.3 S3's paired spreads (814 / 1,064 / 15: reproduced), D7 99.4-99.5 %; `grep -n "\[E\]"` lists nine hits, every one an estimate of the spec's, each named as such |
| the busy fraction by the corrected method (report §3) | ✅ | `prof/p1/t19/poisson_e4_report.json` (`poisson`) |
| the synchronisation gate on blocking calls (report §4) | ✅ with I-1 | `prof/p1/t19/sync_rel_e4_graph_report.json` |
| the canary study and the cost runs (report §10-§11) | ✅ | `p1/t19/canary/*.jsonl`, `analysis.json`, `p1/cost/*` |
| §2.2's six cells from queue 10 | ✅ | reproduced to the digit |
| §2.6's gates in the ruled readings | ✅ with I-1, I-5 | doc:1241-1343 |
| §1.6 and §1.9 | ✅ with M-3; I-2, I-3 for the proposals | doc:268-272, 397-439 |
| Step 6: one commit, the plan's files, the trailer | ✅ | b178e9e; all four commits carry `Co-Authored-By: Claude Fable 5.1` (env.md's) |

## Findings

**Critical: none.**

### Important

**I-1. The synchronisation gate's blocking count (51.3) is the value at 22.9 Newton steps a step; it scales with the Newton steps and
the document gives it as E4's.** `doc:1246` (the gate row), `doc:1309-1342` (the table), `doc:1413` (the decision points), report §4.
The trace is E4's first two frames (68 steps from the 10th) and its coupled ledger's Newton steps a step are **22.94**
(`p1/cost/b2_e4_40f_counts`), exactly the table's "the Newton steps (`newton`: one packed record a Newton step) 22.94 counted, 22.94
blocking". The cost window runs 28.57 Newton steps a step, the glide whole 30.17, the teaser whole 37.13, E4 whole 45.46
(`ledger.csv` means). If only that record scales (it is one blocking call per Newton step), the blocking calls are at least 57, 58,
65 and **74** there (above the gate's 70 on E4 whole); the counted calls scale too (a regression of the E4 counting run's `api_syncs`
on its Newton steps and solves: 5.8 a Newton step). The gate is defined on B2's scene and the counting runs are two frames, so the
verdict "missed as counted" stands, but the 51.3 and the decision points' magnitudes are early-flight numbers. Fix: print the Newton
steps and solves a step of the traced window beside 241.0 / 203.3 / 51.3 and the per-Newton-step slope (§2.6 row and §2.7 additions),
and say that the 51.3 is the value at 22.9 Newton steps a step.

**I-2. The whole-run window-check proposal (doc:430-438; report §13 ruling 3): the evidence reproduces, the rule has holes the document
does not name.** Reproduced: with the existing check's quantities (`robin_ms` over Poisson iterations; `shell_ms` over a no-intercept
least-squares fit on Newton steps, PCG iterations and solves), windows of 1,000 steps, the median over steps from 1,000, the worst
windows after the first are (Poisson low / Poisson high / shell-fit high, %): s7 glide 1 -5.7 / +5.4 / +5.2; glide 2 -5.7 / +5.4 /
+5.5; legacy-step glide -7.2 / +4.3 / +3.6; teaser -6.8 / +5.8 / +1.7; E4 whole -9.6 / +3.3 / +4.1; B1 -7.0 / +3.7 / +2.0; B6 -5.4 /
+3.8 / +8.0 (+8.3 as-is); the first window reads 0.83x on the s7 glides (-17.2, -17.5 %), 0.82x legacy, 0.86x B1. "Every whole run
within +-9.6 %" holds. Holes:
 (a) **It cannot fire on a run shorter than about 2,000 steps.** The 40-frame windows have 1,560 steps (E4, glide) and 800 (teaser):
 after the first window the E4 window has one window (steps 1,000-1,559) tested against its own median (deviation 0 by construction)
 and the teaser window none. The controller's ruling keeps the median check for the 40-frame windows, but the document's proposal
 (doc:434-437) says neither that nor where the cutoff lies; and "a sharing episode in a run's first 1,000 steps is seen by the canary
 and the process list only" understates it: for every window of §2.2 and the cost table those 1,000 steps are 64-100 % of the run.
 (b) The tolerance stays 15 % (`WINDOW_TOL`) while the idle windows after the first drift -5 to +6 % smoothly on a glide (the leaf
 cells grow x1.6-1.8) and -9.6 % on E4: a window median must move more than 15 % to register, and a sharer present for more than half
 the run moves the run's median with it and is invisible to a median-relative check.
 (c) The shell's fit is a per-run normaliser, not a model: its coefficient on the solves is -2.6 / -2.6 / -1.3 / -3.9 / -4.2 / +0.5 /
 -4.6 ms (glides, legacy, teaser, E4, B1, B6), negative and of both signs (collinear with the Newton steps; the report's own ruling 5
 says so), the design matrix's condition 4.7e3-1.6e4 raw and 5-20 after column scaling (well-conditioned numerically, 3 parameters on
 8,000-24,960 steps and 8-25 windows, in-sample: a sharer over 20 % of a run is partly absorbed); and it does not remove the landing
 (B6 +8.3 % at steps 7,000-7,999).
 (d) The "worst windows" pairs (doc:437-438) are (the Poisson iteration's worst low, the shell fit's worst high): the Poisson highs
 (+5.4, +5.8, +3.7 ...) are not shown.
Fix: state the cutoff (steps) below which the median check stays, the tolerance, and which side each quantity bounds; word the cost
as "the first 1,000 steps of a whole run and all of a 40-frame window".

**I-3. The canary-band proposal (doc:419-429; report §13 ruling 2): the evidence bears the loosening, not the stated cost.** What
bears it (all reproduced from the 68): the 5 % air band refuses 45 and the 10 % one 13; the excursions are single canaries (adjacent
out-of-band pairs 2, 2.3 expected under independence; windows of three with at least two out 6 of 60, 9.6 % expected); the runs do not
see them (ledger means of the shared first attempts 322.5 against 322.9 ms a step and 242.6 against 243.1; wall 504.7 / 505.4 s,
380.0 / 380.8 s; queue 10's pairs and triples within 0.6 %); the excursions follow the host launch round trip (Spearman 0.49 between
the air and the launch canary) and not the GPU's clock, power or temperature (|rho| at most 0.24; one of the 13 out-of-band air
canaries had a low clock). Holes:
 (a) **Estimated from the 68, for the rule as adopted** (two more canaries 60 s apart only when the first is out, the run judged on the
 median of the three): on the 42 sixty-second-spaced start points the first canary is out in 10 and the run would be judged shared in
 4 (**9.5 %** false-reject on the quiet machine, against 24 % for the single-canary rule). A persistent sharer that shifts the air
 canary by +3 / +5 / +8 / +10 % (a multiplicative shift of the empirical distribution) is **accepted 70 / 36 / 18 / 10 %** of the time
 (the single canary: 56 / 29 / 16 / 9 %): the rule is more lenient than a single canary toward a sharer, because a first canary out
 gets a second chance.
 (b) The band is anchored to the idle values of 2026-10-22, which the quiet machine no longer shows (the air step's median is +6.3 %,
 the launch's +6.5 % above them): the nominal "10 %" is 3.4 % above the quiet median on the air step and 3.3 % on the launch, so the
 band is a "+3-5 %" detector on the host side, not a "10 %" one; the cost-if-wrong line ("a sharer under 10 % goes unseen") is
 wrong both ways. The protocol's way out, re-taking the idle values, is declined (instruction of 2026-10-25) although a window of five
 agrees (8 of 16 windows of five among the 20 pass the tool's test, reproduced) with medians 8.1 µs and 58.3 ms.
 (c) **The proposal changes only the bands; the canary before a run stays one canary retried up to 10 times, 120 s apart
 (`canary_gate`, tool:1808).** That is a maximum filter: against a persistent +5 % sharer a run starts within its ten tries with
 probability 1 - 0.71^10 = 97 % (+8 %: 82 %; +10 %: 61 %). The after-run median of three is stricter than the before-run gate.
 (d) A sharer that ends with the run (or before the first after-canary) leaves nothing for the three after-canaries.
 (e) "No cool-down": 5- to 8.5-minute windows only; for Task 18's 1- to 2-hour runs the ledger's refusals are the only evidence. The
 recovery sentence (doc:411-414) says the first five minutes' medians "equal" those after ten: 60.9 / 60.6 and 63.0 / 63.6 do, **57.3 /
 62.3 (the glide window) differ by 8.7 %**, more than the 95 % spread of two five-medians drawn from the 68 (3.8 ms, 6.2 %); the
 direction (low first) is not a cool-down, so "no monotone decay" is the claim the data bear.
Fix: restate the cost-if-wrong with these rates; consider the median-of-three (or two consecutive in-band canaries) also for the gate
before a run; reword the recovery claim.

**I-4. The two Task-18 glides cannot be re-judged "idle" under the adopted rule, and the document says they can.** `doc:1208-1211`:
"under §1.9's proposed rules their windows pass and a single after-run canary decides nothing". The adopted rule is the median of
three canaries 60 s apart when the first is out; the glides have one after-canary each (glide 1 air 65.10 ms, +13.3 %; glide 2 launch
9.1 µs, +18.2 %: `run.json`), the other two were never taken and the machine's state at 08:00 and 10:01 is gone. The in-run part does
pass from step 1,000 (worst windows -5.7 / +5.4 %). So the re-judgement the ledger asks for at the fix round ("the whole-run rows
re-judged under the final rule") can only read "undetermined (one canary after)", and a "single canary decides nothing" rule is not one
proposed. The headline then rests on the controller's ruling and the idle 40-frame window's 1.55x, which the document should say.

**I-5. Lines of the document that read differently against `s7-perf` (eef37ef, Task 16b): the allocation gate and A15.** See "Stale
against s7-perf" (21 places). The §2.6 allocation row is rewritten on both branches (`4f01bef..s7-perf` and this branch change the same
row), so the merge will conflict there and, expected, at the adjacent A15 row; the Task-19 text ("**0 but 6 logged growths at steps
10-11**", "met", "Task 16 closed the shell's and the driver's", §2.2's Task 16 "the gate closed") must give way to "met over the flight,
missed on the floor until Task 16b". I did not run a trial merge.

### Minor

**M-1.** The headline's mean is 43.82, not 43.83: (43.5293 + 44.1201) / 2 = 43.8247; the document rounds the rounded 43.53 and 44.12.
`doc:1207, 1232, 1440`, report:240, 268 (and the commit message and the ledger). The factor 1.4879 stands (1.49x). The brief's "6,282
and 6,367 s over 2.4 s -> 43.83" is the wall clock and gives 43.92 (B1's wall 9,413.9 s: 65.37; 1.488x): the document correctly uses
the step clock (`sum total_ms`), both denominators like for like.
**M-2.** `doc:271, 1224, 1362`: the h ratio 1.308 is the legacy cap 9.8e-5 over 1.28205e-4; B1's mean step is 9.615e-5 (24,960 steps in
2.4 s, 10,400 steps a second), so h grows x1.3333 and the exponent is 0.76, not 0.81 (line 1224) or 0.82 (lines 271, 1362: the two
disagree). Line 1224's "(... not the budget's x2.55-2.9 at C = 1.0's x2.55)" is garbled.
**M-3.** `doc:269`: "337.1 ms a step - inside this table's 374.4-475.5 ms": 337.1 is below that range (the per-stage table, doc:1233,
says "below (§1.6)"). Reword.
**M-4.** The per-stage readings are per step across steps 1.95x apart (doc:1219-1233): per simulated second every stage is above the
budget (shell 183.1 ms x 7,800 = 23.8 min against 219-282 x 4,000 = 14.6-18.8; air begin 7.4 against 3.0-4.0; Robin 9.5 against
3.0-4.7; commit 2.9 against 0.9-1.5), so "shell **below**" (and doc:271) reads as better news than it is. Add a per-simulated-second
column.
**M-5.** Not in the document: the tree at the legacy step on the glide (`p1/gate/glide3_legacy_step`, `analysis.json` C: 296.9 ms a
step, 51.5 min per simulated second, 1.27x over B1; the run is shared by the start-up window) against the s7 step's 43.8 (1.17x more):
it separates the items' gain from the step policy's and is the clean statement of "the cause is the step". Suggested.
**M-6.** `doc:1374-1376`: the smoother "51 %" and the five `LaunchVoxelsOnAllTilesHelperKernel` launches "28 %" of the iteration's
kernel time, "40 of the iteration's 73 kernels", are not reproducible from `poisson_e4_loop_report.json`: the smoother is 65.6 % of the
Robin solves' kernel time (51.1 % in the commit range), the helper kernels 7.6 % (14.9 %); the loop's iteration is 72 kernels, the
graph body's 73. The direction (the smoother is the largest part) holds.
**M-7.** Report §3 / `doc:1298`: "the NFM pass 2,883.5 against 2,889.8 ms" is not in the stored reports (they give 2,464.3 / 2,470.7 for
the adaptAndAdvect kernel, 2,547.7 / 2,554.1 for the `nfm` range; the ratio, 0.3 %, is the same; WallCrossings 694.3 / 694.1 and P2G
241.7 / 241.6 reproduce). The "stretch" inference compares two runs (the node-level body 408.8 µs against the graph-level span 410.3),
and the 11.7 µs between the node-level body and the loop's 397.1 is of the size of the graph body's extra `CgStopKernel`; the
direct-launch numerator is a lower bound either way, so the gate's verdict does not move, but "no real kernel time can be" above 1 is
not a demonstration.
**M-8.** `doc:1245`: "E4's cost window: 54 logged calls on 16 steps" is the air ledger alone from step 10; the window's coupled ledger
holds 6 more (steps 165 and 166, the shell/driver side the same row says Task 16 closed).
**M-9.** `doc:1226-1227`: "(B1 8.9)" and "(B1 16.6)" are B1's per-solve and per-commit time less 24.17 and 29.0 iterations at the new
0.397 ms, not B1's measured outside-iterations time (B1's iteration is 0.765 ms all in): label them.
**M-10.** Small slips: report:270 "no sharer in 1,193 polls" (glide 1 has 1,191 polls, glide 2 1,207; 1,193 is a log's line count);
`doc:1392` the glide's sheet top speed 4.96 is run 1's (run 2 5.005), E4 5.497 and the legacy diagnostic 5.45 (all under 7.62);
`doc:411` "at its full 2,745 MHz at every canary" (59 of 68; the others 2,580-2,730, unrelated to the excursions); S3's quantiles
1.02e-3 and 5.03e-3 (doc, §2.3) are 1.01e-3 and 5.02e-3 from the log.
**M-11.** Tests and usage: no case for `poisson_report`'s `tracing_cost` (the +1.5 % evidence and `TRACE_COST_MAX`), the `cmd_profile` and
`cmd_ncu` `--hold` paths, `cmd_items`' frame-clock print; the usage text (tool:38) lacks `[--hold WHO]` for `ncu`.
**M-12.** The shared attempts' rows are not kept beside the idle ones (plan Step 2; the directories exist: 322.5 ms / 41.93 and 242.6 /
31.53); `table.md` carries every row's factor against B2 ("1.96x faster" for the glide window) while the document's factors use each
scene's baseline, which the document does not say.
**M-13.** Paragraphs at doc:684, 730, 769, 820, 855 still say the windows are pending (the note at 513 covers them); `### 2.6` and `###
2.7` follow a paragraph without a blank line (doc:1240-1241, 1343-1344).
**M-14.** B6: the killed repeat `baseline/b6_teaser` (10,381 of 10,400 steps, 468.1 ms a step, 40.56 min per simulated second, verdict
idle) agrees with the first attempt per PCG iteration within 2 % (28.3 against 28.8 µs of shell), which supports ruling 9 and gives the
teaser whole a range 1.39-1.42x against 1.42x alone.
**M-15.** The tree is named "the phase-1 tree", "the final build", "the final tree", "every task" (doc:268, 445, 511, 1179, 1346, 1384;
report:21) and measured at 1f38d69; Task 16b's `src/contact` change is not in it. The three 40-frame windows end before the landing
(no `friction_snapshot` steps); the whole glides have 546 of 18,720 steps on the floor. Name the tree "1f38d69, before 16b".

## The numbers (recomputed; reproduced / not)

| quantity | claimed | recomputed from the files | |
| --- | --- | --- | --- |
| E4 window `p1/cost/b2_e4_40f` | 322.9 ms, 41.98 min, 1.48x over B2 61.99 | 322.93 / 41.98 / 61.99 -> 1.4767 | reproduced |
| glide window `b1w_glide3_40f` | 243.1, 31.61, 1.55x over 49.13 | 243.14 / 31.608 / 49.1275 -> 1.554 | reproduced |
| teaser window `b5_teaser_40f` | 335.2, 22.35, 1.33x over 29.75 | 335.24 / 22.350 / 29.753 -> 1.331 | reproduced |
| medians, p95, shell/air/Robin/commit/driver, K, solves, Newton, PCG, Poisson, adaptation passes (all six rows) | table doc:1193-1200 | identical to the digit (the 6 ledgers and air ledgers) | reproduced |
| glides: 43.53, 44.12; B1 65.21; 1.50x / 1.48x; mean 43.83; 1.49x; 1.37x against 60.2; 1.54x against 67.31 | | 43.5293, 44.1201, 65.2056; 1.498 / 1.478; **mean 43.8247**; 1.4879; 1.374; 1.536 | reproduced except the mean (M-1) |
| per step 337.1; 7,800 steps a second vs 4,000 | | 337.113 ms; 7,800.0 | reproduced |
| per-stage means (183.1 / 56.7 / 73.3 / 22.3 / 1.6) and B1's (149.4 / 95.3 / 101.9 / 28.1 / 1.5 / 376.2); §1.6's and §2.5's budget rows quoted | | identical; the budget rows are the document's own §1.6 table (doc:249-260) and the spec §2.5 | reproduced; the readings within/below/above are right per step (M-4 per second) |
| PCG iterations a Newton step 212.2 / 170.5, Newton a solve 5.68 / 5.20, sweeps 4.42 / 4.51 (5.56, 5.81; 4.43, 4.42), PCG per simulated second 51.0 M / 50.9 M | | 212.17 / 170.46, 5.683 / 5.205, 4.424 / 4.515, 51.02 M / 50.88 M | reproduced; the exponent h^0.81/0.82 is 0.76 (M-2) |
| canary study (68): launch 8.0-8.9, median 8.2 (+6.5 %), 66 within 10 %, 11 within 5 %; PCG 21.78-22.12 (never over 1.6 %), 68 / 68; air 55.98-68.73, median 61.09 (+6.3 %), 55 and 23 | | identical (min/median/max and counts) | reproduced |
| eight windows of five agreeing among the 20; first five spreads 4.2 % and 2.5 %, medians 8.1 µs and 58.3 ms | | 8 of 16 windows; 0.0423, 0.0247; 8.1, 58.29 | reproduced |
| recovery: first-5-min medians against after-10-min (air 60.9 / 60.6, 57.3 / 62.3, 63.0 / 63.6) and the 20 before | "equal" | 60.89 / 60.57, 57.30 / 62.29, 62.95 / 63.64; the 20 before 60.35; against the next ten 59.76, 62.19, 62.60 | numbers reproduced; "equal" overstated for the glide window (I-3 e) |
| the runs do not see the excursions | 504.7 / 505.4 s, 380.0 / 380.8 s, triples within 0.6 % | run.json walls identical; ledger means 322.5 / 322.9 and 242.6 / 243.1; queue 10's `t16` 502.9 / 502.4 / 501.9 (base 507.2 / 505.6 / 508.4), `t17` 503.9 / 502.8, `t9` 517.7 / 519.4 / 519.5 | reproduced |
| the window check: every whole run passes, worst windows within +-9.6 % | | worst low -9.6 (E4 whole, Poisson), worst high +8.0 (B6, shell fit); the pairs of doc:437 reproduce as (Poisson low, shell high); the first window 0.83x | reproduced; the fit's form: no intercept, 3 parameters (I-2) |
| synchronisation classes: 241.00 counted (the counter 241.01), 37.71, 203.29, 51.26; shell 128.9 (ccd 64.24, newton 22.94), begin 94.2 (label 33.71, walls 13.44), commit 10.3, driver 4.6, sheet state + shell commit 3.0 | | `sync_rel_e4_graph_report.json`: identical, every sub-part; the counting run's `api_syncs` 241.015 | reproduced from the stored report (I did not re-query the 28 MB export); I-1 for the Newton scaling |
| busy fraction: 397.1 / 410.3 = 0.968; commit 396.8 / 403.9 = 0.982; node-level 0.809; tracing cost +1.5 % (53.96 / 53.18); 12 % to cross 0.85 | | `poisson_e4_report.json`: 397.0696 / 410.2596 = 0.96785; 396.839 / 403.918 = 0.98247; 0.8087; 1.01468; 1 - 0.85 x 410.26 / 397.07 = 12.2 % | reproduced from the stored analysis; the sqlite exports not re-queried; M-6, M-7 |
| §2.2's six cells and deltas: 331.9, 396.5, 324.1, 320.6 against 324.8, 322.9, 321.3; Task 15 shell +6.2 (+3.4 %); Task 10 Robin -1.2; Task 16 -4.2; Task 17 D6 0.187 -> 0.042 | | 331.9, 396.5, 324.1, 320.6 / 324.8, 322.9, 321.3; shell 183.1 -> 189.3; Robin 68.0 -> 66.8; -4.2; outside the step 0.1868 -> 0.0415 (frame lines of `p1/t16`, `p1/t17`); baselines' 0.39 / 0.45 / 0.45 | reproduced |
| the cost runs' attempts: 17:22 shared1 (+19.5 % launch), 5 refusals, 17:41 idle 505.4 s; 18:06 shared1 (air +14.7 %), 18:13 idle 380.8 s; 6 refusals, 18:46 idle 269.3 s | | `run.json` start/wall/why and `analysis.json` `cost_canary_lines` identical | reproduced |
| phase 2's budget at C = 0.5: shell 7.1-57.8 / 38.4-77.4; Robin 22.0-34.0; commit 14.0-16.4; begin 55.4-55.7; total 100.2-165.6 / 131.5-185.2; 13.0-21.5 / 17.1-24.1 min; 2.04-3.36x / 1.82-2.56x over phase 1; 3.0-5.0x / 2.7-3.8x over B1 | inputs: PCG 157.5 = 6,541 x 24.08 µs, rest 25.6 (0.83 a Newton step / 4.73 a solve), Robin 3.87 + 0.397 a iteration, commit 10.85 + 0.397, sweeps 2.13-2.77, Newton a solve 2.07-3.10 | I recomputed every cell from the stated inputs (to 0.1 ms): equal; the 24.08 µs is the glide's own too (5,007.1 ms / 208,083 iterations = 24.06 µs in `p1/t15_review/glide_paired`); the negative per-solve coefficient is confirmed (-2.6) | reproduced; the both-ways bound is right as a bound |
| reseeding 2.40 ms a step (E4 window; glide 2.66), the snapshot never fires (`snapshot_ms` 0 at 18,720 + 18,720 + 8,000 + 10,911 steps), threshold 7.62 m/s (Δx_b/2 / (2 h) = 0.0019531 / 2.564e-4), sheet speeds 4.96 / 5.50 | | 2.402, 2.661; sums 0; 7.617; 4.96 (run 2 5.005), 5.497 | reproduced (M-10) |
| the floor 6.2 min (47.8 ms x 7,800), 21.5-24.5 ms -> 2.8-3.2 min, the air's share 45 %, the shell 54 % | | 31.3 + 3.0 + 2.0 + 11.5 = 47.8 -> 6.21; 2.80 / 3.19; 152.3 / 337.1 = 45.2 %; 54.3 % | reproduced |
| adaptation 5.96 / 6.06 / 6.33; kernel launches 2,129.7 / 1,867.3; graph launches 29.6 / 23.3; `pcg_unfused_solves` 0; steps a frame 39 / 39 / 20 | | 5.957 (median 5.85, p95 6.83), 6.06, 6.33; 2,129.69 / 1,867.30; 29.63 / 23.34; 0 in all seven runs | reproduced |
| D7 99.4-99.5 %, B6's window numbers (-6.3 to +4.2 %, +17.6 %, +5.0 % fitted) | | analysis.json and my windows: -6.3 / +4.2, +17.6, +5.0 | reproduced |
| not reproduced | 43.83 (M-1); h^0.81/0.82 and h x1.308 (M-2); 51 % / 28 % (M-6); 2,883.5 / 2,889.8 ms (M-7); 1,193 polls; "full clocks at every canary" (M-10); "equal" for 57.3 / 62.3 (I-3 e) | | |

## The rulings (19: sound / not)

§7 (the prepared hand-back):
1. **The Poisson iteration's kernel time is the plain loop's direct launches: sound** as a lower bound (the loop's iteration lacks the
 graph's stop kernel, the period includes the prologue and epilogue); the stated evidence for "stretching" overreaches (M-7). The 12 %
 margin to 0.85 reproduces.
2. **The period is the graph spans over their iterations: sound** (an upper bound); "the latency left is at most 13 µs (3 %)" in §2.7
 item 3 includes the prologue, the epilogue and the stop kernel, and is worded "at most". The measure is on E4's first four frames,
 the smallest grid (cells grow x1.4-1.8): conservative for the fraction.
3. **The events enter as `robin_ms`: sound** for the gate (+1.5 % at the step, about 6 µs of 410 an iteration if it all lies in the
 iterations); the step-level agreement cannot exclude a per-iteration perturbation hidden inside it, as the ruling says; the code
 path has no test (M-11).
4. `--hold WHO` for untimed runs and profiles: sound (the timed refusal is tested).
5. **The synchronising calls classed by nsys's enum tables: sound** (a device memset and a D2D copy return after the enqueue; H2D
 copies of pageable memory counted as round trips is conservative, 0.12 of them block); the classification is not the problem, the
 scaling is (I-1).
6. The sync trace on the frozen `aero_run_t17f1.exe`: sound (the counter's 241.015 is identical on both binaries).
7. D6's column the frames' wall clock: sound (0.187 -> 0.042 reproduced).
8. §2.1 against the idle B1: sound (reproduced).
9. **The in-run check stays; B6's row marked: sound**, and better supported than the report says (M-14).
10. The rulings in the report, not the ledger of that branch: sound.
11. The RelWithDebInfo build `aero_run` alone: sound.

§13 (the final stages):
1. The idle values not re-taken: sound as an instruction; its consequence (bands that compensate for a stale anchor) is I-3 (b).
2. **The canary bands (proposal): the evidence bears the loosening; the cost-if-wrong is misstated; holes in I-3.**
3. **The whole-run window check (proposal): the evidence reproduces; holes in I-2; the re-judgement in I-4.**
4. **The headline the glide whole with its mark: sound.** The shared verdicts are the start-up window (systematic: -17 % on the glides,
 -14 % on B1, whose band was 15 %) and a single canary each; no process in 1,191 and 1,207 polls (M-10); the window's 1.55x and the
 arithmetic agree within 4 %.
5. **Phase 2's budget bounded both ways: sound** (reproduced; the ends are stated).
6. ncu not measured after one probe: sound (the log is `ERR_NVGPUCTRPERM`; the aborted air run after it is the probe's own failure).
7. `ncu --hold WHO`: sound; untested one line (M-11).
8. The time cells are queue 10's kept attempts: sound (six cells reproduced; the attempts agree within 0.6 %).

**The two proposals' holes, one line each.** Bands: against a persistent sharer the adopted conditional median-of-three accepts 70 / 36 /
18 / 10 % at +3 / +5 / +8 / +10 % of the air canary (more lenient than one canary), the 10 % band sits only 3.4 % above the quiet
median, and the canary before a run stays one canary retried ten times (a +5 % sharer starts a run 97 % of the time). Whole-run
check: it is vacuous below about 2,000 steps (every 40-frame window), keeps the 15 % tolerance and a per-run fit with a negative,
run-dependent solves coefficient, and leaves steps 0-999 to the canary and the process list; the glides it is meant to rescue have a
single after-canary where it needs three.

## The concerns (§14: six)

1. **Confirmed: 1.49x, the target 6-8x and the budget 2.1-2.8x missed**; the cause (C = 0.5's 7,800 steps against 4,000) holds by the
 arithmetic and the legacy-step run (M-5). A finding, not a merge criterion (§2.4, §4.6).
2. **Confirmed, and not closable the way the ledger expects** (I-4): the controller's adoption of the proposals decides the headline's
 standing; the re-judgement under the final rule cannot be done for the glides.
3. **Confirmed**, with the scaling of I-1: the gate is missed as counted (241.0 / 217.3) and on the round trips (203.3); the blocking
 reading (51.3) is the value at 22.9 Newton steps a step.
4. **Confirmed**: the probe's log; the owner's setting; nothing for the merge.
5. **Closed by eef37ef on `s7-perf`; this branch carries the old reading in 5 places** (below).
6. **Confirmed in kind, not in the cost numbers**: eef37ef changes §2.4's prose, the A15 row, the capped-steps paragraph and the
 allocation row, none of the cost windows, the glides' or the teaser's timings (the runs are the same); what the document reuses from
 §2.4 (the glides' and the teaser's whole-run rows, the 40 / 55 / 60 ms touchdown margins, the capped-step counts over the flight)
 is unchanged by eef37ef.

## Stale against `s7-perf` (21 places; they change at the fix round after the merge)

A15, the old reading (3.1x / 3.8x as a finding of the step) - 5:
- `doc:1119` (§2.4 (c) table, `particles_erased_outside` "3.1, 3.8 ... finding"; Task 18's text, replaced by eef37ef's row)
- `doc:1174` (§2.4 gate's verdict: "A15's `particles_erased_outside` (3.1-3.8x) findings for the controller")
- `doc:1253` (§2.6 table, "A15's counters ... 3.1x and 3.8x ... a finding for the controller")
- `doc:1394-1396` (§2.7 item 6: "erased outside ... 280 and 345/s against 90/s (3.1x and 3.8x: a finding ...)")
- report:288 (§14 concern 5, and the hand-back list)

The allocation gate and "0.09 a step, 6 logged growths" - 9 (3 readings, 6 count cells that must carry "before the landing"):
- readings: `doc:508` (Task 16's row, "the gate closed"), `doc:798-800` (Task 16's paragraph, "is met"), `doc:1245` (§2.6 row: "**0 but 6 logged growths at steps 10-11** ... met ... Task 16 closed the shell's and the driver's"; eef37ef: met over the flight, missed on the floor until Task 16b: `friction_snapshot`'s four per-step temporaries, 585 of 18,720 steps on glide 1, 1,980 of 1,980 floor steps on E4)
- counts (true of the two-frame counting runs, which end before the landing, but read as the gate's closing): `doc:510`, `doc:511`, `doc:837`, `doc:1190`, report:228, report:244

The tree's name and the "final build" (Task 16b changes `src/contact`; the glide-whole rows contain floor steps) - 7:
- `doc:268, 445, 511, 1179, 1346, 1384`, report:21

Not stale (checked): §2.7 item 1's capped steps over the flight and after the touchdown (0 / 0 / 0; 55 of 546, 97 of 702) and the touchdown margins; §2.1; the cost numbers. eef37ef's other corrections (ROUNDOFF 1e-12, the E4 y+ layer, the teaser's capped steps against both B6 samples, the oracle ratios, the heavy test's log) live in §2.4 text this branch does not edit; the doc's own B6 paragraph (§1.9) says the repeat was "killed at step 10,380", eef37ef "exit 1 at step 10,381" (the same step, 0-based).

## The tool (3e4657a..b178e9e)

`items`, `report` (adaptation passes, frame clock, outside the step), `cost_row`, `frame_clock` / `wall_row`, `while_bodies`,
`graph_spans`, `loop_iterations`, `poisson_gate` / `poisson_lines` / `poisson_report`, `api_classes` / `api_lines`, `profile
--graph-mode node|graph|both|all|loop --untraced --hold`, `run --untimed --hold`, `ncu --hold`, the trace report's graph executions
and note. Correct on reading and against the data they produced (every figure above that came from them reproduces); the pairing is
by launch order within steps whose ledgers agree, the lower-bound argument is in the code's comment; no dead code found;
`cmd_profile`'s loop over modes replaced the duplicated nsys block; `ncu --hold` three lines. Gaps: M-11. **The merge acb8795 is only
the merge**: the changed-line sets of the task's three files equal before and after it (102 / 561 / 257 lines, 0 differing), and
`tool/aero_v7.py`, `tool/plane/compare_glide.py`, `test_aero_v7.py`, `test_compare_glide.py`, the ledger and Task 18's report are
byte-identical to 4f01bef: the bands are exactly the controller's (`CANARY_TOL_BY_KEY` launch 10 %, PCG and air 5 %;
`CANARY_TOL_AFTER_BY_KEY` air 10 %; `canary_tol(key, tol, when)`). The 107 tests pass.

## Boundaries and quality

No `src/` change (`git diff 4f01bef..b178e9e --stat -- src` empty); nothing under `output/` tracked; trailer on all four commits;
section numbering and the `[E]` audit consistent (M-13 for the blank lines); no duplicated paragraph (§2.7's "The protocol" bullet is
a summary of §1.9); the report's runs, times, attempts and verdicts agree with `run.json`, `procs.log`, `analysis.json` and
`waits.log` (M-10 for the poll count); the protocol was kept (the report discloses its one light probe at 17:34:55 between two canary
tries). The headline binary `aero_run.exe` is the SHA-256 `3add7084...` recorded in `p1/gate/binaries_start.txt` and in the cost runs'
`run.json` head `acb8795`; I did not hash it.

## What I ran

- The tool's three test files from the worktree: `uv run --frozen --project tool/plane python -m pytest tool/plane/test_aero_s7.py
  tool/plane/test_aero_v7.py tool/plane/test_compare_glide.py -q`: **107 passed** in 2.0 s (no timed marker, no hold of mine).
- My own read-only Python scripts (scratchpad `r19/`): the cost rows of every ledger named above, the window-check and fit study over
  seven ledgers, the canary statistics, recovery medians, correlations and false-accept/false-reject estimates over the 68, the
  five-window test, the frame-clock columns, the S3 paired quantiles from the log, the sync and busy-fraction analyses read from the
  stored report JSONs. `git diff` / `git show` of the commits, the s7-perf delta and the merge's line sets.
- Not run: any build, GPU run, profiler, ctest, a trial merge, the nsys sqlite re-queries, binary hashes. `uv run` created the ignored
  `tool/plane/.venv` in the worktree.

C/I/M = 0/5/15
