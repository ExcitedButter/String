# Task 18 review: the fidelity gate of phase 1

Reviewer: a fresh agent (Sonnet), 2026-10-25, in `.worktrees/s7-r18` (detached at 4f01bef). Brief: `output/s7/briefs/review-18.md`.
Judged: the task's text (plan 8692-8860), the spec (§3.1-§3.6, §4.6, §5.8), the controller's brief, `git diff 36fe0f0..4f01bef`
(the doc's 155 added lines, the tool's 47, the test's 26, the report), the gate's queue and logs, and the runs under
`output/s7/p1/gate/`. Nothing was fixed, staged or committed; the only file written is this one.

**Spec: ✅** (the gate ran §3.1-§3.6 and §4.6's items with the brief's substitutions; one recorded gap: the heavy
`test_air_open_sides` did not complete, the brief's own provision, ruled by the controller; §4.6 (2) stays open for it)

**Quality: Needs fixes** (no code defect; three readings in §2.4/§2.6 and the report rest on premises the files do not bear out, and the
controller's rulings on findings 2 and 3 were taken on them)

## Findings

### Important

**I-1. A15 `particles_erased_outside` 3.1x/3.8x is the landing's exposure inside a fixed 2.4 s window, not a rate of the step.**
`output/s7/p1/gate/glide3_s7_{1,2}/air_ledger.csv`, `glide3_legacy_step/air_ledger.csv` (column `particles_erased_outside`);
report §5 and §11.3, `doc/aero-s7-measurements.md` §2.4 (c) (the A15 table and "finding"), the ledger entry of 17:25 ruling (3).
Every one of the 671 / 827 / 216 events lies after t = 2.277 / 2.304 / 2.339 s (none earlier in any run), i.e. on the floor: the s7 runs
touch down at 2.330 and 2.310 s, the diagnostic at 2.370 s, and all three end at 2.400 s, so the s7 runs spend 70 and 90 ms on the
floor and the diagnostic 30 ms. Counted from each run's own touchdown (`check_glide.json` `end_t_run`), the cumulative count at
touchdown + 30 ms (the diagnostic's whole post-touchdown time, its 172 after the touchdown plus 44 before) is **207 and 214 against 216**
(0.96x, 0.99x); the events after the touchdown alone in the first 10 / 20 / 30 ms: 39 / 97 / 175 (run 1), 36 / 106 / 189 (run 2), 32 / 88 / 172
(diagnostic), 1.0-1.2x. So the counter does not discard a "small, growing set of particles" faster at the C = 0.5 step; the earlier
touchdown (the step's effect on the trajectory, finding 1) lengthens the exposure. The absolute level the controller quoted holds
(671 and 827 are 0.131 % and 0.162 % of the mean particle count 5.1e5). Fix: add the landing-aligned reading to §2.4 (c) and report §11.3
(the 3.1x/3.8x is the whole-glide reading §3.3's amendment asks for; at equal time since touchdown the counter is within the 1.2x
bound), and amend the ledger's ruling (3) wording ("the step's difference ... a small, growing set of particles near the open sides" is
not what the files show). The ruling's outcome (accepted, not a block) stands and is, if anything, safer than it states.

**I-2. The teaser finding's premise names the wrong B6 directory and one of two samples; the capped steps moved rather than fell.**
`output/s7/baseline/b6_teaser_shared1/ledger.csv` (112 of 10,400 = 1.077 %, the shared first attempt, exit 0, the row B6 keeps) versus
`output/s7/baseline/b6_teaser/ledger.csv` (14 of 10,381 = 0.135 %, the killed repeat, exit 1, the ledger's 06:18 note "the 10,381-step
directory is the killed repeat"); the ledger entry of 17:25 ruling (2) cites `baseline/b6_teaser` for the 1.077 %; the doc (§2.4 (c)) and the
report §5/§11.2 give 112 of 10,400 without naming the second sample. Same binary (sha 18dc73a5...), same scene blob (530580a7...) in
both B6 runs and the gate's teaser. Where the capped steps lie (recomputed from the ledgers): the phase-1 tree 62 of 141 steps (44 %) in
0.979-1.0145 s, 0 of 1,120 on the floor (t >= 1.72 s); B6 shared1 10 of 185 in that window and 34 of 1,456 on the floor; B6 killed repeat
0 of 185 and 1 of 1,437. The count 0.787 % lies inside the baseline's own two-sample range (0.135-1.077 %), so "not a regression of the
count" survives; "the phase-1 tree caps less" and "bounded by the comparison with B6" do not: the capped steps are in a different
place, the release transient, at about 8 times the density of B6's shared first attempt, and no legacy-step run of the teaser exists to say whether the step or
another phase-1 change did it (the glide has its diagnostic, the teaser has none). Fix: name both B6 samples and their locations in §2.4
(c), the report and the ledger; before the spec row gets its note, run `teaser.json` to about 1.1 s at the legacy step untimed (about
45 min at B6's 41 min a simulated second) to split the step's share, or rule explicitly that the release transient's capping is
accepted as the step's with the numbers above.

**I-3. §2.6's allocation row is true of the first 2 and 12 frames only; the landing allocates on a third to all of its steps.**
`output/s7/p1/gate/glide3_s7_1/ledger.csv`, `launch_e4/ledger.csv` (column `growth_calls`, the shell's and driver's noted high-water
growths, cudaMalloc/cudaFree calls); `doc/aero-s7-measurements.md` §2.6 first row. The counting runs (`e4_counts` 78 steps,
`glide3_counts` 468 steps) end before the release and the landing, so 0.09 and 0.23 a step is the early run: I reproduced them (6 calls
on E4 steps 10-11; 106 on glide steps 28, 29, 77, of which 72 in step 28) and that every one is a noted growth (`api_allocs` = ledger +
air `growth_calls` at each step, air row = ledger step + 1). In the full runs the ledger records growth calls on 585 of 18,720 glide
steps (2,953 calls; all but 7 steps after t = 2.2 s, where 578 of 1,560 steps = 37 %) and on 2,010 of 10,911 E4 steps (8,902 calls; 100 %
of steps from t = 1.2 s, 4 calls a step through the last step), none between about 0.2 s and the touchdown. The "met as ruled" reading
(noted growths only) holds as the rule is written, but a growth is a cudaMalloc/cudaFree (a synchronising pair) on a third to all of the
landing's steps, which the row does not say and which Task 19's landing costs and phase 2 should know. Fix: add the sentence and the
numbers to §2.6 (the full runs' ledgers give them without a rerun).

### Minor

**M-1. Slips in the report against its own files.** (a) report §3 row 2 says the killed repeat was stopped "at step 507"; its
`glide3_s7_1_killed_repeat/ledger.csv` ends at step 935 (936 rows, t = 0.1199 s, 08:02:36 to about 08:06); (b) "9-240 s each" for the V4
runs: 7.6-235.6 s (`t18_tables.md`); (c) the heavy test "stopped at 16:58": its log ends 16:57:36; (d) report §1 calls the recorded E4
stop "S5's recorded run"; it is S4T §6.1.12 (`doc/aero-s4-teaser.md:2726`, 1.3517 s, 271 of 301 frames), as the doc says.

**M-2. §2.4 (e) "within 1 % of §2.8's" is 1.4 %.** Of the 30 cells (|dv_c|, |dx_c| at 1, 2.5, 5, 10, 20 ms, three steps), 29 are within
0.4 % of S3M's; |dv_c| at 20 ms, h = 50 us reads 2.118e-7 against 2.09e-7 (1.34 %), its neighbour orders 1.06, 1.02 against 1.07, 1.00 (the
row sits 1 ms from a sign change of dv_z). Say "within 1.4 %". The orders (0.97-1.20 against 0.97-1.21) are right.

**M-3. The heavy test's evidence is outside the gate directory and the doc's "about 1 s" is not in it.** `gate/ctest_heavy_memory.txt` holds
only "1352 MiB in use before"; the paging record is `output/test/air_open_sides/teaser_box_open_sides.log` (not cited): the tile pool
reserved 23,062,629,888 B (21.5 GiB; "grew 5 times to 727776 tiles (22976.2 MB)"), "Using CUDA Memory: total 23.988G, free 0.000G, used
23.988G" at the first iteration, iterations of 32.5 and 25.9 s (P2G 16 s) and then 66-74 s each (P2G 42-44 s, advection 13 s). The doc's
"against about 1 s" is not what the log shows (the unpaged baseline is not in it). Copy the log into `p1/gate/` and cite it.

**M-4. The tool: two untested exits and a loose allowance.** `tool/plane/compare_glide.py:160-161` (the `glide_ok` branch: exit 1 on either
run's `check_glide` FAIL or a left pitch band, ruling 2) has no test; the seven cases cover only the repeat-rule outcomes, the rounding and
the single-run form. `ROUNDOFF = 1e-9` (line 32) is three orders looser than the 8e-16 relative the case needed; harmless (see Numbers
(i)), but 1e-12, or comparing the touchdown in whole frames, says what it means. `--write-delta` with `--second` writes run 1's rows only;
the docstring does not say so. No dead code; the single-run print and JSON are byte-for-byte as before.

**M-5. E4's stop is the y+ layer, not x+.** `launch_e4/aero_run.log`: "the candidate face at (5.59375, 1.93945, 0.0957031) m (axis x, level
5) has a DIRICHLET (open) cell": y = 1.93945 lies in the y+ open layer (1.9375-2.0; `resolved_config.json` opens x+, x-, y+, y-, z+). The
doc's "reaches the 7 m box's open layer ... x = 5.59 m" reads as the x+ end at 7 m. Same kind of stop as S4T's (a sheet sliding after the
landing); say y+ and the position (x_c 5.619, y_c 1.847).

**M-6. Smaller wording.** The oracle clusters' "to two digits": cluster III reads 16.17 / 12.62 / 8.24 / 9.31 against the baseline's 16.23 /
12.68 / 8.42 / 9.48 (up to 2 %); the reviewer's own 83a5db6 draw has 8.29. The capped-steps reading "over the flight" for E4 and the
teaser is the implementer's extension of the 05:40 ruling, which names the glide; the doc's column header says "the ruling of 2026-10-23
05:40" over E4 too (harmless; E4 caps 0 over the flight and 15.7 % after the touchdown).

C/I/M above are counted in the last line. There is no Critical: no verdict of the gate changes under any of the corrections.

## The numbers

Reproduced from the run files (my own scripts under the session scratchpad, `uv run ... python -I`, CSV/JSON reads only):

(i) **The repeat rule.** 18 quantities from `glide3_compare.json` rows and `baseline/tolerances.json` (tolerance = max(table, 2 x delta);
only `v_release` widens: 0.006136). Deviations run 1 / run 2 (as a share of the tolerance): v 0.00244 / 0.00102 (0.40 / 0.17); pitch at
t_r 0.0032 / 0.0029 (0.01); dx at 0.1-0.4 s <= 0.0012 / 0.0018 (0.12 / 0.18); lost <= 0.0030 / 0.0053 (0.30 / 0.53); pitch samples
<= 0.30 / 0.91 deg of 1.5 (0.20 / 0.61); touchdown 0.04 / **0.06000000000000005** of 0.06 (0.67 / 1.00); touchdown point 0.1326 / 0.1677
of 0.20; ratio 2.851 % / 3.885 % of 5 %; pitch deviation 1.135 / 1.250 deg of 2. 18 pass, 0 findings, 0 fail: reproduced. Taking the
literal `<=` on doubles, run 2's touchdown is over by 5e-17 and, both runs landing early, the repeat rule would return "fail" (same
sign): the allowance decides the gate's verdict, which the report and the ledger say.
**ROUNDOFF bound** (`d <= tol x (1 + 1e-9)`; the largest deviation that passes, tolerance + excess): v_release 0.006136 + 6.1e-12 m/s;
pitch at t_r 0.25 + 2.5e-10 deg; dx, lost 0.010 + 1e-11 m; pitch samples 1.5 + 1.5e-9 deg; touchdown 0.06 + 6e-11 s; touchdown point 0.20 +
2e-10 m; ratio 0.05 + 5e-11 (relative); pitch deviation 2 + 2e-9 deg. The data are quantised far coarser (pitch 0.01 deg, touchdown 5 ms,
and the runs' own spread 1e-4 or more), so the slack can only absorb a rounding tie, not a real miss: a 13-frame touchdown (0.065) fails
(the test pins it); the tool's rule was already `<=` before this task (the 50 ms case). Ruling 6 is sound.

(ii) **Capped steps.** Whole run / over the flight [release, touchdown) / after: `glide3_s7_1` 55 of 18,720 (0.294 %) / 0 of 9,984 / 55
of 546 (10.07 %), first step 18,285 (t 2.3442 s); `glide3_s7_2` 97 (0.518 %) / 0 of 9,828 / 97 of 702 (13.82 %), first 18,097 (2.3201 s);
`glide3_legacy_step` 10 of 24,960 (0.040 %) / 0 of 13,728 / 10 of 312 (3.21 %), first 24,652; `launch_e4` 311 of 10,911 (2.850 %) / 0 of
8,931 [0, 1.145) / 311 of 1,980 (15.71 %), first 9,228 (1.1831 s). The teaser 63 of 8,000 (0.787 %), t = 0.9790-1.0135 s (34.5 ms; the
release_time in the config is 0.95 s; 3,080 steps from 0.95 to 1.72 s as the doc says). B6: `b6_teaser_shared1` 112 of 10,400 (1.077 %), 78
between 0.95 and 1.72 s (reproduced: 11 + 67), 34 after 1.72 s; `b6_teaser` 14 of 10,381 (see I-2). Scene and binary confirmed. All
reproduced.

(iii) **A15** (sums over `air_ledger.csv`, 2.4 simulated s each): erased_level 169,594 / 196,647 / 256,044; erased_outside 671 / 827 / 216;
removed_at_walls 94,572 / 95,615 / 103,625; NFM unresolved 2.627 / 2.635 / 2.598 %; coarser 17.20 / 17.22 / 17.12 %; mean n_particles
511,135 / 510,238 / 522,918; floor 51.1 and 51.0 a second. Ratios 0.662 / 0.768, 0.913 / 0.923, 3.106 / 3.829, 1.011 / 1.014,
1.005 / 1.006: reproduced to the digit. The attribution is I-1.

(iv) **V4** against S3M (`doc/aero-s3-measurements.md` §2.2, §2.3, §2.8): blow-up steps 7 and 79 and none at 300, factors 6.372 / 1.159 /
0.214 (over m_a/m 1.118 / 1.118 / 1.129), k8 fall 0.1727 / 0.5059 / 0.8421, k1 fall 0.1721 / 0.5063 / 0.8423, k1 mom_err/bound 0.00041 /
0.00088 / 0.0025 and capped 215 / 62 / 11: identical to the digits S3M prints. The blow-up steps read from `sheet.csv` `speed_max` by
`aero_v4.py`'s rule (first step above 50 m/s): sigma_s 10: step 6 = 42.97, step 7 = 105.2 m/s; sigma_s 55: step 78 = 38.7, step 79 = 65.0
m/s. Splitting orders 0.97-1.20 at 1-20 ms (S3M 0.97-1.21); differences: M-2. The order test: `v4split.txt` 0.980-1.270; h read back from
`sheet.csv`: 117 / 234 / 468 steps in 3 frames = 39 / 78 / 156 a frame; ruling 1's arithmetic: dt/1.28205e-4 = 39.000039 (ceil 40),
dt/6.41025e-5 = 78.000078 (ceil 79), dt/1.28206e-4 = 38.999735 (39), dt/6.41026e-5 = 77.999956 (78). Reproduced.

(v) **Item gates** (`e4_counts`, `glide3_counts`, `launch_e4`): allocations 0.088 / 0.231 a step after the 10th (every one a noted growth; I-3 for
the rest of the run); syncs 241.01 / 217.26; launches 2,129.69 / 1,867.30; graph launches 29.63 / 23.34; adaptation over `launch_e4`'s first
1,560 steps mean 5.957, median 5.849, p95 6.831 ms (whole run 6.592); steps a frame 39 / 39 / 20; `pcg_unfused_solves` 0 in every run of `t18_tables.md`;
invariants per run recomputed from `ledger.csv`, `stats.csv`, `air_ledger.csv`, `sheet.csv`: mom_err/bound on uncapped steps 0.0022 / 0.0022 /
0.0021 / 0.0103 / 0.0020, wall_move_cells 0.160 / 0.161 / 0.136 / 0.140 / 0.159, cfl 0.475 / 0.480 / 0.370 / 0.437 / 0.487, no pockets, leaks,
redos, flags, all columns finite, `max_penetration` < 0, poisson_resid_max <= 1e-6: all as the doc's table.

(vi) **Oracle**: from `t18_tables.md` (the tool's table): this tree 2 / 7 / 1 in clusters I / II / III, 83a5db6 1 / 7 / 2, frame 0 identical 20 of 20,
cluster III's w and vor within 2 % across binaries (M-6). Counted by hand from the per-run rows: as stated.

(vii) **TOTAL lines**: `demos.txt` 7006 / 7006 (801 + 3 x 2,001 + 2 x 101), `uncoupled.txt` 485 / 485 (21 + 61 + 151 + 151 + 101), 0 stats cells;
the output directories hold the same file counts. ctest `ctest_all.log`: 80 tests, "100 % tests passed, 0 failed", only #25
`test_air_open_sides` skipped; pytest logs 545 passed, 32 skipped, 6 failed (the ruled six) / no tests collected (exit 5).

Not reproducible from a file, or only as the tool's own output (named, not rerun): the demos' and the 485 files' byte comparisons (read from the
tool's lines and the file counts, not re-`cmp`ed); the oracle's per-channel ratios (no rerun of `air_compare` over the airdumps); ctest and
pytest (logs read, not rerun: 449 s); the nsys profile's range table; the canary figures (read from `run.json`). The doc's "the Poisson
iteration ... 0.83x rising to 1.06x" reproduced (first window 0.831 / 0.830 / 0.824, maximum 1.058 / 1.060 / 1.047, glides and diagnostic).

## The six findings

1. **The touchdown at the tolerance's edge: confirmed.** Premise checked: "+-0.06 s includes 0.06": the tool's `<=` predates the task and a
   touchdown is a whole number of 5 ms frames (check_glide's frame 252 against B1's 264 = 12 frames), so 12 frames is exactly the
   tolerance and 13 (0.065) fails, as the test pins. The three C = 0.5 samples land 40, 55 and 60 ms early (this gate's two and Task 3's),
   mean 51.7 ms, sample sd 10.4 ms from three; 65 ms (13 frames) is about one sd above the mean, so roughly one run in seven could fail
   on this quantity alone, and with both runs early the repeat rule gives "fail", not "finding" (n = 3: indicative only). The diagnostic lands at
   B1's frame (0 ms): the shift is the step's. "Named to the owner as the thinnest point" is right; the gate passes by the letter.
2. **The teaser's capped steps: count confirmed, premise not as stated** (I-2). 63 of 8,000 = 0.787 %, all in 34.5 ms (0.979-1.0135 s), none
   later. Premise (a) "the 0.5 % was written from S4 round 3's 0.27 %": confirmed (spec line 402). Premise (b) "the start tree itself caps
   1.077 %": one of two samples of the same binary on the same scene (1.077 % in `b6_teaser_shared1`, 0.135 % in `b6_teaser`, the path the
   ledger cites); the locations differ (the baseline caps the floor phase, 34 of 1,456 in the better-known sample; the phase-1 tree caps the
   release transient, 44 % of its steps there). "Not a regression of the count" holds; "caps less" and "bounded by B6" do not.
3. **A15 erased-outside 3.1x/3.8x: numbers confirmed, attribution not** (I-1). The diagnostic is the same binary and the profile's other
   accelerations are on in both, so the difference is the step's, but through the earlier touchdown: at equal time since touchdown the
   cumulative counts are 207 / 214 against 216 (0.96-0.99x). The level (<= 0.162 % of the mean particle count over the glide) is confirmed.
4. **E4's exit 1: confirmed.** S4T §6.1.12 (`doc/aero-s4-teaser.md:2726`): exit 1 at 1.3517 s after the landing, "the known open-layer
   stop", 271 of 301 frames, judged to the landing; this run 280 of 301 frames at 1.3988 s, 0.25 s after its touchdown at 1.145 s, the sheet
   at the y+ open layer (M-5). §3.1's E4 row asks for the whole committed run once with `check_glide` reported beside 3.137: met (3.279);
   the plan's "300 frames, exit 0" is the plan's, not the spec's, and the scene has never done it.
5. **The heavy test: confirmed not run** (M-3). The memory file says 1,352 MiB before; the test's own log says the 21.5 GiB tile pool plus
   "memory size 5.631G" fill the 23.988 GiB card ("free 0.000G" at iteration 0) and the first two iterations already took 32.5 and 25.9 s:
   it thrashed from the start, not after minutes. Remedy: a freed desktop gives back at most the 1.35 GiB and is the right first try, but
   the log does not show that it is sufficient (the test wants about the whole card); shrinking the footprint means changing the test's
   scene or the pool's reserve, outside this task. So: free the desktop's GPU apps, run it, and read the first iteration's "free" line;
   if it is not clearly positive (a GiB or more), the footprint is the remedy and the owner should know before the final report promises
   the run. The controller's recording of it as the one part of (d) not run is right; "not a blocker for the tag" is the controller's to
   weigh with the scale-dependence it names.
6. **The timed runs' shared verdicts are systematic: confirmed.** The in-run window check fails from step 0 on all three glides, first window
   0.831 / 0.830 / 0.824 of the run's median (the diagnostic included), and `launch_e4` at step 9,000; `procs.log` holds 1,193 / 1,209 /
   1,408 / 666 / 836 lines for the five timed runs with no entry but the run's own start and end (1,191 "none" polls in the first); the
   canary-after readings (+13.3 %, 9.1 us) follow 1.75-2 h of load.

## The rulings (12: 12 sound)

1. **Sound.** The arithmetic above (the ceil of dt/h0 gives 40 and 79 steps a frame at the plan's values); h read back 39 / 78 / 156.
2. **Sound** (stricter, as a PASS beside a failed `check_glide` would mislead); add the test (M-4).
3. **Sound.** Fresh configure at the plan's and `aero_s7.py`'s path, `CMAKE_CUDA_ARCHITECTURES:STRING=89` checked in
   `build/win-relwithdebinfo-double/CMakeCache.txt`; the old directory kept as `..._t7_20261022`.
4. **Sound.** Verified: `procs.log` of `glide3_s7_1` has 1,193 lines, 1,191 "none", one start (pid 26224), one end (exit 0); the window check
   fails from step 0 on every glide (first-window ratios above, diagnostic included, so a second sample cannot change the verdict); the
   killed repeat is kept apart (`glide3_s7_1_killed_repeat`, 936 rows) and the first attempt is complete (18,720 steps, run.json 06:15-08:00,
   wall 6,281.6 s). Departing from "--repeats 2" saved about 15 h and could not have produced an idle verdict; the cost (no protocol
   times from the glides) is stated in the doc. Only the step number in the report is wrong (M-1).
5. **Sound.** The hold only around the ctest round; the cs_run byte checks after the queue's own wait for a free GPU; the machine was the gate's.
6. **Sound** (bounded, see Numbers (i)); consider the frame-quantised comparison (M-4).
7. **Sound** as a reading of §3.3's amendment (floor 1e-4 of the mean particle count a second; NFM 1e-4 a sample); the reading over the whole
   glide is what the amendment asks, and I-1 adds the aligned one.
8. **Sound.** Both k0 exits are the consequence of the blow-up (the CFL step collapses to 1e-20 s at sigma_s 10; the sheet reaches an open
   layer at 55); the blow-up steps are the same by the same rule (rows in Numbers (iv)).
9. **Sound.**
10. **Sound as an action** (stopped by its own PID after 23.5 min, the paging visible in the test's log); its evidence belongs in the gate
    directory (M-3).
11. **Sound.**
12. **Sound.** The source and the claim are as checked in finding 4.

## What I ran

- `uv run --frozen --project D:/Github/aero_solver/.worktrees/s7-r18/tool/plane python -m pytest tool/plane/test_compare_glide.py -q` from
  inside the worktree: **7 passed in 1.13 s**; `output/s7/TIMED_RUN_IN_PROGRESS` did not exist immediately before (checked twice). It
  created `tool/plane/.venv` in the worktree (ignored by git; `git status` is clean in both checkouts).
- Reads of CSV/JSON/log files and ten small Python scripts (`uv run ... python -I`, seconds each, no loop over the heavy files: the
  largest read was one ledger of 18,720 rows at a time); `git diff`, `git show`, `grep`, `awk`. No build, no GPU run, no `aero_run`, no
  ctest, no touch of any process, nothing on C: (the scripts are in the session scratchpad `...\scratchpad\r18\`), nothing under
  `output/s7/` written or removed.

C/I/M = 0/3/6
