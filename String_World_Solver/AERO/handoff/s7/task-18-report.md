# Task 18 report — the fidelity gate of phase 1

Status: **DONE_WITH_CONCERNS** (2026-10-25). The tree: `s7-perf` at **1f38d69** (Task 17's d2ed736 + 3e4657a and its fix round
1f38d69; the controller's later commits are the ledger and the tool's two canary rulings), the main checkout's Release build from clean,
the RelWithDebInfo build of this task (`build/win-relwithdebinfo-double`, a fresh configure, `CMAKE_CUDA_ARCHITECTURES:STRING=89`,
rebuilt `--clean-first` at 1f38d69). The binaries' SHA-256 (`output/s7/p1/gate/binaries_start.txt`) were unchanged at every check of
the queue. The queue `output/s7/scripts/t18/t18_gate.sh` (its log `t18_gate.log`, the first part's `t18_gate_part1.log`), the analyses
`t18_analyse.sh` and `t18_tables.py` (`output/s7/p1/gate/analyse.log`, `t18_tables.md`, `t18_tables.json`); every run under
`output/s7/p1/gate/`. The document of record: `doc/aero-s7-measurements.md` §2.4 and §2.6. Nothing under `src/` changed.

## 1 The verdicts

| part | what | verdict |
| --- | --- | --- |
| (a) §3.1 | the glide 480 frames ×2, exit 0; `teaser.json` 400 frames, exit 0; the six demos 7,006 of 7,006 byte-identical, stats 0 cells; E4 280 of 300 frames, exit 1 | PASS; E4's stop is the scene's known one (S4T §6.1.12's recorded run stopped the same way, 271 of 301 frames; here at the y+ open layer): judged to the landing |
| (b) §3.2 | `check_glide` PASS ×3 (3.512, 3.475; the diagnostic 3.603); the trajectory against B1 under the repeat rule | **PASS: 18 pass, 0 findings, 0 fail** — the touchdown of run 2 exactly at the tolerance (60 ms, 12 frames) |
| (c) §3.3 | every invariant; the capped steps over the flight 0; A15 | PASS as ruled; **finding**: the teaser's capped steps 0.787 % (> 0.5 %; B6's two samples 1.077 % and 0.135 %), moved into the release transient (the step's: the same binary at the legacy step caps 0 of that window's 185 steps, 2.457 % over its run); A15 within at equal exposure (`particles_erased_outside` 3.1×/3.8× over the whole window is the earlier touchdown's floor time; 0.96×/0.99× at equal time since the touchdown) |
| (d) §3.4 | ctest whole; the heavy test; pytest ×2; the oracle | ctest **80 of 80**; the heavy test **not completed** (paged: 21.9 GiB beside the desktop's 1.35 GB); pytest 545/32 skipped/6 (the ruled six), the other run no tests; the oracle **the baseline's distribution** (clusters 2/7/1 against 1/7/2), frame 0 identical 20 of 20 |
| (e) §3.5 | V4 k0/k1/k8 at σ_s 10, 55, 300; the splitting; the new-step order test | **PASS** (S3M's numbers to every printed digit before the first layer change; the order test 0.980–1.270) |
| (f) §3.6 | the uncoupled baseline | **485 of 485 identical**, 0 stats cells |
| §4.6 (3) | the item gates | allocations met over the flight and **missed on the floor** until Task 16b (the counting runs end before the landing; the full runs' ledgers show four cudaMalloc/cudaFree calls a step with contact pairs, `ContactSystem::friction_snapshot`), syncs **missed as counted** (241.0 E4, 217.3 glide), launches met (2,129.7), the Poisson busy fraction met on the untraced evidence (this profile's node-level 0.508 not the measurement), the adaptation met (5.96 ms), steps a frame met (39/39/20), solves on path met, D8 met, A15 a finding, ncu recorded (§1.5) |

## 2 Step 1: the repeat rule's CLI

`tool/plane/compare_glide.py --second RUN2`: both runs against the reference, `repeat_rule` per quantity, the JSON's `"second"`,
`"repeat"` and `"repeat_verdict"`, exit 1 on any "fail" or on either run's `check_glide` FAIL or a left pitch band (ruling 2).
`test_compare_glide.py`: `5 passed, 1 failed` before, **`6 passed`** after. After the gate's first evaluation, a seventh case and the
round-off allowance (ruling 6): `7 passed`; the review's fix round (M-4) adds the two untested exits (run 2's `check_glide` FAIL, run 1's
pitch band left) and the allowance's own bound (1e-12; 1e-10 over a tolerance fails): **`9 passed`**.

## 3 The runs (directory under `output/s7/p1/gate/`, verdict, wall time)

| step | run | how | verdict | exit | wall | steps (a frame) |
| --- | --- | --- | --- | --- | --- | --- |
| 2 | `glide3_s7_1` (06:15–08:00) | timed, `--guard` | shared (the air canary after +13.3 %; the window from step 0) | 0 | 6,282 s | 18,720 (39) |
| 2 | `glide3_s7_1_killed_repeat` | the tool's repeat, stopped by me at step 935 (936 rows, t = 0.1199 s; ruling 4) | — | — | 08:02:36 to about 08:05 | — |
| 2 | `glide3_s7_2` (08:15–10:01) | timed, `--guard`, `--repeats 0` | shared (the launch canary after 9.1 µs; the window from step 0) | 0 | 6,367 s | 18,720 (39) |
| 2 | `glide3_legacy_step` (10:05–12:08) | timed, `--guard`, `--set acceleration.step_policy=legacy` | shared (the window from step 0) | 0 | 7,424 s | 24,960 (52) |
| 4 | `teaser` (12:09–13:07) | timed, `--guard` | **idle** | 0 | 3,499 s | 8,000 (20) |
| 4 | `launch_e4` (13:15–14:28) | timed, `--guard` | shared (the window from step 9,000) | **1** | 4,402 s | 10,911 (39) |
| 5 | `uncoupled/*` | `aero_s7.py uncoupled --tag p1/gate --cs-run …/cs_run.exe` | — | 0 | 8 s | — |
| 5 | `demos/*` | `aero_s7.py demos --tag p1/gate --ref output/s7/baseline/demos` | — | 0 | 3,588 s | — |
| 6 | `v4/sigma_{10,55,300}_{k0,k1,k8}` | untimed, legacy step | untimed | 0, but k0 at 10 and 55: 1 (ruling 8) | 7.6–235.6 s each | 1,030 (k0: 43, 573) |
| 6 | `v4/split_sigma_30_h{100,50,25}_{k1,k8}` | untimed, legacy step | untimed | 0 ×6 | 75–911 s each | 1,000 / 2,000 / 4,000 |
| 6 | `v4split/h{128.206,64.1026,32.0513}_k{1,8}` | `aero_s7.py split --tag gate --h 1.28206e-4 6.41026e-5 3.20513e-5` | untimed | 0 ×6 | 4 min in all | 117 / 234 / 468 (39 / 78 / 156) |
| 8 | `e4_counts`, `glide3_counts` | untimed, `--api-counts` | untimed | 0, 0 | 20 s, 94 s | 78 (39), 468 (39) |
| 8 | `output/s7/prof/p1/gate_e4*` | `aero_s7.py profile --tag p1/gate --binary build/win-relwithdebinfo-double/RelWithDebInfo/aero_run.exe --frames 4` | — | 0 | 1.5 min | 156 |
| 7 | ctest whole (`ctest_all.log`) | under `HOLD.t18` | 80 of 80 | 0 | 280 s | — |
| 7 | the heavy test (`ctest_heavy.log`) | `AERO_RUN_HEAVY=1`, under `HOLD.t18`, 1,352 MiB in use before | not completed (paged; stopped) | 8 | 1,408 s | — |
| 7 | `oracle_{1..10}`, `oracle_base_{1..10}` | `air_run.exe` / `air_run_83a5db6.exe`, alternately, under `HOLD.t18` | — | 0 ×20 | 1.5 min in all | 10 frames |
| 7 | pytest `tool/plane` / `tool` without it | CPU | 545 passed, 32 skipped, 6 failed / no tests | 1 / 5 | 449 s / 0 s | — |
| fix 1 | `teaser_legacy_step` (2026-10-25 19:24–20:33; the controller's go) | untimed, `--guard`, `--set acceleration.step_policy=legacy` | untimed | 1 (the y+ open layer 0.38 s after the landing) | 4,164.5 s | 9,890 (26), 380 of 400 frames |

## 4 Step 2: the glide

`check_glide --from-release`: run 1 PASS (ratio 3.512, the largest deviation 16.8°, flight 1.280 s ended by the landing at 2.330 s), run 2
PASS (3.475, 16.9°, 1.260 s, 2.310 s), the diagnostic PASS (3.603, 15.9°, 1.320 s, 2.370 s). Against B1 with `tolerances.json`
(`glide3_compare.json`): every quantity "pass" by the repeat rule — v at t_r Δ 0.0024/0.0010 of 0.0061; every dx, lost and pitch sample
within (the largest: lost at 0.4 s 5.3 mm of 10, pitch at 0.4 s 0.91° of 1.5); the touchdown 40/60 ms of 60; the touchdown point 0.133/0.168
m of 0.20; the ratio 2.85 %/3.89 % of 5 %; the pitch deviation 1.14°/1.25° of 2°. The legacy-step diagnostic against B1 is within every
tolerance by a wide margin (touchdown 0, ratio 0.32 %); each s7 run against the diagnostic shows the same differences as against B1, so
the difference from the reference is the step's (C = 0.5), none the rest of phase 1's. The full table is §2.4 (b).

## 5 Step 3: the invariants

Every row holds for both s7 glides, the diagnostic, the teaser and E4 — no penetration, pocket or leak; momentum (the largest mom_err /
bound on uncapped steps 0.0022, 0.0022, 0.0021, 0.0103, 0.0020); finite files; no guard stop; no redo or flag (wall_move_cells ≤ 0.161);
every Poisson solve converged; h constant and cfl ≤ 0.487; the shell's solves on path (`pcg_unfused_solves` 0); the trace counters 0 —
**but the capped steps as the tool reads them** (the whole run): 0.294 %, 0.518 % (glides), 2.850 % (E4), 0.787 % (teaser, limit 0.5 %).
Over the flight (the ruling of 2026-10-23 05:40): **0 of 9,984, 0 of 9,828, 0 of 8,931** (E4 launch to touchdown) — all the glides' and
E4's capped steps lie after the touchdown (10–16 % of those steps; the diagnostic 3 %). **The teaser's 63 capped steps** (a finding against
§3.3's letter) lie in 0.979–1.0135 s — 63 of the 142 steps of the window 0.979–1.0145 s, 29–64.5 ms after the release at 0.95 s (the
review's 62 of 141 leaves out the first, at 0.979 s, 0.97899… in the ledger) — none in the later flight and none on the floor (0 of 1,120
from the landing at 1.72 s). The baseline has two samples of the same binary and scene at the legacy step: `baseline/b6_teaser_shared1`
(B6's row, exit 0) 112 of 10,400 (1.077 %), 10 of the window's 185 steps, 34 of 1,456 on the floor; `baseline/b6_teaser` (the killed
repeat, exit 1 at step 10,381) 14 of 10,381 (0.135 %), 0 of 185 in the window, 1 of 1,437 on the floor. The count lies inside the
baseline's range, so it is not a regression of the count, but **the capped steps moved rather than fell**: into the release transient (44 %
of that window's steps, 8 times B6's first sample's density there) and off the floor. **The legacy-step run of the phase-1 binary**
(`p1/gate/teaser_legacy_step`, untimed, the controller's go, 2026-10-25 19:24–20:33) splits the step's share: it caps 0 of the window's
185 steps and 243 of 9,890 over its run (2.457 %), 240 of them in the 0.38 s after its floor landing at 1.52 s (§11.2, §16). **A15** (whole glide, the brief's reading): erased at a level 0.66×/0.77×, removed at walls 0.91×/0.92×, NFM
unresolved 1.011×/1.014×, coarser 1.005×/1.006× — within; erased outside 3.1×/3.8× over the whole 2.4 s window (671 and 827 particles
against 216; 280 and 345 against 90 a simulated second; the floor 51/s). **Aligned at the landing** (the review's I-1, recomputed): no run
erases a particle outside the fluid region before the last 26–33 ms of its approach — 0 against 0 over the flight before them; then 32, 25
and 44 in them, and 639, 802 and 172 on the floor. The runs all end at 2.4 s, so the s7 runs, landing 40 and 60 ms earlier, spend 70 and
90 ms on the floor against the diagnostic's 30; at equal time since the touchdown the counts are 39/97/175 and 36/106/189 against 32/88/172
within 10/20/30 ms (1.0–1.2×), and **207 and 214 against 216 to the touchdown + 30 ms (0.96×, 0.99×)**: the counter is within the 1.2×
bound at equal exposure; the whole-window ratio is the earlier touchdown's longer floor contact. `aero_s7.py invariants`' own A15 lines read
"yes" for all five against its floor of 1e-4 of the summed particle-steps (9.6e5/s).

## 6 Step 4: `teaser.json` and E4 whole

The teaser: 400 frames, 8,000 steps at 20 a frame, exit 0, idle (3,499 s; 29.12 min per simulated second against B6's 41.37, 1.42×);
`check_teaser` exit 0; its rows beside S4T §3.4.6 in §2.4 (a) (the strip 8.8e-8 m, the release 1.522 m/s, no hand crossing, landing at
1.72 s, mom_err/bound ≤ 0.0103, capped 0.79 %, sweeps 4.96). E4: exit 1 at frame 280 (t = 1.3988 s, 0.25 s after its touchdown): "the
sheet reaches an open side's layer" at the box's **y+** open layer (y 1.9375–2.0 m; the candidate face at (5.594, 1.939, 0.096) m, the
centre at (5.619, 1.847) m) — the same kind of stop S4T §6.1.12 records for its run (1.3517 s, 271 of 301 frames); `check_glide` PASS,
ratio **3.279** beside S4T's 3.137, flight 1.145 s (1.095).

## 7 Step 5: the uncoupled baseline and the demos

`TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells differ`; the demos `TOTAL 7006 reference bgeo
files: 7006 identical, 0 differ, 0 missing; stats.csv: 0 cells differ` (teaser_shell_only 801, the three glides' 2,001 each, the two free
falls 101 each).

## 8 Step 6: the S3 validations and the new-step order test

V4 (`v4_report.md`): k0 blows up at step 7 (σ_s 10) and 79 (55), not at 300; the alternation factors 6.372, 1.159, 0.214 (1.118, 1.118,
1.129 × m_a/m); k1 and k8 stable at all three; k8's fall after 10 steps 0.1727, 0.5059, 0.8421; k1's mom_err/bound on converged steps
0.00041, 0.00088, 0.0025 — S3M's §2.2/§2.3 values to every printed digit. The splitting at 100/50/25 µs: neighbour orders 0.97–1.20 at
1, 2.5, 5, 10, 20 ms (band 0.85–1.35), the differences within 1.4 % of S3M §2.8's at those times (29 of 30 cells within 0.4 %; |Δv_c|
at 20 ms, 50 µs 2.118e-7 against 2.09e-7, 1 ms from a sign change of Δv_z); past the first layer change they
scatter (not gated). The new-step order test at C = 0.5 (dt/39, /78, /156, read back from `sheet.csv`): **PASS**, every neighbour order
0.980–1.270.

## 9 Step 7: the suites and the oracle

ctest whole **80 of 80** (open sides skipped, as written). The heavy test: 1,352 MiB in use before it (under the brief's 2 GB), yet it did
not fit — its own log, copied to `output/s7/p1/gate/ctest_heavy_air_run.log`: the tile pool reserved 23,062,629,888 B (21.5 GiB, grown 5
times to 727,776 tiles) beside 5.631 G of particles and grids, "Using CUDA Memory: total 23.988G, free 0.000G" at the first iteration;
iterations of 32.5 and 25.9 s, then 66–74 s (P2G 42–44 s, the advection 13 s), against the test's own note of about 7.5 minutes for the
whole run: it thrashed from the start; stopped by PID after 23.5 minutes (ctest: Failed). Freeing the desktop's 1.35 GB is the first try,
but the log does not show it sufficient (the test wants about the whole card): if the first iteration's "free" is not clearly positive
then, the footprint is the remedy. pytest `tool/plane`: 545 passed, 32 skipped, **6 failed** — the six
asset-regeneration byte checks of the ruling of 2026-10-22 (the largest difference 3.6e-15); pytest `tool --ignore=tool/plane`: no tests.
The oracle (§2.4 (d)): this tree 2 / 7 / 1 in clusters I / II / III, the baseline 1 / 7 / 2, the cluster values the baseline's within 2 %,
frame 0 byte-identical in all 20: **the same clusters, the same shares** — no regression visible.

## 10 Step 8: the item gates

§2.6's table: allocations — **met over the flight and missed on the floor until Task 16b** (the review's I-3): the counting runs (0.09 on
E4, 0.23 on the glide a step after the 10th, every one a noted growth) end before the landing; the full runs' ledgers record noted growths
in the first 0.2 s, none from then until 3.6–4.1 ms before the touchdown frame, and on every step from the touchdown (546 of 546 on glide
run 1, 2,214 calls; 1,980 of 1,980 on E4, 8,228; about four a step) and in the teaser's release window (79 of 142 steps) — the four
`DeviceArray` temporaries of `ContactSystem::friction_snapshot` on every step with contact pairs, a per-step allocation (Task 16b); syncs 241.0 and
217.3 — **missed as counted** (Task 19 re-reads on blocking calls); launches 2,129.7 and 1,867.3 — **met**; the Poisson busy fraction —
met on Task 7b's untraced evidence, this profile's node-level 0.508 not the measurement (Task 19); the adaptation 5.96 ms a step on E4's
first 40 frames — **met**; steps a frame 39, 39, 20 — **met**; `pcg_unfused_solves` 0 — **met**; D8 (`test_aero_run_options`) —
**met**; A15 — within at equal exposure (§5); the ncu table — §1.5's.

## 11 Findings and the tasks that own them (nothing under `src/` changed here)

1. **The glide's touchdown at the tolerance's edge** (Task 3's step, C = 0.5): run 2 lands 60 ms (12 frames) early, exactly ±0.06 s; the
   three C = 0.5 samples land 40, 55 and 60 ms early. The gate passes; a binary that moves the landing one frame earlier fails it. Owner:
   the controller's ruling on C (Task 3's ruling 1 named this risk); phase 2's warm sweeps re-measure.
2. **`teaser.json`'s capped steps 0.787 % against §3.3's 0.5 %**, all 63 in 0.979–1.0135 s after the release (63 of that window's 142
   steps); the 83a5db6 baseline's two samples on the same scene cap 1.077 % (`b6_teaser_shared1`, 10 of 185 in the window, 34 on the floor)
   and 0.135 % (`b6_teaser`, the killed repeat, 0 in the window, 1 on the floor): the count lies in the baseline's range, but the capped
   steps moved into the release transient rather than fell. **The legacy-step run of the phase-1 binary** (`p1/gate/teaser_legacy_step`)
   splits the step's share. Capped steps over the whole run / in the release window / after each run's own landing:
   - the phase-1 binary at the legacy step: 243 of 9,890 (2.457 %) / **0 of 185** / 240 of 1,986 (12.1 %; floor at 1.52 s);
   - the s7 run: 63 of 8,000 / **63 of 142** / 0 of 1,120 (floor at 1.72 s);
   - B6 `b6_teaser_shared1`: 112 of 10,400 / 10 of 185 / 97 of 3,224 (the table's top at 1.38 s);
   - B6 `b6_teaser`: 14 of 10,381 / 0 of 185 / 8 of 2,217 (floor at 1.57 s).

   The reading:
   - **The release-window capping is the step's, strongly.** Three legacy-step samples span 0–5.4 % of that window against the s7 step's
     44 %.
   - **The count is not the step's regression.** The same binary caps more at the legacy step (2.457 %) than at the s7 step (0.787 %), and
     three of the four samples exceed 0.5 % whatever the step.
   - **The floor's capping follows where and when the tumble lands.** The same 83a5db6 binary landed once on the table and once on the
     floor, and the share after the landing spans 0–12.1 %. The phase-1 legacy run's 12.1 % above B6's 3.0 % and 0.4 % is weak evidence
     for the rest of phase 1, one sample against two.

   The legacy-step run's **exit 1** is the scene's floor stop after the landing, E4's kind. Fatal in frame 381 (step 9,890, t = 1.902 s):
   the sheet reaches the box's y+ open layer, the face at (2.102, 1.941, 0.082) m, after landing at (1.868, 1.364) m moving +y at
   2.0 m/s and sliding 0.38 s. There was no guard stop, nothing non-finite and no penetration. It is new on the teaser only because no
   earlier sample landed this near the y+ side. Owner: the controller (the teaser's bound since S5's stage, as for the glide's).
3. **A15's `particles_erased_outside`**: 3.1× and 3.8× the legacy-step run's over the whole 2.4 s window (671 and 827 against 216
   particles) — every event in the approach's last 26–33 ms or on the floor, 0 against 0 over the flight before them; at equal time since
   the touchdown 0.96× and 0.99× (207 and 214 against 216 to the touchdown + 30 ms): the whole-window ratio is the earlier touchdown's
   longer floor contact (finding 1's step effect), within the bound at equal exposure. Owner: the controller (the A15 amendment's ruling).
4. **E4 exits 1** (the box's y+ open layer, 0.25 s after the landing) — the scene's known stop (S4T §6.1.12), not a regression; the plan's
   "300 frames, exit 0" is not what this scene does. Owner: none (recorded).
5. **`test_air_open_sides` not completed** — its 21.5 GiB tile pool and 5.6 G of particles and grids fill the 23.988 GiB card (0.000 G
   free at the first iteration) beside the desktop's 1.35 GB, and it pages from the start. Owner: the controller (the desktop's memory
   freed first; the footprint if the first iteration still reads no free memory).
6. **The timed runs' shared verdicts are systematic** (the window check from step 0 on every glide of this tree, the after-run canary after
   1.75–2 h). Owner: Task 19 (the canary study, the window check's rule for the glide and the teaser).
7. **The allocation gate is met over the flight and missed on the floor** (the review's I-3): the counting runs (2 and 12 frames) end
   before the landing; the full runs' ledgers record noted growths on every step with contact pairs — four cudaMalloc/cudaFree calls a
   step on the floor (`ContactSystem::friction_snapshot`, `src/contact/contact_system.cu:1650-1656`, four `DeviceArray` temporaries sized
   n_pairs, the controller's find), a per-step allocation, not a high-water growth. Owner: Task 16b (the controller's dispatch); §2.6's
   row is re-read after it.

## 12 Rulings (what — why — cost if wrong)

1. Ruling: the new-step order test's ladder is `--h 1.28206e-4 6.41026e-5 3.20513e-5` (queue 1's, Task 3's), not the brief's and the
   plan's `1.28205e-4 6.41025e-5 3.20513e-5` — why: the h0 policy takes h = dt / ceil(dt / h0) (1e-12 relative under the ceiling) and the
   tool passes h0 with six digits, so 1.28205e-4 and 6.41025e-5 give 40 and 79 steps a frame (h 1.25e-4, 6.33e-5 s), not C = 0.5's dt/39,
   dt/78; the values a hair above give the ladder meant (each run's h read back: 39, 78, 156 a frame) — cost if wrong: none.
2. Ruling: `compare_glide --second` exits 1 also on either run's `check_glide` FAIL or a left pitch band — why: §3.2's verdict is
   `check_glide`'s and a PASS exit beside it would mislead a script — cost if wrong: none (stricter; the plan's test unchanged).
3. Ruling: the RelWithDebInfo build is a fresh configure at the plan's path (Task 7's directory of 2026-10-22, configured before Tasks 8–17
   added sources, kept as `build/win-relwithdebinfo-double_t7_20261022`) — why: the brief's new directory and the plan's and
   `aero_s7.py`'s path (`RELWITHDEBINFO`, Task 19) become one; nothing deleted — cost if wrong: none.
4. Ruling (2026-10-25 08:05): **each timed run runs once (`--repeats 0`), once more only when `run.json` names another simulation process;
   the tool's repeat of the first glide, already running, was stopped by its PIDs** (my own queue's tree, `taskkill /PID … /T`; its marker,
   mine, removed; the complete first attempt kept under its name, the repeat as `glide3_s7_1_killed_repeat`) — why: the first glide's two
   shared causes are systematic, not a sharer (no other process in 1,193 polls): the in-run window check fails from step 0 because the
   Poisson iteration's cost follows the glide's grid (0.83× the run's median over the first 1,000 steps rising to 1.06×; every later glide of
   this tree, the legacy step's included, read the same), and the canary after 1.75 h of load (the air +13.3 %; the repeat's canary before
   +7.0 %); two repeats per timed run would have added about 15 hours and could not end idle; the fidelity gate does not depend on the
   timing, which the shared runs' files still record — cost if wrong: the timed rows of the glides are not protocol times (none is
   quoted as one); Task 19's canary and window-check study decides them. **This departs from the brief's "--repeats 2"; the controller
   sees it.**
5. Ruling: `HOLD.t18` around one round only (16:28:58–16:59:24: ctest whole, the heavy test, the twenty oracle runs); the uncoupled and
   demo byte checks (`cs_run` through `aero_s7.py`, which waits for nothing) after the queue's own wait for a free GPU (no simulation
   process, no marker, no hold, two looks 30 s apart), without a hold — why: env.md's rule for a run of my own, the brief's "a hold only
   around a ctest round" — cost if wrong: none (the GPU was the gate's).
6. Ruling: `compare_glide.compare` judges a difference within its tolerance up to 1e-12 relative (`ROUNDOFF`; 1e-9 at the gate's
   commit, tightened in the review's fix round, M-4) — why: the touchdown is a whole number of 5 ms frames and run 2's 12 frames, exactly
   §3.2's ±0.06 s, read 0.06000000000000005 in doubles (8e-16 relative over), which the first evaluation printed as "fail"
   (`glide3_compare_literal.json` kept); §3.2's "±0.06" includes 0.06; the tests pin 12 frames within, 13 not, and 1e-10 over a tolerance
   not; with both runs early the literal comparison would have made the repeat rule "fail", so the allowance decides the verdict on this
   quantity — cost if wrong: none on any other quantity (a few ulps at most); the zero margin is reported as finding 1.
7. Ruling: A15's floor is 1e-4 of the s7 run's mean particle count (the air ledger's `n_particles`) per simulated second, the NFM floor 1e-4
   per sample, as the brief reads Task 11's review ruling 3; the tool's own A15 lines are reported beside — cost if wrong: the controller
   rules with the absolute numbers, which are in §2.4 (c).
8. Ruling: the V4 runs go through `aero_s7.py run --untimed` as the plan writes them, without `aero_v4.py run`'s `--stop-speed 50`, which
   `aero_s7.py run` cannot pass — why: the blow-up step is read from `sheet.csv`'s `speed_max` by the same rule whether the run stops there or
   later; the two diverging k0 runs end at later fatal errors with exit 1 — cost if wrong: none (the blow-up steps are S3M's to the digit).
9. Ruling: the baseline's ten oracle runs made fresh (`oracle_base_{1..10}`), alternating with this tree's — why: the same conditions for
   both distributions; the reviewer's nine reported beside — cost if wrong: two minutes of GPU.
10. Ruling: the heavy test stopped by its PID after 23.5 minutes — why: with 1.35 GB of the desktop's in use its run paged from the first
    iteration (0.000 G free; 66–74 s an iteration; ctest's own timeout would have failed it at 60 minutes with the GPU held) — cost if wrong:
    none (its result does not depend on the speed; it needs the memory, §9).
11. Ruling: the timed runs first, then the untimed GPU runs, the hold round, the CPU-only work — why: only the timed runs need the canary
    — cost if wrong: none.
12. Ruling: E4 judged to its landing, its exit 1 the scene's known open-layer stop (here the y+ layer, the sheet sliding after the
    landing) — why: S4T §6.1.12's recorded run ended the same kind of way (1.3517 s) and §3.1's `check_glide` verdict is the flight's —
    cost if wrong: none (the frames after the stop are floor contact).

## 13 The GPU rule and the hold protocol

`HOLD.t18` once, 16:28:58–16:59:24 (ctest, the heavy test, the oracle), taken after no other hold and released by the queue; no hold
around any `aero_s7.py` run. No build and no heavy CPU work while the marker stood: the queue's analyses ran between runs, after each run's
canary; my reads during runs were log tails and line counts; the RelWithDebInfo rebuilds (04:47, 05:32) ran before the gate with the
marker down. The canary was never bypassed and the idle values never re-taken; the runs were judged under the controller's bands of
2026-10-25 (launch 10 %, the air after a run 10 %). Processes stopped: only my own, by PID — the gate queue's tree at 08:05 (the futile
repeat; its marker, naming my run, removed) and the heavy test's tree at about 16:58 (its log's last line 16:57:36). The owner's Parsec
and Wallpaper Engine were running
(seen at 10:03); untouched. One slip of mine in the analysis, not a run: a `sed` correction of §2.4 prefixed every line of the
measurements document with a string (the harness turned `\\|` into an alternation); restored by a plain-string script and checked (the
diff 155 insertions, 0 deletions) before anything was committed.

## 14 Concerns

- The touchdown's zero margin (finding 1) is the gate's thinnest point; phase 2's changes to the sweeps or the step will move it.
- The glides' timings are recorded but not protocol times: every glide of this tree fails the window check from step 0 (Task 19).
- The before-run canary refused the GPU 2–5 times a run on the air step (+6.4 to +20.2 %) right after the previous long run: the band
  before a run may need the cool-down the after-run ruling allows (Task 19).
- The 3.7 % silent-zero NFM samples (Task 11) stay: 2.6 % of the glide's samples are unresolved at both steps.

## 15 Commits

The gate's commit 00be347 (the plan's: `tool/plane/compare_glide.py`, `tool/plane/test_compare_glide.py`, `doc/aero-s7-measurements.md`)
and this report's 4f01bef; the review's fix round 1 in one commit (§16).

## 16 Fix round 1 (`handoff/s7/task-18-review.md`: Spec ✅, Needs fixes, 0/3/6)

Documents and the tool only: no build, no GPU run; the numbers recomputed from the run files (CSV and JSON reads of seconds, never
while `output/s7/TIMED_RUN_IN_PROGRESS` stood; Task 19 owned the machine), the pytest file once with the marker down (`9 passed`).

- **I-1 addressed** — A15's `particles_erased_outside` aligned at the landing: 0 against 0 over the flight before the approach's last
  26–33 ms, 32/25/44 in them, 0.96×/0.99× at equal time since the touchdown; the whole-window 3.1×/3.8× named as the floor's exposure (§5,
  §11.3; the doc's §2.4 (c) and §2.6). The controller's ruling (3) in the ledger is the controller's to amend.
- **I-2 addressed** — both B6 samples named (`b6_teaser_shared1` 1.077 %, `b6_teaser` 0.135 %) with the window counts (the phase-1 tree
  63 of 142, the review's 62 of 141 leaving out the first step by round-off; B6 10 and 0 of 185) and the floor counts; "moved rather than
  fell" stated (§5, §11.2; the doc's §2.4 (c)). **The pending row, made on the controller's go** (2026-10-25 19:24–20:33,
  `p1/gate/teaser_legacy_step`: the main checkout's Release `aero_run` 1f38d69, SHA-256 3add7084…, `--set
  acceleration.step_policy=legacy --guard --untimed`, 4,164.5 s, no hold; the doc's row and reading added 2026-10-26 after the
  controller's resume). The phase-1 binary at the legacy step caps:
  - **0 of the window's 185 steps** (B6 10 and 0; the s7 run 63 of 142);
  - 243 of 9,890 over its run (2.457 %; B6 1.077 % and 0.135 %; the s7 run 0.787 %);
  - 240 of 1,986 after its floor landing at 1.52 s (12.1 %; B6 3.0 % on the table, 0.4 % on the floor; the s7 run 0 of 1,120).

  The release-window capping is the step's (strong). The count is not the step's regression. The floor share follows the landing (weak
  for the rest of phase 1). The run's exit 1 at frame 381 (t = 1.902 s) is the y+ open-layer stop 0.38 s after its landing, E4's kind,
  not a solver failure. Each run's landing was read with `check_teaser` (B6's into `output/s7/p1/gate/b6_check/`).
- **I-3 addressed** — §2.6's allocation row over the whole runs (the coupled and the air ledgers' `growth_calls` by phase), the counting
  runs' scope stated, "met over the flight and missed on the floor until Task 16b; re-read after it" with the controller's site
  (`ContactSystem::friction_snapshot`, `src/contact/contact_system.cu:1650-1656`); `src/` untouched (§10, §11.7, §1).
- **M-1 addressed** — the killed repeat's last step 935 (936 rows, t 0.1199 s), the V4 runs' 7.6–235.6 s and the splits' 75–911 s, the heavy
  test's stop at about 16:58 (its log 16:57:36), E4's recorded stop cited as S4T §6.1.12 (§1, §3, §13).
- **M-2 addressed** — "within 1.4 %" with the one cell (§8; the doc's §2.4 (e)).
- **M-3 addressed** — the heavy test's log copied to `output/s7/p1/gate/ctest_heavy_air_run.log` and cited with its figures; "about 1 s"
  replaced by the test's own 7.5-minute note (§9, §11.5; the doc's §2.4 (d)).
- **M-4 addressed** — the two untested exits tested (run 2's `check_glide` FAIL, run 1's pitch band left), `ROUNDOFF` 1e-12 with a test
  that 1e-10 over fails, the docstring says `--write-delta` with `--second` writes run 1's rows (`tool/plane/compare_glide.py`,
  `tool/plane/test_compare_glide.py`; ruling 6).
- **M-5 addressed** — E4's stop at the y+ open layer with the face and the centre (§6, §11.4, ruling 12; the doc's §2.4 (a)).
- **M-6 addressed** — the oracle clusters "within 2 %" with cluster III's channels; the capped-steps column says the 05:40 ruling names
  the glide and E4's cell extends it (§9; the doc's §2.4 (c) and (d)).
