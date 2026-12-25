# S7 phase 2 Task 13 report: the cost table (§3.5), the hand-off to phase 3a (§3.7)

Implementer: opus, worktree `.worktrees/s7-p2-t13` (branch `s7-p2-t13` from 0f43b54, Task 12's merge). The brief:
`output/s7/briefs/p2/task-13.md` with `folds-t13.md`; the plan's Task 13 (`doc/aero-s7-phase2-plan.md:5167-5272`). Nothing under `src/`,
`test/` or `app/config` changed; no build; no GPU step (the Step 2 exception did not apply).

**Verdict: DONE_WITH_CONCERNS.** The work commit is **dd290ba** (the plan's three files, the plan's message, the trailer); this report
is in its own commit after it.
- **Headline:** the glide end to end is **18.74 min per simulated second** (18.40, 19.08). That is **2.34× over phase 1's 43.82** and
  **3.48× over B1's 65.21**.
- **Target (P2-RC18):** 8.76–14.61 min, and the absolute "about 2 min" — **both missed**.
- **Budget (M§2.7, the factor path):** 13.0–21.5 min — **within**, at 68 % of the range.
- A missed headline is a finding with the table, not a merge criterion (§2.4, §4.6).

## 1. The tool, test first (Step 1 and the folds M1, M2)

- **The tests.** Three new tests in `tool/plane/test_aero_s7.py`, each failing first on the old code:
  - `test_report_takes_a_baseline_per_run_and_the_phase2_table`: argparse rejected `--baseline-of` ("unrecognized arguments").
  - `test_invariants_read_the_capped_bound_over_the_flight`: KeyError on the landing's row.
  - `test_invariants_a15_floor_is_the_runs_mean_particle_count`: the detail named the old floor, 1e+05.
- **`report` (`cmd_report`, the parser, the module docstring):**
  - `--baseline-of RUN=BASE` is repeatable. It is parsed into `{run: base}`, and each run's row is costed against its own base,
    `--baseline` staying every other run's.
  - A malformed spec (no `=`) exits 2, naming it.
  - An `against:` line above the table names each run's base.
  - `--phase2` prints `v7.table(PHASE2_HEAD, …)` from `items_counts_cells(run, run)[:-1]`. `items_counts_row` is now the join of
    `items_counts_cells`, so the existing tests are unchanged.
- **`invariants` (`check_invariants`), M1:** when the run's `check_glide.json` ends on a landing, the capped bound reads over
  [t_from, end_t_run). These are Task 12's masks: t ≥ t_from − 1e-12 and t < the touchdown.
  - A new row, "capped steps after the touchdown" (ok None), records the landing's capped steps, not bounded.
  - The detail names the whole run's share and the steps before the release.
  - Without a landing in `check_glide.json`, the whole run is read as before. The teaser has no `check_glide.json`.
- **`invariants`, M2:** the A15 particle floor is now 1e-4 × the run's mean `n_particles` per simulated second. The NFM floor is
  1e-4 per sample, as before. A counter above 1.2× reads "a finding" with both runs' totals. That is the amendment's "not a FAIL by
  itself"; the exit code does not count it (ruling 1).
- **Results:** `test_aero_s7.py` 79 passed in 4.1 s (Task 12's 76, the split cases included, + 3). No other module imports `aero_s7`.
- **The amended tool on the gate's runs** (2026-10-29; the outputs are in my scratchpad, `t13/inv_glides.txt` and `t13/inv_others.txt`).
  Every run exits 0 now.

  | run | capped over the flight | after the touchdown | A15 (`--legacy p2/gate/glide3_legacy_step`) |
  | --- | --- | --- | --- |
  | `p2/gate/launch_e4` | 0 of 8,307 [0, 1.065) s — **yes** (the gate's tool read 0.798 % — NO) | 89 of 2,849 (3.124 %), recorded | — |
  | `p2/gate/glide3_s7_1` | 0 of 9,906 [1.050, 2.320) s — yes; before the release 0 of 8,190 | 5 of 624 (0.801 %) | the floor 51.1/s; erased_level 0.799×, removed_at_walls 0.948×, unresolved 1.01×, coarser 1.00× — yes; **erased_outside 4.77× (782 against 164) — a finding** |
  | `p2/gate/glide3_s7_2` | 0 of 9,828 [1.050, 2.310) s — yes | 6 of 702 (0.855 %) | the floor 51.08/s; 0.868×, 0.915×, 1.02×, 1.00× — yes; **erased_outside 4.46× (732 against 164) — a finding** |
  | `p2/gate/glide3_legacy_step` | 0 of 13,832 — yes | 0 of 208 | — |
  | `p2/gate/teaser` | the whole run, 0.325 % of 8,000 — yes (≤ 0.5 %) | — | — |

  These are §3.4's numbers to the step. The aligned A15 reading, 0.82× and 0.77×, stays the document's.
- **M4, `rejudge` on the three cost windows** (2026-10-29; the earlier `run.json` files are in my scratchpad as
  `t13/run_*_40f.before.json`):

  | window | rejudged |
  | --- | --- |
  | `p2/cost/e4_40f` | idle under the final rules (the window check within; the canaries' medians of three within: before +4.9 / −0.4 / +3.1 %, after −32.1 / −1.3 / +4.6 %, the launch in the fast mode) |
  | `p2/cost/glide3_40f` | idle under the final rules |
  | `p2/cost/teaser_40f` | idle under the final rules (the launch −30.9 % before, the fast mode) |

  None was shared, so the Step 2 exception did not apply.

## 2. The two tables (Step 2) and §3.5

The plan's two commands wrote `output/s7/p2/cost/table_vs_base.md` and `table_vs_p1.md` (each with the `--phase2` table). The rest of
the arithmetic comes from `output/s7/scripts/p2/t13/t13_numbers.py`, whose output is `output/s7/p2/cost/t13_numbers.{md,json}`. None of
this is committed.

| run (verdict) | min per sim. s | against its baseline | against phase 1's |
| --- | ---: | --- | --- |
| `p2/cost/e4_40f` (idle, re-judged idle) | 14.32 | B2 61.99: **4.33×** | `p2/ref/e4_40f` 41.68: **2.91×** |
| `p2/cost/glide3_40f` (idle, re-judged idle) | 12.02 | B1w 49.13: **4.09×** | `p2/ref/glide3_40f` 31.26: **2.60×** |
| `p2/cost/teaser_40f` (idle, re-judged idle) | 5.53 | B5 29.75: **5.38×** | `p2/ref/teaser_40f` 22.16: **4.00×** |
| `p2/gate/glide3_s7_1` (idle, re-judged idle) | 18.40 | B1 65.21: **3.54×** | the mean of `p1/gate/glide3_s7_{1,2}` 43.82 (shared at the time, re-judged undetermined): **2.38×** |
| `p2/gate/glide3_s7_2` (idle, re-judged idle) | 19.08 | **3.42×** | **2.30×** |
| `p2/gate/teaser` (idle, re-judged idle) | 15.27 | B6 `b6_teaser_shared1` 41.37 (**shared**, re-judged undetermined): **2.71×**; its killed repeat 40.56: 2.66× | `p1/gate/teaser` 29.12 (idle, re-judged undetermined): **1.91×** |
| `p2/gate/glide3_legacy_step` (idle, re-judged idle) | 21.31 | B1: **3.06×** | `p1/gate/glide3_legacy_step` 51.46 (shared, re-judged undetermined; another tree): 2.42× |

E4 whole (`p2/gate/launch_e4`) is **shared**, re-judged shared, so it is not a row. As information only: 71.97 min per simulated
second against phase 1's 52.35 (also shared) — slower.

**Task 11's windows against Task 12's:** 109.535 / 92.446 / 83.357 against 110.122 / 92.454 / 83.018 ms a step (1.005×, 1.000×,
0.996×), and the shell 25.43 / 22.69 / 28.38 against 25.55 / 22.69 / 28.25. That is within the windows' spread of about 1 %: the same
tree, and the particles' spread on E4.

**The headline arithmetic.** The step clock, Σ `total_ms`, is used on every side:
- the mean of 18.40 and 19.08 is 18.7386;
- 43.8247 / 18.7386 = **2.339×**; 65.2056 / 18.7386 = **3.480×**.

The controller's dispatch reading, on the wall clock: 2,712.65 s mean / 2.4 s / 60 = 18.84 min, the same reading.
- **Target:** 43.82 / 5 = 8.76 to 43.82 / 3 = 14.61 min — **missed**, and the absolute 2 min is missed by 9.4×.
- **Budget:** 13.0–21.5 min — within (18.74 lies at (18.74 − 13.0) / 8.5 = 0.68 of the range); block-Jacobi's 17.1–24.1 is within
  too.
- **Why it sits there:**
  - the landing (F4): 19.2 % and 23.0 % of the glides' step clock;
  - the air's begin_step, untouched (55.8 ms, 7.26 min, 39 %);
  - two item gates missed: K 3.84 against M§2.7's 2.13–2.77, and Newton a solve 3.54 against 2.07–3.10.
- Even before the touchdown the glide reads 15.31 min, 2.79× over phase 1's 42.69 over the same span — above 14.61.

**M3, the split at the touchdown** (`t13_numbers` `split`):

| run | part | ms a step | shell | min per sim. s | share of the step clock | PCG a Newton step |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `glide3_s7_1` | before 2.320 s | 118.2 | 27.2 | 15.37 | 80.8 % | 2.77 |
| `glide3_s7_1` | after | 817.1 | 722.0 | 106.22 | 19.2 % | 41.53 |
| `glide3_s7_2` | before 2.310 s | 117.3 | 26.7 | 15.25 | 77.0 % | 2.66 |
| `glide3_s7_2` | after | 901.4 | 806.9 | 117.19 | 23.0 % | 40.76 |
| E4 whole (shared) | before 1.065 s | 122.1 | 27.1 | 15.87 | 16.4 % | 2.74 |
| E4 whole (shared) | after | 1,811.8 | 1,723.7 | 235.54 | 83.6 % | 57.15 |

Phase 1's same parts are in §3.5: its landing shell is 389.6 / 465.7 ms a step, and on E4 465.5. The landing's shell is all PCG on
the factor: 2,299 and 2,577 iterations a step × 0.315 ms = 724 and 812 ms.

**The arithmetic bound on the fall-back** (`t13_numbers` `whatif`; labelled in the document as arithmetic, not a measurement):
- with the landing's shell at phase 1's own landing shell, the glides read 16.96 / 17.41 min, 207 / 240 s less;
- the mean is 17.19 — 2.55× over phase 1, 3.79× over B1;
- this is a lower bound of the gain, because phase 2's landing has fewer sweeps and Newton steps than phase 1's.

**Per stage** (ms a step on the glide whole: B1 / phase 1 / phase 2 measured / M§2.7 factor ; block-Jacobi → the reading; then min per
simulated second, phase 1 / phase 2):

| stage | B1 | phase 1 | phase 2 | M§2.7 | reading | min/s (p1 / p2) |
| --- | ---: | ---: | ---: | --- | --- | --- |
| shell | 149.4 | 183.1 | 53.1 | 7.1–57.8 ; 38.4–77.4 | within, at the top: 17.16 Newton steps a step against 6.5–11.7; about 40.2 ms PCG at 315 µs; before the touchdown 26.9 | 23.8 / 6.9 |
| begin_step | 95.3 | 56.7 | 55.8 | 55.4–55.7 | above by 0.13 (0.2 %; run 2 55.70 within): only the probe moved, 2.78 → 1.75 | 7.4 / 7.3 |
| Robin | 101.9 | 73.3 | 25.0 | 22.0–34.0 | within: 4.845 solves × 5.17 ms (5.26 iterations × 0.486 = 2.56 + 2.61 outside them as measured; E4's fit puts 2.15 outside: 22.8, 91 %) | 9.5 / 3.3 |
| commit | 28.1 | 22.3 | 8.8 | 14.0–16.4 | below: 1.61 iterations × 0.281 = 0.45 + 8.36 of own work as measured (E4's fit puts 7.38 there: 7.83, 89 %); Task 10's round trips 10.32 → 1.00 at −0.26 ms | 2.9 / 1.1 |
| snapshot | 0 | 0 | 0 | 0 | none at any step of any phase-2 run | 0 / 0 |
| driver | 1.5 | 1.6 | 1.36 | 1.6 | below by 0.26, not attributed | 0.21 / 0.18 |
| total | 376.2 | 337.1 | 144.1 | 100.2–165.6 ; 131.5–185.2 | within both | 43.82 / 18.74 |

B1's and phase 1's columns are recomputed from their ledgers and equal §2.5's to the digit.

**The floor:**
- the NFM pass 31.43 + P2G 3.02 + the advection 1.99 + the commit's projection 1.608 × 0.486 = 0.78 → **37.23 ms a step, 4.84 min**
  (phase 1: 47.8 ms, 6.2 min);
- with the NFM pass at its gate: 10.8–13.8 ms, 1.40–1.79 min;
- the air's share of the step: (55.83 + 25.03 + 8.81) / 144.14 = **62 %** (phase 1: 45 %); the shell 37 %.

## 3. §3.7, the nine items in brief

1. **The measured step and the factor path's decision:**
   - the step is 144.1 ms, 18.74 min, by stage as above;
   - the decision is Task 9's (b2), R 0.341;
   - on the glides: nnz(L) 1,571,061; jobs 107.7 / 107.4 ms; 0 waits; fresh 97.73 / 97.46 %;
   - it stands for the flight, not after a landing (F4);
   - the candidate rule (ruling B): fall back past about bj / 13 iterations (315 / 24 = 13.1), worth at least 1.55 min on the glide.
2. **The air's begin_step by part** (air ledgers; the glide whole, then E4's window): NFM 31.43 / 27.62, adaptation 6.34 / 5.99, walls
   5.19 / 5.10, P2G 3.02 / 2.76, reseeding 2.66 / 2.35, labelling 2.46 / 2.11, advection 1.99 / 1.91, probe 1.75 / 1.39, the rest 1.00
   / 0.19; begin_step 55.83 / 49.42. Against §2.5's [E] for phase 3a: 5–8, 1–3, 1, 2.2, 0.3, 0.5, 1.3, 1–2, 0.5–1. Only the probe moved.
3. **The NFM pass:** 31.43 / 27.62 ms (phase 1: 31.3 / 27.1), 22 % of the step and 4.1 min. **The ncu table is still missing**
   (`ERR_NVGPUCTRPERM`; the owner's counter permission).
4. **The reseeding:** 2.35 ms on E4's window (2.40), 2.66 on the glide, against §8.2's 1 ms — R15 is phase 3a's.
5. **The round trips** (Task 11's classes): 121.15 a step in all.
   - The air's begin_step 93.21: the labelling 33.71 (phase 1: 33.7), the walls 13.44 (13.4), the reseeding, particles, P2G, gauge and
     adaptation 24.06, the rest 22.00.
   - The air's commit 1.00, against phase 1's 10.3. Task 10 put the commit on the device; the dryer's face counts remain, at −0.26 ms.
   - The driver 4.31, the sheet state 1.00, the shell 21.63.
6. **The probe and the snapshot:**
   - the probe at 1e-4 on the main stream: 35.65 against 48.90 ms on a probed step at Task 5's tree and window (`p2/t5/e4_40f`); on
     the final tree 27.86 ms and 1.39 ms a step on E4's window (`p2/cost/e4_40f`), 1.75 ms a step on the glide;
   - its stream is not adopted (0.767, then 0.830 on the factor path);
   - the snapshot is 0 on every step of every phase-2 run, so R27 gains nothing on the demos — for phase 3a's plan to rule.
7. **The silent zeros and A15:**
   - Task 10b: 2.661 % / 3.362 % of the samples; 98.6 % / 99.4 % of them are the faces next to the domain's six faces;
   - A15 on the glides: within, but for `particles_erased_outside`, 4.77× / 4.46× over the whole run (a finding) and 0.82× / 0.77×
     aligned.
8. **Phase 3b** stays deferred (R26; cause (b), C = 0.5 unchanged).
9. **Phase 3a's budget at C = 0.5:**
   - kept from phase 2: 53.12 + 25.03 + 8.81 + 1.36 = 88.32 ms;
   - begin_step: NFM 5–8 + P2G 3.02 + advection 1.99 + probe 1.75 + [E] 3.3–5.8 = 15.06–20.56 ms;
   - the step 103.38–108.88 ms; × 7,800 / 60,000 = **13.44–14.15 min**, i.e. 1.32–1.39× over phase 2 and 4.61–4.85× over B1;
   - **the NFM pass at its measured 31.43:** 16.88–17.20 min, 1.09–1.11× and 3.79–3.86×;
   - the kept part is 81–85 % of the step;
   - with the landing at phase 1's shell (arithmetic): 11.89–12.60 min.

## 4. The consistency pass (Step 5), change by change

The tool for it is `output/s7/scripts/p2/t13/t13_consistency.py`. It recomputes every §3.2 row with `items_row` and `items_counts_row`,
using each task's documented `--counts` and `--before`, cell by cell.

**§3.2:**
- **Both tables:** all 42 existing rows (Tasks 1, 2, 10, 3, 4, 9, 11 × 3 windows × 2 tables) equal their run directories cell for cell.
- **Task 5's six rows were missing** (its paragraph names the command), so I added them after Task 10's from `items --task 5 --run
  p2/t5/<w>_40f --counts p2/t5/<w>_2f_counts --before p2/t10/<w>_40f`:
  - times: 224.0 / 179.9 / 214.0 ms, factors 1.00×;
  - counts: K 4.049 / 3.158 / 3.330, the probe's change only.
- The header note now says so. Task 3's bullet now says "Task 5's rows … are in the tables above".

**§3.0:**
- **(g):** the adopted column was filled where a task had left a dash or a pointer:
  - `sweep_start` "iterate" (the default);
  - `robin_tol` **1e-6** (§3.1.2);
  - `robin_warm` true;
  - `probe_tol` 1e-4;
  - `probe_stream` **false**: not adopted (0.767, 0.830);
  - `shell_preconditioner` **"auto" = the factor path** (§3.1.4, R 0.341).
  The lead-in sentence says these cells were filled. I checked (b)'s three rows against `report` — equal.

**§3.4:**
- the timed runs' sentence: the three windows re-judged by Task 13;
- **(c):** the table's whole-run row is labelled "the tool's reading at the gate", with a note below the table giving the amended
  tool's flight reading on the five runs (E4 now "yes", every one exit 0) — M1;
- the A15 parenthetical: the amended floor and "finding", the re-read numbers, the aligned reading kept — M2.

**§3.6:** the E4 window cell says re-judged idle.

**`[E]`:** `grep -n "\[E\]"` over §3 lists only estimates named as the spec's or the plan's. Two were unnamed, and are now named:
- line 2086's "[E] 1–8" → "the plan's [E] 1–8 (Task 7's, from §7.2's ranges)";
- line 2169's "[E]'s 1" → "the 1 of §7.2's [E] (1–3 a Newton step with a fresh factor)".

**The opening paragraph's sentence on §3** was no longer whole. It now adds that the whole runs are also against phase 1's gate runs
and the 83a5db6 baseline, and that §3.5 gives both factors.

**No "shared (repeat pending)" row** exists in §3.0–§3.6.

## 5. Rulings

1. Ruling: `invariants` reads an A15 counter above 1.2× as "a finding" (ok "finding"), not "NO", and its exit code does not count it —
   why: §3.3's amendment of 2026-10-24 ("reported as a finding … ruled by the controller, not a FAIL by itself"), and with M2's floor the
   glides' `particles_erased_outside` is above 1.2× over the whole run, which §3.4 records as a finding within at equal exposure — cost
   if wrong: one word, and the glides' exit code 0 instead of 1.
2. Ruling: M1's flight is [t_from, end_t_run) with Task 12's masks; the hold before the release is named, not bounded; a run without a
   landing in `check_glide.json` is read whole — why: it reproduces §3.4's splits to the step and the spec's "launch to touchdown" —
   cost if wrong: the hold's steps (0 capped on every run) outside the bound.
3. Ruling: `report`'s "against the baseline" cell keeps its form, and an `against:` line names each run's base — why: the plan's test
   reads "2.00× faster" in the cell — cost if wrong: one line of output.
4. Ruling: M3's "before" part is t < the touchdown, the hold included — why: the cost table divides the run's step clock, and it
   reproduces Task 12's in-flight shell of 27.2 / 26.7 ms — cost if wrong: the before part's minutes include the 1.05 s hold.
5. Ruling: the floor's commit projection uses §3.1.3's Robin-fit 0.486 ms an iteration (the commit fit's 0.281 beside) — why: phase 1's
   floor used one per-iteration cost for both, and the commit fit's R² is 0.22 — cost if wrong: 0.33 ms a step (0.04 min).
6. Ruling: the fall-back's size is in §3.5 and §3.7 as arithmetic on the measured numbers (phase 1's own landing shell), marked "not a
   measurement" and a lower bound — why: ruling B sends the candidate rule to §3.7, and phase 3a's planner needs its size, while a
   measured bound needs a solver change — cost if wrong: one paragraph to remove.
7. Ruling: Task 5's rows inserted in §3.2; §3.0 (g) filled — why: Step 5's "the §3.2 rows of every task, both tables" and (g)'s own
   "the later tasks fill in" — cost if wrong: six rows, six cells.
8. Ruling: the analysis scripts and outputs live under `output/s7/scripts/p2/t13/` and `output/s7/p2/cost/` (not committed), as
   Tasks 11–12's do; my scratch is in `<scratchpad>/t13/` — why: the document names them for the reviewer — cost if wrong: none.
9. Ruling: the headline is on the step clock (18.74), the wall clock's 18.84 beside — why: §1.9's and §2.5's protocol — cost if wrong:
   0.1 min.
10. Ruling: this report is committed in its own commit after the plan's — why: Task 12's ruling 12 — cost if wrong: one commit.

## 6. Concerns

- **The target is missed** (18.74 against 8.76–14.61). Even the glide's span before the touchdown misses it (15.31). It is a finding
  for the phase's final review and the owner (§2.4, §4.6).
- **F4 is the phase's largest single cost.** The landing is 19–23 % of the glides' step clock, and E4 whole is slower than phase 1's
  (shared). Phase 3a's budget at C = 0.5 is only 1.32–1.39× over phase 2: the kept shell and Robin solves are 81–85 % of it. The
  planner should weigh the fall-back rule against the air work.
- **Quoted denominators that were shared** carry their verdicts in the document:
  - phase 1's glides, shared at the time and re-judged undetermined;
  - B6 `b6_teaser_shared1`, shared, re-judged undetermined;
  - E4 whole of both phases, shared.
- **Not attributed:** the driver's 0.26 ms fall. **Approximate:** the Robin and commit rows split
  their time at E4's fitted per-iteration costs (0.486, 0.281 ms); the two fits whole give 91 % and 89 % of the measured.
- **No p2/cost counting runs** exist for the glide window and the teaser; §3.5 quotes Task 11's (the same tree).
- **§3.4's readings are annotated, not rewritten:** the gate's whole-run "NO" on E4 stays as the gate's tool read it, with Task 13's
  re-reading beside.

## 7. Process

- **Commands:** git only from the worktree's root. The tool and Python ran via `uv run --frozen --project tool/plane python -X utf8`.
  uv created `tool/plane/.venv` in the worktree; it is ignored.
- **CPU only:** no marker or hold stood during my work. I touched no process, ran no PowerShell, and no permission was refused.
- **Outputs written outside the commit:**
  - the rejudged field in the three windows' `run.json`;
  - `output/s7/p2/cost/table_vs_base.md`, `table_vs_p1.md`, `t13_numbers.{md,json}`;
  - `output/s7/scripts/p2/t13/t13_numbers.py` and `t13_consistency.py`;
  - scratch under `<scratchpad>/t13/`.
