# Review of S7 phase 2 Task 12 (the fidelity gate): 7563025 and 1696284 on b086a98

Reviewer worktree `.worktrees/s7-r-p2t12` (detached at 1696284). Scope: the tool change, the two documents' sections, the gate's runs
under `p2/gate/` and `p2/cost/`. `p2/gate/attr/` is left out (the attribution queue's, re-checked apart).

**Spec: ✅**
**Quality: Approved**

C/I/M = 0/0/4

## Findings

All four are Minor; none changes a verdict.

1. **Minor, `tool/aero_s7.py:1710`.** The docstring of the function that reads `e` from the k1/k8 runs still says "in
   output/s7/p1/<tag>/v4split/h<us>_k<k> (split_run)". `split_run` now also writes `output/s7/p2/<T>/v4split/...`. Fix: say "below
   output/s7 per split_run".
2. **Minor, report §2 and `t12_tables.md` `factor`.** (i) The report says the runs' HEAD was 3468ec9 (`head_start.txt`). Every `run.json` says
   `head f65c1d10`, the controller's launch ledger commit. `git diff b086a98 f65c1d1` is one ledger file, so the tree claim stands. Fix:
   name f65c1d1 as the runs' head, with 3468ec9 as the start reading. (ii) The `jobs` column counts swaps seen in the ledger: 112 for
   glide run 2 and 131 for the diagnostic. The logs' summary lines say 113 and 133 jobs. §3.6's "113 jobs a glide" is the log's, so it is
   true, but the table beside it undercounts by the last in-flight job. Say so in the part's header.
3. **Minor, §3.6 and §3.4.** (i) The glide-whole reference runs `p1/gate/glide3_s7_{1,2}` are "shared, re-judged undetermined" in
   `gates2`. They are counts, so the clock does not move them, but the glide-whole column should say it. (ii) The gate's "E4 window" reads
   the whole 1,560-step ledger of `p2/cost/e4_40f` (as `cost_row` and `items_counts_row` do), not "from the 10th step". With the first 10
   steps dropped the values are 4.0606 / 3.1701 / 5.9834 against 4.7316 / 5.0 / 23.167: the same three readings (missed, missed, met).
   One clause in §3.6 would pin the window.
4. **Minor, §3.4 (e) V6(a) row.** The verdict cell reads "PASS but the plateau's last 10 ms: a finding". Three of the sixteen 5 ms samples
   lie below the letter's 0.54 m/s (0.5378, 0.5305, 0.5342). The letter is missed there, and the text, the report and the gate's verdict line
   all say so. The cell should read "finding" or "miss on the last 10 ms", as the V5 row does, so the table agrees with its own text.

## Spec compliance (the plan's Steps 1-9)

- **Step 1 (a)** ✅ `tool/aero_s7.py:1652-1672`. `split_phase_root` takes any `p<digits>/` head except `p1`. `split_run` roots such a tag
  at itself and keeps `p1/<tag>/v4split/...` for the rest. The test (`test_aero_s7.py:345-346`) asserts `split_tag("p2/gate") == "p2/gate"`
  and `split_run("p2/gate", 2.5e-4, 8) == "p2/gate/v4split/h250_k8"`. The second assert fails on the old code ("p1/p2/gate/..."). The first
  passes on the old code and is a guard. Phase 1's three forms (`p1/gate`, `gate`, `t3`) are unchanged and asserted on the line before. Edge
  cases: `p2` alone (no separator) and `p10/x` behave as intended.
- **Step 1 (b)** ✅ Task 3's rule was already in `check_invariants` and its test; nothing changed. All five `invariants.txt` carry the line.
- **Steps 2-3** ✅ The queue is in the plan's order (cost windows first, timed five, untimed sets, `HOLD.t12` round, CPU part). The owner
  handling is as ruled: four stops each by the run's own PID, five quiet waits, no `/IM`. Read in `t12_gate.log` and `watch_owner.log`. The
  `_old` directories exist, and the log says "the owner's stops: 4".
- **Steps 5-8** ✅ The expected values are in §3.4. See the evidence.
- **Step 9** ✅ 7563025 holds the plan's three files (doc, tool, test); 1696284 holds the report alone. Both carry the Co-Authored-By
  trailer. Nothing under `src/`, `test/`, `app/config`, `output/` or `build/` is in the diff. `git diff b086a98..1696284 -- tool/`
  contains only the split change, its docstrings and the test's two asserts.

## The evidence (recomputed by my own scripts under `<scratchpad>/r12/`)

All numbers reproduced unless noted.

- **(a) Repeat rule** (`glide3_compare.txt`, `check_glide.json`, `tolerances.json`). 18 pass. Touchdowns 2.32 / 2.31 against B1 2.37: Δ
  0.05 / 0.06 against max(0.06, 2 × 0.0100) = 0.06. Run 2 sits exactly at 12 frames. `compare_glide.py:33` allows ROUNDOFF 1e-12
  (the doubles read 0.06 + 8e-16), a Task 18 precedent with its own test. The spec says only a run "outside a tolerance" fails, so equal is
  within. The rule is sound. The touchdown is quantised to 5 ms, so "within" means at most 12 frames.
- **(b) Two limits** (`capped.py`). Phase 2 glides: 5 of 624 and 6 of 702 after the touchdown, 0 of 18,096 / 18,018 steps before it (0 of
  9,906 / 9,828 from the release). Phase 1: 55 of 546 and 97 of 702. P2-RC15's "not both beyond 55 ms" holds (run 1 at 50 ms), and Task 9's
  untimed glide at 2.310 s gives the third sample.
- **(c) Capped splits** (`capped.py`, `c2.py`).
  - Teaser: 26 of 8,000, all from 1.531 s; 0 of 142 in the window (the tool's half-open window, `t12_tables.py:244`); 0 of 1,398 from the
    release to the landing (116 before the window plus 1,282 after it); 26 of 2,660 after 1.335 s.
  - Phase 1's teaser: 63 of 142 in the window.
  - E4: 89 of 11,156; 0 of 8,307 in flight; 89 of 2,849 after.
- **(d) A15** (`a15.py` from `air_ledger.csv`). `particles_erased_outside` is 782 / 732 against 164 over the whole glide. Before the
  touchdown: 34 / 35 against 63. In the first 10 / 20 / 30 ms: 43 / 100 / 195 and 40 / 91 / 167 against 38 / 101 / 101. Cumulative to the
  touchdown + 20 ms: 134 / 126 against 164. The other four counters are within 1.02 (rerun of `t12_tables.py a15`, identical).
  - The reading "within at equal exposure" is not a new rule. The amended §3.3 says that below a few hundred events the 20 % bound "decides
    nothing" and that a counter above 1.2x is a finding reported with absolute numbers, ruled by the controller. The aligned reading is Task
    18's precedent (review I-1). The doc prints the 4.77x / 4.46x whole-glide ratio and both absolute numbers beside the aligned one, so it
    is disclosed. It stays the controller's ruling. I judge it honest.
- **(e) Item gates** (`gates.py`). E4 window 4.0519 / 3.1683 / 6.0047 against 3.53942 / 3.00000 / 13.9112 (missed, missed, met). Glide whole
  3.8448 / 3.5410 / 5.2599 against 3.31817 / 3.41005 / 14.5738. The standing rows' spread is 6e-4 on K, 1e-4 on Newton, 2.5e-3 on Poisson
  (the air's particles). Flight 3.212 / 3.207 and landing 12.46 / 14.35 Newton steps a solve reproduce.
- **(f) Factor** (`fac.py`, logs). nnz(L) 1,571,061 (AMD 1,369,569). Worker job median 107.7 / 107.4 ms in the table; log factorize medians
  95.7 / 95.6 ms. 113 jobs per glide in the logs, 0 failures, 0 waits. PCG iterations a Newton step on the factor: 2.75 / 2.65 on-factor
  steps in flight (2.77 / 2.66 over all flight steps), 41.5 / 40.8 after the landing, E4 57.1. Shell ms a step in flight 27.2 / 26.7;
  after the landing 722 / 807 against phase 1's 390 / 466; E4 1,724 against 465. F4's arithmetic: 315 / 24 = 13.1. **Ruling 6's fix:**
  `t12_tables.md` against `t12_tables_queue.md` differ only on the five `factor` rows, and the log's 133 diagnostic jobs match the
  corrected table's "0 of 133". The queue's 595 was the age-return miscount. See Minor 2 for the swap column.
- **(g) Oracle.** `oracle_distribution.json`: 4 / 4 / 2 (this tree), 5 / 4 / 1 (83a5db6), 2 / 7 / 1 (phase 1); frame 0 identical 10 / 10
  each.
- **(h) §3.5.** `v4_report.md`: k0 blow-ups at steps 7 / 16 / 79 (105, 75.3, 65 m/s), none from σ 100, factors 1.118 / 1.120 / 1.118 / 1.088 /
  1.129 / 1.126; k8 falls 0.1727 / 0.3660 / 0.5059 / 0.6453 / 0.8421 / 0.9462; `tol` sweeps 1.454 / 1.342 / 1.181 / 1.078 / 1.028 with capped 0.
  `v4split.txt`: dx 1.027-1.137, dv 0.976-1.307, PASS. V6(a) every 5 ms from `sheet.csv`: 0.5464-0.5625 to 0.345 s, then 0.5378 / 0.5305 /
  0.5342, peak 0.5654 at 0.3188 s, identical in both runs. V6(b): 7,987 of 8,225 from 0.1 s, 8,213 of 8,771 whole. V6(c): the 1 % rule gives
  the onset at ledger row 1,683 (0.081666 s; the doc's 1,682 / 0.081715 is the one-row convention of its definition); the fatal line is
  step 2,182, h = 6.8e-18 s. V5's 2.5 card flutters (-12.6 to +10.0, net +17.4), so the FAIL on its letter is right.
- **(i) Bytes.** `uncoupled.txt` 485 of 485, `demos.txt` 7,006 of 7,006, `v4_legacy_compare.txt` IDENTICAL, `v4_legacy_air_ledger.txt` EQUAL.
- **(j) Timed runs.** All five idle and idle under the final rules, except E4 whole: shared by the in-run window check (whole run, from
  step 10,000), as phase 1's. The three cost windows are idle.
- **(k) Night.** Four stops and five waits match the log. Binary hashes in `binaries_start.txt` equal `p2/t11merge/binaries.txt`. See
  Minor 2 on the runs' head.
- **Tool.** `uv run --frozen --project tool/plane python -m pytest tool/plane/test_aero_s7.py -q`: **76 passed in 6.24s**.
  `t12_tables.py` rerun into my scratch (capped, a15, gates2, limits, factor, oracle) is identical to the committed `t12_tables.md`.

## The document

§3.4 and §3.6 agree with the recomputation row by row, and "PASS / FAIL / finding" are used as the spec and plan define them. §2.4's form
is kept. The opening paragraph's protocol lines are true. Minors 2-4 are the only disagreements.

## The rulings

The report's twelve rulings are sound. 1-5 and 12 are process, with no cost if wrong. Ruling 6 is a verified bug fix. Ruling 7 (E4 whole
quoted, times information): arithmetic is not moved by sharing, and 1,167 polls found no other process. Ruling 8 (V5 FAIL reported, runs
not started) was right at the time. Ruling 9 (the plateau read every 5 ms) is the finest honest reading, and a per-step reading is worse,
as the report says. Ruling 10 keeps comparability with §2.4 (c). Ruling 11 (Task 9's glide as a third sample, information only) is fine.
The controller's A-E are not judged. Minors M1-M4 are rightly folded to Task 13 (tool, document and cost-table matters; none belongs to a code
task).

## What I ran

CPU only: the tool's pytest (76 passed); `t12_tables.py` parts into scratch; my scripts `capped.py`, `c2.py`, `gates.py`, `a15.py`,
`fac.py`, `nw.py`, `v6.py`, `v6bc.py`, `runs.py`, `tz.py`; reads, greps and `git diff`. No GPU work, no process touched, no commit, no
permission refused.

C/I/M = 0/0/4
