# Final whole-branch review of S7 phase 2 - reader notes: tests, tools, documents

Range s7-phase1..c4fbf74 on s7-perf (main checkout at daceec4, documents only). Read: the brief and env.md; the whole diff of tool/aero_s7.py
(selected hunks in full: invariants, split, rejudge, canary, report, items, matrix, probe-overlap, the head of robin-calib) and tool/aero_v7.py;
test/ by grep for #undef NDEBUG, assertion counts, paths, output directories, plus test_air_nfm_trace.cu, test_lbvh_device_box.cu and the
assertions of test_air_multigrid.cu; the test/CMakeLists.txt diff; the spec diff (R31 and the pointers); the README phase-2 paragraph; MIGRATION's
table; the IMPORT.md and src/air/README.md diffs; section 3 of the measurements at the quoted numbers (not all of 3.0-3.7 line by line).
app/: `git diff --stat s7-phase1..c4fbf74 -- app` is empty (nothing changed, confirmed).
The one pytest run (tool/plane, from D:\Github\aero_solver): `6 failed, 591 passed, 32 skipped, 2 warnings in 504.45s (0:08:24)`; the six are
exactly the ruled asset-regeneration ones (test_bake_hand x3, test_dryer, test_relax_plane, test_throw_glide s4 schedule). Nothing else failed.
No permission was refused.

## Findings
No Critical, no Important.

Minor
1. MIGRATION.md (phase-2 table, row 14): "merge pending" stands in the tree that c4fbf74 merged. Stale by construction; fix: one line when the
   tag is placed.
2. doc/aero-s7-performance-spec.md: the pointer before the section 9.3 table says the table "is the owner's to amend ... the legacy column is
   unchanged", and R31 (13) says the owner amends the `mg` row, yet the `mg_level_iters/mg_cycle` row is amended in place (2026-10-27, Task 4), as are
   the 7.2 ordering sentence and the 3.4 / 7.3 row (R31 (3), (7), labelled). The in-place amendments are dated and ruled; the pointer text should say
   which rows were amended in place and which are left to the owner.
3. R31 items (1), (4), (6) carry no ledger date (task and plan ruling only); the brief asks each item to name one. The other items do.
4. README.md phase-2 paragraph and MIGRATION row 12: "ctest 92 of 92" without the two skipped tests (test_air_nfm_trace, test_air_open_sides);
   measurements 3.4 (d) discloses them (p2/gate/ctest_all.log: 100 % passed, 2 skipped). Say "92 of 92, 2 skipped".
5. README.md "ratios 3.495 and 3.477" in the fidelity bullet is check_glide's glide ratio and sits near the cost factors 3.48x over B1: unlabelled,
   easy to misread. Label it.
6. tool/aero_s7.py check_invariants: ok may now be "finding" (a third value); cmd_invariants handles it (`is False`), but any future `all(r["ok"])`
   reader would treat it as a pass. The only consumer today is cmd_invariants: no defect, a note.
7. The brief names aero_v6.py's `report`; tool/aero_v6.py is unchanged in the range (the tool files changed: aero_s7.py, aero_v7.py,
   aero_ledger_compare.py, plane/nfm_trace_report.py and two test files). Nothing to judge there.

## What the tool does, as ruled
- split_phase_root / split_tag / split_run: p1/ tags as before, p<n>/ (n != 1) tags kept as the root (tested, test_aero_s7.py:441-443).
- canary: launch one-sided before and after (v7.canary_in_band, one_sided, fast notes); PCG and air symmetric; canary_within, rejudge and run_one
  use the same helper; verdict_note joins the fast note and the window-check fallback note. Consistent.
- invariants: flight reading from check_glide.json (t_from, end_t_run), empty flight -> False ("the gate does not pass what it cannot read"),
  capped steps after touchdown recorded (ok None), the Robin tolerance rule per step, A15 floor 1e-4 x mean n_particles, "finding" not counted in
  the exit code. As the ledger rulings in the docstrings say.
- report --baseline-of RUN=BASE malformed -> exit 2 with a message (not silent); --phase2 prints the counts table without the change column.
- matrix --oracle-failed malformed raises (not silent). probe-overlap refuses different binaries and wrong probe_stream roles (exit 2).
- No changed default of an existing option found; no dead code found in the hunks read.

## Tests under test/
- Every changed or new test file has `#undef NDEBUG` except test_scene_config.cpp, which uses its own CHECK macro and failure counter (not assert),
  so it is fine. Assertion counts range from 4 (test_air_nfm_trace) to 147 (test_aero_run_options).
- test_air_nfm_trace returns 77 in the default build, its header says so, CMake registers SKIP_RETURN_CODE 77 for test_air_*; the trace build
  asserts per-step equality and the histogram sum (not vacuous there). test_shell_factor_pcg joins the 77 list with its reason in the comment.
- Output: new tests write under CS_TEST_OUTPUT_DIR (kOut, air_test::OutputDir, getenv CS_TEST_OUTPUT_DIR); no hard-coded drive path found in the
  tests' diff.
- test_lbvh_device_box (6 asserts) and test_air_multigrid read: assertions on bit equality and formulas, they can fail.
- Not read assertion by assertion: the larger shell/spsv/supernodal/robin tests (counted only).

## Claims checked (hold unless stated)
1. Glide 18.74 = mean of 18.400 and 19.077 (output/s7/p2/cost/t13_numbers.md); 2.339x / 3.480x; 144.14 ms x 7800 / 60000 = 18.74: holds.
2. Item gates 4.0519 / 6.0047 / 3.1683 and bounds 3.539 / 13.91 / 3.000: the same in measurements 3791-3793, README 234-236, MIGRATION 261, spec R31 (18):
   hold. cost/e4_40f ledger mean sweeps 4.0519 (recomputed by awk): holds.
3. References: E4 320.62, glide 240.47, teaser 332.36 ms a step and K 4.7192 / 3.3840 / 3.8150 from the ledgers equal measurements 1678-1679 and MIGRATION
   row 0 (41.68 = 320.6 x 0.13): hold.
4. ctest 92 of 92 (p2/gate/ctest_all.log: 100 % passed, 2 skipped), heavy test passed, demos 7006 of 7006 identical: hold (see Minor 4).
5. Touchdowns 2.320 / 2.310 vs B1 2.370 (margins +10 / 0 ms) in measurements 3448, MIGRATION, README: hold. The 2.330 at measurements 1195 is
   phase 1's own table (2.4): consistent.
6. R31 (17), (19) against 3.2 / 3.5: agree with the README and MIGRATION. "68 % of the range" 13.0-21.5: (18.74-13)/8.5 = 67.5 %: holds.
7. MIGRATION table order and merge hashes against `git log --merges`: all 17 merges present with the stated hashes (Task 0 is a direct commit 464dab9).
8. pytest 587 passed in 3.4 against 591 now: Tasks 13-14 added tests after the gate's run; no contradiction.

## The spot checks (ten numbers)
1. 18.400 / 19.077 / mean 18.7386: output/s7/p2/cost/t13_numbers.md (p2/gate/glide3_s7_1, _2 run.json both idle, pinned 0xffff).
2. 144.14 ms total_ms: same file.
3. 3.8448 K, 5.2599 Poisson, 3.5410 Newton (glide whole): same file.
4. 43.8247 phase 1 mean and 65.206 B1: same file.
5. 320.62 ms E4 reference: p2/ref/e4_40f/ledger.csv (awk), run.json idle.
6. 240.47 ms glide reference: p2/ref/glide3_40f/ledger.csv.
7. 332.36 ms teaser reference: p2/ref/teaser_40f/ledger.csv.
8. 4.7192 K reference: p2/ref/e4_40f/ledger.csv; 4.0519 K E4 cost window: p2/cost/e4_40f/ledger.csv.
9. launch idle 8.1 us (output/s7/canary_idle.json) and 7.7 kept at p2/ref/canary_idle_before_phase2.json: as the ledger and spec state.
10. p2/gate/launch_e4 run.json verdict shared with the fast-mode verdict_note, quoted as shared in measurements 3711: holds. ctest_all.log and
    demos.txt counts (92, 7006): hold.

## What I did not read
The plan (doc/aero-s7-phase2-plan.md) beyond headings; the handoff reports and reviews by existence only (all of tasks 0-14 incl. 5b, 10b present; Task 0 has
no review, the ledger rules it a documents-and-tool task checked by the controller; re-checks exist for 12, 13, 14): their contents against the ledger were not
compared line by line; measurements 3.0-3.7 only at the quoted numbers; the math / S2 / S3 spec pointers; robin-calib and mg-table decision code beyond the
first hunks; the C++ tests' assertions beyond counts and samples.

C/I/M = 0/0/7
