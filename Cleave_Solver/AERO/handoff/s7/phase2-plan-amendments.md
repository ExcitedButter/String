# S7 phase 2: the pre-flight review's amendments applied to the plan

Editor (opus). Read only, then edits to `doc/aero-s7-phase2-plan.md` alone (working tree, **not committed, not staged**). No build, no GPU.
**Inputs:** the plan at `f4250b2` (5,154 lines, amendments 1 and 2 applied by the assembler); `handoff/s7/phase2-plan-review.md`;
the controller's rulings in `handoff/s7/phase2-ledger.md` (the entry "The pre-flight review of the plan", rulings (3)–(12) and "the
twelve Minors as the review writes them"); the spec `doc/aero-s7-performance-spec.md` for every spec line an edit quotes. After the edits
the plan has 5,367 lines (`git diff --stat`: +440 / −234 before the last rewraps); its code fences balance and no task header sits inside
a fence (checked with awk). Plan lines below are after the edits (`plan:N`).

## The amendments

| # | sev. | status | where (plan, after the edits) |
| --- | --- | --- | --- |
| 1 | C | applied (by the assembler: the sections' order); its ruling text reworded here | the order ruling plan:139-145; P-RB17 plan:159-160, :629-632; the note under Annex B's §4 table plan:716-718 |
| 2 | I | applied (by the assembler: Task 0's section whole, the fences closed); **its keys-table half was not in the re-assembled plan — applied here** (with 16) | Task 0 Step 5's keys table plan:1237-1238 (`probe_stream` added; `shell_preconditioner` "Task 7 / decided by Task 8") |
| 3 | I | applied as ruled (ledger (3): E4's window decides, the glide whole beside, the factor's paired ratio deciding) | preamble plan:21-25, :29-32; P2-RC11 note plan:129-133; P-RB18 note plan:161-162; A-Q1 note plan:199-201; P2-RA14 (Annex A) plan:335-344; P-RB18 (Annex B) plan:633-636; P2-RC11 (Annex C) plan:830-836; Task 0 Step 5 (f) plan:1212-1224; Task 1 Step 9 plan:1514-1516; Task 2 Step 12 plan:2082; Task 3 Step 10 plan:2946-2947; Task 8 denominators plan:3821-3823; Task 12 `gates2` plan:5064-5068, Step 8 plan:5115-5119, Step 9 plan:5123 |
| 4 | I | applied as ruled (ledger (4): the chain 1 → ref, 2 → t1, 10 → t2, 5 → t10, 5b → t5, 3 → t5b, 4 → t3, factor tasks → t4, 11 → the last measured; s7 V4 against the previous task's run; legacy against `p2/ref/v4_55_k8_legacy`; one name `glide3_40f`) | the rule in the Global Constraints plan:77-82 (V4) and :90-102 (`--before`, counting runs, ctest "+ k"); Annex B §0 plan:504, :508-512; Task 1 plan:1349-1351, :1476-1481; Task 2 plan:2055-2059; Task 10 plan:2276-2286; Task 5 plan:2454-2462; Task 5b plan:2541-2557; Task 3 plan:2891-2894, :2940-2945; Task 4 plan:3080-3083, :3125-3131; Task 6 plan:3482-3485; Task 7 plan:3764-3766; Task 8 plan:3903-3914; Task 9 plan:4009-4011; Task 10b plan:4441; Task 11 plan:4507-4511, :4874, :4884, :4891-4892 |
| 5 | I | applied as ruled (ledger (5–6)) | Task 3 Step 9: the step policy on the V4 lines plan:2910-2911 and the run on Task 2's decision build plan:2903; set C gains capped ≤ the 10⁻⁶ run's on every scene and §3.5's V4 `tol` row (≤ 1.606 / 1.235 / 1.063 mean sweeps, capped ≤ 2 / 0 / 3) plan:2930-2933 |
| 6 | I | applied as ruled (ledger (5–6)) | P2-RC9 clause (v) plan:814-818; `matrix_decision` plan:1977-1982; `cmd_matrix` plan:1985-1986; the pytest's new case plan:1959-1964; Step 11's §3.1.1 plan:2052-2056 |
| 7 | I | applied as ruled (ledger (7): the screen on the same binary) | Task 4 Step 1 case (e) (`CgSolvePeriod` per variant) plan:3062-3064; Step 5 plan:3078-3083; Step 6 the screen, the (1, V, 10) rerun `p2/t4/e4_40f_1V10`, `--repeats 2 --guard` plan:3084-3131 |
| 8 | I | applied as ruled, with three additions flagged below | Task 14 Files plan:5261-5262; **Step 2b** (new, named 2b to keep the numbering) plan:5316-5334; commit plan:5353-5357 |
| 9 | I | applied as ruled (ledger (9): δ_cold's perturbed start on the same solve) | P2-RA2 plan:264-275; Task 1 `ColdVariant::PlainZero` plan:1309-1312, five solves plan:1322-1324, the CSV's `d_cold_path` plan:1336-1340, test (b) plan:1361-1364, Step 4 plan:1410-1413, Step 5 plan:1450-1451, :1454, Step 6 plan:1461-1463 |
| 10 | I | applied as ruled (ledger (10): "replaced as the review writes") | P-RB8 plan:576-582 (per wall on steps whose wall lists match, and per-step \|ΔJ_norm\|/J_norm, decide; the net impulse reported, not a criterion; the two-10⁻⁶-run floor kept); Task 3 Step 9: E4 runs at `AERO_ROBIN_CALIBRATE=2` plan:2908-2914, `robin-calib`'s measure plan:2922-2925, C plan:2933 |
| 11 | I | applied as ruled (ledger (11)) | P2-RA14 note plan:190-194; P2-RA14 (Annex A) plan:335-344; Task 7's crosscheck contract (order alternated) plan:3611-3615; Task 8 Step 1 (timed under the protocol, `--repeats 2 --guard`) plan:3825-3832, the third / cold / sweep-0 runs plan:3841-3843 |
| 12 | I | applied as ruled (ledger (12)) | Task 3 Files plan:2608-2609; the rule and `test_invariants_read_the_robin_tolerance` at the end of Step 7 plan:2868-2876; Step 8's expectation plan:2891-2892; the cross-area note plan:177-178 |
| 13 | M | applied | P-RB3 note plan:148-153; P-RB3 (Annex B) plan:539-548 |
| 14 | M | applied | P2-RC2 note plan:122-125; P2-RC2 (Annex C) plan:757-759 |
| 15 | M | applied | P2-RA8 note plan:184-189; P2-RA8 (Annex A) plan:300-309; Task 8 Step 4 plan:3866-3868 and its table row plan:3881 |
| 16 | M | applied | the stray H1 "area A added when its draft lands" deleted (was plan:107); the withdrawn "anchor" note deleted (was plan:149-151) and P2-RA1's back-reference to it trimmed plan:181-182; `shell_preconditioner` note reverted to P2-RA15 / Task 7 plan:175-176; `probe_stream` in the Global Constraints' key list plan:71-72 and Task 0's keys table plan:1237; "(§0)" / "(§4)" in Tasks 3, 5, 10 now "Annex B §0's form" or the explicit `--before` (plan:2280, :2456, :2893, :2942) |
| 17 | M | applied | see "Anchors corrected" |
| 18 | M | applied | Task 6 test (d): 0.5 s cap, `cudaStreamQuery(0)` flush plan:3346-3349; Step 8's demos check plan:3478, expectation plan:3482-3484 |
| 19 | M | applied | P-RB12 plan:598-606; Task 5 test (g) asserts `max_diff / max_ma <= 1e-4` plan:2352, its line plan:2362, Step 6's expectation plan:2454-2455 |
| 20 | M | applied (extended to Task 9, flagged) | Task 5b Step 7 plan:2555-2557; Task 8 Step 6 (the pair repeated, `probe_stream` kept or flipped) plan:3910-3914, its commit message plan:3929; Task 9 Step 4 plan:4011; Task 0's keys table plan:1237 |
| 21 | M | applied | decision commits spelled: Task 4 plan:3143-3149, Task 5b plan:2569-2574, 9b plan:4032-4039; Task 3's report path `p2-task-3-report.md` plan:2610, :2971; Tasks 1 and 2 each scene's own counting run plan:1506-1511, :2070-2075; `--guard` on Task 2 Step 12 plan:2070 and Task 12's `cost_args` plan:4979-4981; `probe_stream=false` in P2-RC16's pairs plan:870-871 |
| 22 | M | applied | the bounds unrounded wherever a gate is stated (E4 3.539 / 13.91 / 3.000; the glide whole 3.318 / 14.574 / 3.410): the places of amendment 3 |
| 23 | M | applied | Task 14 Step 4: the Cirrus tasks 3, 4, 5b, 10b; Tasks 5 and 10 change no Cirrus file plan:5347-5351 |
| 24 | M | applied | the "Order" paragraph after the task table plan:1016-1021 (the one overlap; rebase on the decision commit; Task 3's calibration after Task 2's decision commit), and Task 3 Step 9 plan:2902-2903 |

**Counts:** 24 applied (1 and 2 by the assembler, each completed here as noted), 0 not applied.

## The rulings reworded (the review's §1 AMEND / REVERT)

- **The controller's decisions:** P2-RC2 note; P2-RC11 note; the order; P-RB3; P-RB13 (a §9.3 amendment; the key in both tables); P-RB17
  (reverted → its chain adopted inside area C's frame); P-RB18; the cross-area "anchor" note (deleted); the cross-area
  `shell_preconditioner` note (**REVERT** to P2-RA15 / Task 7); P2-RA8; A-Q1; A-Q2 (no wording change needed: its "recorded for Task 14's
  amendment pointer" now has the pointer, Step 2b (3)). Also P2-RA14's note (§1.1 says KEEP "under §4.1, the order alternated (11)").
- **Area A:** P2-RA2, P2-RA8, P2-RA14.
- **Area B:** P-RB2 (the spec's stale `GMGSolver.cu:542` kept as the quote, today's `:581-582` beside), P-RB3, P-RB6 (the departure from
  §7.3(i)'s sampler recorded), P-RB8, P-RB12, P-RB13, P-RB17, P-RB18.
- **Area C:** P2-RC2, P2-RC9, P2-RC11.

25 amended + 1 reverted, as the review counts.

## Anchors corrected (amendment 17; each read in the tree)

| plan (after) | was | now |
| --- | --- | --- |
| :231 | `bending_spmv_view.cuh:66-100` | `:17-24` |
| :3170 | `bending_spmv_view.cuh:66-76` | `:17-24` |
| :233 | `wall_spmv_view.cuh:110-136` | `:20-26` |
| :3171 | `wall_spmv_view.cuh:110-120` | `:20-26` |
| :1559 | "`aero_couple` globs `src/**/*.cu`, `src/CMakeLists.txt:39`" | "globs `src/couple`'s `*.cu`, `src/couple/CMakeLists.txt:6`" |
| :533-534 | P-RB2's `GMGSolver.cu:542` | kept as the spec's quote, "at `GMGSolver.cu:581-582` in today's tree" beside |
| :643 | `aero_simulator.h:137-140` | `aero_simulator.h:136` |
| :822 | P2-RC10's "(line 1248)" | "(line 1247)" |

## Placed by the editor — the review gives the change, not its exact place (please check)

1. **Amendment 4, the V4 directories:** the review asks "each task names the V4 directory it makes" without names. Placed: Task 2 makes
   `p2/t2/v4_55_k8_s7` on its decision build (Step 11); Tasks 3 and 4, whose plain name is taken before the decision, make
   `p2/t<N>/v4_55_k8_s7_adopted` (Task 3 Step 10; Task 4 Step 6 on an adoption); Task 5b's `p2/t5b/v4_55_k8_s7`; Task 8 (on a pass) and
   Task 9 (on a (b2) pass) `p2/t8|t9/v4_55_k8_s7`. **Added:** when Task 6's probe finds `SpSV` not bitwise run to run, the later s7 byte
   checks run with `shell_preconditioner=block_jacobi` against Task 7's run (Task 8 Step 6, Task 11 Step 0) — else Task 11's check would
   fail spuriously, the defect amendment 4 is about.
2. **Amendment 4, Task 1:** its Step 0 `_before` runs kept and now checked against Task 0's references; Step 7's legacy check moved to
   `p2/ref/v4_55_k8_legacy` (ledger (4)).
3. **Amendment 4, Task 4 without an adoption:** the factor tasks' E4 "before" is `p2/t4/e4_40f_1V10` (Task 4's own rerun of the shipped
   setting), the glide and teaser Task 3's (Global Constraints plan:97-98). The review's table says "the newest of `p2/t4` / `p2/t3`".
4. **Amendment 7, the screen:** the review names `CgSolvePeriod` and a 2-frame E4 run but not where the period is taken: placed as
   `test_air_multigrid` case (e) (printed, not asserted); the screened cost's formula (iterations × the period + the solves × (1, V,
   10)'s fixed cost a solve) is mine.
5. **Amendment 8:** the ledger's ruling (8) names five pointers (P-RB3, P2-RA8, P2-RC2, `probe_stream`, the ordering by solve time).
   Step 2b also carries **P-RB6's** sampler (§1's AMEND verdict: "record the departure (8)"), **P2-RA13's** WHILE node (inside the
   review's own §7.2 item of amendment 8, beside P2-RA8) and **B-Q1's** §3.4 row (conditional: only if the case occurred and the controller
   did not amend the row at the time). The form: one ruling R31 after R30 in R28's form, the version line to v0.7, a pointer paragraph per
   amended section. Trim (6), (7) or P2-RA13 if the five were meant exactly.
6. **Amendment 10:** the E4 calibration runs now need `AERO_ROBIN_CALIBRATE=2` (the per-wall J_c comes from `robin_calibration_jc.bin`):
   about 130 MB a 40-frame E4 run (≈ 3,500 walls × 1,560 steps × 24 B), six runs. The cold-start row stays at mode 1.
7. **Amendment 12:** the rule and its pytest sit at the end of Task 3 Step 7 (no new checkbox step); its pytest's three cases are mine.
8. **Amendment 20:** extended to Task 9's (b2) adoption ("Task 8 (or Task 9)"), since that path also changes sweep 0's shell solve.
9. **Amendment 21, the counting runs:** each scene's own counting run (`p2/t<N>/<scene>_2f_counts`, as Task 0 made `p2/ref/*_2f_counts`),
   in the Global Constraints' form and in Tasks 1 and 2 — rather than dropping `--counts` from the glide's and the teaser's rows.
10. **Amendment 24:** stated once, in the "Order" paragraph after the task table; Annex C's "Sharing the GPU" (plan:965-970) left as the
    drafter's text.

## Not applied — outside the amendments' list (the review's other findings)

- §6 items 1, 5, 6 (tests to strengthen): Task 1 (b)/(d) with the warm start not taking effect; Task 5b (h)'s race-certain case; a warm
  device-commit case — in the adopted order Task 3, not Task 10, makes `commit_device` warm (Task 3's test (a) covers warm-from-zero only).
- §7 risks 2, 3, 4, 6, 7, 8 (their pins); 1 and 5 are covered by amendments 5–7.
- §8: the README row's "P2-R…" (plan:5289) left as it is.
- Noticed, not changed: Task 0 Step 5's "3.1.5 the probe's stream, Task 5" (plan:1241; the stream is Task 5b's); Annex C's C.5 question 2
  (plan:979-980: 3.535 / 14.58 / 3.408) and Annex A's A.5 question 1 (3.53 / 3.32) — the drafters' questions, not flagged by the review;
  Annex A's A.4 and Annex C's C.4 "proposed order" texts (labelled proposals; only Annex B's §4 table, which Task 3 cited, got a
  superseded note).

## Conflicts with the spec

None resolved against the review. Two readings to note: (a) P-RB3, P2-RA8, P2-RC2 and P-RB6 depart from the spec's text (the review says
so); the controller's ruling (8) keeps them as amendments of the spec, so they stay, with Task 14's R31 — the plan's "the spec wins" rule
yields to that ruling, not to the review alone. (b) Amendment 7's screen times only the variants within 10 % of the best, while
§7.3(iii) says each variant is "measured on the same window": the review keeps B-Q5 (spec:1207-1210) and the screened-out rows carry
their screen's numbers; applied as the controller adopted it.
