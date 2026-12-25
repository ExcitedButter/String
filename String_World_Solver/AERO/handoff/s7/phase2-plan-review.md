# S7 phase 2 — the plan's pre-flight review

Reviewer: the pre-flight reviewer (read only; no build, no GPU process), 2026-10-26. **Inputs:** `doc/aero-s7-phase2-plan.md` at `f4afb49`
(5,155 lines; its anchors are stated at `ba5c044`, and `git diff ba5c044..HEAD` touches only the plan and the ledger, so every source anchor
was read at HEAD); the spec `doc/aero-s7-performance-spec.md` v0.6 with its amendments (cited `spec:<line>`); the hand-off
`doc/aero-s7-measurements.md` §2.7 (`M:<line>`); `handoff/s7/phase2-ledger.md`; the tree; and the reference ledgers
`output/s7/p2/ref/*/ledger.csv` and `output/s7/p1/gate/glide3_s7_{1,2}/ledger.csv` (read for the denominators). Plan lines are cited `plan:<line>`.
**Method:** every ruling read against the spec sentence it names; 367 file:line citations printed from the tree and compared with the
plan's words; the gates recomputed from the ledgers; each section's Consumes/Files checked against the adopted order; the markdown's
fences parsed.

## Verdict

**Plan: ready after the amendments below** — amendment 1 (Critical) and amendments 2–4 before any task starts (the order, Task 0's section,
the gates' one reading, the "before" and reference chain); amendments 5–12 before the task they name; the Minor ones at the controller's
convenience. Nothing needs redrafting from scratch: the shell's chain (Tasks 1, 6–9, 11) and the consensus's (Tasks 0, 2, 12–14) are sound
and well anchored; the defects are the assembly's (the air area's sections were written for area B's order, which the controller reverted
without re-sequencing them) and a handful of rules that do not yet carry the spec's whole text.

## The amendments

Severity: **C** critical (the plan cannot be executed as written, or a decision would be taken wrongly), **I** important (a check fails
spuriously, a gate is misread, or a spec requirement is not met), **M** minor.

1. **(C) The adopted order breaks the air area's chain** (plan:120-124 the order; Task 3 plan:2047-2049, :2206, :2244-2246; Task 4
   plan:2425-2427; Task 5 plan:2619-2624, :2686-2691; Task 10 plan:3811, :3840-3844; Annex B's order table plan:650-658). The order runs
   3 → 4 → 5 → 5b → … → 10, but the air sections were drafted for P-RB17's 10 → 5 → 5b → 3 → 4: Task 3 *consumes* "this phase's Task 10
   (`commit_device`'s device path), Task 5 (`mProbeTol`), Task 5b (`solvePcgGraphAsync`'s launch stream)" and launches its scalar on
   "Task 5b's stream"; Task 4's `SolveWallsClosed(…, double tol, int level_iters, int cycle, int coarsest_iters)` contract already carries
   Task 5's `tol`; Task 5 (sonnet, code given in full) edits `robin.h:164`/`:224` and `robin.cu:804`/`:812`/`:1135`/`:1137`/`:1146` in their
   pre-Task-4 form, which Task 4 will have changed; Task 10's device commit calls `projectSolveAsync(grid, blocks, components, 1e-6)` cold,
   so once it lands every pocket-free s7 commit drops Task 3's warm start (P-RB7; spec:1170-1172 "for the commit the last Robin solve's x").
   **Change:** adopt **0 → 1 → 2 → 10 → 5 → 5b → 3 → 4 → 6 → 7 → 8 → 9 → 10b → 11 → 12 → 13 → 14** — area B's dependency chain inside area
   C's frame: α is still decided before the Robin calibration, the cycle variants and the factor gate (P2-RC7's reason, plan:122-124, holds),
   and Task 10's window is still latency-only (it is compared with Task 2's window, the one before it). The alternative — keep plan:120 and
   rewrite Tasks 3, 4, 5 and 10 (Task 3 without Task 10/5/5b, Task 4's signature without `tol`, Task 5's code on Task 4's signatures,
   Task 10 carrying `mCommitWarm && robin.x_is_robin` with a warm case in `test_air_commit_device`) — costs four section rewrites. Either
   way amendment 4's references follow.
2. **(I) Task 0's section is broken by the assembly** (plan:935-990 against plan:1194-1199). Step 5's text, the gates' two-reading table,
   the keys table, Step 6 (the commit) and the Report sit in Annex C under "#### 3 Phase 2 / #### 3.0" (the assembler split at the
   `## 3` / `### 3.0` headings inside Step 5's markdown block); the fence opened at plan:1196 closes only at plan:1269, so Task 1's heading,
   Files and Interfaces render as code, and plan:979 and plan:1222 are info-string fences inside open blocks. **Change:** move plan:935-990
   back after plan:1195 and close the block; in its keys table (plan:959-968) set `shell_preconditioner` "added by Task 7; decided by
   Task 8" (not "Tasks 6–9 … Task 9's gate") and add `probe_stream` (Task 5b; s7 false until its measurement, legacy false).
3. **(I) One reading of the gates** (preamble plan:21-23 and :26-27; controller plan:113-114 against plan:173-174; P-RB18 plan:587-589;
   Annex C plan:775-782, :948-952; Task 3 plan:2360-2361; the ledger's opening entry). Two controller notes disagree — "the ledger's opening
   gates (3.32 / 14.6 / 3.41) are the glide whole's" against "E4's window is the spec's letter and decides the item's pass/miss line" — and
   three E4 denominators circulate (phase 1's 1f38d69 cost window, `p2/ref`, the examples). The preamble still states the factor gate as the
   absolute "≤ 0.67 × 5.11 = 3.42 ms", against P2-RA14 (the paired ratio decides). **Change:** the item lines are decided on E4's 40-frame
   window (spec:594 "measured on B2's scene unless named"; "phase 1's" = the final phase-1 tree, `p2/ref/e4_40f`): K 4.7192 → ≤ 3.539,
   Newton steps a solve 5.0000 → ≤ 3.000, Poisson iterations a Robin solve 23.185 → ≤ 13.91; the glide whole (the mean of
   `p1/gate/glide3_s7_{1,2}`) reported beside: 4.4243 → ≤ 3.318, 5.684 → ≤ 3.410, 24.29 → ≤ 14.574 (not 14.58, plan:779 and :951; not 14.6).
   Rewrite plan:21-23 and :26-27 accordingly (the factor: paired R ≤ 0.67 decides; 3.42 ms and 3.83 ms reported) and P-RB18 to read
   `p2/ref/e4_40f`. Neither reading holds the merge (spec:587-588, §4.6 (3)).
4. **(I) The "before" windows and the byte references are stale or placeholders** (Task 3 plan:2359 "the window before it (§4)" = Annex B's
   B-order table; Task 4 plan:2517-2518; Task 5 plan:2686-2691 `--before p2/t10/e4_40f` and V4 against `p1/final/v4_55_k8_s7`; Task 5b
   plan:2771, :2780; Task 6 plan:3126, Task 8 plan:3537, Task 11 plan:4324-4325, :4688 `p2/t<prev>`; Task 10 plan:3842-3844 "against phase 1's
   final runs", "`--before` phase 2's Task 0 E4 window", plan:3840 "81 of 81"; the glide window named `glide_40f` in Tasks 3, 4, 5b and 10b,
   `glide3_40f` elsewhere). After Task 1 the s7 V4 bits differ from `p1/final` by design (plan:1408-1409), so every later "identical to phase
   1's final s7 run" fails spuriously. **Change:** one preamble rule — `--before` is the newest existing `p2/t<N>/<scene>_40f` in plan order;
   the s7 V4 reference is the previous task's `p2/t<N>/v4_55_k8_s7` (or Task 2 Step 7's p1-keys form against `p1/final`); the legacy reference
   stays `p2/ref/v4_55_k8_legacy`; one name `glide3_40f`; ctest counts as "the previous count + k". Each task names the V4 directory it makes.
5. **(I) Task 3's calibration misses the controller's step-policy ruling and §3.5's bound** (plan:2329-2334; controller plan:110-112;
   Task 3's set C plan:2349-2353). The V4 commands carry no `--set acceleration.step_policy=legacy`. And C admits mean sweeps up to the 10⁻⁶
   run's + 0.05 (spec:1202-1203), while Task 12 gates V4 `tol`'s mean sweeps at ≤ S3M's + 0.02 and capped ≤ S3M's (spec:451) — a tolerance
   adopted inside +0.05 can fail the phase gate. **Change:** add the step policy to the three V4 lines; add to C, for V4 at σ_s 10, 55, 300:
   mean sweeps ≤ S3M's + 0.02 (1.586, 1.215, 1.043) and capped ≤ S3M's (2, 0, 3); and on every scene capped ≤ the 10⁻⁶ run's.
6. **(I) Task 2's adoption rule omits V4's sweeps** (P2-RC9 plan:756-766; `matrix_decision` plan:1898-1902). R12 falls back "if V4 or E4
   show more sweeps or caps" (spec:1670-1671); the rule bounds V4's caps and E4's sweeps, not V4's sweeps, and §3.5 gates V4 `tol` at
   ≤ S3M's + 0.02 (spec:451) at the very step the matrix runs. **Change:** admissibility (v): at each V4 σ_s the cell's mean sweeps
   ≤ (1.0, 0)'s + max(3 δ_K, 0.015) and ≤ S3M's + 0.02; `test_matrix_reads_the_cells_and_decides` gains the case.
7. **(I) Task 4 does not apply the adopted W-cycle screen, and its reference is another binary's** (controller plan:144-146; Task 4 Step 6
   plan:2494-2518). All four variants run timed without the screen; the (1, V, 10) row is Task 3's `p2/t3/e4_40f` (Task 3's binary, another
   session) while the adoption threshold is 2 % (plan:2514-2515), inside the session-to-session spread the canary bands allow (10 / 5 / 10 %,
   M§1.9). **Change:** the screen first (`CgSolvePeriod` and a 2-frame untimed E4 run per variant; timed only within 10 % of the best); the
   (1, V, 10) window rerun on Task 4's binary in the same queue (`p2/t4/e4_40f_1V10`); `--repeats 2 --guard` on every timed run.
8. **(I) Task 14 lacks the S7-spec amendment pointers for the plan's own rulings** (Task 14 plan:5057-5152; the controller sends them there:
   P-RB3 plan:126-129, P2-RA8 plan:162-165, Q2 plan:175-177, P-RB13's key plan:130-132, B-Q1's §3.4 row plan:136-138; P2-RC2, amendment 14).
   The plan says "where this plan and the spec disagree, the spec wins" (plan:40-41); without the pointers the spec's text and the code part.
   **Change:** a Task 14 step writing one amendment paragraph each in `doc/aero-s7-performance-spec.md` (§7.3(ii) and R11: the guard's floor;
   §7.2: the swap at a fixed lag with the host's wait, and the factor PCG as a WHILE node of single iterations; §7.2: the ordering if Q2
   changes it; §9.3: `probe_stream`; §7.4: the drop rule as a restart; §7.3(i): sweep 0's start by `SampleLeaf`; §3.4's §7.3 row if B-Q1's
   case occurs), in R28's form (spec:1733-1746).
9. **(I) δ_cold's "perturbed zero" is not the same solve** (P2-RA2/P2-RA3 plan:237-248; Task 1 plan:1245-1247, :1340-1342). `PerturbedPcg`
   changes two things — the Newton step's path (host decisions, the plain loop instead of the device fused kernel) and the start — whereas
   §3.4's row asks for "the same cold solve … with the PCG started from a perturbed zero" (spec:432). The plain loop and the fused kernel alone
   differ by up to 19 iterations and 2.1e-2 in x at rel_tol 1e-4 (spec:426), so 3 δ_cold can be widened by the path, not the start.
   **Change:** add the plain loop started at zero (`debug_x0_rel` 0, the same path) and take d_cold_pcg = ‖x(plain, perturbed) − x(plain, 0)‖∞;
   report the path's own difference beside.
10. **(I) P-RB8's E4 measure cancels** (plan:536-540; Task 3 plan:2297-2300, :2341-2350). On E4 the deviation is the net impulse
    I = Σ_f J_c,f n_f against J_norm = Σ_f |J_c,f| ≥ |I|; per-wall errors of either sign cancel in I, so "< 1 % of J_norm" (spec:1203) is
    weakly tested. **Change:** add the per-wall measure on E4's steps whose wall lists match the 10⁻⁶ run's (as on V4) and the per-step
    |ΔJ_norm| / J_norm; keep the two-1e-6-runs noise floor.
11. **(I) The factor gate is decided on an untimed run** (Task 8 Step 1 plan:3464-3470: `--untimed`). The decision is a timing claim, which
    the spec admits only under §4.1 (spec:1598-1599). **Change:** run the paired crosschecks under the protocol (the marker, a quiet desktop,
    the canary before and after; the wall clock still unused), and alternate the order of the two solves Newton step by Newton step —
    Task 15 measured a launch-order effect of +2.2 against +2.9 % (M:1494).
12. **(I) Task 3 does not carry the invariants rule the controller gave it** (plan:156; Annex C plan:849-851; Task 12 Step 1(b)
    plan:4772-4775 as the fallback; `tool/aero_s7.py:588-590` today: `poisson_resid_max ≤ 1e-6`). Every inexact run fails the tool until the
    rule changes. **Change:** put the rule and its pytest in Task 3; it must also read the per-solve not-converged warning (Task 3 makes
    `WarnNotConverged` read `robin_tol[k]`, plan:2242-2243), because a step's `poisson_resid_max ≤ max(robin_tol_max, 1e-6)` cannot see a
    regular sweep's solve above its own 10⁻⁵ when sweep 0's 10⁻⁴ is in the maximum (spec:406 "each Robin solve's ≤ its own tolerance").
13. **(M) P-RB3's reason is not the spec's text** (plan:501-509; controller plan:126-129). The spec's fallback, "otherwise the next sweep
    runs at that tolerance" (spec:1188-1189), sets the next tolerance to the bound itself, which meets the guard by construction, so "read
    literally the guard is unmeetable … capped" does not follow. Keep the floor; restate why (below 10⁻⁶ the guard would ask for solves
    tighter than today's commit-grade 10⁻⁶ and toward the float CG's attainable floor) and record it (amendment 8).
14. **(M) The controller's P2-RC2 note** (plan:110-111): "the spec's sentence is satisfied by either reading" — spec:1237-1238 compares
    ‖g^{k+1}‖∞ with ‖g^k‖∞ and takes T(z^k), the earlier iterate's plain output (reject and revert); the restart takes T of the iterate whose
    residual grew. Keep the restart (no wasted sweep; a contraction from any iterate); say it departs from §7.4's indices; record (8).
15. **(M) P2-RA8's wait** (plan:162-165, :269-276): spec:1120-1121 keeps the factorization "off the critical path — the solves go on with
    the previous factor … until the new one is uploaded"; a fixed lag with a host wait puts a late worker on it. Keep it (the determinism of
    the V4 byte checks); Task 8 Step 4 reports the waits' ms as a share of `total_ms`; the amendment records it (8).
16. **(M) Leftovers in the rulings**: delete the withdrawn "anchor" note (plan:149-151) and the stale H1 "area A added when its draft lands"
    (plan:107); the shell_preconditioner note (plan:154-155: Task 6, "block_jacobi" both defaults, Task 8 "sets the s7 default to auto") is
    reverted to P2-RA15 and Task 7 (s7 "auto" resolving through `kShellFactorAdopted`, spec:1558); add `probe_stream` to the Global
    Constraints' key list (plan:64-66); "(§0)" and "(§4)" inside Tasks 3, 5, 10 (plan:2317, :2359, :2686, :3842) mean Annex B's sections.
17. **(M) Wrong anchors** (§2): `bending_spmv_view.cuh:66-100` and `:66-76` → `:17-24`; `wall_spmv_view.cuh:110-136` and `:110-120` →
    `:20-26`; Task 2's "`aero_couple` globs `src/**/*.cu`, `src/CMakeLists.txt:39`" → `src/couple/CMakeLists.txt:6` (`*.cu` of `src/couple`);
    P-RB2's `GMGSolver.cu:542` → `:581-582`; P-RB20's `aero_simulator.h:137-140` → `:136`; P2-RC10's "line 1248" → spec:1247.
18. **(M) Task 6's checks**: it edits `src/fem/bending.cu` and `wall_term.*` (the demos' path) but runs no demos check (plan:3116-3126;
    Global Constraints plan:68-73; its own Review Focus plan:374); add `aero_s7.py demos --tag p2/t6`. Its test (d) spins "until a device
    flag is set or 2 s pass" (plan:2991-2993) — Windows' TDR default; cap at 0.2–0.5 s and flush the legacy launch (`cudaStreamQuery(0)`) so
    WDDM's batching cannot hold the setter back.
19. **(M) P-RB12 asserts sums only** (plan:556-561; Task 5 plan:2574-2594): §3.4 reads "m_a within 1e-4 relative" (spec:436); the well-posed
    per-wall measure max_f |Δm_a,f| / max_f m_a,f is computed (`worst_wall`) but only printed — assert it ≤ 1e-4 (or record the measured
    value and the controller's bound).
20. **(M) Task 5b's decision is taken before the factor path changes sweep 0's shell solve**, the solve the probe overlaps (spec:1253-1255).
    If Task 8 adopts the factor path, repeat Step 6's pair (two E4 windows) and keep or flip `probe_stream`'s default.
21. **(M) Commit and run details**: the decision commits of Task 4 (plan:2519), Task 5b (plan:2782) and Task 9b (plan:3648) are not
    spelled; Task 3's report path `task-3-p2-report.md` (plan:2384) breaks the `p2-task-N-report.md` form; Tasks 1 and 2 pass E4's counting
    run to the glide's and the teaser's `items` rows (plan:1434-1435, :1987); Task 2 Step 12 (plan:1983) and Task 12's `cost_args`
    (plan:4791-4793) omit `--guard`; P2-RC16's attribution pairs (plan:811-813) omit `probe_stream=false` (harmless under R0 by Task 5b's own
    bitwise check, but the list should be complete).
22. **(M) Write the bounds unrounded** (3.318 / 14.574 / 3.410 on the glide whole; 3.539 / 13.91 / 3.000 on E4): "≤ 3.32" and "≤ 14.6" let
    3.319 and 14.59 pass bounds they miss.
23. **(M) Task 14's IMPORT.md expectation** (plan:5139-5140) names Tasks 3, 4, 5 and 10; Tasks 5 and 10 change no Cirrus file (plan:2547,
    :3689); the Cirrus tasks are 3, 4, 5b and 10b.
24. **(M) Overlap of consecutive tasks** (plan:1015-1016; Annex C plan:907-912): Tasks 2, 3, 4 and 8 commit their decision
    (`acceleration.cpp`, `test_aero_run_options.cpp`, `tool/aero_s7.py`, the measurements) after their untimed runs — files the next task
    also edits. State that the next task's worktree may code during those runs but rebases on the decision commit before its own runs and
    review, and that Task 3's calibration waits for Task 2's decision commit (its α).

## 1. The rulings against the spec

### 1.1 The controller's decisions (plan:105-178)

| decision | verdict | the spec's text it reads | note |
| --- | --- | --- | --- |
| P2-RC2 note (restart; "either reading") plan:110-111 | AMEND | spec:1237-1238 | the indices say revert; keep the restart as an amendment (14) |
| P2-RC7 note (V4 calibration at the legacy step) plan:110-112 | KEEP | R19 spec:1696-1697; §3.5 spec:444-445 | not applied in Task 3 (amendment 5) |
| P2-RC11 note (gates = the glide whole's) plan:113-114 | AMEND | §4.6 spec:594, :597 | conflicts with A-Q1 (amendment 3) |
| P2-RC13 plan:115 | KEEP | §3.2 spec:390-392 | |
| P2-RC14 plan:116 | KEEP | §3.5 spec:460-461 | |
| P2-RC15/16 plan:117-118 | KEEP | §3.2 repeat rule spec:384-389 | |
| P2-RC17, P2-RC18 plan:119 | KEEP | §2.4 spec:243-249; M:1552-1574 | |
| the order plan:120-124 | AMEND | (the plan's own) | the air sections were not re-sequenced (amendment 1) |
| P-RB3 (the floor) plan:126-129 | AMEND | §7.3(ii) spec:1188-1189; R11 spec:1663-1664 | right decision, wrong reason (13) |
| P-RB13 (5b and its key) plan:130-132 | AMEND | §7.5 spec:1253-1255; §9.3 spec:1543-1560 | a §9.3 amendment to record; the key missing from two tables |
| P-RB16 plan:133 | KEEP | §3.4 A15 row spec:417 | |
| P-RB17 reverted plan:134 | AMEND | — | the revert left the air chain broken (amendment 1) |
| P-RB18 plan:135 | AMEND | spec:594 | denominator `p2/ref/e4_40f`, not 1f38d69's (amendment 3) |
| B-Q1 plan:136-138 | KEEP | §3.4 §7.3 row spec:434; the S3 row's precedent spec:426 | check that the 1e-7 run converged (§7 risk 4) |
| B-Q2 plan:139 | KEEP | §7.3(ii) spec:1193-1194 | |
| B-Q3 plan:140 | KEEP | §7.5 spec:1253-1255 | |
| B-Q5 (the screen) plan:141-143 | KEEP | §7.3(iii) spec:1207-1210 | not applied in Task 4 (amendment 7) |
| cross-area: the cold value "anchor" plan:149-151 | AMEND | §9.3 spec:1556 | withdrawn at plan:159-160; delete it (16) |
| cross-area: the paired denominator plan:152-153 | KEEP | §7.2's gate spec:1157-1158 | |
| cross-area: `shell_preconditioner` by Task 6, block_jacobi both plan:154-155 | REVERT | §9.3 spec:1558 (s7 "auto") | Task 7 and P2-RA15 have it right |
| cross-area: the invariants rule to Task 3 plan:156 | KEEP | §3.3 spec:406 | not in Task 3's section (amendment 12) |
| P2-RA1 "cold" plan:159-160 | KEEP | §9.3 spec:1556 | every `--set acceleration.sweep_start=` line reads `cold` (checked) |
| P2-RA4 plan:161 | KEEP | §7.2 spec:1139-1140 | |
| P2-RA8 plan:162-165 | AMEND | §7.2 spec:1120-1121, :1145-1146 | record the amendment; the wait sits on the critical path (15) |
| P2-RA14 plan:166-168 | KEEP | §7.2 spec:1157-1158 | under §4.1, the order alternated (11) |
| P2-RA19 plan:169-170 | KEEP | §7.1 spec:1092-1093 | |
| P2-RA20 plan:171-172 | KEEP | §6.0; M:1544-1547 | |
| A-Q1 plan:173-174 | AMEND | §4.6 spec:594 | one reading with P2-RC11 (amendment 3) |
| A-Q2 plan:175-177 | AMEND | §7.2 spec:1118-1119 ("the smaller fill") | the Task 14 pointer missing (amendment 8) |
| A-Q3 plan:178 | KEEP | as P2-RA8 | |

### 1.2 Area A's rulings (plan:230-349)

| ruling | verdict | spec | note |
| --- | --- | --- | --- |
| P2-RA1 | KEEP | spec:1556, :1081, :432 | |
| P2-RA2 | AMEND | spec:432 | δ_cold's perturbed variant changes the path too (amendment 9) |
| P2-RA3 | KEEP | spec:432 | |
| P2-RA4 | KEEP | spec:1139-1140 | |
| P2-RA5 | KEEP | spec:1119-1120 | the ingredients instead of the assembled blocks: the same ≈ 3 MB snapshot |
| P2-RA6 | KEEP | spec:1138, :1143 | |
| P2-RA7 | KEEP | spec:1108 | |
| P2-RA8 | AMEND | spec:1120-1121, :1145-1146 | see 1.1 |
| P2-RA9 | KEEP | spec:1166 | |
| P2-RA10 | KEEP | spec:1131-1132 | |
| P2-RA11 | KEEP | plan:55-57; spec:1513-1519 | `cs_device` is `cxx_std_20` (`src/CMakeLists.txt:78`) |
| P2-RA12 | KEEP | spec:1140-1141; R5 spec:1644-1646 | the plan's D is the spec's D⁻¹ (`A.diag_inv`) |
| P2-RA13 | KEEP | spec:1139 | a WHILE node of single iterations rather than "captured blocks": it keeps S2's one readback a Newton step; worth a line in amendment 8 |
| P2-RA14 | AMEND | spec:1157-1158; §9.6 spec:1598-1599 | amendment 11 |
| P2-RA15 | KEEP | spec:1558, :1562; R5 | the 22 aero configs that set the selectors set their defaults (8, true, true, 65536, block_jacobi); the others leave them |
| P2-RA16 | KEEP | spec:1575-1577; §3.3 spec:408 | |
| P2-RA17 | KEEP | spec:1575 | |
| P2-RA18 | KEEP | spec:1145 | |
| P2-RA19 | KEEP | spec:1092-1093 | |
| P2-RA20 | KEEP | §6.0; M:1544-1547 | the asynchronous memsets cannot slip into a capture: every capture is `ThreadLocal` (`newton_device.cu:207`, `pcg.cu:567`, `air_graph.cu:124`), under which today's synchronous forms would already fail |
| P2-RA21 | KEEP | spec:1147-1148 | |
| P2-RA22 | KEEP | spec:1133-1134 | |
| P2-RA23 | KEEP | — | |
| P2-RA24 | KEEP | spec:1114-1115 | |

### 1.3 Area B's rulings (plan:480-599)

| ruling | verdict | spec | note |
| --- | --- | --- | --- |
| P-RB1 | KEEP | spec:1183-1186 | `aero_simulator.cu:1272-1275` as cited |
| P-RB2 | AMEND | spec:1176 | quotes the spec's stale `GMGSolver.cu:542` (a blank line; the threshold is `:581-582`) |
| P-RB3 | AMEND | spec:1188-1189 | amendment 13 |
| P-RB4 | KEEP | spec:1199-1204 | "simpler than the rule" admits a fixed tolerance without the guard |
| P-RB5 | KEEP | spec:1176-1177 | |
| P-RB6 | AMEND | spec:1172-1173 ("the gauge's sampling of `last`'s channel 4") | another sampler (`SampleLeaf`); the reason is sound — record the departure (8) |
| P-RB7 | KEEP | spec:1178-1179 | |
| P-RB8 | AMEND | spec:1200, :1203, :434 | amendment 10 |
| P-RB9 | KEEP | spec:1204 | |
| P-RB10 | KEEP | spec:1207-1210 | |
| P-RB11 | KEEP | spec:1209 | |
| P-RB12 | AMEND | spec:436, :1260 | amendment 19 |
| P-RB13 | AMEND | spec:1253-1255, :1543-1560 | see 1.1 |
| P-RB14 | KEEP | M:1542-1543 | |
| P-RB15 | KEEP | spec:427 (D5's rule) | |
| P-RB16 | KEEP | — | |
| P-RB17 | AMEND | — | its dependencies are real; keep the chain inside area C's frame (amendment 1) |
| P-RB18 | AMEND | spec:594 | amendment 3 |
| P-RB19 | KEEP | spec:1575 | |
| P-RB20 | KEEP | P-R11 | the anchor off by one (amendment 17) |
| P-RB21 | KEEP | — | |

### 1.4 Area C's rulings (plan:696-828)

| ruling | verdict | spec | note |
| --- | --- | --- | --- |
| P2-RC1 | KEEP | spec:1218-1221 | the FP form is exact at N v = ν; α = 1 runs `k_sigma` |
| P2-RC2 | AMEND | spec:1237-1238 | amendment 14 |
| P2-RC3 | KEEP | spec:1238-1239 | `anderson_accepted ≤ max(0, K − 2)` is tight (K regular sweeps; mixing after sweeps 2 … K − 1) |
| P2-RC4 | KEEP | spec:1237 | |
| P2-RC5 | KEEP | spec:1236, :1550-1551 | m = 1 accepted beyond the spec's {0, 2, 3}: harmless |
| P2-RC6 | KEEP | spec:435 | |
| P2-RC7 | KEEP | spec:1241; R19 | |
| P2-RC8 | KEEP | spec:449 | |
| P2-RC9 | AMEND | spec:1242-1243; R12 spec:1670-1671; spec:451 | amendment 6 |
| P2-RC10 | KEEP | spec:1247 | |
| P2-RC11 | AMEND | spec:594, :597 | amendment 3 |
| P2-RC12 | KEEP | spec:545 | |
| P2-RC13 | KEEP | spec:390-392 | |
| P2-RC14 | KEEP | spec:460-461 | |
| P2-RC15 | KEEP | spec:384-389; M:1481-1485 | |
| P2-RC16 | KEEP | — | |
| P2-RC17 | KEEP | — | |
| P2-RC18 | KEEP | spec:243-244; M:1552-1574 | |

### 1.5 Where the areas or the controller disagree, and the reading recommended

- **The order.** Area C and the controller: 0 → 1 → 2 → 3 → 4 → 5 → 5b → 6 … 10 → 10b → 11 (plan:120); area B: 10 → 5 → 5b → §7.4 → 3 → 4
  → 10b (plan:584); area A: 0, 1, 2, 11, 3, 4, 5, 6 … 10, 10b (plan:416). The air sections depend on B's. **Recommended:** 0 → 1 → 2 → 10 → 5
  → 5b → 3 → 4 → 6 → 7 → 8 → 9 → 10b → 11 → 12 → 13 → 14 (amendment 1); Task 11 last as the controller put it (no dependency forces area A's place).
- **The gates' denominators.** The glide whole (the ledger; P2-RC11's note) against E4's window (A-Q1; the spec's letter); E4 from 1f38d69
  (P-RB18, Annex C's examples, Task 3) against `p2/ref` (P2-RC11). **Recommended:** E4's window with `p2/ref/e4_40f` decides; the glide whole
  beside (amendment 3).
- **The step policy of the V4 calibration and matrix scenes.** B-Q4 recommended the s7 step; the controller ruled the legacy step for both;
  Task 2 follows, Task 3 does not. **Recommended:** the legacy step for both (R19; §3.5 gates V4 `tol` at that step) — amendment 5.
- **The cold value's name.** "anchor" (the cross-area note) withdrawn for "cold" (P2-RA1); every command uses `cold`. **Recommended:**
  "cold"; delete plan:149-151.
- **Which task adds which key.** `shell_preconditioner`: Task 6 with block_jacobi both (plan:154-155); "Tasks 6–9 … Task 9's gate"
  (plan:968); Task 7 with s7 "auto" through `kShellFactorAdopted` (P2-RA15, plan:3262-3269). **Recommended:** Task 7's (spec:1558), Task 8
  flips the constant. `probe_stream` (Task 5b) is missing from plan:64-66 and from the keys table. The other keys match §9.3 by name and by
  defaults: `sweep_start` Task 1 ("iterate" / the config's), `relax` and `anderson` Task 2 (1.5 / 1.0; 0 / 0), `robin_tol` and `robin_warm`
  Task 3 ("adaptive" / 1e-6; true / false), `mg_level_iters`, `mg_cycle`, `mg_coarsest_iters` Task 4 (1, "V", 10 both), `probe_tol` Task 5
  (1e-4 / 1e-6), `shell_preconditioner` Task 7 ("auto" / "block_jacobi").

## 2. The anchors

367 citations printed from the tree (`git diff ba5c044..HEAD` changes no source file): **the shell area 132** (Annex A.0; Tasks 1, 6, 7, 11:
`stepper.cu`/`.h`, `pcg.cu`/`.cuh`, `pcg_fused.cu`, `newton_device.*`, `contact_system.*`, `active_set.cu`, `stacklessbvh_lite.*`,
`device_buffer.cuh`, `bsr.*`, `bending.*`, `wall_term.cuh`, the views, `scene_desc.*`, `acceleration.*`, `aero_simulator.*`, the CMake files,
`api_counts.cpp`, `main.cpp`, the tests); **the air area 144** (Annex B; Tasks 3, 4, 5, 5b, 10, 10b: `GMGSolver.*`, `FluidEuler.h`, `FlowMap.*`,
`robin.*`, `air_solver.*`, `air_step_record.h`, `air_stage_events.h`, `air_graph.*`, `air_facade.*`, `air_test_hooks.h`, `air_model.*`,
`facade_air.*`, `beta.cu`, `admm_device.cu`, `walls.cu`, `src/air/CMakeLists.txt`, `test/CMakeLists.txt`, `IMPORT.md`); **the consensus and
the measurements 91** (Annex C; Tasks 0, 2, 12–14: `aero_s7.py`, `test_aero_s7.py`, `admm_device.*`, `step_readback.h`, `ledger.h`,
`aero_simulator.*`, `coupled_run.cu`, the test files, `aero_v6.py`, README, MIGRATION, the CM, S2 and S3 specs, the air's README, and the spec
lines Annex C quotes). **359 right, 8 wrong:**

| plan line | cited | what is there | the right anchor |
| --- | --- | --- | --- |
| plan:204 | `src/fem/bending_spmv_view.cuh:66-100` | the file has 55 lines | `:17-24` (`BendingSpmvView`: `h2` :19, `idx` :20, `grad` :21, `coeff` :22) |
| plan:2815 | `bending_spmv_view.cuh:66-76` | beyond the file | `:17-24` |
| plan:206 | `wall_spmv_view.cuh:110-136` | the file has 66 lines | `:20-26` (`WallSpmvView`: `normal` :24, `K` :25) |
| plan:2816 | `wall_spmv_view.cuh:110-120` | beyond the file | `:20-26` |
| plan:1481 | "`aero_couple` globs `src/**/*.cu`, `src/CMakeLists.txt:39`" | `cs_device`'s glob | `src/couple/CMakeLists.txt:6` |
| plan:496 | `GMGSolver.cu:542` (the threshold; quoted from the spec) | a blank line | `GMGSolver.cu:581-582` |
| plan:596 | the two-argument constructor `aero_simulator.h:137-140` | the comment and the three-argument one | `aero_simulator.h:136` |
| plan:767 | §7.4 "(line 1248)" for the Risk | a blank line | spec:1247 |

Read and right, among others: `stepper.h:111-113`; `stepper.cu:91-97, 496-513, 565-578, 583-588, 628-629, 659, 725-731, 810, 846-847, 872-876,
958, 1114-1133, 1137, 1151-1155, 1192-1204, 1209, 1221, 1228-1233, 1257-1270, 1303-1308, 1342-1348, 1405-1411`; `pcg.cuh:54-82, 108-115`;
`pcg.cu:155-179, 241-268, 271-281, 364, 433-445, 448-485, 557`; `pcg_fused.cu:683-709`; `newton_device.cuh:18, 76, 86`;
`newton_device.cu:114-119, 138, 196-247, 249-286`; `contact_system.cuh:48-57, 117, 128-133`; `contact_system.cu:356-376, 968, 983-988,
1029-1034, 1239-1244, 1249, 1263, 1277, 1438-1445, 1537-1565, 1590-1619, 1717, 1818`; `active_set.cu:177`; `stacklessbvh_lite.cu:117, 157-172,
701-703, 762-783, 984, 1047-1068`; `device_buffer.cuh:169-173, 210-217, 248, 320`; `src/CMakeLists.txt:39-48, 67, 73-78`; `ext/CMakeLists.txt:9-21`;
`GMGSolver.cu:241-251, 349-351, 405-464, 532-534, 565-582, 593, 671, 683, 727-736, 747-752, 792, 806-808, 815-826, 823, 844-845, 937-951`;
`GMGSolver.h:47-50, 80-90, 97, 170-182`; `FluidEuler.h:110, 476, 492, 502, 512, 521-522, 880-882, 1103`; `FlowMap.cu:202-212, 448-498, 487,
489-491, 492-497`; `robin.cu:121-133, 664-672, 727, 757, 762-776, 794, 804-812, 871-911, 1034, 1047, 1087-1091, 1103, 1135-1146, 1152`;
`robin.h:57, 97-100, 139-143, 164, 218-224, 293-298`; `air_solver.cu:58-60, 87-116, 212, 238-244, 403, 479, 756, 788, 811, 847, 850, 866-867,
878, 894, 913, 968-975, 980, 1006-1061, 1115, 1136-1145, 1185-1188, 1266, 1303, 1325, 1339-1340, 1425, 1445, 1458, 1497`; `air_solver.h:356,
485`; `air_stage_events.h:59, 73`; `air_graph.h:36`; `air_graph.cu:167-170`; `air_test_hooks.h:236, 297`; `air_model.cu:36-37`;
`air_model.h:155, 171`; `beta.cu:75-99, 143`; `aero_simulator.cu:309, 356-359, 393-396, 449, 462-465, 528-532, 562, 720-724, 763-764,
1019-1020, 1119-1126, 1166-1167, 1171, 1198-1204, 1223, 1238-1290, 1301, 1310-1312, 1336-1338, 1377, 1389, 1406, 1469-1470, 1481-1482,
1491-1494`; `admm_device.cu:9-11, 20-25, 82-84, 147-149, 200-204`; `admm_device.cuh:46-47`; `step_readback.h:22-30`; `ledger.h:38-39`;
`coupled_run.cu:154-163, 197-203, 249`; `tool/aero_s7.py:26, 444-458, 515, 536-546, 588-590, 653-663`; `test_aero_s7.py:302-306, 585-593`;
`aero_v6.py:181-183`; README:207-212, 229-231; MIGRATION:196, 233-236, 287-289; CM:319, 496, 527, 560, 582, 826, 1071; S2:285; S3:74, 167;
AR:546; `test/CMakeLists.txt:52, 83-87`; `src/air/CMakeLists.txt:35, 57, 68`.

## 3. The gates' arithmetic

**The phase's item gates** (recomputed from the ledgers; the plan's numbers in brackets):

| gate | E4's window, `p2/ref/e4_40f` (the spec's letter) | the glide whole, the mean of `p1/gate/glide3_s7_{1,2}` |
| --- | --- | --- |
| mean sweeps ≤ 0.75 × | 4.7192 → **3.539** [3.535 from 1f38d69's 4.713] | 4.4243 (4.4278, 4.4207) → **3.318** [3.32 ledger; 3.315 Annex C] |
| Newton steps a shell solve ≤ 0.6 × | 5.0000 → **3.000** [3.001 / 3.00] | 5.684 (5.558, 5.809) → **3.410** [3.41; 3.408] |
| Poisson iterations a Robin solve ≤ 0.6 × | 23.185 → **13.911** [13.91] | 24.29 (24.285, 24.294) → **14.574** [14.6 ledger; 14.58 Annex C ✗; 14.57 Task 3 ✓] |

Every bracketed product is right but for 14.58 (0.6 × 24.29 = 14.574); the reading is amendment 3. (The other windows, for the record:
the glide window K 3.384, 5.684 Newton a solve, 23.52 Poisson; the teaser 3.815, 6.369, 18.85.)

**The factor gate.** The hand-off's 5.11 ms (M:1491-1493) is 212.2 iterations (the glides' mean) × 24.08 µs (E4's systems, Task 15) =
5.110 ms → 0.67 × = **3.424 ms** — a hybrid of two scenes. E4's own, from `p2/ref/e4_40f`: 237.36 iterations × 24.08 µs = 5.716 ms →
**3.829 ms** (the plan's 3.83 from 237.6). The spec measures the gate on E4's first 0.2 s (spec:1157); the paired form (Σ T_run ≤ 0.67 Σ T_bj
over every Newton step of the window, the absent and stale ones as they ran) is that measurement with the trajectory's and the GPU's drift
paired out, and conservative where the factor is absent. KEEP, with amendment 11 (under §4.1; the order alternated) and the preamble's
sentence fixed (amendment 3).

**The adoption rules.**

| task | the rule as written | finding |
| --- | --- | --- |
| 2 (α, m) | admissible: V4 capped ≤ (1.0, 0)'s at each σ_s, E4 capped ≤ (1.0, 0)'s, no momentum violation, the oracles pass; least K on E4; ties within max(3 δ_K, 0.015), δ_K ≥ 0.005: the incumbent (1.5, 0), then the smaller m, then the smaller α; tied cells to three runs | consistent inequalities, R12's tie-break; V4's sweeps (R12) and §3.5's ≤ S3M + 0.02 missing (amendment 6) |
| 3 (Robin tolerance) | C = sweeps ≤ the 1e-6 run's + 0.05 on every scene, J_c < 1 %, ratio ≤ 0.1 on every calibrated sweep; the fewest Poisson a step on E4; a fixed f within (1 + max(0.01, 2 δ_P)) of the rule wins (the loosest); without the rule in C, the loosest fixed f | matches spec:1202-1204; §3.5's V4 bound and the step policy missing (amendment 5); E4's J_c measure weak (amendment 10) |
| 4 (the cycle) | the least mean robin_ms + commit_ms, adopted if ≥ 2 % below (1, V, 10) and idle; a W variant failing the symmetry not adopted | the 2 % sits inside the cross-session spread when (1, V, 10) is another binary's window; the screen not applied (amendment 7) |
| 5b (the stream) | adopt if Δ_stream ≤ 0.5 Δ_inplace, both idle | the spec's "at least half" (spec:1255); measured before the factor path (amendment 20) |
| 8 (the factor) | R ≤ 0.67 in both paired runs; straddling: a third run, the majority; within ±10 % of 0.67: a cold-sweeps pair beside | sound; under §4.1 (amendment 11) |

**Does each decision run on the configuration it ships with?** The matrix (Task 2) runs on Task 1's warm sweeps with the Robin solves at
1e-6, (1, V, 10), block-Jacobi and the probe at 1e-6 — the later items move K by at most Task 3's +0.05 (the factor path not at all: the same
criterion), so α is decided on the closest configuration the order allows. The calibration (Task 3) runs on Task 2's α; the variants (Task 4)
on Task 3's tolerance; the factor gate (Task 8) on Tasks 1–5b — all right. Two exceptions: Task 5b decides its stream before the factor path
changes the overlapped solve (amendment 20); Task 3's V4 runs at the s7 step, not the step §3.5 gates (amendment 5).

**The "before" window of every item** (as written → as it must read after amendment 1's order):

| task | as written | after amendment 1 |
| --- | --- | --- |
| 1 | `p2/ref/*` ✓ | `p2/ref/*` |
| 2 | `p2/t1/*` ✓ | `p2/t1/*` |
| 10 | Task 0's E4 window ✗ | `p2/t2/*` |
| 5 | `p2/t10/e4_40f` (right only in B's order) | `p2/t10/*` |
| 5b | `p2/t5/glide…` (Task 5 names no glide window) | `p2/t5/*` (Task 5 to measure all three) |
| 3 | "the window before it (§4)" = Annex B's table | `p2/t5b/*` if adopted, else `p2/t5/*` |
| 4 | Task 3's `p2/t3/e4_40f` as the (1, V, 10) row | `p2/t3/*`; the (1, V, 10) reference rerun on Task 4's binary |
| 6, 7 | none (no runtime effect) ✓ | — |
| 8 | `p2/t<prev>` ✗ | the newest of `p2/t4` / `p2/t3` |
| 9 | Task 8's rows as `p2/t9` | Task 8's `before` |
| 11 | "the previous task's windows" | the newest of `p2/t9` / `p2/t8` / … |

## 4. The order's dependencies

Checked against each section's Consumes and Files (the task table plan:993-1016 and Annex C's table plan:883-897 against Annexes A and B):

- **Broken in the adopted order** (amendment 1): Task 3 needs Task 10's device commit path, Task 5's `mProbeTol` and `SolveWallsClosed(…, tol)`
  and Task 5b's `launch_stream` (plan:2047-2049, :2206, :2244); Task 4's contract carries Task 5's `tol` (plan:2425-2427); Task 5's full code
  assumes the pre-Task-4 `robin.h`/`robin.cu` (plan:2619-2624); Task 10's device commit must carry Task 3's warm start (plan:3811) and is
  checked against phase 1's runs (plan:3842-3843).
- **Keys:** each key is added by the task that builds it (plan:64-66; §1.5) — `shell_preconditioner`'s three statements disagree (§1.5).
- **Measurements:** Task 3's calibration needs Task 2's adopted α (plan:888) — the decision commit (Task 2 Step 11) must land first
  (amendment 24); Task 9 runs only on Task 8's miss, 9b only after an adopted factor path and the glide's intervals (plan:3577-3578) ✓;
  Task 12 needs Task 3's invariants rule (amendment 12) and Task 8's constant (plan:412-413) ✓; Task 13 reads Task 12's runs ✓; Task 14 reads §3 ✓.
- **Files in flight:** the tasks run one at a time (plan:1015); the one overlap the plan allows (untimed GPU work beside the next task's
  builds, plan:1016, :907-912) puts Tasks 2, 3, 4 and 8's decision commits beside the next task's edits of the same files
  (`acceleration.cpp`, `test_aero_run_options.cpp`, `tool/aero_s7.py`, the measurements) — amendment 24. Task 7 touches only the ledger row
  in `aero_simulator.cu` and Task 10 the commit block (plan:414-416): no clash. Task 11 follows Tasks 1, 6, 7 in `stepper.cu`; its Step 4 is
  written as code context, not line numbers, so it survives their edits.

## 5. Each task section's completeness for its tier

| task (tier) | bodies or contracts | tests (§3.4's row made concrete) | measurement and expected | commit | keys / IMPORT.md |
| --- | --- | --- | --- | --- | --- |
| 0 (sonnet) | `items_counts_row`, `p2_v4_compare.py` in full ✓ | `test_items_counts_row` with its exact row ✓ | Steps 1–3 ✓ | **displaced** to plan:977-984 (amendment 2) | keys table stale (2) |
| 1 (opus) | contracts with signatures and semantics ✓ | `test_couple_warm_sweeps` (a)–(d); §3.4 §7.1 on V4 55, V6(a), E4 with max(4 h vtol, 3 δ_cold) and the energy ✓ (δ_cold: 9) | windows and the gate per scene ✓ | ✓ | `sweep_start` ✓ |
| 2 (opus) | kernels in full ✓ | scalar (d), (e) to 1e-10; oracles (c) to 1e-8; sweeps (q); Anderson (a)–(d) ✓ | the matrix (34 runs), the windows ✓ | two ✓ | `relax`, `anderson` ✓ |
| 3 (opus) | kernels and contracts ✓ | `test_air_robin_warm` (a)–(h), `test_couple_robin_tol` (a)–(c); §3.4 §7.3 on V4 55 k8 and E4 ✓ (5, 10, 12) | the calibration's table and decision ✓ | two ✓ | `robin_tol`, `robin_warm`; IMPORT rows ✓ |
| 4 (opus) | `WCycle`'s exact contract and launch formula ✓ (checked: 51, 71, 71, 920, 1,684 at M = 5) | `test_air_multigrid` (a)–(d) ✓ | the variants; the screen missing (7) | code only (21) | `mg_*` ✓; IMPORT ✓ |
| 5 (sonnet) | every body given ✓ (against the pre-Task-4 tree: 1) | `test_air_probe` (g); sums only (19) | V4 against `p1/final` ✗ (4) | ✓ | `probe_tol` ✓; no Cirrus change ✓ |
| 5b (opus) | contracts terse, every fence named ✓ | (h), (i); V4 bitwise ✓ | the Δ pair ✓ | the decision commit missing (21) | `probe_stream` (not in the tables: 16); IMPORT ✓ |
| 6 (opus) | `ShellFactor`, `FactorDevice`, the worker loop in full ✓ | `test_spsv_capture` (a)–(f), `test_shell_factor` (a)–(g) ✓ | the record ✓ | ✓ | no demos check (18) |
| 7 (opus) | `RefactorRule`, the PCG kernels, the entry points ✓ | `test_shell_factor_pcg` (a)–(h): §3.4 §7.2 and §11.2 modes 2, 3 ✓ | the first look ✓ | ✓ | `shell_preconditioner` ✓ |
| 8 (opus) | the constant and the tool ✓ | — (a measurement) | paired runs, windows, the lag, co-rotation ✓ (11) | ✓ | — |
| 9 (opus) | `SupernodalLayout`'s contract ✓ | `test_supernodal_solve` (a)–(e), (i) ✓ | the gate re-measured ✓ | 9b's missing (21) | — |
| 10 (opus) | kernels in full ✓ | `test_air_commit_device` (a)–(e) bit for bit — cold only (§6) | the sync classes; `before` stale (4) | ✓ | no Cirrus change ✓ |
| 10b (sonnet) | device side, host side, test and tool in full ✓ (names checked: `phi1`–`phi3`, `level1`–`level4`, `findVoxel`, `tally->face_level`, `air_test::OutputDir`, exit 77) | `test_air_nfm_trace`, `test_nfm_trace_report.py` ✓ | the E4 and glide traces ✓ | ✓ | two IMPORT rows ✓ |
| 11 (sonnet) | every changed function in full ✓ | `test_lbvh_device_box` (a)–(c), `test_debug_sweep_async` (f); the 485, the demos, V4 s7/legacy and the debug sweep bitwise ✓ | the counts' Δ formula ✓ | ✓ | — |
| 12 (opus) | the queue, the analyses and the table functions as contracts ✓ | all of §3 ✓ | ✓ | ✓ | — |
| 13 (opus) | `report`'s options ✓ | pytest ✓ | the tables ✓ | ✓ | — |
| 14 (sonnet) | text templates ✓ | — | — | ✓ | the S7-spec pointers missing (8); the audit's list (23) |

## 6. The tests' discriminating power

1. **Task 1 (b) and (d) pass with the warm start not taking effect**: "the warm solve's inner_newton ≤ the cold one's" holds with equality
   when the later solve starts at xⁿ, and (d) checks only the flag. Add: over (b)'s 20 steps Σ inner_newton(warm) < Σ inner_newton(cold), or
   x̂ after `k_start_at` equal to the saved anchor on the free rows.
2. **Task 1's δ_cold** is widened by the path change, not only by the start (amendment 9): a warm iterate in another minimum could hide inside
   3 × the plain/fused gap.
3. **Task 3's E4 J_c criterion** (the net impulse) cancels per-wall errors (amendment 10).
4. **Task 5's (g)** asserts sums and M_dd; a per-wall error of either sign that cancels in Σ m_a passes (amendment 19).
5. **Task 5b (h)** spins a kernel on the legacy stream while the probe runs: if WDDM serialises the two streams, a missing out-fence still
   gives the right bits. Add the case that makes the race certain — a spin on the probe stream *before* the probe, then the joined consumer
   (Task 6 (e)'s form), which a missing fence fails every time.
6. **Task 10 (a)–(e)** compare the device commit with the host commit cold only (`mCommitWarm` false by default): in amendment 1's order the
   warm device commit needs its own case (`set_robin_warm(true)`, a Robin solve, `commit_device` against `commit_body(…, warm)`).
7. **Task 12's Poisson invariant** (a step's maximum against `max(robin_tol_max, 1e-6)`) cannot see a solve above its own tighter tolerance
   (amendment 12).
8. **Task 6 (d)** can fail for WDDM's batching rather than for a blocking stream, and spins to the TDR limit (amendment 18).

Strong as written: Task 2's s7 p1-keys V4 check against `p1/final` (α = 1, m = 0 and cold sweeps are phase 1's bits); Task 3 (a) (warm from
zero is the cold solve bit for bit), (b) (a 1 % perturbation makes a loosened solve stop ≈ 100× early) and (g) (no graph rebuild across five
tolerances); Task 4 (a) (the body's node count against the launch formula) and (b) (the symmetry against the V-cycle's own level); Task 7 (a)
(the true residual in the D-norm from downloads, both sides), (c) (the held rows bit for bit) and (f) (the device decisions against the host's);
Task 11's bitwise checks in both profiles; Task 2 (q)'s `anderson_accepted ≤ max(0, K − 2)`, which is tight.

## 7. The risks the plan does not cover (at most eight)

1. **§3.5's V4 `tol` row failing at the gate** (≤ S3M's + 0.02 mean sweeps, capped ≤ S3M's, spec:451) after Tasks 2 and 3 adopt within
   looser bands. *Pin:* amendments 5 and 6 (the same runs, one more admissibility clause each).
2. **The factor path's allocations and memory**: the phase-1 allocation gate (0 a step after step 10, spec:596) must hold with the worker,
   the double buffers, the SpSV buffers and a swap's re-capture. *Pin:* Task 8's counting run with the factor forced (`--api-counts`):
   `api_allocs` 0 and `growth_calls` 0 after step 10; `cudaMemGetInfo` logged before and after `ShellFactor`'s construction (Task 6 (g)).
3. **The host's wait on a late worker** (P2-RA8) on the glide, where refactors may cluster at the landing (rule (2)'s iteration trigger).
   *Pin:* Task 8 Step 7's whole glide reports the waits' ms over the flight and the landing apart, as a share of `total_ms`.
4. **The float CG below 10⁻⁶**: Task 3 Step 8's `robin_tol=1e-7` run is δ_cold's reference (plan:2320-2321); if its solves stagnate (float
   tiles, 1,000 iterations), δ_cold is a non-converged run's spread. *Pin:* every slot of the 1e-7 run converged (no "did not converge"
   line) before it is used; else δ_cold from two 1e-6 runs with different warm states.
5. **Cross-session drift against small thresholds** (Task 4's 2 %, Task 5b's ½, Task 2's 0.015 ties). *Pin:* the same binary and the same
   queue for every compared pair (amendment 7), the canary verdicts on both, the repeat rule.
6. **A probe-stream join missed by an air entry point** (Task 5b's "every other call of the air joins first", plan:2736-2738): a forgotten
   entry reads channels 0–5 mid-probe. *Pin:* a table-driven test calling each public `AirSolver`/`Air` entry right after `probe_device` and
   comparing it with the in-place twin (extend (i) from `robin_solve_device` to the list at plan:2737-2738).
7. **The SpSV analyses made on Task 6's placeholder values** (P2-RA10; Task 7 Step 3): `cusparseSpSV_updateMatrix` keeps the analysis of a
   diagonally dominant placeholder; if cuSPARSE's schedule or its internal data depend on the values, the real factor's solve could be wrong
   or slow. *Pin:* Task 6 (a)/(d)'s accuracy check after `updateMatrix` with a real A_P (not only doubled values), and Task 7 Step 1's times
   taken after an update, not on the placeholder.
8. **The touchdown margin** (40–60 ms early against ±60 ms, M:1483-1485) with four trajectory-moving items: covered by P2-RC15/16, but the
   attribution pairs cost 5–10 h after a failed gate. *Pin (cheap insurance):* one glide with every phase-2 key at its phase-1 value in
   Task 12's untimed day queue, so a failure's first pair already exists.

## 8. Placeholders and leftovers

- **Placeholders that are not templates:** `p2/t<prev>` (plan:3126, :3537, :4324-4325, :4688); "the window before it (§4)" and "(§0)"
  pointing at Annex B's sections (plan:2317, :2359, :2686, :3842); "P2-R…" in the README row (plan:5099). Templates to be filled by the task
  (fine): `<α>`, `<m>`, `<date>`, `<r1>`, `<r2>`, `<adopted | not adopted>` in commit messages and the README text.
- **No "TODO", "TBD" or "XXX".** Every file the plan reads exists (checked: `t16b_v4_compare.py`, `p1/final/*`, `p1/fixb/v4_55_k8_legacy`,
  `briefs/env.md`, `briefs/task-18.md`, `baseline/{demos, uncoupled, tolerances.json, b1_glide3, b1w_glide3_40f, b5_teaser_40f,
  b6_teaser_shared1, oracle_A, oracle/floor_AB.txt}`, `p1/gate/{teaser, glide3_legacy_step}`, `p1/cost/b2_e4_40f`, `scripts/launch.sh`,
  `scripts/t18/*` (`t18_gate.sh` has its 261 lines), the V4/V5/V6 configs, `app/config/{cloth_hang, sphere_drop_plane, twisting_cloth_easy}.json`,
  `test/air_test_scenes.h`; the key `logging.debug_check_penetration` exists, `scene_desc.cpp:797`).
- **Assembly leftovers:** Task 0's Step 5, Step 6 and Report inside Annex C (plan:935-990); the unbalanced fences (plan:938/979,
  plan:1196-1269); the H1 at plan:107 with "area A added when its draft lands"; the withdrawn "anchor" note (plan:149-151); Annex B's order
  table (plan:650-658) and P-RB17 still describing B's order, which Tasks 3, 4, 5, 5b and 10 follow (amendment 1).
- **Stale numbers from a dropped order:** Task 10's "81 of 81 (80 + this test)" and "`api_syncs` 241.0 → ≈ 232.7" (plan:3840, :3847: Task 0's
  tree); Task 5's and Task 10's V4 checks against `p1/final` (plan:2686, :3842).
- **Spec anchors copied without reading:** P-RB2's `GMGSolver.cu:542` (plan:496). The other spec anchors the plan relies on were re-read
  (the plan cites `GMGSolver.cu:565` and `:581-582` where the spec's §7.3 has `:526` and `:542`).

## Counts

- **Rulings:** 94 judged — the controller's 31: kept 19, amended 11, reverted 1; area A's 24: kept 21, amended 3; area B's 21: kept 13,
  amended 8; area C's 18: kept 15, amended 3. **In all: kept 68, amended 25, reverted 1.**
- **Anchors:** 367 sampled (shell 132, air 144, consensus and measurements 91): **359 right, 8 wrong** (shell 4, air 2, consensus 2).
- **Amendments:** 24 — **Critical 1** (1), **Important 11** (2–12), **Minor 12** (13–24).
