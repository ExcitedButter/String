# S7 phase 2, Task 14 report: the README, the amendment pointers, R31, MIGRATION, the IMPORT.md audit

Branch `s7-p2-t14` from 92f4cb1 (Task 13's merge); the commit `af10e27` (the plan's file list, by name; `src/cirrus/IMPORT.md` unchanged).
A documentation task: nothing built, nothing run, no code, scene, config or parameter touched; the measurements, the plan and the ledger unedited.

## Anchors re-located (plan's line -> found, by quoted text)
- README `:162-212` -> `:162` "S7, the acceleration of the coupled solver (...)" through the Limitations bullet ending `:207`; "Timings count only under the spec's §4.1 protocol" `:209`; the last sentence "Next is phase 2, reuse and acceleration of the solves (spec §7)." `:212`; Documents rows `:229-231` -> the phase-1 plan row `:231`, the measurements row `:232`.
- MIGRATION `:196` "**Phases** (one plan each; only phase 1's plan exists):" -> `:198`; the Task 20 row `:233`; §9's paragraph ends `:295`.
- CM: "### 5.1 Sweep structure" `:319`; "### 5.8" `:496`; "| PCG tolerance (air) |" `:527`; the block-Jacobi sentence `:560` in §6.1 (heading `:533`); "### 6.3 One shell problem per step" `:582`; "### B.1 The sweep map" `:1071`.
- S2 "### 4.3 The Robin solve, the commit and the readouts" `:285`. S3 "### 3.3 solve / commit / discard" `:167`; `:74` is a row of the **§1** table "Fact | Consequence" (`:66-82`), not §3.1's.
- AR "- **Determinism.**" `:546`. S7 spec: R28-R30 `:1733-1765`, the version line `:3`, "The amendments in one list" `:1767`.

## Pointers (line after the commit = the amendment's first line)
| Document | Section | Ruling (date) | Line after | Adopted value |
|---|---|---|---|---|
| CM | §5.1 | R12 (2026-10-27) | `:321` | `relax` 1.0 (measured, not adopted), `anderson` 3 (K 4.7163 -> 4.0615) |
| CM | §5.8 head | R11 (2026-10-27) | `:510` | `robin_tol` 1e-6 (measured, not adopted as inexact), `robin_warm`, mg (2, V, 10) |
| CM | §5.8's row "PCG tolerance (air)" | R11 | the row's last cell extended | 1e-6 |
| CM | §6.1 | R10, R5 (2026-10-28) | `:556` | the factor path with (b2); the stop in the block-Jacobi norm |
| CM | §6.3 | R13 (2026-10-26) | `:615` | `sweep_start` "iterate" |
| CM | App. B.1 | R12 | `:1111` | rho(alpha) = 1 - alpha gamma; the measured contractions; alpha = 1 kept |
| S2 | §4.3 | R11 | `:287` | warm start, 1e-6, mg |
| S3 | §1's table (the hook of `:74`), after the table | R10, R5 | `:83` | the factor path; the stop in the block-Jacobi norm |
| S3 | §3.3 | R13 | `:176` | iterate |
| AR | Determinism bullet | R11 | `:550` | `robin_warm` false in the asserting tests |
| S7 spec | §3.4, §4.1, §7.2, §7.3, §7.4, §8.2.1, §9.2, §9.3, §9.6 | R31 | `:416, 492, 1115, 1194, 1250, 1456, 1567, 1589, 1646` | |

Dates are the merge dates of the tasks that decided (Task 1 2026-10-26, Tasks 2-4 2026-10-27, Task 9 2026-10-28), not today's.

## R31 (spec `:1824`, v0.7 at `:3`)
Items (1)-(16) of the plan with the value each recorded, plus (17) Task 11's synchronisation gate (ledger 2026-10-28; §3.2, §3.6), (18) Task 12's gate findings (the repeat rule, the touchdowns 2.320 / 2.310 against 2.370 at +10 / -0 ms, the two limits, the teaser, A15, the item gates, V5's 2.5 card, V6(a), V6(c), F4 with the fall-back rule; ledger 2026-10-29; §3.4, §3.6), (19) Task 13's headline (18.74 min, 2.34x, 3.48x; target missed, budget met at 68 %, phase 3a's budget; ledger 2026-10-29; §3.5, §3.7). "The amendments in one list" gained phase 2's pointers.
Item sources: (1) Task 3 / §3.1.2; (2) Tasks 7-8 / §3.1.4, §3.6; (3) Task 7, ledger 2026-10-27 21:06 (it **occurred**; the rule built is "within 25 % of the smallest fill, the shorter elimination tree wins", recorded as built); (4) Task 2; (5) Task 5b / §3.1.5; (6) Task 3; (7) **occurred** and was already amended in the spec row by the controller on 2026-10-27: recorded, not amended again; (8)-(16) the plan's text with the ledger's entries of Tasks 1, 2, 10, 3, 4, 8, 9, 10b.

## README numbers (each from §3)
18.74 / 18.40 / 19.08, 2.34x, 3.48x, target 8.76-14.61, budget 13.0-21.5 at 68 %, windows 2.91x / 2.60x / 4.00x, the split 15.31 min and 19.2 / 23.0 %, the floor 37.2 ms / 4.84 min and the air 62 % (all §3.5); the gate 18 of 18, touchdowns, ratios 3.495 / 3.477, capped steps 0 / 0.80 / 0.85 %, the teaser 63 -> 0 of 142, 7,006 / 485, ctest 92, V5 and V6 (§3.4); the item gates 4.0519 / 3.8448, 6.0047 / 5.2599, 3.1683 / 3.5410 with their bounds (§3.6); F4 41.5 / 40.8, 722 / 807 against 390 / 466, E4 6,184.7 against 4,401.6, 17.19 (§3.5, §3.6); synchronisations 122 / 121 / 36 / 93 (§3.6, §3.7); NFM 2.66 / 3.36 % (§3.3, §3.7). The Documents rows (the phase-2 plan row, the measurements clause) and the spec row (v0.7, R1-R31) are done; the S7 paragraph's opening and its last sentence updated.

## MIGRATION
Line 21 and the reading order; the spec's version (v0.7); "Phases" (phases 1 and 2 have plans; the phase-2 bullet's outcome); the "Phase 2 task state" table (`:240`: Tasks 0-14 with 5b and 10b, in merge order, each with commit, date and headline from the ledger and §3); §9's "The state at the end of phase 2 (2026-10-29)" (`:327`): the final review, the tag `s7-phase2` and the merge written "pending" (the controller fills them), the owner actions (the ncu permission, the silent-zero NFM boundary ruling, the spec questions), "Next: phase 3a's plan".

## IMPORT.md audit
`git diff --name-only s7-phase1..HEAD -- src/cirrus/ | grep -v IMPORT.md`: `FlowMap.cu`, `FlowMap.h`, `FluidEuler.h`, `GMGSolver.cu`, `GMGSolver.h`. `grep -n "S7 phase 2"`: rows at IMPORT.md `:152-160` (Task 5b `GMGSolver.h/.cu`; Task 3 `GMGSolver.h`, `GMGSolver.cu`, `FluidEuler.h`; Task 4 the same three; Task 10b `FlowMap.h`, `FlowMap.cu`), the preamble naming each task's commit lines (41e304f, 7a2343a, 52bca75, db6bbdf for Tasks 5b, 3, 4, 10b: the merge before each). The commits touching `src/cirrus` since the tag are exactly 58ef07e (Task 3), eb0e007 (Task 4), e66a711 (Task 5b), 3702dd1 (Task 10b); Tasks 5 and 10 touched none. **Every file has its rows; none added; IMPORT.md unchanged.**

## Rulings
- Ruling: S3's preconditioner-hook pointer is after the §1 table (`:66-82`) that contains `:74`, not in §3.1 — the plan's "§3.1's table" names the wrong section for that line; the pointer names §3.1's wall term too — cost if wrong: one paragraph to move.
- Ruling: MIGRATION's phase-2 table is after phase 1's "Execution is sequential" paragraph, not between the table and that paragraph — keeps phase 1's block whole — cost if wrong: a move.
- Ruling: R31 item (3) records the rule as built (the 25 % window, the shorter tree) rather than the plan's conditional wording — it occurred — cost: none.
- Ruling: R31 is one bullet with 19 items (the plan's 16 plus Tasks 11-13's); its pointers are one paragraph per amended spec section, grouping items — cost if wrong: split.
- Ruling: the commit trailer is the brief's (`Claude Fable 5.1`).

## Concerns
- §3 disagrees with nothing I found. R31 item (8)'s clause "where it was judged" points to Task 12's V6(a) row; the 63 of 580 is Task 1's number and §3.4 does not repeat it.
- The spec's §9.3 key table and §7.4 text are not rewritten (the owner's); the pointers say so.
- Nothing the documents could not say: every number needed was in §3. The tag, the merge and the final review are written "pending".
