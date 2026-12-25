# Task 20 report: the README row, the amendment pointers, the IMPORT.md audit

Changed: `README.md` (S7 Status paragraph after S5's, three Documents rows, the runner bullet's options, one Build bullet with the canary and
the CUPTI DLL), `doc/aero-coupling-math-spec.md` §9.1, `doc/aero-s3-spec.md` §4.2 and §5, `doc/aero-s2-spec.md` §8 (four amendment paragraphs,
dated 2026-10-26, rulings R1 and R23), `MIGRATION.md` (§0 state, §7 task table rows 0, 3-20 and new rows 7b and 16b, a state paragraph at the
end of §9 with the protocol's final rules). `src/cirrus/IMPORT.md` unchanged.

## The audit
`git diff --name-only $(git merge-base HEAD dev)..HEAD -- src/cirrus/ | grep -v IMPORT.md` lists the expected 12 files: common/Common.h,
src/{FMParticles.cu,FMParticles.h,FlowMap.cu,FlowMap.h,FluidEuler.cu,FluidEuler.h,GMGSolver.cu,GMGSolver.h,HAGrid.h,PoissonGrid.cu,PoissonGrid.h}.
Each has rows naming S7 and its item (checked by script, and per commit: every commit that changed a Cirrus file added rows for exactly those
files). The preamble is one sentence and carries all 23 "lines of commit" clauses (none lost in the merges f01b348, 0f65a1e, 0143277).
PoissonSolver.cu, HATileInfo.h and HAAccessor.h are untouched in phase 1 and owe no row. Nothing under src/cirrus changed after 2aceaee.

## Rulings
- Ruling: the spec is cited as v0.6 with its amendments of 2026-10-23 (§3.4 S3 row, §9.3 `cg`) and 2026-10-24 (§9.4 `growth_calls`, §3.3 A15 row), not all on the 23rd as the brief says - the spec's own text dates them so - cost if wrong: a date.
- Ruling: the amendment pointers carry the day written (2026-10-26, after the session restart); the README's phase-1 date is 2026-10-25 - cost: none.
- Ruling: the silent-zero NFM samples are quoted as 2.6 % (glide) and 3.7 % (E4), the measurements' own split, not 3.7 % for both.
- Ruling: the teaser's legacy-step row is not in §2.4 yet (it says pending), so the README says pending.
- Ruling: rows 0, 7b and 16b of MIGRATION's table and the stale "first day" bullet were updated too, for consistency.
- The measurements/spec files are CRLF in the working tree (LF in the index); edits kept each file's own endings.

Pytest: `-k "readme or doc or import"` selects 0 of 605 tests (all deselected); nothing else run.
