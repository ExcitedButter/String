# Task 2 re-review (fix round 1: 7aaa72f..581f973; 4f98ec7 is Task 0's, not reviewed)

## Status

| finding | status | where |
| --- | --- | --- |
| I-1 "62 steps" | Addressed | doc/aero-s7-measurements.md:234 (hunk @@ -194,17): "104 coupled steps, 94 after the 10th", rows 0/1 figures given; report's fix-round section says 62 was the column count. The ~1,100 syncs are tied to B3's 1,206 a step, the "about 500" called an early estimate, gate "<= 70" a reduction from ~1,100. The old 62 is gone from the note (the remaining "62" hits at :107, :184 are unrelated). |
| I-2 step_policy reads 1 | Partly | measurements:234 says the steps are legacy (h = 9.8e-5, 52 a frame) while `step_policy` reads 1 in every row until Task 3: the doc part is done. The second half of the fix ("make Task 3's test assert step_policy is the policy actually used") is only in the report; task-3-brief.md:221 asserts `r.step_policy == 1 && r.window == r.h` for the cfl run, which covers the cfl case, but nothing yet asserts 0 for a legacy run vs the ledger. Minor, forward item for Task 3, no code change was asked now. |
| M-3 air ledger one X() a line | Addressed | src/air/air_ledger.h:102-108: seven lines (commit_ms and the six new), each ends in `\`, aligned with the column above; last entry has no backslash. (Column-name check in an air ledger test: optional, not done, not required.) |
| M-4 rows 0 and 1 | Addressed | app/aero_run/api_counts.h:5-8 (take() per step; first row holds setup, second a warm-up, between-step calls go to the next step) and measurements:234 with the figures 23,273 / 5,432 / 6,729. Header text is plain `//` comments, formatting consistent with the rest. |
| M-5 uncounted allocators | Addressed | api_counts.h:7-8 and measurements:234 (cudaHostAlloc, cudaMallocManaged, cudaMallocPitch, cudaMemcpy2D); the header also lists cudaMalloc3D and cudaMemcpyToSymbol, the doc omits those two (harmless, the header is the full list). |
| M-6 overhead | None required (as the review said). | |
| M-7 CMake comment | Addressed | app/CMakeLists.txt, aero_run block: the comment is on its own line above `target_compile_options`, now also says why `--extended-lambda` (canary.cu); the options line is unchanged. |
| HOLD convention (process gap) | Not addressed | See below. |

## HOLD convention
- The refusal itself is in tool/aero_s7.py `holds()` (HEAD :1095-1097; worktree :1106-1107): `OUT.glob("HOLD*")` less the caller's own. It, the docstring sentence (:30-31, "while output/s7/HOLD or an output/s7/HOLD.<who> exists nothing starts") and `ccd`'s own `HOLD.ccd` (:1384, :1319) were introduced in a38b29c (Task 0), not 581f973. 581f973 does not touch tool/ or the HOLD wording.
- The review's remedy (b), a docstring/doc line saying "a plain HOLD is for builds and tests, HOLD.<who> for a measurement, and nobody takes HOLD while a HOLD.<who> exists", is not in the docstring (:30-31 only says nothing starts) nor in any doc (measurements:21 only mentions `HOLD` as the next task's builds; the spec has no HOLD text). Remedy (a), "check that no other HOLD* exists before taking one", is not a tool function (holds are manual files; only `ccd` takes one itself) and is stated nowhere. The report's fix round does not claim either, so this stays open; since it is a process rule it could equally be put in the controller's brief for the tasks that build (Task 3's brief has no HOLD text either: grep finds none).
- The report's closing note (a HOLD seen just before the implementer touched its own, then deleted at the end) is a real race: `ls HOLD*` then create is not atomic and the implementer cannot tell whose file was removed. State now: output/s7/HOLD is absent, output/s7/HOLD.t3 exists (someone else's, left alone). The owner of the hold that may have been removed should be asked; I can't tell from here.

## New findings
1. **Minor, process (HOLD):** the report's own race (above) is a symptom of the open convention item; creating the hold with exclusive-create semantics (`set -o noclobber`, or the tool creating it with `open(..., "x")`) plus the "no other HOLD*" check would close it. No file:line beyond tool/aero_s7.py:1106.
2. **Minor, doc (measurements:234):** the note says the row's `step_policy` "reads 1 (cfl) ... the s7 profile's setting" but the task-3 brief's test (task-3-brief.md:221) is the only guard; add one sentence to the Task 3 report/brief when Task 3 lands that the ledger reads the policy in use (carry-over of I-2, not a defect of this round).

No Important or Critical findings. The uncommitted change to tool/aero_s7.py (the "the step" invariant) in the working tree is Task 3's, not part of 581f973.

**Verdict: Open: I-2 (second half: Task 3's assertion, forward item), HOLD convention text (docstring/doc lines (a) and (b)).**
New findings: 2 (both Minor).
