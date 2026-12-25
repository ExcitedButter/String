# S7 phase 2 Task 10b report: where the silent-zero NFM samples lie

Verdict: DONE. Branch `s7-p2-t10b` from `s7-perf` at db6bbdf. Commits: 3702dd1 (the trace, its test, its tool; the code) and the second
commit (the finding in `doc/aero-s7-measurements.md` §3.3 "Task 10b", this report, and the report tool's two added lines: nearest face and
leaf level of the records, with the pytest's assertion).

## Finding in three lines
- E4's first 40 frames (1,560 steps): 472,956,165 of 17,775,882,776 samples unresolved (2.661 %), boundary 98.59 %, level_edge 1.41 %, other 499 per stage, outside 0, below_coarse 0; 0 record overflow; the trace equals A15's counter on all 1,560 steps.
- The glide's first 40 frames (1,560 steps): 563,442,879 of 16,761,243,048 (3.362 %), boundary 99.36 %, level_edge 0.64 %, other 820 per stage, outside 0, below_coarse 0; 0 overflow; 0 steps differ from the counter.
- Where: the marching faces themselves, in the leaf cells next to the six faces of the box (distances on the lattice of half leaf cells, 0 to 24 fine cells; face level = leaf level 1 or 2; all four RK4 stages alike): the quadratic stencil reaches past the domain's last tile at every level, so these faces march with u = 0. Not the adaptation (no signal of the 2.7-3.4 % size: the share falls with 2 / 3 / 4 passes, the few 5- and 6-pass steps rise, passes are confounded with time), not the band's edge. A fix changes the velocity of 2.7-3.4 % of the NFM samples: not one line, not neutral; none built.

## What changed (file:line)
- `src/cirrus/src/FlowMap.h`: before `VelocityAndJacobian`'s declaration (`:83` as the plan says), `#ifdef AERO_NFM_TRACE`: `NfmTraceClass`, `NfmTraceRecord` (16 bytes), `NfmTraceState`, `NfmTraceSetState`, `NfmTraceUnresolved`.
- `src/cirrus/src/FlowMap.cu`: `RK4ForwardPositionAndF`: `const Vec phi0 = phi;` as the first statement and four calls after the `TallySample`s, both under `#ifdef AERO_NFM_TRACE` (the plan's `:448-498`, `:493-496` held at the start commit); the device trace at the file's end under the same `#ifdef`. CRLF preserved.
- `src/cirrus/IMPORT.md`: two rows after Task 4's three; the header paragraph (line 40) names the rows' base commit `db6bbdf`.
- `src/air/nfm_trace.h/.cu` (new; the `.cu` includes `FlowMap.h`, no contact_solver header), `src/air/CMakeLists.txt` (`nfm_trace.cu` after `air_arena.cu`; the option `AERO_NFM_TRACE`, PUBLIC compile definition), `src/air/air_solver.cu`: `#include "nfm_trace.h"`, `NfmTraceArmFromEnv()` at the constructor's end (`:436`), `NfmTraceResetStep()` after `++mSteps` in `start_step` (`:527`), `NfmTraceCollect(mSteps, r.nfm_samples_unresolved)` in `fill_row_from_record` after the A15 row line (`:1398`).
- `test/test_air_nfm_trace.cu` (new), `tool/plane/nfm_trace_report.py` and `test_nfm_trace_report.py` (new).
- Line shifts against the plan/brief: none in `FlowMap.cu/.h`; the air solver's as the brief named them (destructor `:437`, `start_step` `:521`, `fill_row_from_record` `:1377`).

## Rulings
- Ruling (revised in the review fix round): `NfmTraceCollect` writes one row per begin_step, not per step number: `NfmTraceResetStep` (called by `start_step`) counts begins (`g_begins`), `NfmTraceCollect` drops a call only when its begin was already collected (`g_collected_begin`). `fill_row_from_record` runs from both `read_step_record` and `finish_step`, so one begin must give one row; keying on the step number (the first version) would drop a replay's row after `restore_snapshot` (`air_solver.cu:1871`, `mSteps = s.steps`). Cost if wrong: an attempt dropped before its collection leaves no row; a replay appends its own row with the repeated step number. All inside `#ifdef AERO_NFM_TRACE`: the default build's code is still the empty functions, no V4 rerun.
- Ruling: the report tool adds two lines (its pytest asserts both now) the plan's does not give (records by nearest box face; by class and leaf level of the sample's cell) - the finding asks which faces take the samples - cost if wrong: none (extra output; the pytest asserts the first line).
- Ruling: the report tool skips the ledger's `#` comment lines (the plan's `csv.DictReader` would read a comment as the header) - cost: none.
- Ruling: the runs set `AERO_NFM_TRACE_CAP=1000000` (the default 65,536 would overflow: 300-380 k unresolved samples a step) - cost if wrong: the records' files are 180-215 MB a run under `output/` (not committed).
- Ruling: the shares differ from H item 6's (glide 2.6 %, E4 3.7 %) because those are other windows (the share falls from 3.2 to 2.3 % over E4's quarters and 3.8 to 2.8 % over the glide's); stated in the finding, not a defect of the trace (it equals the counter on every step) - cost if wrong: the hand-off's figures are a different window's.
- Ruling: the byte checks ran on the default build's `aero_run.exe` built from the first commit's tree (the report tool and the documents are in no binary).

## Tests (both builds)
- Default build (`build/win-release-double`, Release): `ctest -j 1 -R "test_air_nfm_trace|test_air_advection_walls"`: `test_air_advection_walls ... Passed 6.05 sec`, `test_air_nfm_trace ... ***Skipped 0.01 sec` (exit 77), "100% tests passed, 0 tests failed out of 2". The whole air set `ctest -j 1 -R test_air_`: "100% tests passed, 0 tests failed out of 35" (two skipped, exit 77: `test_air_nfm_trace` and `test_air_open_sides`), 208.9 s.
- Trace build (`build/win-release-double-nfmtrace`): `test_air_nfm_trace.exe`: `test_air_nfm_trace: 5 steps, 1089948 unresolved samples traced, each step's equal to the counter` and `test_air_nfm_trace: OK`, exit 0. Configured with the plan's command: CMake wrote only under the two worktree build directories; the main checkout's build was not touched.
- The failing test first: `test_air_nfm_trace.cu(8): fatal error C1083: Cannot open include file: 'nfm_trace.h'`.
- `pytest tool/plane/test_nfm_trace_report.py`: 2 passed.

## Byte checks (default build, untimed, under hold p2t10b; runs `p2/t10b/v4_55_k8_s7`, `p2/t10b/v4_55_k8_legacy`, 3 frames each)
- s7 against `p2/t9/v4_55_k8_s7`: `V4 VERDICT: IDENTICAL` (4 of 4 files, sheet.csv identical, 0 stats cells differ); `AIR LEDGER VERDICT: EQUAL` (30 rows, 38 columns).
- legacy against `p2/ref/v4_55_k8_legacy`: `V4 VERDICT: IDENTICAL`; `AIR LEDGER VERDICT: EQUAL` (309 rows, 38 columns).
- Outputs: `output/s7/p2/t10b/v4_*_compare.txt`, `v4_*_air_ledger.txt`.

## The two trace runs (untimed; `run.json` verdict "untimed", exit 0; E4 179 s, glide 152 s)
Reports: `output/s7/p2/t10b/e4_report.md`, `glide3_report.md`. E4 box 7 x 2 x 2 (`launch_e4.json` `box.domain_tiles` [7, 2, 2]), glide 7 x 3 x 2 (`teaser_glide3.json` `box.domain_tiles` [7, 3, 2], line 263-264; its `_comment` says 7 x 3 x 2 m), dx 0.00390625 from both ledgers' `# dx_band` header. The tables and the reading are in `doc/aero-s7-measurements.md` §3.3 "Task 10b". Overflow: 0 in both (largest step 325,824 and 379,572 records against the cap 1,000,000). Every step adapts (2-6 passes), so the report tool's with/without-adaptation line is not printed; the shares by pass count are in the finding.

## Candidate fix
None built or measured. A fix must complete the stencil at the domain's faces (a one-sided or extrapolated stencil, a clamp, or ghost values the grid does not carry); it changes the velocity of every sample of this class (2.7-3.4 % of the NFM samples), so it is neither neutral nor one line. The controller rules.

## GPU time and holds (clock)
- 13:57:05-13:57:19 (default tests, trace test); 13:59:24-14:00:38 (the two V4 runs: 5 s and 67 s); 14:06:24-14:09:54 (the whole air set); 14:10:10-14:15:43 (the two trace runs). No timed run, no marker present, no foreign process on the GPU at any start (tasklist and nvidia-smi checked). `owner_state.ps1` read 32,370-33,497 s idle with Style3D not running, read through the PowerShell tool (`powershell -File` inside my scripts is refused by the machine's execution policy; those echoes failed, harmless: I read the state by hand before each GPU step).
- The post-merge queue of Task 9 logged its end line at 13:56:25; my first GPU work (the test at 13:57:05) came after it. Before it I ran only `aero_run.exe` usage prints (exit 2) and the default build's trace test (exit 77), neither on the GPU.

## Concerns
- H item 6's figures (2.6 % glide, 3.7 % E4) are not reproduced on the first 0.2 s (3.36 %, 2.66 %): other windows, and the order of the two scenes reverses. Noted in the finding; no action.
- V4 byte identity was proved on the default build, not on the trace build (a diagnostic).

## Review fix round (the eight Minors)
1. `doc/aero-s7-measurements.md` §3.3 Task 10b table, "other" row: 1,996 (1.1e-5 % of all samples) and 3,280 (2.0e-5 %), 499 / 820 a stage.
2. The lattice sentence: half leaf cells, 0, 4, 8, 12, 16, 24 fine cells with E4's counts; the per-area sentence: 124 k to 266 k records a m^2, a factor 2.1, the floor the least.
3. A caveat sentence: the symmetric +-2 h test is an upper bound on the pure domain-end mechanism (2.3 % E4, 1.7 % glide of the boundary records 1 to 1.5 leaf cells from a lower wall); the conclusion stands.
4. "all but 428 (E4) and 276 (glide) at face level 2".
5. The passes sentence qualified (5- and 6-pass steps rise; confounded with time).
6. `src/air/nfm_trace.cu`: the guard is per begin_step (see the revised ruling above). Default build unchanged (inside `#ifdef`).
7. `tool/plane/test_nfm_trace_report.py` asserts the class x leaf-level line; `test/test_air_nfm_trace.cu` asserts per step that the class sums of `nfm_trace_hist.csv` equal the steps file's traced count. Trace build rebuilt; the result line is in the hand-back.
8. Scripts and logs copied to `output/s7/scripts/p2/t10b/` (the build, byte-check, test and run scripts with their logs; the runs' commands are `runs.sh`).
