# S7 phase 1 — Task 0 report: the instrument and the honest baseline

Worktree `E:\Github\aero_solver\.worktrees\s7-perf`, branch `s7-perf`. `output/` and `build/` are junctions to `H:\aero_output\s7-perf`
and `H:\aero_build\s7-perf` (since 2026-10-14 03:51). Report as of 2026-10-16 20:55 MDT (final).

## Status: DONE_WITH_CONCERNS

Every item of the brief is done on driver 610.88 except ncu's counters (the known gap, ruling 4). The timed queue
(`.superpowers/sdd/aero-s7-phase1-plan/scripts/redo_610b.sh`, log `output/s7/baseline/driver5.log`) ran from 2026-10-15 20:30 to
2026-10-16 16:53:54 and ended with `done`. Every kept timed run is idle under §4.1 and pinned to the measurement CCD (CCD1, logical
processors 16–31, mask 0xffff0000; spec v0.6 §4.1 item 4, R30). No process of mine is left running; no monitor is left. The completion
commit is e8a8e9c (doc §1 complete; N-3); N-1 and N-2 were 1cd716d.

**The headline numbers (610.88, CCD1):**
- Canary idle values (2026-10-15 22:18): launch 8.9 µs, PCG 21.89 µs/it, air 57.52 ms/step (spreads 1.12 / 0.35 / 3.75 %).
- **B1, the whole glide3, idle: 388.3 ms a step, 67.31 min per simulated second** — 11.9 % above the spec's fast-mode 60.2. Steps
  0–14,999: 357.2 ms (596.21's idle part: 359.9). B6, the whole teaser: 470.2 ms, 40.75 min per simulated second.
- The 40-frame windows: B2 375.1 ms (65.02 min), B1w 296.4 (51.37), B5 356.9 (30.93); against 596.21 +0.8 / +0.4 / +0.5 %.
- **δ_base** (B1 against the recorded run): every quantity under half its tolerance (largest: the centre at touchdown, 0.30), so the
  tolerances from Task 3 on are §3.2's table. check_glide PASS (ratio 3.597, flight 1.310 s, landing 2.36 s); every §3.3 invariant holds
  on B1, B6 and the three windows.
- **The two unknowns** (B3r): the Poisson iteration's latency share 0.429 (the `solve` ranges GPU-busy 0.571); `ms_pcg`'s queued
  non-PCG share 0.021 (the PCG kernel 0.961). Neither moves phase 1's range up.
- **The re-derived phase-1 budget**: 374.4–475.5 ms a step, **25.0–31.7 min per simulated second, 2.12–2.70×** over B1 (§2.5:
  21.5–29.0, 2.1–2.8×).
- B3 (plain 83a5db6 RelWithDebInfo) per step, whole-process totals: 14,614.5 launches, 0 graph launches, 1,206.2 syncs, 653.3
  allocations; GPU busy 0.681. B3r's totals equal B3's call for call and kernel for kernel; inside the `step` ranges 14,613.7 / 1,179.9
  / 594.9.

## Commits (0846a24..HEAD, mine, each with the Fable 5.1 trailer)

| commit | what |
| --- | --- |
| 976bef2 | Step 9: `tool/aero_v7.py` (`OTHER` += `test_duo`; `parse_canary`, `canary_within`, `window_check`), `tool/aero_s7.py`, `tool/plane/compare_glide.py`, their pytests, `app/aero_canary/{canary.h, canary.cu, main.cpp}`, `app/CMakeLists.txt` |
| d5f8f45 | the controller's three items: `split_run` (one name for the order test's runs), `--k-runs` naming an absent run, `report` finding counting runs by every name |
| f21e96a | Step 14: the NVTX instrument (`src/air/air_nvtx.h`; the §4.4 ranges; `-lineinfo` under RelWithDebInfo; `src/cirrus/IMPORT.md`'s two rows) |
| c6e4141 | `trace_report` on nsys's SQLite export (per range: the union of its windows, GPU busy, work launched inside and queued before, the PCG kernel's share; API calls inside `step`; launch shapes, theoretical occupancy) |
| 61dfb35 | the canary's statistics: medians after a warm-up |
| 38a25e4 | UTF-8 stdout, nsys 2024.4's "Kernel Name", the GPU sampled before each canary |
| 7cfec1d | `profile --against` |
| 7759a27 | every child's TEMP/TMP under `output/s7/tmp` |
| aeb70c7 | Nsight Compute with `NV_COMPUTE_PROFILER_DISABLE_STOCK_FILE_DEPLOYMENT=1` |
| 1a20f5c | the GPU and its driver in every `run.json`/`run.txt`, the idle record and a profile's report |
| 2baa3ad | `doc/aero-s7-measurements.md` §1 (first draft) |
| 88feb36 | review fixes I-1..I-4, M-1..M-9 (the canary gate, the idle window of 5 of 15, API names, a failed run not kept, the bounded waits) |
| ac8a62b | spec v0.5 (§4.1 item 2 and §4.4 as built, R29) |
| da60fc7 | doc §1 after the review (M-7) |
| b18d643 | the canary pinned to `output/s7/baseline/bin/aero_canary.exe` (the controller's ruling) |
| 1cd716d | the re-review's N-1 and N-2 |
| a38b29c | the measurement CCD: `aero_s7.py ccd`, every canary and timed child pinned (SetProcessAffinityMask, read back), the mask recorded, per-owner hold files, `aero_canary` in the process list; 88 tests |
| 4f98ec7 | spec v0.6 (§4.1 item 4, R30); doc §1.1's measurement CCD and its side table |
| e8a8e9c | doc §1 complete on 610.88: §1.2 runs, §1.3 δ_base, §1.4 profiles and the two unknowns, §1.5 on 610.88, §1.6 the budget, the status (N-3) |

Tests: `uv run --frozen --project tool/plane python -B -m pytest tool/plane/test_aero_s7.py tool/plane/test_aero_v7.py
tool/plane/test_compare_glide.py -q` → 88 passed at a38b29c. ctest on the NVTX build: 62/62 (`-E test_air_open_sides`). 485/485 byte
checks on both drivers.

Not mine and left uncommitted in the worktree (other tasks' work, as of 20:55): `tool/aero_s7.py` and `tool/plane/test_aero_s7.py`
(the `hold`/`release` commands and Task 3's `split_times`), and two hunks of `doc/aero-s7-measurements.md` (§1.1's "hold files"
paragraph with a `{T3_HOLD_END}` placeholder — the hold released the queue at 2026-10-16 11:52:47 — and §2.2's Task 3 sentence).

## What was built and run, with the outputs

- **Step 1** — the 83a5db6 copies (`aero_run_83a5db6.exe` c08afdd2…, `cs_run_83a5db6.exe` 6ea04249…, `air_run_83a5db6.exe` c0bb0f53…,
  `aero_run_83a5db6_rwdi.exe` 7e69fce5…); hashes and the src-equality check in `output/s7/baseline/binaries.txt`, with the pinned
  canary's SHA-256 (497b1f3d…) and provenance.
- **Steps 2–7** — the tools and the canary (above).
- **Step 8** — idle values on 610.88, CCD1: launch 8.9 µs, PCG 21.89 µs/it, air 57.52 ms (`output/s7/canary_idle.json`); on 596.21
  (side): 6.8 / 21.90 / 56.94 (`output/s7/canary_idle_drv59621.json`).
- **The measurement CCD** (ruling of 2026-10-15, R30): the topology read by `GetLogicalProcessorInformationEx` — CCD0 = LP 0–15 with
  96 MB L3, CCD1 = LP 16–31 with 32 MB. Five canaries pinned to each, alternating (22:13–22:16, `output/s7/affinity.json`,
  `output/s7/baseline/ccd.log`): CCD1 launch 9.0 µs, spread 3.3 % (PCG 0.8 %, air 0.7 %); CCD0 29.9 µs in 3 runs and 8.8–9.2 in 2
  (spread 70.6 %; air 69–71 against 52.5–54.4 ms). CCD1 chosen. Neither CCD reproduced the unpinned 5.8–6.6 µs launch mode.
- **Step 10 (B4)** — 485/485 identical, 0 cells, on both drivers and with the NVTX `cs_run.exe`; the six demos exit 0 (7,006 references).
- **Steps 11–12** — B2, B1w, B5 (40 frames), B1, B6 (whole) on 610.88, all idle (`output/s7/baseline/report.md`). Then `post.sh`:
  `delta_base.json`, `b1_vs_rec.txt`, `b1_vs_b1s.txt`, the check_glide and invariant files, `stages.md`.
- **Step 13** — the NVTX instrument (f21e96a).
- **Step 15** — B3 and B3r on 610.88, pinned (`output/s7/prof/b3_e4*`, `b3r_e4*`; 2026-10-16 12:42–12:47); the 596.21 profile kept in
  `output/s7/prof/drv59621/`.
- **Step 16** — ncu: the known gap (`ERR_NVGPUCTRPERM`). nsys's substitute table in doc §1.5, on both drivers (within 0.3 %).
- **Step 17** — doc §1 (e8a8e9c), every number with its driver; §1.6's arithmetic in
  `.superpowers/sdd/aero-s7-phase1-plan/scripts/budget_p1.py`, its output `output/s7/baseline/budget.txt`.

## Deviations from the brief, and why

1. **The canary's statistics.** Spec §4.1 item 2 said "3 steps", but single measurements spread 6.9–9.4 % on the idle machine. The canary now takes medians after a warm-up, with the longest measure first (R29).
2. **canary.cu's most vexing parse** was fixed with `static_cast<size_t>(n)`.
3. **aero_s7.py goes beyond the brief's code.** It adds `--force`, `--poll-s` and `--wait-h`; `_old<k>` and `_shared<k>` directories; the SQLite trace analysis; the child's TEMP on the data drive; the driver in run.json; the canary gate; the idle window of 5 of 15; the pinned canary; the measurement CCD; and per-owner hold files.
4. **nsys on Windows** runs with `--trace=cuda,nvtx --cpuctxsw=none`.
5. **The 610.88 redo** (ruling 2). The 596.21 runs are a side table (doc §1.8).
6. **The timed runs are pinned to one CCD** (ruling of 2026-10-15, R30). This is not in the brief. The launch round trip was bimodal unpinned, so the idle values could not be written.
7. **The budget re-derivation uses B1's measured anatomy as its baseline** rather than §2.5's fast mode. It follows the plan's rule for the Poisson iteration, applied to B1's 0.790 ms; the spec's 0.77 ms variant is given beside it.

## Concerns

- **The honest baseline is 11.9 % slower than the spec's denominator.** B1 runs at 67.31 min per simulated second against the spec's 60.2.
  - §2.4's targets are stated as factors, but its minutes, and the plan's "the baseline 60.2" in the cost-table step (plan line 8995), should use 67.31.
  - That is the controller's call.
- **Run-to-run spread above δ_base.** B1 and its first attempt (`shared1`) are the same binary, yet they differ by 0.0031 m/s in v at t_r. That is 0.61 of the tolerance and 4× B1's δ_base.
  - Height lost at 0.4 s differs by 0.0038 m (0.38 of the tolerance).
  - §3.2 defines δ_base as one difference, so the tolerances stand.
  - But a gate run may fail v at t_r on the process's own spread. §3.2's straddle clause (two accelerated runs) is the only relief.
  - Worth a ruling before Task 3's gate.
- **The canary's margin is thin.** On 610.88/CCD1 the launch round trip reads 9.1–9.3 µs before and after runs, against the idle value of 8.9, so 2–4.5 % of the 5 % margin is used up.
  - One canary (B6's first, 9.4 µs, +5.6 %) was refused, and its retry passed.
  - If refusals recur, the idle values may need re-measuring on a quieter desktop.
- **The CCD effect is only partly explained.** CCD0 is bimodal pinned (29.9 against 9 µs). The unpinned 5.9 µs mode is not reproduced by either CCD. S7's timings are CCD1's.
- **ncu needs the user's counter permission.** Without it the NFM pass's bandwidth, occupancy and stalls are unmeasured, and so is the hash-lookup share.
- **Hold files and sharing cost the queue about 14 h.**
  - B2's first pinned attempt was shared by the user's other project (`cs_run.exe` from the duo-solver session).
  - `HOLD.t3` held the queue 13.3 h, from 2026-10-15 22:36 to 2026-10-16 11:52, about 3 h of it with no GPU process running.
  - The B1 CUDA error of 2026-10-15 (`b1_glide3_shared2_cudaerr`, amid the user's jobs and nvlddmkm event 153) did not recur on the idle B1.
