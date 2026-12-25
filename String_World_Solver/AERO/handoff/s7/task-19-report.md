# Task 19 report: the cost table and the measurements document

Implementer: a fresh agent (Opus), 2026-10-24, in the worktree `.worktrees/s7-t19` (branch `s7-t19` from **1f38d69**, the phase-1 tree's
final code commit; `output/` a junction to the main checkout's), `output/s7/briefs/env.md` binding (CUDA 13.4, VS 2026, driver 610.88,
RTX 4090, the P-cores the measurement set). Plan: Task 19, `doc/aero-s7-phase1-plan.md` lines 8862-8966; brief
`output/s7/briefs/task-19.md` with this machine's corrections. Staging as the brief binds it: (1) the tool work and the consistency
pass, (2) the untimed measurements — done 2026-10-24, the PREPARED hand-back (1b992ac, 1f123d9; sections 1-8); (3) the canary study and
Step 2's timed cost runs on the controller's "the machine is yours" and (4) §2.5, §2.7, §2.6's final table and the windows' time cells
after Task 18's commit (00be347, 4f01bef) — done 2026-10-25 (sections 10-13). **Hand-back: DONE_WITH_CONCERNS** (section 14).

## 1. The state in ten lines

- **Step 1 done test first**: `cost_row(L, dt, A=None)` (the air ledger's `adapt_passes`, the mean a step; None without it), the
  report's "adaptation passes" cell after "Poisson a commit". The plan's case failed as expected (`TypeError: cost_row() got an
  unexpected keyword argument 'A'`) and passes.
- **The tool's extensions, each with its synthetic-trace case** (`tool/plane/test_aero_s7.py`): the frames' wall clock (D6's column),
  the Poisson iteration on the right period (`while_bodies`, `graph_spans`, `loop_iterations`, `poisson_gate`, `profile --graph-mode
  all`), the synchronising calls classed (`api_classes`: not waits, host round trips, blocking ≥ 50 µs, by part and sub-part of the
  step), `--hold WHO` for untimed runs and profiles. `test_aero_s7.py` **51 of 51**; the whole Python suite **547 passed, 32 skipped,
  6 failed** (the six asset-regeneration tests of the 2026-10-22 ruling, unchanged).
- **The Poisson gate on E4, the phase-1 tree at 1f38d69: met, ≥ 0.968** (the Robin solves; the commit's CG ≥ 0.982): the plain loop's direct
  kernels, 397.1 µs an iteration, over the graph-level spans, ≤ 410.3 µs an iteration; the node-level trace's own reading 0.809
  (Task 7's artifact reproduced: 408.8 µs in 505.4). **Found:** the node-level trace stretches the kernels inside a graph too (its body
  kernels are 0.996-1.010 of the graph-level span), so its kernel sums are not the numerator either (section 3).
- **The synchronisation gate on blocking calls** (the Release build of 1f38d69, 2 frames of E4, graph-level trace): **241.00 counted
  (= the counter's 241.01), 37.71 memsets and D2D copies, 203.29 host round trips, 51.26 blocking ≥ 50 µs**; by part: the shell's
  solves 128.9 (the CCD 64.2, the Newton record 22.9), the air's begin_step 94.2 (the labelling 33.7, the walls 13.4), the air's
  commit 10.3, the driver 4.6. Missed as counted and on the round trips (section 4).
- **The consistency pass of §2.1-§2.3 as far as the rows exist**: every §2.2 row recomputed from its run directories by `items` (equal
  to the digit); §2.1's glide comparison restated against the idle B1 (it quoted B1's first attempt's), B1's capped steps corrected;
  §2.3's heading; S3's paired spreads added; the `[E]` audit clean (section 5).
- **B6's in-run window check** measured along its run: the landing's PCG mix, not sharing; ruled (section 6).
- Nothing under `src/` changed; no committed scene touched. GPU work only under `HOLD.t19` (06:20:33-06:25:54 and 06:32-06:35:54).

## 2. The tool (tool/aero_s7.py, tool/plane/test_aero_s7.py)

| function / option | what | its case |
| --- | --- | --- |
| `cost_row(L, dt, A=None)`, `report_row`, `REPORT_HEAD` | §4.3's adaptation passes a step from `air_ledger.csv` (Step 1) | `test_cost_row_reads_the_adaptation_passes` (the plan's, verbatim) |
| `frame_clock(log)`, `wall_row(L, frames)`; the report's "frame clock" and "outside the step" columns; `items` prints both for the run and its before | the frames' wall clock a step from the runner's frame lines, and the time outside the ledger's step clock (D6's gain, Task 17's concern 1): `p1/t17/e4_2f_counts` 0.065 against its base's 0.184 ms a step | `test_frame_clock_from_the_runner_log`, `test_report_row_has_the_adaptation_passes_and_the_frame_clock` |
| `while_bodies(db, range)` | a node-level trace's CG graphs: N per launch (the count of the nodes run more than once), the body's busy time, the once-run nodes', the trace's own period, the body's kernels by name and the iteration's marker | `test_while_bodies_of_a_node_level_trace` |
| `graph_spans(db, range)` | a graph-level trace's CG graph executions (`CUPTI_ACTIVITY_KIND_GRAPH_TRACE`) per launch | inside `test_poisson_iteration_on_the_right_period` |
| `loop_iterations(db, marker, range)` | the plain loop's iterations as direct launches, marker to marker: the iteration's kernel time and the loop's own period | `test_loop_iterations_between_the_markers` |
| `poisson_gate`, `poisson_lines`, `poisson_report`; `profile --graph-mode node/graph/both/all/loop`, `--report` with `<prefix>_graph`/`_loop`, `--untraced RUN` | the gate's reading (section 3); the graph-level trace's cost against an untraced run by the ledger's event columns | `test_poisson_iteration_on_the_right_period` (a synthetic trace of each mode, the pairing over steps whose counts agree, the node-only and no-loop readings) |
| `api_classes`, `api_lines` (every profile's report prints them) | the counter's synchronising calls classed by nsys's own copy and memory kinds (its enum tables; nsys numbers memory kinds 0 pageable, 1 pinned, 2 device), by part, by sub-part and by call | `test_api_classes_of_the_synchronising_calls` |
| `trace_report`: graph executions counted as GPU time; a range's graph launches counted; the `solve` line says when it is not the iteration's | the per-range table no longer offers a graph-holding range's union fraction as the Poisson iteration's latency share | the existing `test_trace_report_from_the_sqlite_export` |
| `run --untimed --hold WHO`, `profile --hold WHO` | the wait ignores the caller's own hold (env.md: an untimed trace under its owner's hold); a timed run refuses `--hold` (release first) | `test_an_untimed_run_under_the_callers_own_hold` |

Test first: Step 1's case failed with the plan's `TypeError` before the edit; the five extension cases failed on missing functions
before theirs; the sub-part case was written with its code in one edit and then shown failing against the saved pre-edit module
(`KeyError: 'subgroups'`). A slip: the own-hold case first hung (the hold was compared by name, not path); I stopped my own pytest by
its task id (no other process touched), fixed `hold_path`, and it passes.

## 3. The Poisson iteration's GPU-busy fraction on E4 (the corrected method)

Runs (untimed, under `HOLD.t19`, 06:21-06:36): the RelWithDebInfo build of 1f38d69 configured and built in this worktree
(`build/win-relwithdebinfo-double`, the architecture **89** checked in the cache; only the `aero_run` target, 06:14-06:18; SHA-256
`1180e46b2bd36e91…`; it started at its first launch); E4's first 4 frames (156 steps; the steps from the 10th read):
`p1/t19/e4_4f_rwdi` (untraced, 41 s), `aero_s7.py profile --tag p1/t19/poisson --graph-mode both` (the node-level trace
`prof/p1/t19/poisson_e4` and the graph-level `poisson_e4_graph`), then `--graph-mode loop` (`poisson_e4_loop`: the graph-level trace of
`--set acceleration.air_cg_graph=false`), the report `--report ... --untraced p1/t19/e4_4f_rwdi` (`poisson_e4_report.json`). The four
ledgers agree on every step's sweeps and Poisson iterations, so the launches pair one to one.

| | the Robin solves | the commit |
| --- | ---: | ---: |
| the body's kernels an iteration, node-level trace | 408.8 µs (2,499 iterations of the 97 of 707 launches with a recorded body) | 407.8 (730 of 22 of 146) |
| the node-level trace's own period / its fraction | 505.4 µs / 0.809 | 504.3 / 0.809 |
| the graph-level spans over the iterations (an upper bound of the period) | 410.3 µs (the 97 launches, 23 steps) | 403.9 (22, 22) |
| the node-level kernels over that period | 0.996 | **1.010** |
| the iteration's kernels as the loop's direct launches (marker `NegativeLaplacianSameLevel128Kernel`) | 397.1 µs (2,459 iterations) | 396.8 (708) |
| **the fraction, the direct kernels over the graph-level period (a lower bound)** | **≥ 0.968: met** | **≥ 0.982: met** |
| the graph-level run's Robin solves against the untraced run (`robin_ms`, CUDA events) | 53.96 against 53.18 ms a step, **+1.5 %** | |

The method as the brief wrote it (the node-level trace's kernels over a period from events or a graph-level trace) needed two
corrections, each found by measurement:

1. **A graph's kernel durations from the node-level trace are not usable as the numerator.** Over the right period its kernel time
   is 0.996 (Robin) and 1.010 (commit) of the whole graph span, while the direct kernels outside graphs agree between the node- and
   the graph-level runs within 0.3 % (the `nfm` range's kernels 2,547.7 against 2,554.1 ms over the window in the two exports'
   `_nvtx_kern_sum.csv`, `WallCrossingsKernel` 694.3 against 694.1, P2G 241.7 against 241.6): the same clocks and work. (Corrected in
   fix round 1: the first text quoted 2,883.5 / 2,889.8 ms, every direct `LaunchVoxelsOnAllTilesHelperKernel` of the window and not the
   NFM pass alone, and said "no real kernel time can be above 1" — two runs cannot tell a stretched kernel from a period without
   idle.) So the numerator is the plain loop's direct launches (A4: the same
   kernels, inputs and order; an iteration of the loop runs 72 kernels, the graph's body the same 72 and `CgStopKernel`, so the
   graph's own kernel time is at least the loop's and the bound is
   conservative).
2. **The events.** nsys's export holds the `cudaEventRecord` calls but no GPU timestamp (`CUPTI_ACTIVITY_KIND_CUDA_EVENT` reads 0 in all
   11,230 rows), and a launch-by-launch fit of each graph's idle on its iterations is ill-conditioned on E4 (25 or 26 iterations in nearly
   every Robin solve; the first fit gave negative slopes). So the period is the graph spans over their iterations (an upper bound: the
   prologue and epilogue counted in), and the events enter through the ledger's `robin_ms` (Task 16's CUDA-event intervals): the
   graph-level run's Robin time is the untraced run's +1.5 %, within M-3's 5 % — the device-side `%globaltimer` stamps (M-3's exclusion
   test, a `src/` change this task may not make) are not needed.

## 4. The synchronisation gate on blocking calls

`aero_s7.py profile --tag p1/t19/sync_rel --binary build/win-release-double/Release/aero_run_t17f1.exe --frames 2 --graph-mode graph`
(the frozen runner of 1f38d69, SHA-256 `14803c607b4684cd…` as the ledger records it; untimed, under the hold), `api_classes` over the 68
steps from the 10th (`prof/p1/t19/sync_rel_e4_graph_report.json`):

| a step | counted | memsets, D2D (not waits) | host round trips | blocking ≥ 50 µs |
| --- | ---: | ---: | ---: | ---: |
| the shell's solves (the CCD 64.24 / the Newton record 22.94 / the rest 41.71) | 128.88 | 36.71 | 92.18 (55.06 / 22.94 / 14.18) | 33.81 (9.37 / 22.94 / 1.50) |
| the air's begin_step (the labelling 33.71, the walls 13.44, the reseeding 6.59, the particles 5.47, P2G 5.21, the gauge 3.44, the adaptation 3.35, the rest 23.00) | 94.21 | 1.00 | 93.21 | 10.46 |
| the air's commit | 10.32 | 0 | 10.32 | 2.41 |
| the shell's commit, the sheet state | 3.00 | 0 | 3.00 | 0 |
| the driver | 4.59 | 0 | 4.59 | 4.59 |
| **total** | **241.00** | **37.71** | **203.29** | **51.26** |

The gate (≤ 70) is missed on every reading (fix round 1, the review's I-1): these are the counting run's values at its 22.9 Newton
steps and 4.6 solves a step; the blocking calls hold one a Newton step (the record) and the counted ones grow by 5.81 a Newton step and
1.16 a solve, so the blocking count is at least 57 on the cost window and about 74 on E4 whole (Task 16's review on 53af117: 205.3 and
51.4; the two fewer round trips are Task 17's downloads). The decision points for phase 2's plan are named in §2.6 of the measurements
document (written there).

## 5. The consistency pass of §2.1-§2.3 (as far as the rows exist)

- **§2.2**: every row recomputed with `aero_s7.py items` from its run directories — Tasks 3 (and the teaser window), 5, 6, 7, 8, 12, 13,
  14 windows and the counting runs of 9, 10, 11, 15, 16 (and its base), 17 (and its base): **equal to the digit**. Task 2's directory is
  the old machine's and did not travel: its row's driver cell held the driver's version (610.88), now "—" with the note. The windows of
  Tasks 9, 10, 11, 15, 16 (and its base) and 17 **do not exist yet** (every attempt refused by the canary): their cells stay "window
  pending" until queue 10 or the controller runs them (stage 4).
- **§2.1**: the C = 0.5 row quoted the comparison against B1's first attempt (05:35); restated against the idle B1
  (`p1/t3/glide3_c05/compare.json`, 08:13: ratio Δ 0.036, touchdown Δ 0.055 of 0.06, the point 0.154 m, the pitch 1.16°, v_release
  0.0012) with the first beside; the references' paragraph now gives the idle B1 (3.615, 2.370 s, 1.320 s) and the pair's spread;
  the invariants' paragraph said "B1 13" — the idle B1 caps 1 step (step 24,940), its first attempt 13 (from 24,542), the legacy
  diagnostic 1 (step 8,787), recounted from the ledgers. The cost numbers of the step's share recompute (`report`).
- **§2.3**: the heading "The capture results and the per-task checks"; Task 14's graph counts read from the runs' "newton graph" lines,
  Task 15's crosscheck table from the runs' summary lines, D7's 99.5 % and A15's E4 rows recomputed from their ledgers: all equal. S3's
  paired spreads (the review's 1,103 solves) and the launch-order range +2.2 to +2.9 % added from `p1/t15_review/*`.
- **`[E]` audit**: `grep -n "\[E\]"` listed one mark, the plan's estimate in Task 17's paragraph (not the spec's): reworded "the plan's
  estimate"; the audit now lists none (the §2.5 and §2.7 text of stage 4 will mark the spec's estimates it quotes).

## 6. B6's in-run window check

Measured along `baseline/b6_teaser_shared1` (its ledger): `robin_ms` a Poisson iteration within −6.3 to +4.2 % of the run's median in
every window; `shell_ms` a PCG iteration **+17.6 % at steps 8000-8999**, where the PCG iterations a Newton step halve (276-356 before,
135.8 there: the landing); with the mix fitted (`shell_ms` on Newton steps, PCG iterations and solves over the whole run) that window is
+5.0 %. Both canaries within the band, no process seen. Written into §1.9's B6 bullet with the ruling below.

## 7. Rulings

- Ruling: the Poisson iteration's kernel time is the plain loop's direct launches (`acceleration.air_cg_graph=false`), not the
  node-level trace's in-graph kernels — why: measured, the node-level trace stretches a graph's kernels (the commit's above the whole
  graph span) while direct kernels agree across runs to 0.3 %; A4 makes the loop's kernels the graph's — cost if wrong: a graph kernel
  slower than its direct launch by x % moves the bound by x %; it would take 12 % to cross 0.85.
- Ruling: the period is the graph spans over their iterations (an upper bound), not a fit of the idle on the iterations — why: E4's
  solves run 25 or 26 iterations, the fit is ill-conditioned (it gave negative slopes) — cost if wrong: none for the gate (the bound is
  conservative); the iteration's exact idle stays unresolved below 3 %.
- Ruling: the events enter as the ledger's `robin_ms`, an untraced run's against the graph-level run's (+1.5 %); the `%globaltimer`
  exclusion test is not run — why: the export has no event timestamps, M-3's 5 % criterion is met at the step level, and the stamps
  need a `src/` change this task may not make — cost if wrong: a per-iteration perturbation of the graph-level trace hidden in a 1.5 %
  step-level agreement, at most about 2 % of the period.
- Ruling: the profile and the untimed run take `--hold WHO` (the caller's own hold ignored by their wait) — why: env.md puts an
  untimed trace under its owner's hold and the tool's waits blocked on it — cost if wrong: none (a timed run refuses the option).
- Ruling: the synchronising calls are classed by nsys's own enum tables (a memset of device memory and a D2D or P2P copy are not waits;
  every other counted call is a host round trip; blocking means a host duration of 50 µs or more) — why: the runtime returns after
  enqueueing a device memset or a D2D copy; the controller's wording is "50 us or more" — cost if wrong: a pinned-memory memset counted
  as a round trip (none in E4's trace).
- Ruling: the synchronisation trace is the frozen `aero_run_t17f1.exe` (1f38d69's Release runner, SHA-256 as the ledger), graph-level,
  2 frames — why: the same source as a fresh build, no build needed, and a graph-level trace adds no idle at the body launches — cost
  if wrong: none.
- Ruling: D6's column is the frames' wall clock a step (the runner's frame lines over their steps) with the time outside the step clock
  beside it, in `report` and `items` — why: Task 17's concern 1 (D6's gain lies outside `total_ms`) and the review's adopted ruling —
  cost if wrong: the frame lines exclude each frame's flush and export (as Task 17 measured), which the column does not show.
- Ruling: §2.1 quotes the comparison against the idle B1 (08:13) with the first attempt's beside — why: the ledger's 08:20 entry made
  the idle B1 the reference; the doc still quoted 05:35's — cost if wrong: none.
- Ruling: the in-run window check stays as the protocol has it; B6's row stands, marked "judged shared by the in-run check alone; the
  landing's PCG mix"; Task 18's whole-teaser run judged shared the same way is read the same way with its windows' numbers — why: the
  measured cause is the scene's work mix (+5.0 % with the mix fitted), both canaries passed; a protocol change inside the phase would
  re-judge every run — cost if wrong: a sharing episode hidden in a teaser's landing window; the canaries after the run bound it.
- Ruling: the rulings go into this report and §1.9/§2.6 of the measurements document, not into `handoff/s7/phase1-ledger.md` on this
  branch — why: the ledger is the controller's live file on `s7-perf` (newer than this branch's copy); editing it here would conflict at
  the merge — cost if wrong: the controller copies the lines.
- Ruling: the RelWithDebInfo build is the `aero_run` target alone — why: the profile runs only `aero_run` — cost if wrong: none.

## 8. Concerns and notes

- **A node-level trace's kernel sums inside graphs are not kernel time** (section 3). Every per-range figure from a node-level trace of
  a range that holds graph launches (Task 7's `t7_e4_report.json`, the Newton graph's ranges) carries both nsys effects (the body-launch
  idle and the stretched kernels); B3/B3r (no graphs) are unaffected. `trace_report`'s `solve` line now says so.
- **The windows** (Tasks 9, 10, 11, 15, 16 ×2, 17): none exists yet; queues 6-9 exhausted their canary tries in the fast regime (5.8 µs)
  this morning; queue 9's Task 11 window waited on my hold twice (06:20-06:26, 06:32-06:36), as the protocol intends. Task 15's stale
  waiter (`p1/t15/e4_40f`, PIDs 23516/12876) still polls (Task 15's review M-6): when its window exists, its `run.json` `head` decides
  which kernel it measured (stage 4 checks it).
- My build (06:14-06:18) and a full pytest run (06:06-06:13) ran while queue 8's canary tries ran (no marker stood, env.md allows a
  build then; every try was refused at 5.7-5.9 µs, the fast regime).

## 9. Stage 3 and 4's start (2026-10-25 17:16)

`s7-perf` at 4f01bef merged into `s7-t19` (**acb8795**, no conflict: Task 18's gate and report, the controller's canary rulings 95ff637
— the launch round trip's band 10 % — and 25151b8 — the air step's band after a run 10 %); `test_aero_s7`, `test_aero_v7` and
`test_compare_glide` 107 of 107. The binary of the timed runs: the main checkout's Release build from clean of 1f38d69 (`aero_run.exe`,
SHA-256 `3add7084f4dcf2f7…`, Task 18's), the same before and after the runs; my RelWithDebInfo build of 1f38d69 for the ncu probe.

## 10. Stage 3: the canary study

**Runs** (all under §4.1's start condition, the original canary `output/s7/baseline/bin/aero_canary.exe` pinned to the P-cores; GPU work
under `HOLD.t19` 17:18-17:22, then between the windows): 20 canaries before any run (17:19-17:21), and 16 one a minute for 15 minutes
after each of the three cost windows (17:49-18:05, 18:19-18:35, 18:51-19:06), each with nvidia-smi's temperature, SM clock, power,
utilization and the CPU's `% Processor Performance` (`output/s7/p1/t19/canary/study_idle.jsonl`, `recovery.jsonl`; the driver
`scratchpad/t19/canary_series.py`; the summary `output/s7/p1/t19/analysis.json`).

| measure (68 canaries) | range | median, against idle | within 5 % | within 10 % |
| --- | --- | --- | ---: | ---: |
| the launch round trip (idle 7.7 µs) | 8.0-8.9 µs | 8.2 (+6.5 %) | 11 | 66 |
| the PCG (idle 21.77 µs an iteration) | 21.78-22.12 µs | 21.92 (+0.7 %) | 68 | 68 |
| the air step (idle 57.45 ms) | 55.98-68.73 ms | 61.09 (+6.3 %) | 23 | 55 |

- **No monotone decay**: the GPU 43-54 °C (2,745 MHz after 59 of the 68 canaries, 2,565-2,730 after 9) and the CPU at 210-222 % of
  base; after each window the first five minutes' medians against those after ten: the air 60.9 / 60.6, 57.3 / 62.3 (8.7 % apart, low
  first: not a cool-down) and 63.0 / 63.6 ms; the 20 before any run read the same distribution. (Fix round 1: the first text said
  "equal" and "at its full 2,745 MHz at every canary".)
  Task 18's refusals after its 1-2 h runs (+6.4 to +20.2 % at 120 s, not monotonic) are this distribution's tail.
- **The runs do not see the excursions**: `p1/cost/b2_e4_40f`'s first attempt, judged shared by one canary after (the launch 9.2 µs,
  +19.5 %), ran 504.7 s, its idle repeat 505.4 s; `b1w_glide3_40f`'s (the air +14.7 %) 380.0 s, its repeat 380.8 s; queue 10's triples
  agree within 0.6 %; the evening's E4 window equals the night's (505.4 against 502.8 s, the same tree).
- **The protocol's own idle test would accept a re-take** (eight windows of 5 consecutive canaries within 5 % among the 20: e.g. the
  first five, the air step 4.2 %, the launch 2.5 %; medians 8.1 µs, 58.3 ms). I first wrote the opposite in the document and corrected
  it before the commit (the agreement test is the spread among the five, not the distance to the old values).
- The ncu probe (19:07-19:08, under the hold): `ERR_NVGPUCTRPERM` — this user may not read the GPU's performance counters, as on the old
  machine; the probe's air run then failed (the profiled kernel not run). Not retried: the owner's setting.

## 11. Stage 3: Step 2's timed cost runs

`stage3.sh` (`scratchpad/t19/`), 17:22-19:06: each window `aero_s7.py run p1/cost/<name> --scene ... --frames 40 --binary <the Release
aero_run.exe> --repeats 2` (the tool's marker raised; nothing else running beside it, I did no computation while a window ran — one light probe of mine, a `typeperf` sample and a module import at 17:34:55-17:35, fell between two canary tries before the E4 repeat, the try at 17:35:00 refused at +10.0 % on the air step, in line with the tries before and after it: +13.4, +11.6 %), then
the recovery series under the hold; the counting run `p1/cost/b2_e4_40f_counts` (2 frames, `--api-counts --untimed --hold t19`, 20 s);
`report` as the plan writes it into `output/s7/p1/cost/table.md`.

| run | attempts | kept | ms a step | min per sim. s | its baseline | factor |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| `p1/cost/b2_e4_40f` (E4) | `_shared1` (17:22-17:30, the launch after +19.5 %), the repeat after 5 refused canaries before | idle, 17:41-17:49, 505.4 s | 322.9 | 41.98 | B2 61.99 | 1.48× |
| `p1/cost/b1w_glide3_40f` (the glide, 40 frames) | `_shared1` (18:06-18:13, the air after +14.7 %), the repeat at once | idle, 18:13-18:19, 380.8 s | 243.1 | 31.61 | B1w 49.13 | 1.55× |
| `p1/cost/b5_teaser_40f` (the teaser, 40 frames) | 6 refused canaries before (the air +7.0 to +12.1 %, the launch 9.0 µs once) | idle, 18:46-18:51, 269.3 s | 335.2 | 22.35 | B5 29.75 | 1.33× |
| the counting run `b2_e4_40f_counts` | untimed | 20 s | — | — | — | syncs 241.0, launches 2,129.7, graph launches 29.6, allocations 0.09 (2 frames, before any landing) |

Every window: no other simulation process in any poll, the in-run check within, the canary after within the bands at the kept attempt;
D7 99.4-99.5 %; D6's "outside the step" 0.04 ms a step (the baselines' 0.39-0.45).

## 12. Stage 4: the document

- **§2.2**: the six pending rows from queue 10's windows, recomputed by `items` with the brief's `--before` (Task 9 331.9, Task 15 396.5,
  Task 10 324.1, Task 16 320.6 against its base 324.8, Task 11 322.9, Task 17 321.3 ms a step — the controller's numbers to the digit),
  each with its frozen runner, its kept attempt's verdict and its shared attempts; Task 15's window measures the pipelined kernel as built
  (the shell +6.2 ms, +3.4 %); Task 17's D6 in the frame clock (outside the step 0.187 → 0.042 ms a step); the phase-1 tree's own row (the
  cost window); a note on the paragraphs that call the windows pending; D7 on the windows in §2.3.
- **§2.5**: the cost table (the six runs with each scene's own baseline and factor), the headline (the glide whole 43.82 min per
  simulated second against B1's 65.21, 1.49×; 60.2 beside, 1.37×), the target missed, the budget missed and why (C = 0.5's 7,800 steps
  against the budget's 4,000), the per-stage comparison with §2.5's and §1.6's phase-1 columns, the floor against the measured air
  (6.2 min per simulated second of the air's own GPU work at C = 0.5; 45 % of the step the air's).
- **§2.6**: the gates table in the readings ruled — the allocation gate as eef37ef reads it since the fix round's merge ("met over the
  flight and missed on the floor until Task 16b", the counting runs' 6 logged growths at steps 10-11 before any landing) with the sites; the
  synchronisation gate missed as counted (241) and on the round trips (203.3), 51.3 blocking; the Poisson iteration ≥ 0.968, met; the
  adaptation 5.96 / 6.06 / 6.33 ms, met; ncu refused on this machine (a gap).
- **§2.7**: the seven items of §4.6.1 with the brief's additions (the landing's capped steps and the touchdown margin; the silent-zero
  NFM samples with the glide's 2.6 %; the timed reseeding 2.40 ms against §8.2's 1 ms; the recentring-flag skip; the w_c download; the
  cooperative residency and the TDR; phase 3b deferred by cause (b); S3 not adopted; the decision points) and phase 2's budget at C = 0.5:
  13.0-21.5 min per simulated second on the factor path, 17.1-24.1 with block-Jacobi (3.0-5.0× / 2.7-3.8× over B1).
- **§1.6** the budget against the measurement; **§1.9** the protocol notes (the canary study and the window-check study with the proposed
  rules); the `[E]` audit: only the spec's estimates, each named as the spec's.

## 13. Stage 3 and 4's rulings and readings

- Ruling: the idle values are not re-taken although the protocol's test would accept a re-take — why: the controller's instruction of
  2026-10-25, and the air step's measured range (55.98-68.73 ms) makes any five-repeat median a draw — cost if wrong: refusals continue
  under the 5 % before-band until the controller rules on the bands.
- Ruling (proposed to the controller, not applied to the tool): the air step's band 10 % before a run as after; the launch 10 % before
  and after; the PCG 5 %; the canary after a run judged on the median of three canaries 60 s apart; no cool-down wait — why: 68 canaries
  on the quiet machine (the 5 % before-band refuses 45 of them, 10 % 13), no recovery curve after a window, every excursion a single
  canary, the runs' times equal within 0.2 % across a shared attempt and its repeat — cost if wrong: a sharer whose effect on the canary is
  under 10 % goes unseen by the canary (the in-run check and the process list remain).
- Ruling (proposed): the in-run window check from step 1,000 with the shell's quantity over its run-wide work-mix fit — why: the glides'
  first window is the air's start-up (0.83× a Poisson iteration) and the landings' the PCG mix; every whole run of this machine passes
  the proposed check (the worst windows within ±9.6 %) — cost if wrong: a sharing episode inside a run's first 1,000 steps is seen by the
  canary and the process list only.
- Ruling: the headline is the glide whole (Task 18's two runs, 43.82 min per simulated second, 1.49×) as the brief names it, reported
  with its "shared" mark and the reasons, beside the protocol-idle 40-frame glide window's 1.55× — why: the shared verdicts are the
  systematic start-up window and a single canary each (no other process in their 1,191 and 1,207 polls), and the window confirms the factor — cost if wrong: a
  headline 1-3 % off; the controller may prefer to quote the window's factor.
- Ruling: phase 2's budget is re-derived at C = 0.5 with the shell's non-PCG part bounded both ways (all per Newton step, all per solve)
  — why: a fit gives a negative per-solve coefficient (collinear with the Newton steps) — cost if wrong: the ranges are wider than a
  split would give; the ends are stated.
- Ruling: the ncu table is reported as not measured (`ERR_NVGPUCTRPERM`) after one probe — why: the counters' permission is the owner's
  system setting; more runs measure nothing — cost if wrong: none; §8.2.1's input waits for the permission.
- Ruling: `ncu --hold WHO` (the caller's own hold ignored), as for `profile` and the untimed `run` — why: env.md's hold around a GPU
  probe — cost if wrong: none.
- Ruling: the time cells of Tasks 9, 10, 11, 15, 16 and 17 are queue 10's kept (idle) attempts under the controller's two rulings, with
  the shared attempts named — why: the windows the brief names; their verdicts are the controller's annotations — cost if wrong: none for
  the factors (the attempts agree within 0.6 %).

## 14. Hand-back

**DONE_WITH_CONCERNS** (as handed back at b178e9e; the fix round's state in section 15). The concerns: (1) the headline 1.49× misses
the target 6-8× and the budget 2.1-2.8× — the step policy's C = 0.5 is the cause (§2.5), a finding for the owner, not a merge criterion;
(2) the glide's whole-run timings carry the tool's "shared" verdict at the time (after the fix round: undetermined under the final rules,
idle by the controller's reading); (3) the synchronisation gate is missed on every reading (the blocking count scales with the Newton
steps: section 15, I-1); (4) the ncu table is a gap until the owner grants the counters; (5) the silent-zero NFM samples stay open
(`particles_erased_outside` is closed by Task 18's fix round eef37ef: the landing's exposure, within at equal time since the touchdown);
(6) Task 18's review ran in parallel: its fix round eef37ef changed §2.4's A15, capped-step and allocation readings, merged here.

Commits on `s7-t19`: 1b992ac (the tool), 1f123d9 (PREPARED: the document and this report), acb8795 (the merge of `s7-perf` at 4f01bef),
and the closing commit of Step 6 (the tool's `ncu --hold`, the document's §2.2, §2.5-§2.7, §1.6 and §1.9, this report; its hash in the
hand-back message).

## 15. Fix round 1 (the review `handoff/s7/task-19-review.md`, C/I/M 0/5/15; the controller's rulings of 2026-10-25 20:05)

No GPU, no build. The commits on `s7-t19`: **63b0a86** (the merge of `s7-perf` at 061814b) and the fix round's commit (its hash in the
hand-back). The tool's tests: `test_aero_s7.py`, `test_aero_v7.py`, `test_compare_glide.py` **117 passed** (109 before the round, the
eef37ef merge's two included; 8 new cases, 6 existing cases updated to the ruled behaviour). The whole Python suite: **563 passed, 32 skipped, 6 failed** (the six
asset-regeneration tests of the 2026-10-22 ruling). Line numbers are the files' at the fix
commit (`doc/` = `doc/aero-s7-measurements.md`).

| item | | where |
| --- | --- | --- |
| 1. merge `s7-perf` 061814b; §2.6's allocation row eef37ef's reading plus the growth sites; the A15 row eef37ef's | addressed | 63b0a86; `doc/`:1330 (the allocation row: "met over the flight and missed on the floor until Task 16b; re-read after it", the counting runs' air sites, the cost windows' coupled calls at steps 165-166 etc.), `doc/`:1338 (A15); the tool tests after the merge 109 passed |
| I-1: the blocking count with its Newton-step dependence; "met on the blocking calls" removed everywhere | addressed | `doc/`:1331 (the gate row: 51.3 at the counting run's 22.9 Newton steps; counted 102.4 + 5.81 a Newton step + 1.16 a solve; at least 57 on the cost window, 58.5-59.8 the glides whole, 65 the teaser whole, about 74 on E4 whole; "missed on every reading"), `doc/`:1404 (the paragraph), `doc/`:1508 (§2.7's decision points), `doc/`:1265 (§2.5's counts line); report §4 and §14; the numbers from `p1/cost/b2_e4_40f_counts` and the runs' ledgers (`scratchpad/t19/fixnums.py`) |
| I-2 (the review's numbering): the whole-run check, as ruled, in the tool with tests; the re-judgements recorded | addressed | `tool/aero_v7.py`:155 (`WHOLE_RUN_STEPS`, `START_UP_STEPS`, `FIT_COND_MAX`), :215 (`whole_run_check`: from step 1,000 for runs of 2,000 steps or more; the shell over a no-intercept fit on the Newton steps and the PCG iterations, the coefficients non-negative, rank 2, the scaled condition under 1,000, else "median after start-up (the fit ill-conditioned)"; the 15 % tolerance; the record's note on steps 0-999); `tool/aero_s7.py`:1814 (`run_window_check`), :2038 (`run_one` records `window_check`), :1821 / :1866 (`rejudge`, `cmd_rejudge`: run.json's `rejudged` beside the verdict at the time); tests `test_aero_v7.py`:712, :734, `test_aero_s7.py`:243, :1030; the re-judgements of 11 whole runs (§2.4's new table, `doc/`:1069; each run.json, the verdicts at the time unchanged, checked against backups); `doc/`:442-453 (§1.9's rule and what it cannot see) |
| I-3 (the review's numbering): the bands and the medians of three, as ruled, in the tool with tests; §1.9 the canary's power and the idle values | addressed | `tool/aero_v7.py`:143 (`CANARY_TOL_BY_KEY`'s air 10 %; the after-table kept, equal), :199 (`canary_median`); `tool/aero_s7.py`:110-113 (`CANARY_TRIES` 3, `CANARY_SAMPLES` 3, `CANARY_SAMPLE_GAP_S` 60), :1876 (`canary_samples`), :1889 (`canary_gate`: each try the median of three), :2027 (`run_one`: the after-run median of three, both samples recorded); tests `test_aero_v7.py`:117, :694, `test_aero_s7.py`:395, :1010 and the updated cases; `doc/`:427-441 (the final rule, the idle values re-taken at phase 2's start, the power — corrected in fix round 2, section 16: +5 % passes 21 % of the median-of-three checks, 29 % of single canaries —, the guards the process list and the in-run check, the runs' times unmoved 0.2 %) |
| I-4: the two glides cannot be re-judged; the controller's reading | addressed | `doc/`:1086 (§2.4), :1277-1278 (§2.5's table cells), :1286-1292 (the headline) |
| I-5 and the 21 stale places | addressed | A15 (5): §2.4's rows are eef37ef's after the merge, `doc/`:1338, :1489 (§2.7 item 6), report §14; the allocation gate (9): `doc/`:528 (Task 16's row), :820 (its paragraph), :1330 (the gate row), :530-531, :858, :1265 (the counting runs' cells "before any landing"), report §11's table; the tree's name (7): `doc/`:269, :465, :531, :1252, :1478, report §1 ("the phase-1 tree at 1f38d69, before Task 16b's fix, which follows it and which the tag's tree will include") |
| M-1 the mean 43.82 | addressed | `doc/`:269, :1286, :1317, :1536; report §12, §13 |
| M-2 the h exponent 0.76 (B1's mean step 9.615e-5 s, h ×1.333); the garbled sentence | addressed | `doc/`:271, :1308, :1453 |
| M-3 "inside this table's" | addressed | `doc/`:269 ("below this table's 374.4-475.5 ms, which are for a step 1.95 times as long") |
| M-4 a per-simulated-second column | addressed | `doc/`:1306-1318 (every stage above per simulated second: the shell 23.8 against 14.6-18.8 ...) |
| M-5 the legacy-step glide | addressed | `doc/`:1279 (the row: 296.9 ms, 51.46 min, 1.27×), :1292 (the step policy's share: 1.27× the items', 1.17× the step's) |
| M-6 the smoother's and the helper's shares | reproduced and corrected | `doc/`:1467: 66 % and 8 % (`ResidualAndRestrict128Kernel` 9 %) of the loop's iteration kernels, 16,866 iterations of the Robin solves from step 10, from `prof/p1/t19/poisson_e4_loop.sqlite` (the first text's 51 % / 28 % divided by the whole trace's kernel time, the NFM pass's helper launches included); the loop's 72 kernels and the body's 73 |
| M-7 the NFM total and "no real kernel time above 1" | reproduced and corrected | `doc/`:1381 (the `nfm` range 2,547.7 / 2,554.1 ms from the two `_nvtx_kern_sum.csv`; the inference stated as the review frames it); report §3 |
| M-8 the coupled ledger's growth calls on the cost window | addressed | `doc/`:1330 (E4's 6 at steps 165-166; the glide's 110, the teaser's 94) |
| M-9 B1's outside-iterations figures labelled | addressed | `doc/`:1310, :1311 |
| M-10 the polls, the speeds, the clocks, S3's quantiles | addressed | report §13 (1,191 and 1,207 polls), `doc/`:1086; `doc/`:1486 (4.96 / 5.005 / 5.45 / 5.50 m/s); `doc/`:415 (59 of 68 at 2,745 MHz); `doc/`:1001 (1.01e-3, 5.02e-3 from the paired run's log) |
| M-11 the missing cases; the usage | addressed | `test_aero_s7.py`:1058 (`poisson_report`'s tracing cost), :1076 (`items`' frame clock), :1084 (`profile`/`ncu --hold`); `tool/aero_s7.py`:28, :40 (the usage of `rejudge` and `ncu --hold`) |
| M-12 the shared attempts' rows; `table.md`'s factors | addressed | `doc/`:1272, :1274 (the rows), :1252-1256 (the note: `table.md` written again with them, its column against B2 for every row); `output/s7/p1/cost/table.md` |
| M-13 the pending paragraphs; the blank lines | addressed | `doc/`:703, :724, :749, :789, :841, :876; :1326, :1435 |
| M-14 B6's repeat | addressed | `doc/`:1278 (40.56 min, the teaser whole 1.39-1.42×), :1299 |
| M-15 the tree's name | addressed | with I-5's seven places |

**The re-judgements** (`aero_s7.py rejudge`, 2026-10-25; superseded by fix round 2, section 16: every timed run reads "undetermined (one
canary where the rule takes three)"): first written as idle under the final rules for the legacy-step glide, E4 whole, B1's first
attempt, B6's first attempt (the row), and (already idle) the teaser, B1, B6's killed repeat; undetermined for Task 18's two s7 glides
(one canary after each, outside its band; the rule takes three); untimed with the window check within for Task 3's two diagnostics.
No whole run needed the fallback (the fits 0.63-1.86 ms a Newton step and 22.1-25.5 µs a PCG iteration, the scaled condition 3.2-11.3).

**Rulings of the fix round** (`Ruling: what — why — cost if wrong`):
- Ruling: the canary before a run and after it are always the median of three (not "two more only when the first is out") — why: the
  controller's message of 2026-10-25 ("each the median of three canaries taken 60 s apart"); the conditional form is the more lenient
  one the review computed — cost if wrong: two minutes more per run.
- Ruling: the fit for the whole-run check is over the steps from 1,000 (not the whole run) — why: the steps before are the start-up the
  check leaves to the canary; a fit that includes them would carry the start-up into the normaliser — cost if wrong: none measurable (the
  re-judged runs pass either way).
- Ruling: the fallback's conditioning threshold is a column-scaled condition of 1,000 with rank 2 required — why: the runs of this
  machine read 3.2-11.3, and a rank-1 (constant) design is the degenerate case the test pins — cost if wrong: a borderline fit judged
  by the shell's PCG quantity, marked.
- Ruling: `rejudge` writes a new run.json field and never the verdict, the canaries' "undetermined" when one canary outside its band
  stands where the rule takes three, "untimed" runs judged by the window check only — why: the brief's "never overwrite the verdict at
  the time" — cost if wrong: none.
- Ruling: §2.4 carries the re-judgement table (the verdicts are §2.4's), §2.5 and §1.9 refer to it — why: one place for the record —
  cost if wrong: none.
- Ruling: `table.md` is written again with the shared attempts, the legacy-step glide and B6's repeat (the plan's "rows kept as shared
  beside the idle ones") — why: the review's M-12 — cost if wrong: none (an output file, not committed).

## 16. Fix round 2 (the re-review `handoff/s7/task-19-rereview.md`: Approved, C/I/M 0/0/5; the controller's rulings on its five Minors)

No GPU, no build. One commit on `s7-t19` (its hash in the hand-back). The three tool test files: **121 passed** (117 before; 4 new
cases, 2 updated).

| item | | where |
| --- | --- | --- |
| R-1: the whole-run check needs two windows after step 1,000: runs of 3,000 steps or more, shorter ones the median check | addressed | `tool/aero_v7.py` (`WHOLE_RUN_STEPS` 3000 and its comment); test `test_whole_run_check_needs_two_windows_after_the_start_up` (`test_aero_v7.py`: a 50 % sharer from step 1,500 at 2,000, 2,499 and 2,999 steps caught by the median check); §1.9's rule (`doc/`, "a run of 3,000 steps or more") |
| R-2: the fallback marked on the verdict as well | addressed | `tool/aero_v7.py` (`FALLBACK_RULE`); `tool/aero_s7.py` (`run_one`'s `verdict_note`, `run_txt`'s verdict line, the log line; `rejudge`'s verdict string); test `test_the_fallback_is_marked_on_the_verdict`; §1.9 |
| R-3: a single canary "undetermined (one canary where the rule takes three)", never "within"; "no ledger: not judged"; the eleven re-judged again | addressed | `tool/aero_s7.py` (`rejudge`); `test_rejudge_records_the_final_rule_beside_the_verdict_at_the_time` (a single canary inside its band: undetermined; the medians of three recorded: idle; no ledger); the eleven runs' `rejudged` fields re-written (every timed run "undetermined (one canary where the rule takes three)", the whole-run check within for all, the verdicts at the time unchanged against the backups); §2.4's table and the paragraph after it, §1.9's B6 note, §2.5's legacy-step row and the headline's step-policy sentence |
| R-4: the power for the rule as implemented, the empirical figure beside | addressed | §1.9: +5 % passes 21 % (pooled from the 68; 18 % from the 48 after-run canaries; a single canary 29 %), three tries start a +5 % sharer about 51 % of the time, the quiet machine 90 %; the empirical 14 of 42 triples (33 %, about 7 points' binomial error) beside — recomputed by Task 19 from `p1/t19/canary/*.jsonl` |
| R-5 (a): the idle values' agreement 5 % on every measure, apart from the gate's bands | addressed | `tool/aero_v7.py` (`IDLE_AGREE_TOL` 0.05); `tool/aero_s7.py` (`cmd_canary --write-idle`'s test and messages); tests `test_idle_values_agree_within_five_percent_on_every_measure`, `test_idle_values_need_five_percent_agreement_on_every_measure` |
| R-5 (b): the report's §12 allocation wording | addressed | §12 now gives eef37ef's reading |

Rulings of the round (`Ruling: what — why — cost if wrong`):
- Ruling: the fallback's mark goes into `verdict_note` beside the verdict (run.json, run.txt's verdict line, the log line), the
  `verdict` field keeping its keyword — why: the tool's keep logic and the queues read `verdict == "idle"`; the mark still stands on
  every printed verdict and in `rejudge`'s verdict string — cost if wrong: a reader of the bare field misses the mark (none of the eleven
  runs used the fallback).
- Ruling: a single canary before a run is read like a single canary after it (undetermined where the rule takes three) — why: the rule
  takes the median of three on both sides — cost if wrong: none for the verdicts (every timed run also has a single canary after).
- Ruling: the median check below 3,000 steps keeps its start-up window (it runs over every window from step 0, as before the round) —
  why: the controller's "shorter runs keep the median check"; the 40-frame windows' start-up is part of their own median — cost if
  wrong: none for this phase's windows (each idle at its kept attempt).
