# Task 7b report: the WHILE body's launch gap (the cause, the bitwise-safe remedy)

Implementer: a fresh agent (Opus), 2026-10-22; code commit 9e0db23 on `s7-cg`; in the worktree `.worktrees/s7-cg` (branch `s7-cg` from `s7-perf` at 9360c7f), its own build
directory. The brief: `output/s7/briefs/task-7b.md`; `env.md` read first.

**Result.** The ~92 µs gap at each launch of the WHILE node's body is **the profiler's**: nsys with `--cuda-graph-trace=node` (the
tool's `profile`, Task 7's trace) adds 90 to 120 µs of GPU idle at every launch of a conditional node's body graph, whatever the body
(the review's synthetic spin body included); untraced, or traced with `--cuda-graph-trace=graph`, the WHILE iteration is as dense as a
flat graph of the same kernels (397 µs against 412 µs a flat iteration on v6b's air; 279 against 291 on the plate). The iteration's
GPU-busy fraction is about 1.0 (0.95 or more), not 0.81: Task 7's graph meets §4.6's 0.85 as it is. The bitwise-safe remedy (the
IF-guarded second iteration) was built behind a switch, off by default, and measured: it changes nothing (399.7 µs against 397.3
untraced; 0.80 against 0.80 under the node trace, where the IF's body launch pays the same tracing cost), as there is no gap to remove.
Task 7's review M-3, M-4, M-5 are done (below). **The controller accepted the cause; the cleanup round (the last section) removed
both switches, the IF-guarded passes and `CgRecord::go`.** The sections in between describe the investigation as it ran.

## What was built

- **`air::WhileGraph::build(prologue, body, latch, epilogue, generation, passes)`** (`src/air/air_graph.h/.cu`): `passes` (1 to 4)
  iterations a launch of the WHILE node's body. 1 is the old `build()` (which now calls it; the graph it builds is Task 7's). For 2 or
  more the body's recorder runs once per pass, pass k + 1 inside an IF node that follows pass k (nested), and `latch` follows the
  outermost IF. Pass k's recorder gets the handle of the IF that guards pass k + 1 (the last pass its own IF's: a handle not associated
  with a conditional node may fail the instantiation, the runtime header says) and sets it; `latch` gets the WHILE's handle. Each IF's
  handle is created on the graph that holds the IF node (`cudaGraphCondAssignDefault`, 0). The conditional-node insertion is factored into
  `AddConditionalToCapture` (WHILE and IF, the CUDA 13 call forms guarded as before).
- **`GMGSolver::graph_passes`** (`src/cirrus/src/GMGSolver.h/.cu`, the remedy's runtime switch; default 1 = Task 7's graph, or the
  environment's `AIR_CG_GRAPH_PASSES` for a whole process, read once): `solvePcgGraph` builds with `graph_passes` (in the cache's key); the
  body's recorder is unchanged (its `CgStopKernel` sets `rec->go` and the handle it is given: the WHILE's with 1 pass, the next IF's with
  more); the new `CgLatchKernel(rec, h)` sets the WHILE's condition from `rec->go`, the verdict of the last stop that ran. A pass after a
  stop never runs (its IF read that stop's verdict), so x, the iterations and the `SolveResult` are the loop's bit for bit, the NaN case
  stops after one iteration, and the tail after the stop runs once, as in Task 7's graph.
- **`GMGSolver::graph_lead`** (default false, `AIR_CG_GRAPH_LEAD=1`): an empty one-thread kernel without a stack frame at the start of each
  pass of the body. The second candidate, for a hypothesis the trace suggested and the harness refuted (section "The harness": the body's
  first kernel is one of the four with a 16-byte stack frame, the trace's 104 MiB local-memory total against 100 MiB for the others, and the
  only change of it that falls on a body launch). It changes nothing either.
- **The harness** `test/test_air_cg_gap.cu` (C++17, links `air`; the plate or `test_air_cg_gap v6b`, each well under a minute) with the hooks
  `air::CgGapBench`, `air::CgSolvePeriod`, `air::SetCgGraphPasses`, `air::SolveWithOtherGridsComponentsThrows`
  (`src/air/air_test_hooks.h/.cu`). The times are printed, not asserted; the asserts are the iteration counts.

## Task 7's review, the three items of `GMGSolver.cu`

- **M-3, A5's skip dropped a stale-grid tripwire.** Restored: `GMGSolver::checkComponentsGrid(grid)` throws `std::logic_error("GMGSolver: the
  grid is not the one the components label")` when `components` labels another grid, at the start of `solvePcg` (the loop path) and of
  `solvePcgGraph`. Before A5 every solve with components reached `RecentrePerComponent`'s check (`is_pure_neumann || components` launched the
  recentring), so the check is where it was in effect, now also when no group is flagged. Pinned by `test_air_cg_graph` (g) (the newest
  grid's components given to a solve on the ring's oldest grid, on the open plate box whose component is not flagged: both paths throw).
- **M-4, `CgRecord::go` written and read by nothing.** Used: the latch of a body of several passes reads it on the device. Its comment says
  the host does not read it (`CgResult` needs it not). If the controller deletes the switch (ruling 1), `go` goes back to unread: then drop it.
- **M-5, the recentring variant rebuilt twice a step in a pocket scene.** Made once a step (the step's new grid's build): the only piece of
  the captured recentring that held the group count was `GroupMeansKernel`'s launch width and argument. `SetRecentreGroups` now writes
  n + 1 group offsets whatever the group count (the groups past `n_groups` empty), `group_means` holds n slots, and `GroupMeansKernel` runs
  over the n slots and leaves an empty group alone (`src/air/components.cu/.h`); the group count no longer moves the components' generation
  (a moved or resized array still does). The real groups' means are computed as before, in the same order (bitwise; every `test_air_*` that
  recentres passes). Pinned by `test_air_cg_graph` (a): `3 graph builds (1 instantiations, 2 updates), 6 graph solves` in the pocket scene's
  3 steps, `1 graph build(s) in the last step` (it was 2: the Robin solves' grouped pockets, then the commit's group per pocket).

## The harness and the bisect

`air::CgGapBench` builds each variant `<body>/<container>` on the newest grid (the capture checks' start: r a fixed field, z := V(r),
p := z, gamma), launches it to run 10 and then 30 iterations (an iteration counter on the device; one warm launch and 5 timed launches
each, CUDA events on the capture stream) and gives the period (median at 30 − median at 10) / 20. Bodies: `full` (the real body without
the recentring: `iterationUpdate`, (r, r), a stop, `iterationTail`), `novc` (no V-cycle), `nodot` (no dot products, so no cub reduction),
`op` (the operator alone), `vc` (the V-cycle alone), `spin` (the review's 73 spin kernels of 5.5 µs), `stkspin` (`spin` led by a kernel
with a stack frame), `pre` (`full` led by an empty kernel). Containers: `while` (Task 7's shape), `late` (the stop counts, a second kernel
at the body's end sets the condition: the brief's (e)), `if2`/`if4` (2 or 4 passes a launch), `seq` (one iteration a host launch of a
`SequenceGraph`: the brief's (d)), `flat` (10 iterations in one `SequenceGraph`: the kernels' own time). `air::CgSolvePeriod` times the real
`GMGSolver::solve` (the solver's own graph cache, tolerance 0, max_iters 10 then 30) by host wall time around the solve.

All under HOLD.t7b with no other GPU process (section "The hold protocol"), µs an iteration:

| | plate (232 leaf tiles of 553) | v6b's air after 3 steps (1,465 leaf tiles) |
| --- | --- | --- |
| the real solve, the loop | 487.9 | 635.3 |
| the real solve, Task 7's graph (1 pass) | **280.4** | **397.3** |
| the graph, 2 passes (the remedy) / 4 passes | 281.1 / 280.7 | 399.7 / 399.3 |
| the graph, 1 / 2 passes with the lead kernel | 280.3 / 282.2 | 398.8 / 397.4 |
| full: while / late / if2 / if4 / seq / **flat** | 279.3 / 288.2 / 289.1 / 288.6 / 292.5 / **291.2** | 399.5 / – / 409.7 / – / 412.9 / **412.2** |
| novc: while / flat | 35.3 / 34.9 | |
| nodot: while / flat | 274.4 / 277.9 | |
| op: while / flat | 13.8 / 12.1 | |
| vc: while / flat | 247.3 / 250.0 | |
| spin: while / flat | 430.6 / 434.4 | 432.6 / 435.4 |
| stkspin: while / flat | 428.0 / 433.5 | 429.6 / – |
| pre: while / flat | 288.0 / 292.5 | 409.3 / – |

No variant has a gap to lose: every WHILE body runs at or below its flat graph's period (the flat graph pays a tenth of a host graph
launch per iteration; `op` is the only body short enough for a body launch's 1.7 µs to show). The real solve's graph period equals the
`full/while` body's. The brief's step 1 ("confirm ≈ 500 µs against the sum of the kernels") does **not** confirm: the period equals the
kernels' (the flat graph's) on both scenes.

The standalone control (the review's benchmark, rebuilt in my scratchpad with two additions; nvcc 13.4, no relocatable device code;
73 x 5.5 µs, 60 iterations): flat / WHILE 443.0 / 440.1 with a stack-frame kernel first in the body, 445.5 / 442.2 with one first and
last, 663.0 / 658.2 with 3,000 separate 32 KB `cudaMalloc`s touched by a body kernel (the air's tiles are one `cudaMalloc` each): no boundary
cost. Its `-rdc=true` build (as `air` is compiled) was blocked by Smart App Control and not run; the harness, inside `air`, covers it.

**The profiler.** The same harness on v6b's air under nsys 2026.3.2 with the tool's options (`--trace=cuda,nvtx --cuda-graph-trace=node
--sample=none --cpuctxsw=none`), the periods read from the trace (consecutive stop kernels; busy = kernel time over the span):

| | node trace: period, busy | graph trace: period (from the executions' spans) | untraced (above) |
| --- | --- | --- | --- |
| the real solve, every configuration (1, 2, 4 passes, lead) | 519–521 µs, **0.79–0.80** | 396 µs | 397–400 µs |
| full/while | 517.9 µs, 0.804 | 397 µs | 399.5 µs |
| full/if2 | 530.6 µs, 0.804 | 409 µs | 409.7 µs |
| full/flat | 425.9 µs, 0.955 | 411 µs | 412.2 µs |
| spin/while (the review's synthetic body) | **529.9 µs, 0.811** | 431 µs | 432.6 µs |
| spin/flat | 447.7 µs, 0.959 | 435 µs | 435.4 µs |

The node trace reproduces Task 7's E4 trace exactly (a period about 100 µs longer than the kernels, busy 0.80, the idle at the body's
launch) on every WHILE body, the synthetic one included, and on the IF's body too (if2 gains nothing under it); the flat graphs lose only
3 to 4 %. The graph-level trace and the events agree to 1 %.

## The cause

**nsys's node-level tracing of a conditional node's body (CUPTI's per-node records of a device-launched body graph) costs about
95 µs (90 to 120) of GPU idle at each launch of the body, on this driver (610.88, WDDM) and CUDA 13.4; untraced the launch costs nothing.**
Task 7's 0.81 came from such a trace (the tool's `profile` uses `--cuda-graph-trace=node`, as it must to see kernels in graphs). The
review's synthetic benchmark was timed by events without nsys, so it saw no gap; Task 7's cross-check against the untraced window
(503 µs a Robin iteration) compared an iteration with a quotient that holds each Robin solve's own work too (the datum, the divergence, the
readouts, the prologue and epilogue, the graph's launch and its synchronisation: 132.7 iterations in 5.73 solves a step, so a
per-solve cost of about 2.2 ms reads as about 95 µs an iteration; arithmetic, not measured here: a least-squares split of the window's
steps into a cost per iteration and per solve is ill-conditioned, the two counts moving together). The same trace's other symptom, the bodies of 266 of 440 solves with
no kernel records, is CUPTI's struggle with the same device-launched graphs.

Ruled out on the way: a non-kernel node (none: 73 kernel nodes), cub's reductions (`nodot`), the V-cycle (`novc`, `vc`), the operator
(`op`), the condition's device write and its place (`late`), host launches (`seq`), the number of distinct kernel functions and the
grid's size (the real body on both scenes), a stack frame or a local-memory change at the body's start (`stkspin`, `pre`, the control),
thousands of separate allocations (the control), relocatable device code and the per-thread stream (the harness is inside `air`).

## The remedy, measured

The IF-guarded second iteration (`graph_passes` 2), and 4, and the lead kernel: untraced 399.7 µs (2 passes) and 399.3 (4) against
397.3 µs (Task 7's graph) on v6b, 281.1 / 280.7 against 280.4 on the plate; under the node trace 0.79–0.80 for all. **Its busy fraction is
the same as Task 7's graph's: about 1.0 untraced (0.95 or more: the untraced period, 397–400 µs, is below the 406.7 µs of kernels the node
trace records an iteration in the flat graph, 0.955 x 425.9), 0.80 under the node trace. It meets 0.85 only because Task 7's graph already
does; it removes nothing.** `test_air_cg_graph` is green with it (every case run with 1 and 2 passes).

What the gate needs instead (the controller's): the Poisson iteration's busy fraction measured on E4 as the kernels' time an iteration
(from a node trace, which records the kernels' durations right) over the iteration's period from a `--cuda-graph-trace=graph` trace or
from events (a node trace's period is the profiler's); and `trace_report` (Task 19) should not count the ~95 µs at each body launch of a
node trace as idle, besides the bodies CUPTI drops. I did not run E4 (below).

## Tests

- `test_air_cg_graph` (19 s, both pass counts): every case of Task 7 green (12 + 6 + 32 + 2 + 2 solves compared, 0 mismatches; the closed
  box's global recentring bit for bit; tolerance 0: 50 of 50 and the new 49 of 49 (the IF's stop inside a body launch); NaN: 1 iteration;
  b = 0; A5; the stale throw; P4), (a)'s M-5 line and (g)'s M-3 line above.
- `ctest -R "test_air_|test_couple_facade_smoke|test_scene_config|test_aero_run_options|test_pcg_fused_capture" -E
  "test_air_open_sides|test_air_cg_gap" -j 1`: 26 of 28 passed (273 s), the other two "Not Run" (Smart App Control); re-run:
  `test_air_advection_walls` passed (10.6 s), `test_air_robin` passed after a relink (6.2 s): **28 of 28**. The legacy loop's
  bitwise tests (`test_air_robin` (i), `test_air_solver_split`, `test_air_box_equals_smokesphere`) pass with M-3's check and M-5's padding.
- `test_air_cg_gap`: `plate 10 30 5` (the table's plate column) and `v6b 10 30 5 <8 variants>` OK. After those runs its defaults were set to
  10, 30, 5 (they were 20, 60, 5: at tolerance 0 the plate's CG stops short of 60 iterations, which tripped the count assert before any
  output) and stdout unbuffered; that last build was compiled, not run (the default run is the `plate 10 30 5` run above).
- Not run: the 485-file baseline (no change in `src/scene`, `src/shell`, `app/`), the whole 70-test set (the shell's tests reach none of
  the changed code), an E4 run.

## Rulings (what — why — cost if wrong)

1. Ruling: both switches (`graph_passes`, `graph_lead`) committed off by default — why: the brief asks for the remedy under a switch until
   the controller rules, and the measurements above are theirs — cost if wrong: about 120 lines and 9 s of `test_air_cg_graph`; I
   recommend deleting both (then `CgRecord::go` is unread again: drop it).
2. Ruling: the switches are runtime members with a process-wide default from the environment (`AIR_CG_GRAPH_PASSES`, `AIR_CG_GRAPH_LEAD`;
   `AIR_DEBUG_LOG` is the precedent) — why: an `aero_run` window could be measured without a scene key — cost if wrong: a side channel.
3. Ruling: M-5 by making the capture independent of the group count (padded offsets, n slots), not by caching two graphs — why: the
   group count was the only thing the capture held that alternates, and the components' generation moved with it — cost if wrong: none seen.
4. Ruling: M-3's check at the start of both paths — why: before A5 every solve with components reached it — cost if wrong: none.
5. Ruling: two relinks inside the hold (Smart App Control blocked every freshly built binary at its first launch: the harness, the CG
   test, `test_air_robin`, `aero_run`, the controls) — why: the window was short and the night queue waited on the hold anyway; no marker
   was up — cost if wrong: about 3 minutes of the hold.
6. Ruling: the E4 check skipped — why: the worktree's `aero_run.exe` stayed blocked by Smart App Control after a relink (126 at 23:15,
   23:18, 23:26) and the cause was in hand on v6b's air — cost if wrong: the E4 number is the controller's to take (section "The remedy").

## The hold protocol

- Builds (no hold, no marker): the whole tree 20:28–20:43 (before my edits), then incremental 20:44–20:54 (exit 0 each).
- `hold t7b` requested at 20:31 (`--poll-s 15`); taken at **23:14:14**, after the queue's glide (ended about 22:30), HOLD.t8 and HOLD.t14
  (with t14's timed run). `tasklist` showed no `aero_run`/`cs_run`/`air_run` on two polls 30 s apart, no marker, the GPU at 0 %.
- In the hold: the controls, `test_air_cg_gap` (plate, v6b), four nsys runs of it (the second pair, with `--show-output=true`, overwrote the first pair's traces; the app's table did not reach the log either time, so the periods were read from the second pair's traces), the relinks,
  `test_air_cg_graph`, the ctest set. **Released at 23:27:19.** No process of another owner was touched.

## Concerns

1. **The gate's measurement method.** The tool's `profile` traces graphs at node level, which adds about 95 µs at each body launch of a
   conditional node: every per-range busy fraction of a range holding a graph solve is understated by it (besides the bodies CUPTI drops),
   and Task 7's §2.6 paragraph, the ledger's ruling and the review's "15 ms a step" rest on it. The measurements doc and the ledger need the
   correction; the E4 number should be re-taken as section "The remedy" says.
2. Smart App Control blocked every binary of this worktree at its first launch, and `aero_run.exe` stayed blocked after a relink.
3. `test_air_cg_graph` now runs its cases twice (19 s); `test_air_cg_gap` runs in ctest (the plate, well under a minute; its times are printed, not asserted).

## Cleanup round (the controller's ruling of 2026-10-22, after 6542b66)

Removed: `GMGSolver::graph_passes` and the IF-guarded passes (`CgLatchKernel`, `CgGraphPassesDefault`, `AIR_CG_GRAPH_PASSES`), the lead
kernel switch (`graph_lead`, `CgLeadKernel`, `CgGraphLeadDefault`, `AIR_CG_GRAPH_LEAD`), the cache key's `passes` and `lead`,
`air::WhileGraph::build` with passes and its `AddConditionalToCapture` (`src/air/air_graph.h/.cu` are 9360c7f's again), the hook
`SetCgGraphPasses`, `CgSolvePeriod`'s passes and lead parameters, the bench's `if2`/`if4` containers, and `test_air_cg_graph`'s second run
of its cases. There was no scene or facade plumbing (the switches were the environment's). **`CgRecord::go` is gone** (M-4): the start and stop
kernels set the WHILE's handle from the same expressions directly. Kept: M-3 (`checkComponentsGrid` at both solve paths, test (g)), M-5 (the
padded group offsets, the pocket scene's single build, test (a)), the odd-count (49) and NaN cases of (d), and the harness.

**The harness stays a ctest test**: `test_air_cg_gap` runs in 2.0 s under ctest (3 s started directly) on the idle machine and prints the
untraced period against the flat graph's (plate: the real graph solve 279.8 µs an iteration, the loop 537.7; `full/while` 278.4 against
`full/flat` 290.7; every WHILE body at or below its flat graph's period, `op` 2.0 µs above it).

Final files against 9360c7f: `src/cirrus/src/GMGSolver.cu`, `src/cirrus/src/GMGSolver.h`, `src/cirrus/IMPORT.md` (the preamble's Task 7b
clause and the two rows rewritten for the change as it stands, the lines of 9360c7f), `src/air/components.cu`, `src/air/components.h`,
`src/air/air_test_hooks.cu`, `src/air/air_test_hooks.h`, `test/test_air_cg_graph.cu`, `test/test_air_cg_gap.cu` (new), this report.

Ruling: `src/air/components.cu` has no row of its own in `src/cirrus/IMPORT.md` — why: the file lists the deltas of the imported Cirrus
files only (every row's path is under `src/cirrus`); M-5's change is named in the `src/GMGSolver.cu` row's reason — cost if wrong: one row.

Build: the whole tree after touching every `.cu` of `src/air`, `src/cirrus/src` and the air tests, finished 23:38, exit 0 (no marker).
Tests under HOLD.t7b, taken 23:39:51 (after HOLD.t14; an `aero_run.exe` seen at the first poll had ended, then two empty polls 30 s apart,
no marker, the GPU at 0 %), released 23:42:40. Each fresh binary started once first: **none was blocked** by Smart App Control this time
(`test_air_cg_graph` exit 0 in 12 s, `test_air_components` 4 s, `test_air_robin` 8 s, `test_air_solver_split` 9 s,
`test_couple_facade_smoke` 10 s, `test_air_cg_gap` 3 s). Then:

```
ctest --test-dir build/win-release-double -C Release -R "^(test_air_cg_graph|test_air_components|test_air_robin|test_air_solver_split|test_couple_facade_smoke|test_air_cg_gap)$" --output-on-failure -j 1
1/6 Test  #9: test_air_cg_gap ..................   Passed    2.01 sec
2/6 Test #10: test_air_cg_graph ................   Passed    9.63 sec
3/6 Test #11: test_air_components ..............   Passed    2.39 sec
4/6 Test #24: test_air_robin ...................   Passed    5.25 sec
5/6 Test #26: test_air_solver_split ............   Passed    6.69 sec
6/6 Test #38: test_couple_facade_smoke .........   Passed    5.98 sec
100% tests passed, 0 tests failed out of 6
```

`test_air_cg_graph`'s lines: (a) the plate 12 solves compared, 0 mismatches; the closed box's two pockets 6 compared, 0 mismatches, `3 graph
builds (1 instantiations, 2 updates), 6 graph solves`, `1 graph build(s) in the last step`; the closed box without a sheet: the loop 15
iterations, the graph 15, x bit for bit; (b) 32 compared, 0 mismatches, 24 builds (2 instantiations, 22 updates); (c) the stale replay threw,
2 compared after the refine; (d) 50 of 50 and 49 of 49 at tolerance 0, both paths; NaN: the graph 1 iteration, residual nan; b = 0: 0
iterations; (e) A5 x bit for bit; (f) the growth inside a capture refused, 2 compared; (g) the loop threw, the graph threw;
`test_air_cg_graph: OK`.
