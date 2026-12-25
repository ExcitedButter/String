# Task 7b review (scoped): the CG graph's launch gap, its finding and the cleanup

Reviewer: sonnet, 2026-10-22 23:48-23:55 MDT. Code: branch `s7-cg` at 99ecc10 (worktree `.worktrees/s7-cg`, build at 99ecc10, the binaries
newer than every source) and the merge f01b348 / eeb4f6f in the main checkout. Read: `output/s7/briefs/env.md`, `task-7b.md`, `review-7b.md`,
`.worktrees/s7-cg/handoff/s7/task-7b-report.md` (with its cleanup section), `handoff/s7/task-7-review.md` (Important 1, M-3, M-4, M-5), the ledger
entries of 23:35 and 23:55, `doc/aero-s7-measurements.md` section 2.6, the net diff `9360c7f..99ecc10` in full, the merge's resolution.

**Finding: sound** (the numbers follow from the harness; the one reading the harness cannot exclude is named in finding 3, and it is owed to Task 19, not to 7b).
**Cleanup: complete** (one stale comment, finding 1).

## What I verified by running (HOLD.r7b taken 23:48:16, released 23:50:58; no coupled run, no marker, GPU at 0 %, two empty polls 43 s apart)

- `ctest --test-dir .worktrees/s7-cg/build/win-release-double -C Release -R "test_air_cg_graph|test_air_cg_gap|test_air_components|test_air_robin" -j 1`
  (each binary started once first, none blocked): `1/4 test_air_cg_gap Passed 1.88 sec`, `2/4 test_air_cg_graph Passed 9.12 sec`,
  `3/4 test_air_components Passed 2.28 sec`, `4/4 test_air_robin Passed 5.15 sec`, `100% tests passed, 0 tests failed out of 4`.
  `test_air_cg_graph` printed `(a) the closed box's two pockets: 6 solves compared, 0 mismatches`, `3 graph builds (1 instantiations, 2 updates), 6 graph solves`,
  `(a) ... 1 graph build(s) in the last step`, `(d) tolerance 0: 50 iterations of 50 ...` and `49 iterations of 49 ...`, `(d) NaN: the graph 1 iteration(s)`,
  `(g) the components of another grid: the loop threw, the graph threw`, `test_air_cg_graph: OK`.
- `test_air_cg_gap` printed periods, plate (us an iteration): solve/loop 518.2, solve/graph 285.1; full/while 278.5, late 287.1, seq 291.2, **flat 290.3**;
  novc 35.4/34.7, nodot 274.7/278.0, op 14.0/12.1, vc 256.0/249.4, spin 430.2/**435.4**, stkspin 427.7/432.3, pre 288.5/293.6 (while/flat).
  v6b's air (1,465 leaf tiles; `test_air_cg_gap v6b 10 30 5 full/while full/late full/seq full/flat spin/while spin/flat`): loop **594.8**, graph **396.8**;
  full/while 396.9, late 411.0, seq 410.7, flat 410.6; spin/while 430.9, spin/flat 433.6. This reproduces the report (397.3 / 412.2 / 280.4 / 291.2); the
  loop is 6 % under the report's 635.3 (host-bound, unpinned: it does not enter the finding).
- Beyond the brief, the finding's core, reproduced: the same harness (plate, `full/while full/flat spin/while spin/flat`, 10 30 5) under nsys 2026.3.2 with the
  tool's options, once at `--cuda-graph-trace=node`, once at `=graph`, read from the SQLite exports (my scratch, `...\scratchpad\r7b\`). Node trace, consecutive
  `GapStopKernel`s: full/while **388.1 us, busy 0.762**; full/flat 302.1, 0.956; spin/while **528.3, 0.819**; spin/flat 446.0, 0.969 (the report's v6b: 517.9/0.804,
  425.9/0.955, 529.9/0.811, 447.7/0.959). The largest gap of each of 239 iterations of full/while is a median **89.2 us**, in 231 of them between the same two
  `LaunchVoxelsOnAllTilesHelperKernel`s 57 kernels after the stop (the body's last kernel to the next body's first); quantiles 88.4 / 88.9 / 89.2 / 89.6. Graph
  trace: the WHILE bodies are not above their flat graphs (full 300-307 vs flat 310-322; spin 414-417 vs 434; the real solve's graph 282-293 vs events 285).
  So: the gap is in the WHILE body's launch under the node trace, the synthetic spin body has it, the untraced events have none.

## Judgement, in the brief's order

**1. The finding's method.** Sound. `RunGapVariant` times whole launches at n1 = 10 and n2 = 30 iterations (limit in device memory, counter reset, a warm
launch, the median of 5 timed ones) with events on `CaptureStream()` (= `cudaStreamPerThread`, the stream `WhileGraph::launch` and `SequenceGraph::launch`
use) and takes (T30 - T10) / 20: a fixed launch cost cancels, a per-body-launch cost does not, so a gap of 95 us at every body launch would show in the slope.
The `cudaMemcpy` and `cudaMemset` before the first event are synchronous, so the timed span starts on an idle stream. The condition is a fixed count
(`c < limit`), the tolerance off; the iteration counter read back after the last launch is asserted equal to n2 (not vacuous: an early exit or an extra
pass changes it). `seq` and `flat` are the host-launched controls; `flat` is a graph of 10 iterations, so it pays a tenth of a host launch an iteration,
which is why `while` is 12-14 us under it (a tenth of the 140-177 us launch): the report says so and the numbers agree.
The numbers follow from the output lines. The busy fraction "at least 0.95" is a bound, not a measurement: the node-traced kernel sum of a flat iteration is
0.955 x 425.9 = 406.7 us, over the untraced 397.3 us it is 1.02, so the trace's kernel durations are slightly inflated (the flat graph is 3.3 % longer traced);
even if all of that inflation were in the kernels the fraction is 0.99. The gate's 0.85 needs a kernel sum of only 338 us. Margin ample.
Is "the node-level trace adds about 95 us of idle at every launch of a conditional node's body" the only reading? As a statement of what the traces and the events
show, yes: the three arms (events: no gap; node trace: 89-100 us once per body launch; graph trace: none) separate the profiler from the GPU. The mechanism clause
("CUPTI's per-node records of a device-launched body graph") is a gloss no experiment tested; it does not matter for the gate. The reading the harness does not
exclude is about the coupled run, not the harness: that E4 itself, untraced, has a per-iteration cost the isolated GPU does not show. See finding 3 for the
measurement that would exclude it. Evidence it is the same iteration: E4's node-traced kernel time per iteration (405.3 us, 73 kernels, Task 7's review) equals
the harness's (406.7 us on v6b's air), so the grids are the same size.
Task 7's 503 us (robin_ms 66.69 ms / 132.7 iterations): rightly dismissed as a measurement of the iteration period, since `robin_ms` also holds each solve's datum,
divergence, readouts, launch and synchronisation. The positive attribution (about 2.2-2.4 ms a Robin solve, 5.73 solves a step) is itself unmeasured, as the report
says; it is supported, not proved, by the loop path: Task 6's quotient on the same stage was 690 us an iteration, 55-95 us above the harness's loop slope
(595-635 us), the same order as the graph path's 106 us excess.

**2. The cleanup is complete.** `git grep` of `graph_passes|graph_lead|AIR_CG_GRAPH|CgLatch|CgLead|GraphPassesDefault|GraphLeadDefault|SetCgGraphPasses|IfNode`
over src, test, app, tool at eeb4f6f: no hit (only the report, the ledger, the old review and the measurements doc, which describe the investigation).
`src/air/air_graph.cu/.h`, `src/scene/*`, the facade (`air_facade.*`), `air_solver.*` are byte-identical to 9360c7f. `CgRecord` is `{rhs2, thr, rr_stop,
rr_final; int it}`; nothing reads or writes `go` outside the bench (`GapStopKernel`'s own `go` serves the `late` container). `CgStartKernel` sets
`(rhs2 != 0.0 && max_iters > 0) ? 1u : 0u` and `CgStopKernel` `(isfinite(rr) && !(rr < rec->thr) && rec->it < max_iters) ? 1u : 0u`, after the same
`rec->it += 1`: the expressions of 9360c7f, so x and the count are the loop's (the 50-of-50, 49-of-49, NaN-one-iteration and b = 0 cases of
`test_air_cg_graph` (d), which crosschecks both paths, passed). The GMGSolver.cu net change is 15 lines, all M-3 and M-4.

**3. The folded items.** M-3: `checkComponentsGrid` (`GMGSolver.cu:548-553`) is called at the top of `solvePcg` (`:561`) and `solvePcgGraph` (`:780`), before
`recentres` and any launch; same condition and logic_error as `RecentrePerComponent` (`components.cu:720`); test (g) runs on the plate (no group flagged), where
A5 had removed the throw, so it fails without the check: a real pin. M-5: `GroupMeansKernel` over the `n` slots skips `offsets[g] == offsets[g+1]`; the groups
are non-empty by construction (each starts at its representative), so every real group runs the same loop on the same inputs: bitwise; the padded slots are never
read (`SubtractMeansKernel` indexes `group[comp]`); `group_offsets` is `n+1`, `group_members` and `group` `n`, `group_means` `n`, so the sizes the generation watches
no longer move with the group count; `n_groups` is read nowhere else. Pinned: the single build a step by `test_air_cg_graph` (a) (`assert(last_step_builds == 1)`,
measured 1, was 2); the values only indirectly (finding 5).

**4. The harness as a test.** `test_air_cg_gap` asserts only iteration counts (`p.iters == n2` for the real solves by both paths and for each of the 18 variants);
times are printed, so it cannot flake on a shared GPU, and it is a test of "the harness and the graph run what they were asked", not of the finding. That is the right
trade for ctest at 2 s. The 329 lines in `air_test_hooks.cu` are acceptable where they are: the bench needs `CgCheckSetup`/`CgCheckRestore`, `TilePointers`,
`NewestGrid` and `GMGSolver::iterationUpdate/Tail` from the hooks' anonymous namespace, the hooks file is the existing home of such capture checks, and nothing
links it into `aero_run`. Not a finding. What I would do: nothing now; when Task 19 has its own method, drop the eight-body bisect and keep `full/spin` x `while/flat`
and `CgSolvePeriod` (about 120 lines).

**5. The boundaries.** `src/cirrus/IMPORT.md`: the two 7b rows' anchors checked against `git show 9360c7f:` : `GMGSolver.h :44-46` (the comment), `:49` (`int it, go;`),
`:170` (`};` of `struct Variant`); `GMGSolver.cu :546` (`recentres`), `:553` (solvePcg's first declaration), `:773` (`solvePcgGraph`), `:727-728` and `:735-736` (the two
kernels' `rec->go` lines): all land. The preamble's clause names Task 7b with `9360c7f`; in the merged file (eeb4f6f) the preamble names Task 7 (`b10b99a`, "before
Task 8's six"), Task 8 (`7e53b7a`) and Task 7b (`9360c7f`), and the rows are in that order (6 + 6 + 2). `components.cu` has no row, correctly (not under `src/cirrus`).
`air_test_hooks.cu` includes `FluidEuler.h` (C++17, as before) and no contact_solver header; the test is C++17 by the `test_air_` glob. Nothing under `output/` or `build/`
in the three commits (checked by name); the trailer `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` on 9e0db23, 6542b66, 99ecc10. The merge: its net change
against the first parent is exactly the s7-cg net diff (10 files, 740 insertions, 21 deletions); `air_test_hooks.cu` at eeb4f6f differs from 99ecc10's only by Task 8's
32 lines (`SetNextTilePoolCapacity`, `TilePoolGrowths`, `TilePoolAccount`, `ReleaseLabellingAndWallBuildScratch`, each closed) before Task 7b's block, which ends in
`}  // namespace air`; the header holds both sets of declarations. The main checkout's `test_air_cg_gap.exe` is stamped 23:48 (a build of the merged tree by someone
else; I did not touch it), so the merged hooks compile; I did not run the merged binaries.

## Findings

1. **Minor** - `src/air/air_test_hooks.cu:1019` (99ecc10; `:1051` at eeb4f6f): the comment of `GapStopKernel` still says "set on h when set_cond (the WHILE's, or the IF's of the
   next pass)"; the IF-guarded passes are gone. Fix: "(the WHILE's)". The `set_cond` parameter and `go` stay (the `late` container uses them).
2. **Minor** - `test/test_air_cg_gap.cu:74`: the line "the flat graph's period over this one (the busy fraction's estimate)" prints a ratio that is not a busy fraction and exceeds 1
   (1.018 on the plate, 1.035 on v6b, because the flat graph pays a tenth of a launch an iteration); a reader will quote it as one. Fix: label it "flat period / this period" and
   say in the comment that the busy fraction needs the kernel sum from a node trace (section 2.6).
3. **Minor** (owed to Task 19, as the ledger says; no action in 7b) - the gate is met on the harness's two scenes, not on E4 itself: the E4 check was skipped (`aero_run.exe`
   blocked) and Task 7's 503 us stays a stage quotient. This is the reading the harness cannot exclude. The measurement that would: in the E4 window, untraced, the device-side
   period of the Robin solves, i.e. `%globaltimer` stamps written by `CgStartKernel`/`CgEndKernel` into the record (8 bytes each; or events around the graph launch in
   `solvePcgGraph` under a debug flag), per solve (end - start) / iterations against 397-400 us plus the prologue; with the per-solve fixed cost that gives, the 2.2-2.4 ms
   the attribution assumes becomes a number. Until then section 2.6's "met" is "met on v6b's air and the plate, E4 owed", which its closing sentence already says.
4. **Minor** - `src/air/air_test_hooks.cu:1315-1335` (`SolveWithOtherGridsComponentsThrows`): the solver's members (`use_graph`, `crosscheck`, `wall_blocks`, `components`) are
   put back only after a `std::logic_error` or a normal return; any other exception from `solve` leaves the solver pointing at the other index. `CgSolvePeriod` has the
   `put_back` for it. Fix: the same `catch (...) { restore; throw; }` (the test aborts anyway today).
5. **Minor** - M-5's "bitwise" rests on the argument above and on tests that exercise it indirectly: `test_air_robin` (e) checks the mean of a two-component group is 0
   (a group with one padded slot), `test_air_cg_graph` (a) compares the loop with the graph (both use the new kernel). No test compares a grouped recentring with a host
   mean or with the old kernel's values. Fix: a case in `test_air_components` that sets a two-component group (`SetRecentreGroups` through a hook that takes the groups; the
   existing `RecentreComponents` hook uses one group a component) and compares the subtracted means with a host sum in the fixed order.
6. **Minor** - `doc/aero-s7-measurements.md` section 2.6 (the Task 19 method: "the period taken from events or from a `--cuda-graph-trace=graph` trace") and the report's
   "the graph-level trace and the events agree to 1 %": true on v6b's air, not general. In my plate trace the graph-trace period is 282-293 us for the real solve (events 285),
   300-307 for full/while (278.5), 310-322 for full/flat (290), and 414-417 / 434 for the spin bodies (430 / 435), with launches alternating by about 300 us (2805 / 3113 us for
   10 iterations). Within the gate's 15 % margin, but noisier than events. Fix: in Task 19 take the period from events first and the graph trace as a cross-check.

C/I/M = 0/0/6

Task 7b: complete
