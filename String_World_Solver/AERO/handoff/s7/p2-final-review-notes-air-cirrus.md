# S7 phase 2 final whole-branch review - reader notes: the air and Cirrus

Range `s7-phase1..c4fbf74` on `s7-perf` (main checkout), area `src/air`, `src/cirrus`, their tests, `src/cirrus/IMPORT.md`,
`src/air/README.md`. Brief: `output/s7/briefs/p2/final-reader-air.md`; environment: `output/s7/briefs/env.md`.

**Files read** (diffs by `git -C ... diff s7-phase1..c4fbf74 -- <path>` and file reads at the tree): `src/air/{robin.h,robin.cu,
air_solver.h,air_solver.cu,air_facade.h/.cu,air_graph.h/.cu,air_stage_events.h,air_step_record.h,air_crosscheck.h,snapshot.h,
air_test_hooks.h/.cu,nfm_trace.h/.cu,CMakeLists.txt,README.md}`; `src/cirrus/src/{GMGSolver.h/.cu,FluidEuler.h,FlowMap.h/.cu}` and
`src/cirrus/IMPORT.md` (the new rows); the key resolution in `src/scene/acceleration.cpp` and the driver's use of the setters in
`src/couple/aero_simulator.cu:495-525,1340-1410,1420-1430`; the plan's Area B annex (P-RB1..P-RB21, lines 543-665) and
P2-RC13; tests `test_air_robin_warm`, `test_air_multigrid`, `test_air_probe` (header), `test_air_commit_device` (header),
`test_air_nfm_trace`, the diffs of `test_air_cg_graph`, `test_air_facade_device`, `test_scene_config`/`test_aero_run_options` (the
"W" lines); the reviews of tasks 3, 4, 5, 5b, 10, 10b (headers, counts, the parts on the code).
**Run:** nothing (no build, no test, no GPU, no process). All verdicts below are from reading; the bitwise claims (device commit
= host commit, graph = loop, V4 byte checks) rest on the tests' and reviews' recorded runs, which I did not repeat.
No permission was refused.

## Findings

No Critical, no Important.

### Minor

**M1. `src/cirrus/IMPORT.md`, the Task 10b `src/FlowMap.h` row: "before the declaration of `VelocityAndJacobian` (`:83`)".** At the
row's base (3702dd1~1, equal to s7-phase1 for this file) `:83` is the closing brace of `TraceFace`; the declaration is `:85`
(`git show 3702dd1~1:src/cirrus/src/FlowMap.h | grep -n "VelocityAndJacobian(const"`). Every other before-change pointer I resolved
(about 40, see Claims 9) lands on the named line. Fix: `:85` (or "after `:83`").

**M2. `src/couple/aero_simulator.cu:510` (outside my area, seen on the key trace): the comment "(1, V, 10 under both profiles until the
measurement)" above `air->set_multigrid(acc.mg_level_iters, ...)` is stale** - `acceleration.cpp:81` resolves `mg_level_iters` 2 under
s7 (the adopted (2, V, 10)). The code is right. Fix: the comment.

**M3. `src/cirrus/src/FluidEuler.h:497-501` (`projectSolve`) and `:531-543` (`projectSolveAsync`): `mSolver.warm_start` and
`rel_device` are put back to false/nullptr only on a normal return.** A throw out of `solve`/`solvePcgGraphAsync` (the
"stale graph" logic_error, an allocation failure, the new `std::runtime_error` at `:536`) leaves them set. The air's own callers
set both before every solve (`projectSolve`, `projectSolveAsync`, `SolveWallsClosed*` at `robin.cu` set false/nullptr), so only a
test hook that drives `euler().mSolver` directly (`air_test_hooks.cu` `SolveCg`/period hooks set `wall_blocks`, `components`, `cycle`
but not `warm_start`/`rel_device`) could start warm after a throw. No production path; a step that threw is failed anyway. Fix: set the
two members in those hooks, or reset them in a scope guard.

**M4. `src/air/air_solver.cu:1646-1654` (`probe_device`, the in-place branch) and `:1609-1633` (`probe`): the probe's interval is
opened with `OpenInterval` and closed by an explicit `close`, not by `IntervalCloser`.** P-RB21 (Task 10) converted the Robin and commit
intervals only; a probe that throws after the open leaves its `kProbe` interval unclosed (the own-stream branch does close it in its
`catch`). Effect: the failed step's `probe_ms` only. Fix: `IntervalCloser` in the two in-place branches.

**M5. `test/test_air_nfm_trace.cu:33-41`: the per-step equality `counter == traced` is asserted, the total is not asserted > 0.** A
trace that never fired on a scene whose counter is 0 would pass. The recorded trace-build run traced 1,089,948 samples
(`handoff/s7/p2-task-10b-report.md:30`), so it is not vacuous there; the test would not notice the scene changing. Fix:
`assert(total > 0)`. (The test is skipped, exit 77, in the default build by design.)

## Judged items (brief section "What to judge")

1. **The legacy profile unchanged - holds, with one documented replacement.** Traced each key reader -> use:
   - `robin_tol` (value 1e-6 under both profiles, `acceleration.cpp:71`): legacy calls `robin_solve_device(..., 1e-6, 0)`
     (`aero_simulator.cu:1427-1428`) -> `robin_enqueue(tol, nullptr, 0)` -> `projectSolveAsync(.., tol, nullptr, false)`; the
     loop CG ignores `rel_device` (nullptr) and `warm`; `HostSlotKernel`/`CgSlotKernel` only gain output words.
   - `robin_warm` false under legacy (`:72`): `x_is_robin` bookkeeping is host state; `warm 0` takes the old statements in order
     (`GMGSolver.cu:688`, `:962-967`: `if (!warm) {Fill; DotAsync; CgStartKernel}` as before).
   - `mg_*`: legacy (1, V, 10) = the `FluidEuler` member defaults (`FluidEuler.h:113-114`); `Cycle` at cycle 0 is `VCycle`'s call
     (`GMGSolver.cu:545-548`); the graph key gains `cycle` (`:955`), the rest unchanged.
   - `probe_tol` legacy 1e-6 (`acceleration.cpp:62`) and the multigrid values reach `SolveWallsClosed*` as arguments equal to the
     old literals (`robin.cu`, `SolveWallsClosed(Async)`).
   - `probe_stream` false (`:64`): `probe_device` takes the in-place branch (`air_solver.cu:1645-1654`), the statements of Task 10 plus
     `join_probe()` (a no-op while nothing is in flight).
   - The CG record grew (`rel`, `warm`): `CgRecord` is read by size; the variant cache 6 -> 12 (cold variants keep their indices,
     warm ones +6: `GMGSolver.cu:935`).
   - **The one path a legacy run takes that is new:** `commit_device` for a step without a pocket runs `commit_device_body`
     (`air_solver.cu:825`, no key). Ruled in the plan (P2-RC13: "D1-D5 run under both profiles"; spec 6.0), claimed bit for bit
     the host commit by `test_air_commit_device` (a) on the CG graph and (b) on the loop CG (the legacy solve), (e) the
     `kCheckCommitDevice` crosscheck, and the review's legacy V4 IDENTICAL; I read the kernels (`robin.cu` `CommitDatumKernel`,
     `CommitReadoutKernel` with `__dadd_rn`/`__dmul_rn`, `CommitSumsKernel` in the walls' order) against the host loops quoted in
     `crosscheck_commit` and see no difference in operands or order. Under legacy the commit keeps its synchronous solve branch
     (`FluidEuler.h:512-531`), so only the w_c download and the host readout loops are gone. Two non-bit differences: a non-finite
     `w_c` is found at `finish_step`, after the air has advanced (documented in `air_solver.h`, M3 of Task 10's review), and
     `snapshot()` now does `last_commit_J()`, i.e. two `cudaMemcpy` per snapshot after a device commit (`air_solver.cu:1842`).
2. **The s7 defaults equal section 3.1 - holds.** `acceleration.cpp:62` probe_tol 1e-4 (s7) / 1e-6, `:64` probe_stream false,
   `:71-72` robin_tol 1e-6, robin_warm s7 true / legacy false, `:81-83` (2 / 1, V, 10). "W": `acceleration.cpp:79-80` and the parser
   (`scene_desc.cpp`, `check(*d.mg_cycle != "W", ...)`) refuse it with "W is not accepted ... P-RB11 ... not symmetric"
   (`test_scene_config.cpp:568`, `test_aero_run_options.cpp:215-217` assert the substrings); the test hooks still run it
   (`GMGSolver::WCycle`, `ApplyPreconditioner`, `CgBodyNodeCount`, `AirSolver::set_multigrid(.., 1, ..)` accepts cycle 1). The adaptive rule
   stays selectable: `acceleration.cpp:68-70` accepts "adaptive" and `aero_simulator.cu:1423,1427,1472` uses it.
3. **Stream and capture correctness - no defect found.**
   - Warm start inside the graph: `warmStart` is in the captured prologue (`GMGSolver.cu:964-977`) with only launches on the capture stream
     and no allocation or host read; `k_d` is written by `ScaleExponentKernel` earlier in the same prologue; the tolerance is read from
     `rel_own_d`, written by a one-thread kernel on `launch_stream` before every launch (`:1003-1004`), so no rebuild per tolerance;
     `rr0_d` is a solver scalar (slot 11 of the 12-double `d_tmp`). The P-RB5 stop is `CgStartKernel` `:874`, `CgResult` `:889`,
     `CgSlotKernel` (`robin.cu`) all with `(it > 0 || warm)`.
   - Multigrid in the graph: `Cycle` is called at the prologue and `iterationTail`; the graph variant records `cycle` (`:955`, `.h:226`).
   - Deferred nu check / error words: the new words `kErrCommitInput`, `kErrCommitTriangle` (`air_step_record.h`, `kNumStepErrors` 11
     < the reset block's 32 threads, `air_solver.cu:533`) are reset at `begin_step`, thrown by `ThrowStepError` in an order after the
     Robin input check; `robin_reference_device` uses its own `ref_error_d`, so the calibration cannot set a step word.
   - Probe stream: fence in `air_solver.cu:1662-1663` (event on the per-thread stream after `EnsureNeighborTiles`), all probe launches on
     `s` (`ProbeRhsAsync`, `SolveWallsClosedAsync` -> `solvePcgGraphAsync(.., s)`, `WriteSolveSlot(.., s)`, `ZeroComponentCells(.., s)`,
     `ProbeTermAsync`, `ProbeSumsAsync`; I checked each takes the stream), fence out `:1677`, `join_probe` (`:1701-1706`) makes the legacy
     and per-thread streams wait with no host wait; 35 `join_probe()` calls cover every entry that launches or reads probe-written data
     (host-only getters and the two pointer getters excluded, as the header says); the destructor synchronises the stream before
     destroying it. The probe's graph variant (walls closed: `wall_blocks == nullptr`, variant 0 or 6) is never the Robin/commit variant
     (`wall_blocks != nullptr`), so no exec is rebuilt or relaunched while the other stream's launch is in flight, and the shared
     solver scalars/record are ordered by the join. With `probe_stream` false (default) the branch is not taken. `probe_stream` true is
     refused for the loop CG, the crosscheck and zero walls (in place).
   - Commit on the device: ordering against the upload - `CommitDatumAsync` copies `d_w_c` device to device on the per-thread stream,
     which is blocking against the legacy stream the driver's `launch_commit_inputs` ran on (`--default-stream=per-thread` is on the
     `air` target, `src/air/CMakeLists.txt:58`); every statement is on `cudaStreamPerThread`; the dryers' face-count readback
     (`UpdateDryerAreas` in `projectGradient`) is left as P-RB14 rules and documented in `air_solver.h`.
   - Trace `#ifdef` blocks: `FlowMap.cu:449-451,498-506,759-815`, `FlowMap.h:85-98` are inside `#ifdef AERO_NFM_TRACE`; the option is OFF
     by default (`src/air/CMakeLists.txt`), `nfm_trace.cu`'s OFF branch is four empty functions; `air_solver.cu` calls them (no effect).
   - No `__activemask`, `__shfl*`, `__ballot`, `__syncwarp`, `volatile` in any added line of `src/air`/`src/cirrus`; the one
     multi-thread-per-block reduction added, `CommitSumsKernel`, is four independent threads each summing a contiguous array in
     the walls' order (no inter-thread exchange). No `cudaMalloc/Free` in the step except the trace's arming (diagnostic build).
   - Allocations: the commit's arrays are sized at `begin_step` through `EnsureSize` (growth noted, contents kept by thrust's reserve);
     `IntervalEvents` capacity `kMaxRobinSolves + 16` = 80 covers 64 Robin + walls x2, components, probe, commit, 2 gauge passes (71).
   - Unchecked CUDA returns on new paths: the kernel launches added in `GMGSolver.cu` (`WarmScaleXKernel`, `WarmResidualKernel`,
     `SetScalarKernel`, `CopyScalarKernel`, `WReinitKernel`) carry no per-launch check, as the surrounding Cirrus code; failures surface at
     the graph launch / the solve's synchronisation. The trace's `cudaMemsetAsync`/`cudaMalloc` are unchecked (diagnostic build only).
4. **The tests - assert what their reports say; asserts are live.** `#undef NDEBUG` is present in every `assert`-based file I opened
   (`test_air_cg_graph`, `_commit_device`, `_facade_device`, `_multigrid`, `_nfm_trace`, `_probe`, `_robin_warm`, `test_couple_robin_tol`,
   `_warm_sweeps`, `test_aero_run_options`); `test_scene_config` uses `CHECK`. `test_air_robin_warm` (a)-(h): (a) warm-from-zero equals cold
   bit for bit on three scenes and on the plate commit; (b) asserts the 3x bound only on cells where the cold solve resolves nu* and
   `assert(asserted > 0)` guards against the vacuous case; (c) compares every INTERIOR leaf cell with a host re-derivation of the
   sampling and asserts `equal == cells`; (g) asserts `builds` unchanged across five tolerances; (h) record byte for byte across the
   reference. `test_air_cg_graph` (h) asserts the warm repeat takes 0 iterations and the graph built once per variant. `test_air_multigrid`
   (a) asserts the node count against the launch formula, (d) the refusals and the rebuild. W's symmetry is reported, not asserted,
   except on the uniform box (documented, W refused at the key). A test that would pass with the feature absent: only M5 (the trace
   total). The heavy-test memory claim (the pool's cap) is not in this area's tests.
5. **IMPORT.md and README - rows present, pointers resolve** (one stale pointer, M1). `git diff --name-only s7-phase1..c4fbf74 --
   src/cirrus/` = `IMPORT.md, FlowMap.cu, FlowMap.h, FluidEuler.h, GMGSolver.cu, GMGSolver.h`; rows naming S7 phase 2 and the task:
   GMGSolver.h/.cu (5b, 3, 4), FluidEuler.h (3, 4), FlowMap.h/.cu (10b). The README's one added bullet (the Determinism amendment)
   matches `air_solver.h` (host calls cold, device calls warm under `robin_warm`).

## Claims checked

1. Task 3 / P-RB5, "a warm start already below the threshold runs no iteration": `GMGSolver.cu:874`
   (`!(warm && rr0 < rec->thr)`), `:889` (`(r.it > 0 || r.warm)`), `robin.cu` `CgSlotKernel`, loop path `solvePcg` returns before the loop
   (`GMGSolver.cu` ~`:708-719`). **Holds.**
2. Task 3, "the tolerance is read from device memory, a different tolerance replays the graph": `GMGSolver.cu:951` (`rel_ptr =
   rel_own_d`), key `:955` (`v.rel_ptr != rel_ptr`), write `:1003-1004`. **Holds.**
3. Task 3, "12 variants, warm +6": `GMGSolver.cu:935`, `GMGSolver.h:233`; max index 11. **Holds.**
4. Task 3 / P-RB7, "the host-array calls stay cold": `robin_solve` passes `(1e-6, nullptr, 0)` (`air_solver.cu:1009`), `commit(w_c, J_c)` passes
   `warm=false` (`commit_body(.., bool warm = false)`), `commit_device`'s host path `:847`. **Holds.**
5. Task 4, "Cycle at (1, V, 10) is VCycle's launches in order": `GMGSolver.cu:545-548`, three call sites replaced (`solvePcg`,
   `iterationTail`, the prologue). **Holds.**
6. Task 4, "set_multigrid refuses level_iters < 1, a cycle not 0/1, coarsest odd or < 2, naming the setting, setting nothing":
   `air_solver.cu:1479-1493`. **Holds** (checks precede the three assignments).
7. Task 5b, fences and "every entry joins first": `air_solver.cu:1662-1663`, `:1677`, `:1701-1706`; the header's list of 27 vs 35 call sites
   (set_probe_stream, probe, probe_device and the others also join). **Holds.**
8. Task 10 / P-RB14, "a step with a pocket keeps the host path": `air_solver.cu:825` (`n_open == n`), test (c) of `test_air_commit_device`.
   **Holds.** And "`finish_step` checks the record's path word against the step's": `:859-865`. **Holds.**
9. IMPORT.md rows' before-change pointers: resolved against `e66a711` (Task 3's base), `58ef07e` (Task 4's), `3702dd1~1` (10b's) and
   `s7-phase1` (`FluidEuler.h`): `GMGSolver.h:47,50,73,77,127,140,162,174,186,192`, `GMGSolver.cu:519,555,558,565,578,584,727,736,749,785,
   793,806,820,845,850,942,946` and Task 4's `:402,466,644,734,891,823,870,913`, `GMGSolver.h:84,112,171,194,200,201,209`,
   `FluidEuler.h:110,474,476,491,492,494,495,512,522,527,530,534`, `FlowMap.cu:448,493,496,498` - all on the named construct;
   `FlowMap.h:83` does not (M1). **Holds but for M1.**
10. Task 10b / P-RB16, "compiled out, the production code unchanged": the added lines of `FlowMap.cu`/`FlowMap.h` are all inside
    `#ifdef AERO_NFM_TRACE`; `nfm_trace.cu` OFF branch empty; option OFF. **Holds.**
11. Task 10 review's "`commit_J_x_d` separate from `J_x_d`; `last_J_walls` sound (a growth keeps contents)": `robin.h`, `air_scratch.cuh:89-95`
    (`Grow` reserves with copy, `resize(capacity)`). **Holds.**

## What I did not read

- The coupled driver beyond the setter and sweep-loop call sites (`launch_robin_tol`, the guard, Anderson) and the `src/scene` parser
  beyond the `mg_cycle`/`robin_tol` lines: other readers' areas.
- `test_couple_*`, `test_shell_factor*`, `test_spsv_capture`, `test_supernodal_solve`, `test_lbvh_device_box` (not this area), and the bodies of
  `test_air_probe` (g)-(i) and `test_air_commit_device` (d)-(f) beyond their headers and a sample of asserts; `test_air_robin_warm` (e)-(f) bodies
  only by their asserts.
- `robin.cu` lines not in the diff (the Robin datum, readout, gauge kernels), `components.cu`, `walls.cu`.
- The implied CUDA semantics I relied on (an event recorded on the per-thread stream orders after prior legacy-stream work; a re-launch of an
  exec on a second stream serialises with the first) are the reviews' and the plan's reading; I did not run anything to confirm them. The
  probe stream is off by default and measured-not-adopted, so a flaw there would not touch the default runs.
- All measurements, the V4 byte comparisons and every recorded run: taken from the reports, not repeated.

C/I/M = 0/0/5
