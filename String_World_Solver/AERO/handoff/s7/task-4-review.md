# Task 4 review (db20886 on s7-t4, from 581f973)

Read-only review. No build, no GPU run. The GPU results are the implementer's recorded outputs (task-4-report.md). I read all 7 files of the diff, the brief, the spec (P3, A4, section 10, R22, R28) and the consuming tasks' branches (Task 7 Step 6 and the update note at plan line 5062; Task 9 `kLabelWhileNode` at 5810; Task 14 flags at 7176-7220 and `NewtonSequence::record` at 7690-7760).

## Verdicts

- **A. Spec compliance: PASS (✅)**, with one open item that belongs to the controller (I-1) and one carry-forward (I-3).
- **B. Quality: Needs fixes** (one small implementer fix, I-2; the rest minor).

Counts: Critical 0, Important 3 (I-1 controller, I-2 implementer, I-3 carry-forward), Minor 7.

## A. Spec compliance

| decision point | answered? | form Tasks 7/9/14 consume | check |
| --- | --- | --- | --- |
| WHILE node supported | yes: YES | table row 1 + JSON `while_node` + (a) 100, (c) NaN 1 pass, (g) 3 CG passes bitwise | Task 7 builds `WhileGraph`, Task 9 `kLabelWhileNode = true`, Task 14 `while_in_graph = true`: the report names each branch. OK |
| `cudaGraphExecUpdate` on a conditional-node graph | yes: YES while the topology is unchanged (handle, pointers, launch widths carried); a topology change is refused (`cudaErrorGraphExecUpdateFailure`, `...ErrorTopologyChanged`) and re-instantiated, 0.047-0.56 ms | JSON `exec_update_with_conditional`, `update_carries_parameters`, `topology_change_*`; the `last_update_refusal()` string | Real evidence: (f) leaves the old counter at -1 and shows the new width 256, so "accepted and ignored" is excluded. Matches Task 7 line 5062. OK |
| Cirrus CG captured on the per-thread stream, bitwise | yes: YES, 60 kernel nodes | `cirrus_capture` | Step 5 not taken, P-R7 stands. The check is not vacuous: alpha nonzero and finite is enforced, fp and alpha are zeroed before the replay, x, r, z compared on every tile by `memcmp`. OK |
| Cooperative launch inside a capture | yes: YES, replay == direct (9.6698417493854301) | `cooperative_capture` | Task 14 `cooperative_in_graph = true`. Captured on a `cudaStreamDefault` blocking stream with ThreadLocal mode, as `pcg.cu:341` and `:543` do. OK |
| Grid changed by update (186 to 93) | yes: YES, and proven applied | `cooperative_update_grid`, `cooperative_update_grid_applied` | The block-partials pattern is justified: the brief's assert alone could not distinguish the sizes (same sum bit for bit). Edge indices checked (`part[92]` written, `part[93]` still the pattern). OK |
| Stale replay refused | yes | (e), both classes; message `stale graph: built at generation 5, replayed at 6` | Also "launched before it was built". OK |

- **Air on the per-thread stream (P3 / P-R7).** The flag is in `target_compile_options(air PRIVATE ...)` for CUDA, so it reaches every Cirrus `.cu` (all are sources of `air`; no other CMake target compiles `src/cirrus`) and every `src/air/*.cu`. `cs_device`, `aero_couple`, `air_facade.cu` and the test TUs stay legacy, as the brief says. P3 is satisfied. The `.cpp` and GPUTimer remnants are not a gap (M-1): GPUTimer is never instantiated anywhere, and none of Common/Driver/MetaData/Random/robin_ldlt `.cpp` nor `src/cirrus/common/*.h` calls a CUDA API. The one real residual is the ordering air to PCG stream (I-3), which later tasks must close.
- **Tests exist with real assertions and the brief's cases.** (a)-(e) of `test_air_graph_feasibility` and (a)-(b) of `test_pcg_fused_capture` are the brief's, with the brief's output lines. The additions (f), (g), the block-partials check, the `SequenceGraph` update check and the version keys are justified: each closes a gap the brief's assert could not see; (g) is A4's mechanism one task early and costs one hook. Deviation 1 (absolute paths in the scene; `test_air_gauge` does the same) and deviation 2 (`cudaGraphCondAssignDefault`: the condition is 0 at each launch start, so a prologue that forgets to set it runs no pass instead of looping) are sound.
- **Commit rules.** 7 files by name; nothing under output/, build/, .superpowers/; trailer `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` matches the standing rule. No file under `src/cirrus/` changed, so no "Local deltas" row is due. Step 5 correctly not run. `doc/aero-s7-measurements.md` was not committed (controller instruction; see I-1).
- **IMPORT.md "Built by CMake".** The flag changes how the whole imported tree is compiled but is not a source delta: no row, but the bullet (`src/cirrus/IMPORT.md:13-16`) should say it (M-2).

## B. Findings

### Important

**I-1 (controller, not the implementer). The decisions are not yet in the repo's measurements document.** `doc/aero-s7-measurements.md:236` ("### 2.3 The capture results") is an empty heading. The text, including the "indicative only, not timed under 4.1, not run on 596.21" caveat, exists only in task-4-report.md. Tasks 7, 9 and 14 read section 2.3 (plan 7176, 8950; spec 4.6.1 item 4). The proposed text is accurate and states the caveat in its second bullet and its evidence column.
Fix: the controller commits the report's "Text for section 2.3" (caveat line kept, the JSON key `reinstantiate_ms` explained, M-4) before dispatching Task 7.

**I-2. `test/test_air_graph_feasibility.cu:164-168`: any `std::runtime_error` from (b) or (f) is recorded as "WHILE node unsupported".** The `try` encloses the first build, (b)'s update or instantiation and all of (f). An `air graph: cudaGraphInstantiate ...` error in (f)'s re-instantiation would set `while_node=false`, and Tasks 7/9/14 would take their block-replay branches although the node works. (The asserts abort, so only thrown errors are affected.)
Fix: set `node_ok=false` only for errors of (a)'s first `build`/`launch`; catch (b) and (f) errors separately into `exec_update_error` / `topology_change_error` keys and still fail the test.

**I-3 (carry-forward to Tasks 12/13/14; not a Task 4 defect). The air to PCG-stream ordering is an argument, not a test.** The per-thread stream orders with the legacy stream but not with `pcg.cu:341`'s blocking stream; P-R7's argument needs a legacy-stream operation between the air's work and the Newton step. It holds today (synchronous driver copies), but Task 5 removes synchronisations (P2), Tasks 12/13 hand device pointers (`robin_solve_device`, `walls_device`) from the air to the shell, and under P-R25 the Newton step runs on the PCG stream.
Fix: Task 12 or 14 adds a small test (a per-thread-stream kernel writes a buffer, a legacy-stream marker op, a PCG-stream kernel reads it; repeated without the marker where the handoff drops it) or an event wait at each air-to-PCG handoff; say so in their briefs.

### Minor

**M-1. The report's concern 3 (GPUTimer, legacy-stream `.cpp` remnants) is moot; one related real check belongs to Task 9.** `src/cirrus/src/GPUTimer.cpp:5-13` is the only CUDA API use in the air's `.cpp` files, and `GPUTimer` is never instantiated (only `#include`d at `FluidEuler.h:11`). The timers A1 removes are `CPUTimer` plus `cudaDeviceSynchronize` in `.cu` files, which already carry the flag.
Fix: correct that sentence when folding the report into section 2.3. Task 9 must check that a thrust/cub call in `components.cu` (e.g. `copy_if` at `:527`, which allocates and synchronises) is capturable, and the linker-folding risk (the same template instantiated in a legacy `cs_device` TU) was checked only for the CG iteration.

**M-2. `src/cirrus/IMPORT.md:13-16`, the "Built by CMake as the library `air`" bullet, does not mention `--default-stream=per-thread`.**
Fix: one sentence in that bullet (P-R7 reference), in the next commit that touches IMPORT.md; no delta row.

**M-3. `test/test_air_graph_feasibility.cu:107-144`: (f) cannot tell whether the updated exec uses the old or the new condition handle.** Handle values may coincide between template graphs, the loop ends either way, and the template graph is destroyed after the update. Behaviour is correct (counter -1 / 100 and width 256 prove the kernel parameters are carried); only the report's "handle carried" wording is stronger than the evidence.
Fix: print the two handle values in (f), or soften the wording; Task 7's forced-reallocation test is the real check.

**M-4. JSON key `reinstantiate_ms` (`test_air_graph_feasibility.cu:78`) holds an update's time here, and no JSON file carries the "times indicative" caveat.**
Fix: add a `"timing"` note key ("indicative: not under 4.1") to the JSON and explain the key in section 2.3.

**M-5. `src/air/air_test_hooks.cu`, `TestHookCgIteration` (after the anonymous namespace) has external linkage and no declaration.** The comment explains why (extended-lambda enclosing function), but it is an exported symbol of namespace `air` that no header names.
Fix: declare it in `air_test_hooks.h` under an "internal to the hooks" comment.

**M-6. Unchecked CUDA calls in the test** (`test_air_graph_feasibility.cu:57-59, 68, 70, 84-85, 92-93` and similar: `cudaMalloc`, `cudaMemcpy`, `cudaStreamSynchronize`). A failed sync shows only through the following assert on a stale value.
Fix: wrap them (`assert(call == cudaSuccess)` is enough, the file uses `#undef NDEBUG`).

**M-7. Two combinations are untested, both owned by later tasks.** (i) A cooperative kernel node inside a graph that also holds a conditional node, and the update across both: Task 4's two answers are separate, so Task 14's case (c) must cover it. (ii) R22's "cost measured" is for 3-node graphs and one 60-node unconditional capture; the per-generation update or re-instantiation cost of the 60-node WHILE body is Task 7's measurement (the report already says so).
Fix: name both in Task 14's and Task 7's checklists.

## What I verified

- Diff scope and stat (7 files, +926/-2); the commit message and trailer; no output/ paths; no `src/cirrus` change. `test/CMakeLists.txt`'s glob picks up the two tests with the right standard (`test_air_*`: C++17 against `air`; `test_pcg_fused_capture`: C++20, no Cirrus header). `air_graph.h` includes only the CUDA runtime and the standard library.
- `air_graph.h` against the brief's interface: all members present; the additions (`last_update_refusal()`, private members) are compatible. Header and source agree. Destructors free the exec; copies are deleted; `OwnedGraph` frees the template graph on every path; `RecordThenEnd` ends a capture before an exception leaves; `Check` clears the sticky error; a throw leaves the previous generation and exec (or none after a refused update followed by a failed instantiation, as documented). The stale check covers both classes and "launched before built".
- The capture order (prologue, WHILE node, epilogue, then the body into the node's graph) is the order Task 14's `NewtonSequence::record` copies.
- Hook: `GMGSolver(1.,1.)` and `VCycle(..., 1, 10)` are `FluidEuler::project`'s arguments (`FluidEuler.h:406,414`); the iteration follows `GMGSolver.cu:550-615`; the restore covers x, r, p, Ap, z on all tiles. The direct run precedes the capture, so lazy allocations (cub temporary storage) happen outside it; for Task 7 the first CG of a generation must likewise run uncaptured or take its storage from the arena (P1).
- Not verified (no build or GPU run): the recorded outputs themselves (five-process times, 28/29 ctest). `test_air_probe` fails on its 43-column assert since Task 2 (`test_air_probe.cu:267`; the ledger has 49), which is not this task's, but it is red in the air group and needs the controller's fix before the final regression.
