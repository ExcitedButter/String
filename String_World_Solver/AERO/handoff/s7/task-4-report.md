# Task 4 report: graph feasibility on this toolkit and driver; the air on a capturable stream

**Status: DONE_WITH_CONCERNS.** Commit **db20886** on `s7-t4` (from 581f973), 7 files, by name:
`src/air/CMakeLists.txt`, `src/air/air_graph.h`, `src/air/air_graph.cu`, `src/air/air_test_hooks.h`, `src/air/air_test_hooks.cu`,
`test/test_air_graph_feasibility.cu`, `test/test_pcg_fused_capture.cu`. `doc/aero-s7-measurements.md` was not edited, as instructed:
the text for its §2.3 is below, for the controller to fold in. Nothing changed under `src/cirrus/`, so IMPORT.md needs no row. Step 5
did not run.

The concerns, in short: `test_air_probe` already fails at 581f973, on Task 2's ledger column count, which has nothing to do with this
task. The times are indicative only: they are not timed under §4.1. Notes for Tasks 7, 9 and 14 are under "Concerns".

## Environment

- nvcc **12.6.68**; `cudaRuntimeGetVersion` = 12060.
- NVIDIA driver **610.88**; `cudaDriverGetVersion` = 13030.
- RTX 4090 (sm_89), WDDM, MSVC, `win-release-double` (Visual Studio generator).
- The driver before 2026-10-15 was **596.21**. These tests were **not run on 596.21**, so every result below holds for 610.88 only.

## Decision results (the form Tasks 7, 9 and 14 consume)

| decision point | result | evidence (test, line printed) | the branch it selects |
| --- | --- | --- | --- |
| Is the conditional WHILE node supported? | **YES** | `test_air_graph_feasibility` (a) `WHILE node: counted to 100`; (c) `NaN: 1 pass`; (g) `three CG iterations as a WHILE node's body: bitwise equal` (Cirrus's 60-kernel iteration, 3 passes, against 3 direct iterations) | **Task 7** builds A4 as `air::WhileGraph`. Its Step 6 block replay is **not** needed. **Task 9** builds the labelling as `WhileGraph`, so its block-replay branch is not needed. **Task 14** runs the halving fallback as a WHILE node, so its Step 4 refused branch is not needed. |
| Does `cudaGraphExecUpdate` work on a graph that holds a conditional node? | **YES while the topology is unchanged**: the new conditional handle, the pointers and the launch widths inside the body are all carried. **A change in the body's topology is refused** (`cudaErrorGraphExecUpdateFailure`, `cudaGraphExecUpdateErrorTopologyChanged`), and `InstantiateOrUpdate` then re-instantiates. | (b) `rebuild: cudaGraphExecUpdate (0.022 ms)`. (f) `a rebuild with another counter and launch width: cudaGraphExecUpdate (0.008 ms); the old counter -1, the new 100, the body's width 256`. (f) `a rebuild with one more node in the body: re-instantiated (0.559 ms)`, which is 0.047–0.059 ms in later processes. | **Tasks 7 and 9** refresh by update for each generation. Re-instantiation happens only when a generation changes the body's topology, for example a V-cycle level whose tile count reaches 0 (`if (hNumTiles[i] == 0) continue;` drops its launches). `InstantiateOrUpdate` handles both and counts them. |
| Can Cirrus's CG kernels be captured on the per-thread stream ((d))? | **YES**, and the replay is bitwise equal | (d) `the CG iteration captured on the per-thread stream: bitwise equal`. `CaptureCgIterationMatches`: 232 leaf tiles of 553; 60 nodes, all kernel nodes; captured in 0.049–0.060 ms; instantiated in 0.118–0.161 ms. | **Step 5 is not taken.** P-R7 stands: the air is on the per-thread default stream and `air::CaptureStream()` = `cudaStreamPerThread`. |
| Can the cooperative launch be captured ((a))? | **YES**, and the replay equals the direct launch bitwise | `test_pcg_fused_capture` (a) `a cooperative launch inside a capture: captured`, with replay 9.6698417493854301 = direct 9.6698417493854301 (186 blocks of 256, `grid.sync()`, captured on a `cudaStreamDefault` blocking stream like the PCG's own) | **Task 14** captures the Newton step as **one graph with the PCG's cooperative launch inside**. The Step 4 refused branch (two graphs around a direct launch) is not needed. |
| Can a captured cooperative launch's grid be changed by update ((b))? | **YES** | (b) `the cooperative node's grid changed by cudaGraphExecUpdate: updated`. The replay at 93 blocks equals the direct launch. Block 92's partial is written and block 93's stays untouched, which proves the replay ran 93 blocks (both sizes happen to give the same sum bit for bit, so the sum alone cannot show this). | **Task 14** refreshes the Newton graph by `cudaGraphExecUpdate` when the pair counts change, with no re-instantiation. |
| Extra: a plain `SequenceGraph` rebuilt at another launch configuration | **YES**, by update in 0.003–0.004 ms | (e) | The block replay would refresh by update too. It is not needed (see the first row). |
| §11.2 mode 1: stale replay | **refused** by both classes | (e) `a SequenceGraph: replayed (7), a stale replay refused`, plus the `WhileGraph` stale check in (a)–(c)'s block | — |

## Measured numbers

All are host wall times of a build, which includes the capture plus the instantiation or update. They come from 5 processes and are
indicative only. Each build is measured once per process. The GPU was held but **not measured idle under §4.1**. Order: ctest 1 (the
brief's version), ctest 2 (extended), direct run 3, direct run 4, and run 5, the final regression's ctest. Run 5 printed no lines, so
its values come from its JSON, which has no (d) or (g) times.

| quantity | run 1 | run 2 | run 3 | run 4 | run 5 |
| --- | ---: | ---: | ---: | ---: | ---: |
| (a) first `WhileGraph` build: 3 nodes, a conditional node, instantiation | 1.726 ms | 0.740 | 0.733 | 0.753 | 0.631 |
| (b) rebuild by update, conditional graph (the brief's JSON key `reinstantiate_ms`) | 0.023 ms | 0.022 | 0.035 | 0.021 | 0.017 |
| (f) update carrying a new pointer and width | — | 0.008 ms | 0.011 | 0.007 | 0.006 |
| (f) re-instantiation after the body's topology changed | — | 0.559 ms | 0.059 | 0.058 | 0.047 |
| (e) `SequenceGraph` rebuild by update | 0.004 ms | 0.004 | 0.003 | 0.003 | 0.003 |
| (d) CG iteration: 60 kernel nodes; capture / instantiation | 0.049 / 0.161 ms | 0.057 / 0.134 | 0.051 / 0.118 | 0.060 / 0.124 | — |
| (g) `WhileGraph` build with the CG iteration as the body | — | 0.238 ms | 0.237 | 0.232 | — |

The grid of (d) is small: the plate scene `v2_plate_impulsive_l5` after one 1 ms step, with 232 leaf tiles and 553 tiles in all.
Task 7 measures its own graph on its own scenes.

## Commands and outputs

The hold protocol, by the clock:

- **12:05:44** — No `HOLD.*` file existed. I created `HOLD.t4` by exclusive create (`set -o noclobber`).
- **Until 12:05:55** — `aero_run_83a5db6.exe` (PID 2792, the queue's `b2_e4_40f`) was running. I polled `tasklist` until it finished, at
  12:05:55 (exit 0, 784 s, idle).
- **12:05:56** — The queue logged `b1w_glide3_40f: held (HOLD.t4 exists)`.
- **12:06:35–12:20:13** — Three builds and all the test runs, described below.
- **12:20:24** — I deleted `HOLD.t4`, and only that file.

No other HOLD file appeared, and I touched no process I did not start. The queue polls every 10 minutes, so it resumes at about
12:26.

**Builds.** `cmake --build --preset win-release-double -- -m:8` built all targets: exit 0, 12:06:35–12:08:14, log
`H:\aero_build\s7-t4-build1.log`. The air library's CUDA command lines carry `--default-stream=per-thread`. It was rebuilt after the
(f) and (g) extensions: build2 for the two new tests, then build3 for all targets, both exit 0.

**New tests.** Command:
`ctest --test-dir build/win-release-double -C Release -R "test_air_graph_feasibility|test_pcg_fused_capture" --output-on-failure -j 1 -V`.
Result: 2/2 passed. Lines printed by the final version:

```
(a) WHILE node: counted to 100 (built in 0.740 ms)
(b) rebuild: cudaGraphExecUpdate (0.022 ms)
(b) the rebuilt graph: counted to 100
(c) NaN: 1 pass
(f) a rebuild with another counter and launch width: cudaGraphExecUpdate (0.008 ms); the old counter -1, the new 100, the body's width 256
(f) a rebuild with one more node in the body: re-instantiated (0.559 ms); the update refused: cudaErrorGraphExecUpdateFailure, cudaGraphExecUpdateErrorTopologyChanged; counted to 100, the last node's width 32
(e) a SequenceGraph: replayed (7), a stale replay refused
(e) the SequenceGraph rebuilt at another launch configuration: cudaGraphExecUpdate (0.004 ms), replayed (7)
CaptureCgIterationMatches: 232 leaf tiles of 553; the captured iteration: 60 nodes (60 kernel nodes), captured in 0.057 ms, instantiated in 0.134 ms
(d) the CG iteration captured on the per-thread stream: bitwise equal
CaptureCgIterationsInWhileMatches: 3 passes of the iteration in a WHILE node (built in 0.238 ms)
(g) three CG iterations as a WHILE node's body: bitwise equal
test_air_graph_feasibility: OK
(a) a cooperative launch inside a capture: captured
(a) the replay: 9.6698417493854301, the direct launch: 9.6698417493854301
(b) the cooperative node's grid changed by cudaGraphExecUpdate: updated
(b) the replay at 93 blocks: 9.6698417493854301, the direct launch: 9.6698417493854301; block 92's partial written, block 93's untouched
test_pcg_fused_capture: OK
```

`output/test/s7_graph_feasibility.json`, as run 5 (the final regression's ctest) left it:

```json
{"cirrus_capture": true, "cirrus_in_while": true, "cuda_driver_api": 13030, "cuda_runtime": 12060, "exec_update_refusal": "",
 "exec_update_with_conditional": true, "first_build_ms": 0.6307, "reinstantiate_ms": 0.0167, "sequence_graph": true,
 "sequence_rebuild_ms": 0.0026, "sequence_update": true, "topology_change_ms": 0.0465,
 "topology_change_refusal": "cudaErrorGraphExecUpdateFailure, cudaGraphExecUpdateErrorTopologyChanged",
 "topology_change_reinstantiated": true, "update_carries_parameters": true, "update_carries_parameters_ms": 0.0064,
 "update_carries_parameters_updated": true, "while_node": true}
```

`output/test/s7_pcg_capture.json`:

```json
{"cooperative_capture": true, "cooperative_update_grid": true, "cooperative_update_grid_applied": true, "cuda_driver_api": 13030, "cuda_runtime": 12060}
```

These JSON files were written by run 5, so their ms values are not the lines above, which are run 2's.

**Step 1's regression.** Command:
`ctest --test-dir build/win-release-double -C Release -R "test_air|test_couple|test_aero" -E "test_air_open_sides" --output-on-failure -j 1`.
It ran twice:

- after Step 1 plus the first hook: 27/28 passed, 258.5 s;
- on the committed state with `test_pcg_fused_capture` added: 28/29 passed, 255.3 s, log `H:\aero_build\s7-t4-ctest-final.log`.

Every test passes except **`test_air_probe`**, which aborts with `Assertion failed: names.size() == 43 && lines.size() == 1 + 7 + 1 + 2`
(`test_air_probe.cu:267`). This failure was already there and is not caused by this task:

- Task 2 (7aaa72f, then 581f973) added six columns to the air ledger. `air::LedgerColumns()` now has 49 entries, and the test still
  asserts 43.
- The assert counts a static column list, so the default stream cannot affect it.
- s7-perf's `test_air_probe.cu` still has the 43.
- Task 2's report ran a list of tests that did not include `test_air_probe`.

The bitwise tests the brief names hold:

- `test_air_robin` (d)
- `test_air_solver_split`
- `test_air_box_equals_smokesphere`

The coupled tests also pass on the real air: `test_couple_facade_smoke`, `test_couple_redo`, `test_couple_sweeps` and the rest.

## Deviations, and why

1. **The scene's paths in (d).** The config gives the mesh as `asset/air/plate_10x10.obj` and the output directory as `output/s2/...`,
   both relative to the repository root. ctest runs in `build/.../test`, so the test sets both to absolute paths
   (`CS_TEST_ASSET_DIR`, `CS_TEST_OUTPUT_DIR`), as `test_air_gauge` does. The brief's code would have failed to load the mesh.
2. **`cudaGraphConditionalHandleCreate(..., 0, cudaGraphCondAssignDefault)`** instead of flags 0. The condition is now 0 at the start
   of every launch, so a prologue that sets nothing runs no body pass and leaves no undefined value. This also guards against a hang:
   if a mismatched handle ever went unset, the loop would not run at all rather than loop forever. The header says so.
3. **Additions to the interface** (the brief's members are unchanged):
   - `WhileGraph::last_update_refusal()` and `SequenceGraph::last_update_refusal()` give the `cudaError_t`, the
     `cudaGraphExecUpdateResult` and the error node's type of a refused update. This is the evidence for the refusal above.
   - `Check` puts the error's name in the `runtime_error` text.
   - The captures are ended before an exception leaves `WhileGraph::build`, as the brief asks.
   - `OwnedGraph` destroys the template graph on every path.
4. **`CaptureCgIterationMatches` details the brief left open:**
   - It zeroes x, r, p, Ap and z on every tile first.
   - It runs the solve's prologue once (z := V(r), p := z, gamma := (z, r)), so that p and gamma are a real CG state.
   - It puts back x, r, p, Ap and z on **every tile**, not only the leaves.
   - It zeroes fp and alpha before the replay, so a replay that wrote nothing cannot pass.
   - It compares x, r and z on every tile, plus fp and alpha, with `memcmp`.
   - It throws if the direct alpha is 0 or not finite, which would make the check vacuous.
   - It prints the graph's node counts and the capture and instantiation times.
   - The iteration lives in `air::TestHookCgIteration`, a named function with external linkage rather than a lambda in an unnamed
     namespace, to stay clear of nvcc's extended-lambda enclosing-function rules.
5. **Beyond the brief, added for the decisions' evidence:**
   - **(f)** Shows what an update carries into the WHILE node's body: another counter pointer and another launch width, with the old
     counter left untouched. It also measures the re-instantiation after a topology change. The brief's (b) alone could not tell an
     effective update from one that was accepted and ignored, because both configurations count to 100.
   - **(g)** Runs Cirrus's CG iteration as a WHILE node's body: 3 passes, bitwise equal to 3 direct passes. It uses a second hook,
     `CaptureCgIterationsInWhileMatches(AirSolver&, int passes)`, declared in `air_test_hooks.h`. This is A4's mechanism checked ahead
     of Task 7.
   - **The block-partials pattern in `test_pcg_fused_capture` (b).** The 186-block and 93-block sums are equal bit for bit, so the
     brief's assert alone could not show that the grid changed.
   - **A `SequenceGraph` update check.**
   - **The CUDA runtime and driver API versions** are recorded in both JSON files.
   - **(f) and (g) are asserted only while the node is supported.** (g) runs only when `while_node` is true.
6. **The JSON is written before the last assert** of (d) and of (g), so that a failing check would still be recorded.
7. **No separately observed red compile (Step 2).** All the code was written before the first build window, to keep the hold windows
   few.
8. **The measurements-doc text is in this report** (below) and not in `doc/aero-s7-measurements.md`, per the controller.

## Text for `doc/aero-s7-measurements.md` §2.3

### 2.3 The capture results (§4.6.1 item 4)

Plan Task 4 (commit db20886), `test_air_graph_feasibility` and `test_pcg_fused_capture`, 2026-10-16:

- nvcc 12.6.68 (runtime 12060), NVIDIA driver **610.88** (driver API 13030), RTX 4090 under WDDM, `win-release-double`.
- Not run on 596.21.
- Both tests passed in each of 5 processes. The findings are in `output/test/s7_graph_feasibility.json` and
  `output/test/s7_pcg_capture.json`.
- The times are host wall times of one build (capture plus instantiation or update), in one process each. The GPU was held for the
  tests but not measured idle under §4.1, so they are indicative only. They give the range over the 5 processes, and the first
  process's value where it stands out.

| question | result on 610.88 | evidence | the path it selects |
| --- | --- | --- | --- |
| the conditional WHILE node: `cudaGraphConditionalHandleCreate`, the node added to a capture by `cudaGraphAddNode`, its body captured by `cudaStreamBeginCaptureToGraph`, `cudaGraphSetConditional` from the device | supported | (a) the body counts to 100. (c) a NaN input stops after one pass. (g) 3 passes of Cirrus's CG iteration (60 kernel nodes, cub's reduction among them) as the body are bitwise 3 direct passes. The first build takes 0.63–0.75 ms (1.73 ms in the first process); with the CG body, 0.23–0.24 ms. | Task 7 builds A4 as `air::WhileGraph`; Task 9 builds the labelling as `WhileGraph`; Task 14's halving fallback is a WHILE node. No block replay. |
| `cudaGraphExecUpdate` on a graph that holds a conditional node | an update while the topology is unchanged: the new handle, pointers and launch widths in the body are carried (0.006–0.035 ms on a 3-node graph). A body of another topology is refused (`cudaGraphExecUpdateErrorTopologyChanged`) and re-instantiated (0.05–0.06 ms; 0.56 ms once). | (b), (f): the updated replay writes the new counter at the body's new width (256) and leaves the old counter untouched. | Tasks 7 and 9 refresh by update for each generation. The re-instantiation (counted, timed) is taken only when the topology changes, for example a level of the V-cycle without tiles. |
| Cirrus's CG kernels captured on the per-thread default stream (`air` built with `--default-stream=per-thread`, P-R7) | captured; the replay is bitwise equal to the direct launches | (d): the operator, (p, Ap) by `DotAsync` with cub's reduction, the alpha, both vector updates and the V-cycle: 60 kernel nodes on 232 leaf tiles (553 tiles) of `v2_plate_impulsive_l5` after a step. Captured in 0.05–0.06 ms, instantiated in 0.12–0.16 ms. | The per-thread stream stands; the explicit capture stream (Task 4 Step 5) is not built. |
| the cooperative kernel inside a capture (186 blocks of 256, `grid.sync()`, `cudaLaunchCooperativeKernel` on a blocking stream) | captured; the replay is bitwise equal to the direct launch | `test_pcg_fused_capture` (a) | Task 14 captures the Newton step as one graph with the PCG's cooperative launch inside. |
| a captured cooperative launch's grid changed through an update (186 to 93 blocks) | updated | (b): the replay equals a direct launch at 93 blocks and writes exactly 93 block partials | Task 14 refreshes the Newton graph by update when the pair counts change. |
| a plain captured sequence (`air::SequenceGraph`) at another launch configuration | updated (0.003–0.004 ms) | (e) | — |
| a replay at another generation than its build's (§11.2 mode 1) | refused: "stale graph: built at generation 5, replayed at 6" | (e), and the `WhileGraph`'s in (a)–(c) | — |

With the air on the per-thread stream, the air's and the coupled tests pass unchanged (27 of 28 on 2026-10-16). The bitwise tests
`test_air_robin` (d), `test_air_solver_split` and `test_air_box_equals_smokesphere` are among them. `test_air_probe` fails on its
ledger column count: it asserts 43, while the air ledger has 49 since Task 2's 7aaa72f, so the failure does not depend on the stream.

## Concerns

1. **`test_air_probe` already fails** (see above). The fix is outside this task's files: `test_air_probe.cu:267` asserts 43 columns,
   which should be 49 if the rest of its row parsing lines up. Owner: Task 2's follow-up, or the controller.
2. **The times are indicative.** They are not under §4.1's protocol, and (d) and (g) run on a small grid. Task 7 measures its CG
   graph's capture, update and instantiation per generation on the real scenes, as §2.5 and R22 require.
3. **What the per-thread stream does not cover. For Tasks 7 and 9:**
   - **The `.cpp` files of `air` do not get the flag.** These are Common.cpp, Driver.cpp, MetaData.cpp, Random.cpp, GPUTimer.cpp and
     robin_ldlt.cpp, which MSVC compiles without `CUDA_API_PER_THREAD_DEFAULT_STREAM`. GPUTimer's `cudaEventRecord(mStart)` records on
     the legacy stream. A GPUTimer or any other legacy-stream call inside a captured region would invalidate the capture (A1 removes
     those timers in Task 5).
   - **Other targets are not built with it either.** This covers `air_facade.cu`, the test TUs, `cs_device` and `aero_couple`.
   - **Shared template instantiations could reach the legacy stream through the linker.** A thrust or cub template instantiated both
     in a per-thread TU of `air` and in a legacy TU of another library (in `aero_run`, which links both) could be folded by the linker
     to the legacy copy. Its launches inside a capture would then go to the legacy stream.
     - Checked for the CG iteration: every launch it captures is a Cirrus or air instantiation, and cub's `DeviceReduce::Sum` on
       `double*` appears only in Cirrus's `DeviceReducer`.
     - Not checked: new thrust calls in Task 9's labelling capture (for example `components.cu:527`'s `copy_if`, which also allocates
       and synchronises).
4. **Ordering with the PCG's stream.** The per-thread stream orders with the legacy stream but not with the PCG's own blocking stream
   (`pcg.cu:341`). P-R7's argument is that a legacy operation of the driver always lies between the two. The coupled tests on the
   real air pass (`test_couple_facade_smoke`, `test_couple_redo`), but this is an ordering argument, not a proof by test of every path.
5. **The brief's JSON key `reinstantiate_ms`** holds the (b) rebuild's time whether that rebuild updated or re-instantiated. Here it
   is the update's time (0.022 ms). The re-instantiation's own cost is `topology_change_ms` (f).
6. **IMPORT.md.** Its "Built by CMake as the library `air`" bullet does not mention `--default-stream=per-thread`, a build flag that
   now applies to every Cirrus `.cu`. No file under `src/cirrus/` changed, so no "Local deltas" row is due. The controller may want a
   sentence in that bullet.

## Fix round 1 (review task-4-review.md: 0 Critical, 3 Important, 7 Minor; mine I-2, M-2 to M-6)

Commit **c33da90** on `s7-t4`, 4 files, by name: `src/air/air_test_hooks.cu`, `src/cirrus/IMPORT.md`,
`test/test_air_graph_feasibility.cu`, `test/test_pcg_fused_capture.cu`.

### The findings

- **I-2, fixed.** Only (a)'s first `build`, `launch` and stream synchronisation now sit in the try that decides "WHILE node
  unsupported", and only that try sets `while_node` false. Every later step runs only while the node works, and each has its own
  try: (b) with (c) and the stale check, (f)'s parameter update, and (f)'s topology change. A `runtime_error` in one of those is
  recorded under `exec_update_error`, `update_carries_parameters_error` or `topology_change_error`. The JSON is written, the error goes
  to stderr, and the test fails.
- **M-2, fixed.** IMPORT.md's "Built by CMake as the library `air`" bullet gains one sentence: since Task 4 (P-R7) the CUDA sources
  compile with `--default-stream=per-thread`, onto a blocking stream that orders with the legacy stream both ways, so that the CG can
  be captured; no source line changes. This is not a Local deltas row.
- **M-3, fixed. The two templates' condition handles turn out to have the same value.**
  - (f)'s body kernel, `RecordBody`, now writes the handle it was given. The test also records the host value of each template's
    handle.
  - On 12.6 / 610.88 both templates' handles are **0x1**: a graph numbers its own handles. Every `WhileGraph` template's single handle
    therefore has the same value, and an update has no handle to remap. The updated body saw 0x1 = the new template's.
  - The JSON gains `update_handles_differ` (false) and `update_body_saw_new_handle` (true), and the line printed says so.
  - The loop's evidence stands: with `cudaGraphCondAssignDefault` a handle that no kernel sets is 0 at every launch, so the new
    counter's 100 shows that the node reads the handle the body sets.
  - The report's earlier wording ("the new conditional handle ... carried") should read "the handle, the same value in both templates".
- **M-4, fixed.**
  - The ms keys are now named for what happened: `update_ms` or `reinstantiate_ms` for (b), `update_carries_parameters_update_ms` /
    `_reinstantiate_ms`, `topology_change_reinstantiate_ms` / `_update_ms`, and `sequence_update_ms` / `sequence_reinstantiate_ms`.
  - A `"timing"` key states: "indicative: the host wall time of one build (the capture and the instantiation or update) in one
    process, not measured under section 4.1's protocol".
- **M-5, fixed.** `TestHookCgIteration` is now in the unnamed namespace (internal linkage). nvcc 12.6 accepts the extended
  `__device__` lambdas there, so the earlier comment's external-linkage reason was wrong and is removed.
- **M-6, fixed.**
  - Every CUDA call in `test_air_graph_feasibility.cu` goes through `CHECK`, which prints the call, the file, the line and the error's
    name, then fails an assert. This covers the versions, `cudaMalloc`, `cudaMemset`, `cudaMemcpy` (through `ReadInt`) and
    `cudaStreamSynchronize` (through `Sync`).
  - `test_pcg_fused_capture.cu`'s last three graph destroys go through `CS_CUDA_CHECK` too.
- **I-1, I-3, M-1, M-7:** not mine (the controller's, or carried to Tasks 7, 9, 12, 13 and 14). Nothing changed for them.

### Tests

Three runs of `test_air_graph_feasibility` and `test_pcg_fused_capture`: two through ctest with `-V` (logs
`H:\aero_build\s7-t4-fix1-ctest.log`, `...-ctest3.log`) and two direct runs. Both tests passed every time. The results are unchanged:

- (a) 100; (b) update; (c) 1 pass;
- (f) update, with the old counter -1, the new 100, width 256, handles 0x1 / 0x1, the body saw 0x1;
- (f) topology change: refused, `TopologyChanged`, re-instantiated in 0.059–0.086 ms;
- (e) replayed, the stale replay refused, the update;
- (d) bitwise, 60 kernel nodes; (g) bitwise;
- cooperative: captured, and the update applied (block 92 written, 93 untouched).

The JSON as the last ctest left it:

```json
{"cirrus_capture": true, "cirrus_in_while": true, "cuda_driver_api": 13030, "cuda_runtime": 12060, "exec_update_refusal": "",
 "exec_update_with_conditional": true, "first_build_ms": 1.0331, "sequence_graph": true, "sequence_update": true,
 "sequence_update_ms": 0.0028, "timing": "indicative: the host wall time of one build (the capture and the instantiation or update) in one process, not measured under section 4.1's protocol",
 "topology_change_refusal": "cudaErrorGraphExecUpdateFailure, cudaGraphExecUpdateErrorTopologyChanged",
 "topology_change_reinstantiate_ms": 0.0652, "topology_change_reinstantiated": true, "update_body_saw_new_handle": true,
 "update_carries_parameters": true, "update_carries_parameters_update_ms": 0.0202, "update_carries_parameters_updated": true,
 "update_handles_differ": false, "update_ms": 0.0186, "while_node": true}
```

The full air and coupled regression was not rerun. The only library change is `TestHookCgIteration`'s move into the unnamed namespace,
which only the two S7 hooks call.

### Hold protocol

- **12:31:32** — `HOLD.t4` created by exclusive create. No other HOLD file existed.
- **Until 12:32:19** — waited for the queue's `aero_run_83a5db6` (`b1w_glide3_40f`, PID 22700), which ended at 12:32:19. The queue
  then held `b5_teaser_40f` on `HOLD.t4`.
- **12:32:57–12:34:27** — three small builds (exit 0) and the test runs.
- **12:34:32** — `HOLD.t4` deleted.

### For the §2.3 fold-in (I-1)

- **Key names.** Use `update_ms` (was `reinstantiate_ms`) and `topology_change_reinstantiate_ms` (was `topology_change_ms`).
- **The handle.** Read the handle row as: "an update while the topology is unchanged: the pointers and launch widths in the body are
  carried; the condition handle has the same value (0x1) in every template, so there is nothing to remap".
- **M-1.** The GPUTimer / `.cpp` remnant is moot, as the review says: `GPUTimer` is never instantiated.
