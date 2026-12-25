# Task 4 re-review (fix round 1: db20886..c33da90 on s7-t4)

Read-only, scoped. No build, no GPU run; the recorded outputs are the implementer's. Read: the original review, the fix diff, the report's "Fix round 1", and the current `src/air/CMakeLists.txt:54-56`, `test_air_graph_feasibility.cu`, `test_pcg_fused_capture.cu`.

## Status

| finding | status | evidence |
| --- | --- | --- |
| I-2 (any runtime_error recorded as "WHILE node unsupported") | addressed | The try at `test_air_graph_feasibility.cu` hunk "(a) the feature probe" now holds only `g.build`, `g.launch(1)` and its synchronisation (a failed sync is converted to a `runtime_error` with the error name). Only that catch sets `node_ok = false`. (b)+(c)+stale check, (f)'s parameter update and (f)'s topology change each have their own try; the catch calls `fail(key, e)`, which writes `exec_update_error` / `update_carries_parameters_error` / `topology_change_error`, writes the JSON, prints to stderr and asserts (`NDEBUG` is undefined). This is the shape asked for. A `logic_error` (stale check) is not caught and still aborts. |
| M-2 (IMPORT.md build bullet) | addressed | `src/cirrus/IMPORT.md` +4 lines in the "Built by CMake" bullet. Accurate to the flag's scope: `src/air/CMakeLists.txt:54-56` puts it in `target_compile_options(air PRIVATE ...)` under `$<COMPILE_LANGUAGE:CUDA>`, so exactly the CUDA sources of the vendored tree (all are `air` sources) get it. "A blocking stream that orders with the legacy stream both ways" matches the CUDA semantics of the per-thread default stream, and "no source line changes" is true (no `src/cirrus` file in the diff, so no Local-deltas row). It names P-R7 and Task 4. It does not say what stays on the legacy stream (`cs_device`, `aero_couple`, the tests, `.cpp` files); optional, see N-2. |
| M-3 ((f) cannot tell old from new handle) | addressed, with a limit on what it shows | `RecordBody` writes the handle the body was given; the test records both templates' host handle values and prints and stores `update_handles_differ` (false) and `update_body_saw_new_handle` (true); the assert includes `h_seen == h11`. See the judgement below. |
| M-4 (JSON key / timing caveat) | addressed | The key names the event (`update_ms` / `reinstantiate_ms`, `update_carries_parameters_update_ms` / `..._reinstantiate_ms`, `topology_change_reinstantiate_ms` / `..._update_ms`, `sequence_update_ms` / `sequence_reinstantiate_ms`); `out["timing"]` is set first, so it is in every write including the `fail` path. The remaining part of the original fix (explaining the keys and the caveat in section 2.3) is I-1, the controller's. |
| M-5 (`TestHookCgIteration` external linkage) | addressed (by a better route than asked) | `air_test_hooks.cu` hunk: the function moved inside the anonymous namespace, the "needs external linkage" comment removed. The original review proposed a declaration; internal linkage removes the exported symbol altogether. Callers (`:409, :426, :485, :498`) are all in the same TU. Not verified by me: that nvcc 12.6 accepts the extended lambdas there; the report says it built and the two tests ran three times, which is the evidence. |
| M-6 (unchecked CUDA calls) | addressed | `CHECK` macro (prints call, file:line, error name, asserts); `ReadInt` and `Sync` helpers; every `cudaMalloc`/`cudaMemset`/`cudaMemcpy`/versions call in the test goes through it. A grep of the file for `cuda*(` not under `CHECK(` finds only the macro body, the two kernels' `cudaGraphSetConditional` (device code) and the (a) sync, which is checked by hand and thrown. `test_pcg_fused_capture.cu`'s three graph destroys now use `CS_CUDA_CHECK`. The probe calls there (`cudaLaunchCooperativeKernel`, `cudaStreamEndCapture`, `cudaGraphInstantiate`, `cudaGraphExecUpdate`) stay unchecked deliberately: their results are what the test records. |

Not in scope of this round (unchanged, as stated): I-1 (controller: section 2.3 text), I-3, M-1, M-7 (carried).

## Judgement on the M-3 finding (both handles are 0x1)

- The reasoning is sound for what it concludes. In `g` (alive from (a)) and in `f`'s two templates the one conditional handle has the value 1 each time. Because `g` and `f`'s first exec are alive while the next handle is created, a process-wide counter or a reuse of freed ids would not give 1 again; "a graph numbers its own handles" is the likeliest reading, and "an update has no handle to remap" follows for the one-node-per-graph shape that `WhileGraph` builds.
- But `update_body_saw_new_handle == true` shows nothing when the two values are equal: `h_seen == h11` holds whether the update carried the new kernel argument or kept the old one. The check would only bite on a driver or a graph shape where the values differ. So it does not, by itself, demonstrate what Task 7 needs.
- What Task 7 needs (an updated exec runs the new body and the new parameters) is shown by other assertions that do discriminate: the old counter stays -1, the new counter reaches 100 and the recorded width is 256 (new pointers and launch configuration carried), and the loop terminates only because the WHILE node reads the handle the body sets (`cudaGraphCondAssignDefault` makes an unset handle 0 at each launch). The handle assertion is a harmless extra; the evidence is the counter/width triple. The test's own comment and the printed text say the values coincide, and the JSON puts `update_handles_differ: false` next to the other key, so a reader is not misled if both are read.
- Residual risk, for Task 7 and not this task: a body or prologue that is rebuilt with more than one conditional node (nested WHILE, or a second handle) is not covered; Task 7's forced-reallocation test remains the real check, as the original M-3 said.

## New findings

No Critical or Important. Two Minor.

- **N-1 (Minor). `test/test_air_graph_feasibility.cu`, the (f) handle block (the `assert(... && h_seen == h11)` and the `update_body_saw_new_handle` key).** With equal handle values the assert is vacuous and the key reads as evidence it is not. Suggest, when this file is next touched or in section 2.3: do not cite `update_body_saw_new_handle` as a result in section 2.3 (cite `update_handles_differ: false` and the counter/width triple), or make the assert conditional on `h10 != h11`. The printed "a graph's own index of its handle" is an inference printed as fact for the equal case; harmless on this toolkit, worth wording as "apparently" in section 2.3.
- **N-2 (Minor). `src/cirrus/IMPORT.md`, new sentence.** It does not say what is outside the flag (`cs_device`, `aero_couple`, `air_facade.cu`, the test TUs stay on the legacy stream, and with them the air-to-PCG ordering of I-3). Optional: one clause, so the next reader of IMPORT.md does not assume the whole build is per-thread.

## Verdict

All findings addressed

(I-2, M-2, M-3, M-4, M-5, M-6 are addressed; M-3 with the limit above. I-1 remains the controller's to commit before Task 7, I-3, M-1, M-7 are carried by design. New findings: 2, both Minor.)
