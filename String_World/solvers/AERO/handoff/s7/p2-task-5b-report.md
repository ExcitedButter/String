# S7 phase 2, Task 5b: the probe on a second stream beside sweep 0's shell solve (`acceleration.probe_stream`, spec 7.5's measured option) — report

Status: DONE_WITH_CONCERNS (the concerns are at the end). The decision is **not adopted**: Δ_stream / Δ_inplace = 0.767 > 0.5.
`probe_stream` stays false under both profiles, and the code is kept as the measured option.

- Branch `s7-p2-t5b` from `s7-perf` 41e304f. The code is e66a711; the decision (this report and the measurements' §3) is the second
  commit.
- Frozen runner: `.worktrees/s7-p2-t5b/build/win-release-double/Release/aero_run_p2t5b.exe`, SHA-256
  `fd72ed6c5edd7ccb9eefabb4c2b6297ece38031a7d40d12697c5e79517872dc4`. It is a copy of the e66a711 build (the listed targets
  `--clean-first`, then the whole solution); its first launch exited 2.
- `cs_run.exe` of the same build: `d07fc5230a5f804b7b6666af235f73ca0f394ef97d0ad3593847ed4fe96e0a97`.

## What changed (e66a711)

### Cirrus

`src/cirrus/src/GMGSolver.h:127-131`, `GMGSolver.cu:788-789,850`: `solvePcgGraphAsync(..., cudaStream_t launch_stream =
cudaStreamPerThread)`, and the graph is launched on it. The capture is unchanged (the per-thread stream).

**IMPORT.md row "S7 phase 2 Task 5b"** (`src/cirrus/IMPORT.md`, the last table row): it numbers the lines of the start commit 41e304f
(`GMGSolver.h:127`, `GMGSolver.cu:788`, `:849`). The preamble sentence gains "the row of S7 phase 2 Task 5b … the lines of commit
`41e304f`".

### The air

- `src/air/air_graph.h:37`, `air_graph.cu:167`: `WhileGraph::launch(generation, stream = CaptureStream())`.
- `src/air/air_stage_events.h:78,88`: `IntervalEvents::open(kind, stream)` and `close(s, stream)`.
- `src/air/robin.h:176,192-206,263`, `robin.cu:873-890,1177,1193-1222,1260-1276`: these take a stream:
  - `WriteSolveSlot`, `ProbeRhsAsync`, `ProbeTermAsync`, `ProbeSumsAsync`, `ZeroComponentCells`;
  - `SolveWallsClosedAsync`, which refuses another stream without the CG graph or with stale neighbour tiles.
- `robin.cu`: a new `EnsureNeighborTiles` (S7 A4's once-per-generation neighbour pointers, factored out of `SolveWallsClosed`).
- `src/air/air_solver.h`:
  - `:54-55`: forward declarations `CUstream_st`, `CUevent_st`, so the header has no CUDA runtime include.
  - `:285-304`: `set_probe_stream` and `join_probe_device`, with the contract: the fences, the calls that join, and the shared process
    scratch.
  - `:486-489`: `probe_enqueue(stream)` and `join_probe() const`.
  - `:541-548`: the stream, its two events, the on flag and the mutable in-flight flag.
- `src/air/air_solver.cu`:
  - `:431-437`: the destructor synchronises the stream and destroys the stream and its events.
  - `probe_device` (`:1522`): in place, as Task 10 wrote it, when the stream is off, without walls, without the CG graph, or under
    `kCheckRobinDevice`. Otherwise the own-stream branch:
    - `EnsureNeighborTiles` on the per-thread stream;
    - the fence in: record `ready` on `cudaStreamPerThread`, then the probe's stream waits on it;
    - the `kProbe` interval and the launches on the stream, and `d_m_a` copied there;
    - the fence out: record `done`, and mark the probe in flight. On an exception the fence out is recorded too, then the exception is
      rethrown.
  - `set_probe_stream` (`:1566`): a non-blocking stream and two events with timing disabled, created at the first `true`.
  - `join_probe_device`, `join_probe` (`:1582-1592`): `cudaStreamWaitEvent` of `cudaStreamLegacy` and of `cudaStreamPerThread` on
    `done`.
  - `probe_enqueue(s)` (`:1601`).
  - `join_probe()` first in every call that works on the device or reads what the probe writes, 27 of them as the header lists:
    `initial_dt_cfl`, `set_sheet`, both `begin_step`s, `label_components`, `components`, both `commit`s, `commit_device`,
    `finish_step`, `robin_solve`, `robin_solve_device`, `read_step_record`, `set_cg_graph`, both `warm_start_J`s, `last_commit_J`,
    `begin_prescribed`, `step_prescribed`, `snapshot`, `restore`, `discard`, `walls`, `walls_device`, `dump`, `euler()` and
    `robin_state()` (the test hooks read through those two). `probe` and `probe_device` join as well.
- `src/air/air_facade.h:88-92`, `air_facade.cu:171-173`: `Air::set_probe_stream` and `join_probe_device`.

### The driver and the scene

- `src/couple/air_model.h:155-158`: two no-op virtuals. `facade_air.h:58-59` and `facade_air.cu:245-247` forward them.
- `src/couple/aero_simulator.cu`:
  - `:353`, `:500-504`: `probe_beside_shell = acc.probe_stream && rule == BetaRule::SheetMass && acc.air_cg_graph`, passed to
    `set_probe_stream`.
  - `run_step_device` (`:1301-1372`): when that holds on a probed step, the probe is launched after the warm start J⁰ and `launch_scale`.
    Sweep 0's shell solve and `sweep_velocity_device_impl` follow, then `join_probe_device()` and `carry_fold_device`, before
    `launch_sigma`. Otherwise today's order is kept statement for statement.
  - `:1677-1679`: `set_reference_algebra(true)` throws `std::logic_error` naming `acceleration.probe_stream` (P-RB20).
- `src/scene/scene_desc.h:284`, `scene_desc.cpp:849,869,1310`: the key `probe_stream` (`as_bool`, written when given).
- `src/scene/acceleration.h:35-38,77,93`, `acceleration.cpp:63-64,91,122`: s7 false and legacy false; the JSON block and the banner
  (`probe_stream false`).

### Tools

- `tool/aero_s7.py`: `probe_overlap`, `probe_overlap_line`, `probe_overlap_decision` and `cmd_probe_overlap` (`:861-940`); the
  `probe-overlap --runs INPLACE STREAM` parser (`:2704`); the usage text (`:37`).
- `tool/plane/test_aero_s7.py`: `test_probe_overlap_reads_the_probed_steps_against_their_neighbours` (`:1445`).

### Tests

- `test/test_air_probe.cu`: (h) and (i) (`:38-47` the header, `:194-252` the helpers, `:485-556` the cases).
- `test/test_scene_config.cpp:510-519`: the round trip of both values; 1 and "true" refused naming the key and "boolean".
- `test/test_aero_run_options.cpp:145-160,262-263`: the defaults false/false, the banner, the key over both profiles, "1" refused, and
  `resolved_config.json` writing and re-parsing the key.
- `test/test_couple_sweeps.cu` (q) (`:571-586`): the reference algebra refuses `probe_stream`.

## Tests

- **Failing first** (`output/s7/p2/t5b/checks/step1_*.log`): `test_air_probe.cu(495): error : class "air::AirSolver" has no member
  "set_probe_stream"` (and `(511)` `join_probe_device`); `test_scene_config.cpp(515,13): error C2039: 'probe_stream': is not a member of
  'cs::AccelerationDesc'`; `test_aero_run_options.cpp(147,9): error C2039: 'probe_stream': is not a member of 'cs::AccelerationSettings'`;
  `test_couple_sweeps.cu(574): error : class "cs::AccelerationSettings" has no member "probe_stream"`.
- **ctest** `-E test_air_open_sides -j 1` under `HOLD.p2t5b` (`checks/ctest.log`): `100% tests passed, 0 tests failed out of 82`,
  285.40 s. Task 5's 82 without the open-sides test; no new test file.
- **`test_air_probe: OK`**, with:
  - "(h), (i) flat: B's probe on its stream (beside a 5.00 ms legacy-stream spin, then after it B's Robin solve without the caller's
    join) bit for bit A's in place over 6 steps (90 iterations): m_a, the slots and sums, J and nu, the commits; probe_ms 32.37 in place,
    30.80 on the stream";
  - the tilted line: 396 iterations, probe_ms 112.75 in place and 110.89 on the stream.

  The tilted probe, about 19 ms a step, outlasts the spin.
- **Mutations** (`checks/mut{1,2,3}_probe.log`). Each was reverted; the test was rebuilt and `test_air_probe: OK` again
  (`checks/probe_restored.log`).
  - M1, the internal join of `robin_solve_device` dropped: "(i) flat step 3: B's Robin solve after its probe differs from A's (J 0,
    nu 0)", assertion at line 530.
  - M3, the fence in dropped: "(h) flat step 0: B's probe on its stream differs from A's in place (m_a 0, the slots and sums 0)", line
    538.
  - M2, the join's legacy wait dropped: survives (see the concerns).
- **pytest**: `test_aero_s7.py`, `test_aero_v7.py`, `test_compare_glide.py` 133 passed (`checks/tooltests.txt`).

## Checks

- **485 files**: `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells differ` (`checks/uncoupled.txt`).
- **V4 s7**, `p2/t5b/v4_55_k8_s7` with `--set acceleration.probe_stream=true` (the banner reads `probe_stream true`), against
  `p2/t5/v4_55_k8_s7`: `V4 VERDICT: IDENTICAL`. That is 4 of 4 bgeo, stats.csv 0 cells and sheet.csv identical; the coupled ledger's
  non-clock columns: none differing, 30 rows. `AIR LEDGER VERDICT: EQUAL` (`checks/v4_s7_compare.txt`, `v4_s7_air_ledger.txt`).
  - The probe ran on its stream: the probed step 20's `air_ms` is 11.26 against Task 5's 20.91.
- **V4 legacy**, `p2/t5b/v4_55_k8_legacy` against `p2/ref/v4_55_k8_legacy`: `V4 VERDICT: IDENTICAL` (309 rows, no differing non-clock
  column), `AIR LEDGER VERDICT: EQUAL`.

## The measurement (Step 6) and the decision (Step 7)

The pair ran on `output/s7/scripts/p2/t5b_windows.sh` (log beside it), 10:48:55–11:08:59, on the frozen runner, timed, with `--repeats 2
--guard`. Both windows were idle at the first attempt, with the canaries in the 8 µs state (8.2 / 8.2 and 8.4 / 8.3 µs).

`probe-overlap` (`checks/probe_overlap.txt`) counts the steps from step 9: 1,551 steps, 77 probed steps (every 20th from step 20; step
0 excluded) and 462 unprobed neighbours within ±3.

| window | probed `total_ms` | neighbours | Δ | `probe_ms` (air ledger) |
| --- | ---: | ---: | ---: | ---: |
| `p2/t5b/e4_40f_inplace` | 258.616 | 223.078 | **35.539** | 35.714 |
| `p2/t5b/e4_40f_stream` | 250.485 | 223.217 | **27.268** | 56.710 |

**Δ_stream / Δ_inplace = 0.767 > 0.5: NOT ADOPTED.** The overlap is real: WDDM did not serialise the streams, and the probed step saved
8.3 ms. That is 0.41 ms a step amortised; the windows read 224.1 against 224.5 ms a step.

- On its stream the probe ran 1.59× slower (56.7 against 35.7 ms), sharing the GPU with the fused PCG.
- `shell_ms` on a probed step rose to 97.47, against 95.60 on its neighbours.
- About 25 ms remains as the wait at the join.

The overlap window is tight even without contention. Sweep 0's shell solve averages about 19 ms (95.3 ms over 5.06 shell solves a
step), and hiding half of the 35.5 ms needs about 17.8 ms of it. The windows' rows and this reading are in
`doc/aero-s7-measurements.md` §3.1.5. The decision is re-read if Task 8 or 9 adopts the factor path.

- Not adopted, so the decision commit holds the document and this report; `acceleration.cpp` and `test_aero_run_options` are unchanged.
- No glide or teaser windows were run.
- Task 3's "before" is `p2/t5/`.
- Its s7 V4 reference is `p2/t5b/v4_55_k8_s7`, byte-identical to `p2/t5/v4_55_k8_s7`.

## Rulings

- **`test_couple_sweeps.cu` in the code commit**, outside the plan's file list. Why: P-RB20's refusal is a new branch, and (q) is where
  the reference algebra's refusals are tested. Cost if wrong: one test file in the commit.
- **(h) and (i) run on both plates, and (i) on the same twins' steps 3–5.** Why: the tilted probe (about 19 ms) outlasts the 5 ms spin,
  so (h) also exercises the join while the probe is still running. A's calls of a step come before B's because the two solvers share
  `air::Scratch` and `air::Arena`. Cost if wrong: none (more coverage).
- **The neighbour tiles are made current on the per-thread stream before the fence in** (`EnsureNeighborTiles`), and
  `SolveWallsClosedAsync` refuses another stream with stale ones. Why: the probe is the first solve of a step on a new generation, and a
  `CalculateNeighborTiles` after the fence would race the probe's solves. Cost if wrong: none (the same kernel, earlier on the same
  stream).
- **The probe runs in place under `kCheckRobinDevice`, without the CG graph, or without walls.** Why: the crosscheck's downloads read the
  host, the loop CG synchronises the per-thread stream, and with no walls there is nothing to probe. Cost if wrong: none.
- **The join is two `cudaStreamWaitEvent`s, the legacy stream and the per-thread stream, used by the facade's call and internally.** Why:
  the plan's fence. Cost if wrong: one redundant wait a probe (M2).
- **`probe-overlap` reads "from the 10th step" as step ≥ 9.** The steps are numbered from 0, and step 0's probe is excluded: 77 of the 78
  probes. The neighbours are the unprobed steps within ±3 of a counted probed step, also from step 9. The tool exits 2 when the runs ran
  different binaries or their `probe_stream` is not false, true. Cost if wrong: a re-read of the same ledgers.
- **The pair ran with `--repeats 2 --guard`**, as the per-item windows do. Cost if wrong: none.
- **The air ledger's `probe_ms` under the stream is the probe's span on its own stream.** The interval's events are on that stream.
  The driver's `kProbe` event pair is on the legacy stream and reads about 0, so the coupled `air_ms` no longer holds the probe; `total_ms`
  does. Cost if wrong: one column's meaning under an option that is off.
- **The phase-2 ledger's entry is left to the controller.** This report and §3.1.5 carry the numbers.

## Concerns

- **M2 is an equivalent mutant.** With the per-thread stream's wait in place, the legacy stream already orders after the probe's end
  (P3: the legacy stream waits for the blocking streams' earlier work), so no test can see the explicit legacy wait. It is kept as the
  plan's fence.
- **Every solver of a process shares `air::Scratch()` slots 3–4 and `air::Arena()` slot 0.** A second solver's air work between one
  solver's probe on its stream and that solver's join would race with it. This is documented in `air_solver.h`. The coupled driver has
  one solver; `test_air_probe` orders its twins.
- **The build's `aero_run.exe` was relinked after the mutations were reverted** (`bff210f1…`, the same source as e66a711). The
  measurements and the V4 checks ran on the frozen copy, which was made before the mutations.
