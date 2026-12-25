# S7 phase 2, Task 5b - review (the probe on a second stream beside sweep 0's shell solve; `acceleration.probe_stream`)

Reviewer worktree `.worktrees/s7-r-p2t5b` (detached e77ccaa), diff `41e304f..e77ccaa`, 28 files. Nothing fixed, nothing committed; my
mutations were reverted (`git status` clean in the worktree).

**Spec: ✅**
**Quality: Approved**

Findings: no Critical, no Important, four Minor (below). C/I/M = 0/0/4.

## 1. Spec compliance

- ✅ The key `acceleration.probe_stream`, a boolean (`scene_desc.h:284`, `scene_desc.cpp:869` `as_bool`, written when given `:1310`); s7 false,
  legacy false (`acceleration.cpp:63-64`), the JSON block (`:91`), the banner (`:122`). `test_scene_config` round trip of both values, `1` and
  `"true"` refused naming the key and "boolean"; `test_aero_run_options` defaults, banner, key over both profiles, "1" refused,
  `resolved_config.json` writes and re-parses it. Both pass here.
- ✅ P-RB20: `set_reference_algebra(true)` with the key true throws `std::logic_error` naming `acceleration.probe_stream`
  (`aero_simulator.cu:1677-1679`); `test_couple_sweeps` (q) passes (line quoted below).
- ✅ The Cirrus change is exactly the launch stream: `GMGSolver.h:127-131` / `GMGSolver.cu:788-789` add the last parameter
  `cudaStream_t launch_stream = cudaStreamPerThread`, `:850` is `v.graph.launch(gen, launch_stream)`; the capture (recorders on the per-thread
  stream), the record, the cache test, `checkComponentsGrid`, the arena reserve - every other statement - are untouched (read both diffs whole).
  `WhileGraph::launch(generation, stream = CaptureStream())` (`air_graph.cu:167-169`) keeps the generation check first. Every other caller
  passes nothing and gets the per-thread stream as before.
- ✅ IMPORT.md: the new last row has the form of the rows above (file(s), change, why); its three line numbers are those of 41e304f
  (checked with `git show 41e304f:...`: `GMGSolver.h:127` the declaration, `GMGSolver.cu:788` the definition, `:849` the `v.graph.launch(gen)`);
  the preamble gains the clause "the row of S7 phase 2 Task 5b ... the lines of commit `41e304f`" and the previous "at the end" becomes
  "after Task 11's".
- ✅ The driver's order only when `acc.probe_stream && rule == BetaRule::SheetMass && acc.air_cg_graph` (`aero_simulator.cu:353,500-504`, `rule`
  set at `:403`, before). The two branches of `run_step_device` (`:1301-1372`): with `probe_beside` false the three statements are today's, in
  today's order (`if (probe_pending && nw>0 && !probe_beside)` = the old `if`; `else if (!probe_beside)` = the old `else`; the two new blocks
  are guarded by `probe_beside`). On a probed step with it true the old branch's `carry_spread` is skipped, as it was on a probed step before.
- ✅ C++17/C++20 boundary: `air_solver.h:54-55` forward-declares `CUstream_st` / `CUevent_st` only; `air_facade.h` and `couple/air_model.h`
  add `bool`-only signatures; `air_stage_events.h` and `air_graph.h` already include CUDA. No CUDA runtime include added to a header a
  contact_solver TU reaches. The four test targets and `aero_couple`, `air_facade`, `cs_host`, `cs_device` built clean here.

## 2. Correctness, the streams and the fences (read line by line)

- **Fence in** (`air_solver.cu:1545-1548`): `EnsureNeighborTiles` (per-thread stream) -> `cudaEventRecord(ready, cudaStreamPerThread)` ->
  `cudaStreamWaitEvent(probe, ready)`, all before the interval and the first launch. What the probe reads is enqueued on the per-thread stream
  by `begin_step` (walls, normals, `d_wall_comp`, grid channels, components, Robin state's `walls`) or by the warm start J0 (sides); the driver's
  earlier legacy-stream work (including the previous carry fold's read of `m_a_probe`) is ordered before the event by P3 (the per-thread stream
  is a blocking stream). Nothing the probe reads is enqueued on the legacy stream only. Dropping this fence is caught (report's M3, line 538).
- **Fence out** (`:1572-1574`): `cudaEventRecord(done, probe)` after the last launch and the `d_m_a` copy, then the in-flight flag; the interval's
  end event is recorded before it, so the step's end reads `probe_ms` after the join. **Join** (`:1590-1594`): flag cleared, `cudaStreamWaitEvent` of
  `cudaStreamLegacy` and of `cudaStreamPerThread` on `done`, no host wait.
- **Every entry joins first.** I listed every public method of `AirSolver` (the public part of `air_solver.h`) against the header's 27: the 27
  are exactly the ones that work on the device or read what the probe writes (checked each in `air_solver.cu`; `probe`, `probe_device` and
  `set_probe_stream` join too). The calls without a join are host-only (`set_probe_tol`, `set_frame`, `write_frame_stats`, `ledger_*`,
  `flush_ledger`, `step_limit_counts`, `set_sync_timers`, `crosscheck()`, `set_labelling_*`, `ring_size`, the getters) or return a pointer
  (`step_record_device`, `robin_sweep_words_device`, `wall_blocks`, `sheet_walls`, `component_*`, `solid_state`, `tile_load_check`): see Minor 3.
  `set_probe_tol` while a probe is in flight is safe (it only sets the host member read at enqueue time). The test hooks read through
  `euler()` and `robin_state()`, both joined.
- **`set_probe_stream`** (`:1566-1580`): joins first; at the first `true` creates a `cudaStreamNonBlocking` stream and two `cudaEventDisableTiming`
  events, with the failure path destroying what was made and throwing; `true` twice creates once; `false` after `true` keeps the stream and
  events (flag only; any in-flight probe joined first). Destructor (`:431-437`): only if the stream exists, `cudaStreamSynchronize`, destroy
  the events and the stream, return codes discarded (a torn-down context gives an error nobody reads); events destroyed while a stream still
  waits on them is allowed (deferred). Sound.
- **The exception path** of the own-stream branch (`:1558-1566`): the interval closed on the stream, `done` recorded, the flag set, then
  `throw`. The state is consistent for `discard`/`restore` (both join first) and for the deferred-error read (`read_step_record` joins before it
  reads the error words). `mProbed` is not set on the throw (as in place).
- **`WhileGraph::launch(generation, stream)`**: the graph is captured on the per-thread stream and launched on the probe's; the device-side
  stop (the conditional handle) lives in the graph, the generation check is first and unchanged. `SolveWallsClosedAsync`'s two refusals
  (`robin.cu:1262-1264` another stream without the CG graph; `:1269-1271` stale neighbour tiles) are not reachable through `probe_device`
  (its `own` condition requires `graphAsync()` and `EnsureNeighborTiles` precedes) and no test calls them directly: Minor 2.
- **The in-place path** (stream off, no walls, no CG graph, or `kCheckRobinDevice`): Task 10's statements one for one (`probe_device`
  `:1532-1540`). The only difference is `EnsureNeighborTiles` factored out of `SolveWallsClosed(Async)`: the same kernel on the same
  (per-thread) stream, first thing in the solve as before; it reads topology only, so its position relative to `ProbeRhsAsync` changes nothing.
  The off path's cost at every join is one flag test. The in-place branch is enforced by `own` (`graphAsync()`), and `kCheckRobinDevice` is excluded.
- **M2 (ruling 4), the equivalent mutant**: the legacy stream orders after every blocking stream's earlier work, the per-thread stream
  is a blocking stream, so the legacy wait is redundant given the per-thread wait. It is equally true the other way: a per-thread-stream command
  waits for earlier legacy-stream work, so the per-thread wait is redundant given the legacy wait. I tested it: with the per-thread wait
  dropped (mutant A below) `test_air_probe` passes. The order of the two waits does not matter. The pair is defensive (one extra wait node a
  probe); neither alone is observable. Minor 4.

## The data flow under R0 (ruling 3, the main judgement)

Race-free. From the probe's launch (after the warm start J0 and `launch_scale`) to `join_probe_device()`, the probe stream reads the walls'
device list, normals and `d_wall_comp`, the Robin state's walls, the newest grid's tiles and channels, the neighbour tiles (made current
beforehand), the components' arrays and the probe tolerance (a host value baked into the graph); it does not read J0 or the scale. It writes
`d_m_a`, the Robin state's `values_d`, `sides_d`, `probe_*_d`, `e_d`, `term_d`, `m_a_d`, the GMGSolver's scalars and `rec_d`,
`air::Scratch()` slots 3-4, the arena's slot 0, the step record's probe slots/sums/error words and the newest grid's channels 0-5. Between
the launch and the join the driver runs only: the `attempt_J0` copy (reads `S.J0`, which the probe does not touch), `apply_NT_device` /
`set_impulse` / `solve_shell` / `sweep_velocity_device_impl`, i.e. the shell's own solver and arrays (stepper x, v, force, `impulse`,
`nt_out`, `d_Nv`; the contact system's cache is `cs::DeviceCache`, not `air::Arena`), and no call into the air (every air call joins and none
occurs there). The shell force under R0 reads `S.J0` and `S.beta` (`wall_beta_device` with `needs_m_a` false for sheet_mass,
`beta.cu:50,143,219`), never m_a nor anything the probe writes; `wall_beta_device` is passed `S.m_a`/`S.has_m_a` but does not dereference them
under R0. After the join (legacy and per-thread streams wait on `done`) come `carry_fold_device` (reads `m_a_probe`, `d_walls`, `m_f`; writes
`m_a_tri`/`has_tri`/`S.m_a`/`S.has_m_a`), `launch_sigma` (reads `d_Nv`, `J0`, `beta`) and the sweep's Robin solve (an air call: joins; its
order on the per-thread stream). The only state shared outside the two streams is the process's `air::Scratch`/`air::Arena` (ruling 6), used by
the probe's solves and by no other code between launch and join (the shell does not use them; the contract is stated in `air_solver.h:285-304`).
`S.m_a` is read only after the fold (the ledger sums, later), so moving the fold changes no value. Execution evidence: V4 s7 with the key true
IDENTICAL, air ledger EQUAL. What the argument leans on and no ctest touches: Minor 1.

## 3. The tests

- (h)/(i) (`test_air_probe.cu:38-47`, `:194-252`, `:485-556`): the twins identical but the stream; B's probe, then a 5 ms spin kernel on
  `cudaStreamLegacy` (named explicitly, on a device word of its own), then `join_probe_device`; the comparisons are on **device results copied
  by `cudaMemcpy` on the legacy stream** (m_a, the record's slots and sums, J and nu after B's Robin solve without the caller's join, the
  commits' channels 4, 6-8 and `J_c`), bit for bit (`memcmp`), so a stale read would show. A's calls come before B's (shared scratch).
  Whether (h) on the flat plate exercises the join with the probe still running: the flat probe is about 5 ms against the 5 ms spin, so it is
  marginal there; the tilted probe (about 19 ms) outlasts the spin. My mutation D below shows the flat (h) alone does not see a lost join
  (steps 0-2 passed), (i) flat step 3 does. The test as a whole discriminates.
- Config and options tests: as in section 1. (q): passes. The tool's pytest `test_aero_s7.py:1445` discriminates: step 0 is 1000 ms and
  its neighbours 1-3 are 101 (the floor), non-neighbour unprobed steps are 100 (the neighbour rule; 12 neighbours of 51 steps asserted), the
  half case 0.514 is NOT ADOPTED, shared is NOT ADOPTED, two binaries / swapped roles / a missing run exit 2.
- **My mutations** (each reverted; `air_solver.cu` restored from a copy, `git status` clean):
  - A: the join's per-thread wait dropped (`:1593`): `test_air_probe: OK` - survives (equivalent; see M2 above).
  - D: the fence out not recorded (`:1573`): FAILS, `(i) flat step 3: B's Robin solve after its probe differs from A's (J 0, nu 0)`,
    `Assertion failed: false, ... test_air_probe.cu, line 530` (the flat (h), steps 0-2, passed).
  - Driver-order mutations (the join moved after `carry_fold_device`; the own branch without the CG graph): not run, because no ctest
    drives `AeroSimulator` with `probe_stream` true or the air's own stream with the loop CG (grep: the key appears only in the config tests,
    (q) and `test_air_probe` (h)/(i), both with `set_cg_graph(true)`). Such a mutant is caught by nothing in ctest; the V4 key-true byte check
    would see a manifest race on the fold (the probe takes 20-56 ms against the shell's 19 ms sweep 0). The static argument above holds: Minor 1.

## 4. The tests as run

- `checks/ctest.log`: 82 of 82 passed, 285.40 s, between `HOLD.p2t5b taken` 10:34:51 / the GPU free at 10:35:21 and `released` 10:40:08; the
  first launches (exit 2 each) inside the hold; `probe_first.log` OK; mutation logs: M1 line 530, M3 line 538, M2 survives; `probe_restored.log` OK.
- Run by me, under `HOLD.rp2t5b` (taken 11:33:49, two empty `tasklist` polls 30 s apart, no `TIMED_RUN_IN_PROGRESS`, released 11:35:02; later
  short holds around the mutants, each released right after), worktree build `win-release-double`, arch 89:
  - `ctest -R "^(test_air_probe|test_scene_config|test_aero_run_options|test_couple_sweeps)$" -j 1`: `100% tests passed, 0 tests failed out of 4`
    (0.39, 4.34, 2.66, 0.27 s).
  - `(h), (i) flat: B's probe on its stream (beside a 5.00 ms legacy-stream spin, ...) bit for bit A's in place over 6 steps (90 iterations): ...
    probe_ms 31.88 in place, 29.84 on the stream`
  - `(h), (i) tilted: ... over 6 steps (396 iterations): ... probe_ms 111.22 in place, 109.80 on the stream`
  - `test_air_probe: OK (tr M_a 5.6987e-04 ... 112896 pocket cells masked)`
  - `(q) set_reference_algebra(true) refused on a relaxed, an Anderson and a probe_stream simulator, the message naming relax and anderson, and
    probe_stream` / `test_couple_sweeps: PASS`
  - pytest `test_aero_s7.py test_aero_v7.py test_compare_glide.py`: `133 passed in 4.96s`.

## 5. The evidence

- Windows (`run.json`): both `idle` at the first attempt (`waited_s` 0.3), 10:51:01-10:56:52 and 11:01:03-11:06:54 (the queue log
  10:48:55-11:08:59), canaries launch 8.2/8.2 and 8.4/8.3 us, PCG 21.7-22.0 us/iter, air step 55.5-57.8 ms; `binary_sha256` `fd72ed6c...72dc4`
  for both and for both V4 runs; head e66a711, status clean; `resolved_config.json` `probe_stream` false / true; the commands carry
  `--set acceleration.probe_stream=false|true`.
- **Delta recomputed** by my own script (`ledger.csv`, steps >= 9, probed = `probe` != 0, neighbours = unprobed within +-3 of a counted
  probed step): in place 77 probed at 258.616, 462 neighbours at 223.078, **35.539**; stream 77 at 250.485, 462 at 223.217, **27.268**; ratio
  **0.767** > 0.5. The air ledger's `probe_ms` on the probed steps (rows aligned with the coupled ledger, probe flags equal): 35.714 and 56.710
  (1.59x). All equal `checks/probe_overlap.txt`, the report's table and measurements 3.1.5.
- `probed_components.txt`: air_ms 83.431 -> 48.222 on a probed step (neighbours 47.733 / 47.636), shell_ms 94.981/95.327 against
  97.466/95.604, Robin 58.723/58.492 against 58.294/58.493, commit unchanged (20.095 against 20.069); `items_pair.txt` 224.5 against 224.1
  ms a step, the in-place window 1.00x of Task 5's `p2/t5/e4_40f` (223.99 wall; K 1.002x), K 4.060 against 4.055 (the same work).
- V4 s7 with the key true: bgeo 4/4 identical, stats 0 cells, sheet identical, the coupled ledger's 30 rows no differing non-clock column,
  `V4 VERDICT: IDENTICAL`, `AIR LEDGER VERDICT: EQUAL`; probed step 20 `air_ms` 11.262 against Task 5's 20.912 (I read both ledgers) - the probe
  ran on its stream. V4 legacy: 4/4, 309 rows, IDENTICAL, EQUAL. Uncoupled: `TOTAL 485 reference bgeo files: 485 identical`.
- `binaries.txt` was taken at 10:40:27 (before the mutations): `aero_run.exe` = the frozen copy = `fd72ed6c...`; the build's `aero_run.exe` was
  relinked afterwards (10:47:45) and now reads `bff210f1...` (I checked), as the report says; the windows and both V4 runs ran the frozen copy
  by `binary_sha256`. (The V4 runs' `head` is 41e304f, the tree being modified at the time, as for Task 5's; the binary's SHA is the evidence.)
- `tool/aero_s7.py:861-940` read whole: the neighbour rule, the step floor (`step >= first_step`, 9), exit 2 on a missing ledger / different
  binaries / a wrong `probe_stream` pair, the decision line - as the pytest asserts.
- **The decision by the rule**: 0.767 > 0.5, not adopted. The reading is sound and each number traces to a file: saved 35.539 - 27.268 = 8.27 ms
  a probed step (0.41 ms a step over a 20-step stride, the windows' 224.5 - 224.1); the stream probe 56.7 ms against 35.7 (contention with the
  fused PCG - plausible, not isolated by a separate experiment); the join wait of about 25 ms is consistent with the stream window's `driver`
  column 2.6 against 1.4 ms a step x 20 = 24 ms; shell 95.3 ms / 5.06 solves = 18.8 ms a solve against the 17.8 ms the half needs. The gates
  (K 1.001x, Newton 0.999x, Poisson 1.001x in `items_pair.txt`) are unchanged within the run-to-run spread.

## 6. The rulings of the report

1. (q) in the commit: sound. 2. (h), (i) on both plates, A before B: sound (more coverage; required by the shared scratch). 3. Neighbour
tiles before the fence, with the refusal behind it: sound (a `CalculateNeighborTiles` after the fence would race). 4. In place under
`kCheckRobinDevice`, no CG graph, no walls: sound. 5. The two waits: sound as a defensive pair; either alone suffices (Minor 4). 6. "From the
10th step" = step >= 9: sound. 7. `--repeats 2 --guard`: sound. 8. `probe_ms` is the probe's span on its stream and the coupled `air_ms` no
longer holds it under the option: sound; the header says "timed on the stream"; worth a line in the ledger column documentation if the option
is ever adopted.

## 7. Boundaries and quality

- ✅ `git diff 41e304f..e77ccaa --stat -- app/config` empty; nothing under `output/` or `build/` committed; the trailer
  `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` on both commits; the code commit holds the plan's list plus `test_couple_sweeps.cu`
  (ruling 1); the decision commit holds `doc/aero-s7-measurements.md` and the report only (not adopted, so no `acceleration.cpp` or options-test change).
- The document's rows agree with the report; the header's contract text for `set_probe_stream` and `join_probe_device` is readable and true
  (fences, the 27 calls, the shared process scratch). The spec's 9.3 table has no `probe_stream` row; that is recorded by P-RB13 for Task 14's
  pointer, not this task's. No dead code found; no stale comment except Minor 3.

## Findings

1. **Minor** - `aero_simulator.cu:1301-1372` (the driver's stream branch). No ctest drives `AeroSimulator` with `probe_stream` true (only the
   air-level (h)/(i) and the config tests do), so a driver-order regression (the join after the fold, the probe before the warm start) is
   caught by nothing in ctest, and the post-merge V4 reruns (default false) never take the branch. The static argument holds and the one-off V4
   key-true run was IDENTICAL, so this is Minor. Fix: put "V4 s7 with `--set acceleration.probe_stream=true` against `p2/t5/v4_55_k8_s7`" into
   the checks to repeat whenever `run_step_device` or the air's probe changes (Tasks 3, 8, 9), or add a `test_couple_*` case with the facade
   air and the key true.
2. **Minor** - `robin.cu:1262-1264`, `:1269-1271`. The two defensive refusals of `SolveWallsClosedAsync` (own stream without the CG graph; stale
   neighbour tiles) are unreachable from `probe_device` and untested. Fix: a short test calling it with a non-per-thread stream in each state, or
   leave them as documented guards.
3. **Minor** - `air_solver.h:297-304`. The sentence "every other call of the solver that works on the device or reads what the probe writes ...
   joins first" is true of the 27 listed, but `step_record_device()` (`air_solver.cu:1390`) and `robin_sweep_words_device()` hand out device
   pointers into data the probe writes without a join; the driver and the tests use them after a joined call. Fix: say "callers join first"
   for these two, or join in them.
4. **Minor** - `air_solver.cu:1590-1594`, report's M2 note. Both waits of the join are individually redundant (the report names only the
   legacy one; the per-thread one is equally unobservable: mutant A passes). Not a defect; if a comment is touched, say the pair is defensive.

C/I/M = 0/0/4
