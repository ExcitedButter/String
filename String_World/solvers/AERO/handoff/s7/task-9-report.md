# Task 9 report: the reseeding's compacted readback and the labelling as a device loop (A9, A10)

Implementer: a fresh agent (Opus), 2026-10-22/23, on the new machine (`output/s7/briefs/env.md`: CUDA 13.4, VS 2026, driver 610.88, RTX 4090).
Started from the merge `f01b348` (Task 8's `dc26d3e` with Task 7b's `s7-cg`). Commits: the code and this report's first version
`de3d0d5`; the results (this version) and the measurements row in the follow-up commit (its hash is in the hand-back). Hand-back:
**DONE_WITH_CONCERNS** — everything ran but the timed window: the whole ctest set **74 of 74** on the committed tree (17:41–17:47 under
`HOLD.t9`) and the counting run; the window `p1/t9/e4_40f` could not start (the canary 6.5–9.1 % above idle with the owner's desktop
up, 17:47–19:08), and the controller's night queue runs it with the frozen `aero_run_t9.exe` and fills the row's times.

## The state in five lines

- **The merged build `f01b348` verified** (its six tests, under `HOLD.t9`, 02:41–02:42): all six pass (section 1).
- **The committed tree (`de3d0d5`'s sources, built 11:21), the whole ctest set under `HOLD.t9` at 17:41–17:47: 74 of 74** (331.6 s).
  `test_air_reseed_label: OK` — (a, b) 20 steps of v6b's air, **40 comparisons, 0 mismatches** (the particles bit for bit against the
  full readback's on copies of the generator; the labels and the pass count equal the host-checked loop's), passes at the last step 15;
  (c) **"air components: the component labelling did not settle in 3 passes (1108 leaf tiles)"**; `test_couple_sweeps: PASS` (the
  `graphs` bit from `StepInfo::labelling_graph`, Ruling 5); the folds' tests green (section 6).
- **Task 7b's review (4 Minor) and Task 8's review (I-1, M-1 to M-6) folded in** (sections 4, 5).
- **Counts** (`p1/t8/e4_2f_counts` → `p1/t9/e4_2f_counts`, the same 78 steps, the mean a step after the 10th): **syncs 606.84 →
  564.16 (−42.7)**, launches 2,704.15 → 2,686.49, graph launches 5.72 → 6.72, allocations 55.68 → 55.68. **Times: before**
  (`p1/t8/e4_40f`) reseeding 4.18 ms a step, components 2.72 ms (21 passes); **after: the window is pending** (the night queue); the
  untimed counting runs, indicative only: reseeding 3.13 → 1.79 ms, components 2.60 → 1.71 ms (21 passes in both).
- Not touched: `master`, `dev`, `.worktrees/*`, any committed scene, any process I did not start.

## 1. The merged build's verification (f01b348)

The six test binaries of the merged build (built 23:48:02–23:49:18 from `f01b348`, merged 23:45:11) were copied at 23:55 into my
scratchpad (`t9/merged/`, with the CUPTI DLL; md5 prefixes `cdc03e13ee33` cg_graph, `4828b347fe2f` cg_gap, `f0daaf19ff7d` adapt_pool,
`6b773ee8a63e` growth_tally, `5e7aeb1b1436` components, `87ffb66b6249` facade_smoke) and run under `HOLD.t9` at 02:41–02:42 from ctest's
working directory (`build/win-release-double/test`), after the night's legacy glide and Task 14's window, as the controller ordered at
02:28 ("Task 14's run, the r8 and t9 holds go first, B1 after"):

```
test_air_cg_graph: OK                                   (exit 0, 6 s)
test_air_cg_gap: OK                                     (exit 0, 3 s)
test_air_adapt_pool: OK                                 (exit 0, 4 s)
test_air_growth_tally: OK                               (exit 0, 3 s)
test_air_components: OK (labelling passes: (a) 14, (b) 45 in 8.5 ms with the table, (c) 45; (d) the sealed cell's solve: 1000 iterations unconverged without components, 19 with)
test_couple_facade_smoke: PASS                          (exit 0, 5 s)
```

## 2. What was built, step by step (the plan's Task 9, lines 5541–5891)

**Step 1, the failing test.** `test/test_air_reseed_label.cu` as the plan writes it (its header names the WHILE-node branch, Task 4's).
The red compile was not observed on its own: the code of Steps 2–3 was written before the first build window (the GPU and the build
windows of the night were scarce), as Task 4's report did; a new test's project exists only after a reconfigure (done 00:06).

**Step 2, A9** (`src/cirrus/src/FluidEuler.cu:170-283`, `ReseedParticles` at `:279`). The counts as before; then the cells with a count
above 0 selected by `cub::DeviceSelect::If` over a counting iterator (stable: index order) into the kept arrays `sel` (`[0]` the count,
then the indices) and `sel_counts`, its temporary storage the air arena's raw slot 4 (`air_arena.h` assigns it to Task 9);
`GatherSeedCounts`; `ReadSeedCells` (`:207`): two copies of the count and up to the bound's indices and counts into pinned memory, one
synchronisation, and a second readback only when the count exceeds the bound (the high water's: the bound grows to x 1.5 + 1024, noted).
The host loop then draws for the selected cells in index order: the same cells, the same order, the same numbers. `CheckReseed` (`:256`,
`kCheckReseed`) is the full readback and the loop over every cell on copies of the generator and the counter, the particles compared
field by field (`pos`, `global_idx`, `impulse`, `matT`, `start_time`), one comparison a reseeding. `FluidEuler.h:47-49` gains the
`air::Crosscheck* check = nullptr` parameter; the call (`:563`) passes `mCrosscheck`.

**Step 3, A10** (`src/air/components.cu`). The pass body is one device function `LabelPass` shared by 83a5db6's `LabelPassKernel` (kept
for the crosscheck) and `LabelPassParityKernel` (`:259`, its buffers chosen on the device by the parity word); `LabelStopKernel` (`:268`:
the count, the parity, the verdict on the WHILE node's handle: a key changed and fewer than `pass_cap` passes), `LabelStartKernel`,
`LabelResultKernel` (`:293`: the keys into `index.label` when the last pass wrote `keys`; `labelling_passes` and, when the cap stopped a
pass that still changed a key, `kErrLabellingCap` into the step's record). `LabelComponents` (`:591`) builds the passes as an
`air::WhileGraph`, rebuilt when its key changes (every pointer it holds, the leaf tiles' count, the cap: Ruling 3) and launched once; with
`kCheckLabelling` the host-checked loop (`HostCheckedPasses`, `:538`) runs first from the same initial keys on copies and
`CompareLabelling` (`:558`) compares the keys and the pass count (one comparison a labelling). `air_step_record.h`: `kErrLabellingCap = 6`,
`kNumStepErrors` 7, `StepRecord::labelling_passes` (reset at `start_step`). `air_solver.cu`: `ThrowStepError` throws the cap's error
after the link errors with the plan's message; `read_step_record` sets the ledger's `labelling_passes` from the record (it was
`mComponents->passes` at `begin_step`) and logs the Warn above `kComponentPassesWarn` (moved from `components.cu`); `label_components`
copies the solver's cap (`set_labelling_cap`, 1,000) into `pass_cap`; the constructor hands the crosscheck to the index. Hooks:
`SetLabellingCap`; `ComponentPasses` now reads the device's count (`LabellingPasses`, a synchronisation, tests only). The graphs bit:
`aero_simulator.cu` sets `kGraphLabelling` from `StepInfo::labelling_graph` (Ruling 5). **The block-replay branch is not built**: Task 4
recorded the WHILE node supported (`kLabelWhileNode` true), so the `SequenceGraph` members, the `use_handle` parameters and the pinned
`h_state` of the plan's code are left out. `IMPORT.md`: the rows of `src/FluidEuler.cu`, `src/FluidEuler.h` and (the folds)
`src/HAGrid.h`, the lines of `f01b348`, and the preamble's sentence.

**Task 4's M-1 (a check):** `GPUTimer` is declared and defined (`GPUTimer.h`, `GPUTimer.cpp`, included by `FluidEuler.h`) and never
instantiated; nothing of the air's timing is on the legacy stream.

**Step 4, the tests.** Round 1c (Task 9's code without the folds; binaries of 00:07–00:11): the whole ctest set
(`-E test_air_open_sides -j 1`), 02:42–02:46, 271.6 s: **73 of 74**. The lines that matter:

```
test_air_reseed_label: (a, b) 20 steps: 40 comparisons, 0 mismatches; passes at the last step 15
test_air_reseed_label: (c) air components: the component labelling did not settle in 3 passes (1108 leaf tiles)
test_air_reseed_label: OK
test_air_components: OK (labelling passes: (a) 14, (b) 45 in 7.8 ms with the table, (c) 45; (d) the sealed cell's solve: 1000 iterations unconverged without components, 19 with)
test_air_snapshot: OK (562282 particles of 68 B: ...)        test_air_box_scene: OK (45 committed scenes pass the strict top-level keys)
test_air_probe: OK (...)    test_air_adapt_pool: OK    test_air_growth_tally: OK    test_air_step_errors: OK    test_air_cg_graph: OK
46/74 Test #46: test_couple_sweeps ......Exit code 0xc0000409  (Assertion failed: ... r.graphs == 0, test_couple_sweeps.cu:301)
```

The labels and pass counts of `test_air_components` are the merged build's (14, 45, 45: the device loop gives the host loop's counts),
and its particles' tests (`test_air_snapshot`, `test_air_box_scene`) pass unchanged. `test_couple_sweeps`: Ruling 5's first reading
(`n_components > 0`) set the bit on its mock air, which reports one component; fixed by the `labelling_graph` flag. The plan's
expectation "passes at the last step ≈ 20" reads 15 here (v6b's air at step 20; E4's windows count 21).

**Step 5, the per-item measurement: the counts done, the window pending** (section 6). Before, from `p1/t8/e4_40f` (the air ledger, the
1,550 steps after the 10th): reseeding_ms 4.182, components_ms 2.717 (the labelling, the table and the solids' flux), labelling_passes
21.0; from `p1/t8/e4_2f_counts` (steps from the 10th): api_syncs 606.84, launches 2,704.15, graph launches 5.72, allocations 55.68 a
step. After, `p1/t9/e4_2f_counts`: api_syncs 564.16, launches 2,686.49, graph launches 6.72, allocations 55.68 a step. The row is in
`doc/aero-s7-measurements.md` §2.2 with its time cells "window pending (the night queue)".

**Step 6, the commits:** `de3d0d5` (the code and this report's first version, files by name, the trailer); the follow-up commit with
this version and the measurements row.

## 3. Deviations, and why

1. **No red compile observed** (Step 1): see above.
2. **The block replay not built** (Step 3): Task 4's result; the plan's dead parameters (`use_handle`, `h_state`, the three
   `SequenceGraph`s) left out. The `done` word stays as a guard (no pass after the stop counts or writes).
3. **An exact graph key** in place of the plan's `gen` (Ruling 3).
4. **The pass body shared** (`LabelPass`) instead of the plan's copy in the parity kernel (Ruling 4).
5. **The readback clamped to `n_cells`** (Ruling 6); `sel`/`sel_counts` grown through `air::ResizeGrown`, the pinned buffers' growth
   noted (`air::NoteGrowth`): the plan's `resize` and `cudaMallocHost` would have been unnoted allocations, which `test_air_growth_tally`
   fails.
6. **`SeedCell`**: the loop's body moved into a function both the compacted loop and `CheckReseed`'s full loop call (the selection is what
   the check compares; the draws' code is one).
7. **`ComponentIndex::passes` removed**: the count is the device's; `LabellingPasses(index)` reads it for the tests and the crosscheck.
8. **`AirSolver::set_labelling_cap`** (a public, test-only setter; `air_solver.h` was not in the plan's file list) is what the hook calls.
9. **The `graphs` bit from a new `StepInfo::labelling_graph`** (`air_types.h`, `air_model.h`, `facade_air.cu` with its member-count
   check, 15 → 16): not in the plan's file list (Ruling 5).
10. **`FluidEuler.h`'s line** was `:48` (the plan says `:46`), and the call at `:562` changes too.
11. **`std::min`/`std::max` parenthesised** in `FluidEuler.cu`: `FluidEuler.h` includes `windows.h` without `NOMINMAX`.

## 4. Folded from Task 7b's review (the controller's message, 02:0x)

1. **Minor 1** — `src/air/air_test_hooks.cu:1097`: `GapStopKernel`'s comment says "(the WHILE's)" (the IF pass is gone).
2. **Minor 2** — `test/test_air_cg_gap.cu:70-75`: the line now reads "the flat graph's period over this WHILE period (flat / this)", with a
   comment that it is not a busy fraction (that needs the kernels' sum from a node-level trace, section 2.6).
3. **Minor 4** — `src/air/air_test_hooks.cu:1405-1418` (`SolveWithOtherGridsComponentsThrows`): the solver's members are put back on every
   exit (a `catch (...)` that restores and rethrows).
4. **Minor 5** — `test/test_air_components.cu:348-372`, with `air_test_hooks.h:144-150` / `.cu` `RecentreComponents(..., rep)`: a group of
   two components and one alone, every cell less its group's mean as the host forms it (the members' device sums added in their order
   over their cells added alike, GroupMeansKernel's arithmetic at 9360c7f and after M-5), the float less the double rounded to float: bit
   for bit: 1,854,944 cells, 0 differ (the 17:41 round).

## 5. Folded from Task 8's review (the controller's message, 02:3x; built at 11:21, run at 17:41–17:47: section 6)

1. **I-1** — `src/cirrus/src/HAGrid.h:937-957` (`checkDeviceTables`): each level's device tile array against a full scan of the host's
   hash table (its occupied slots in slot order, upstream's `copy_if`), field by field, a check of its own at every synchronisation under
   `kCheckAdaptUpload` (`test_air_adapt_pool`, every ring grid, every step).
2. **M-1** — the source confirmed in the code: the reducer's `d_data` and its two cub temporaries, and the all-tiles list, were grown by
   thrust's value-initialising `resize` (a fill kernel and a synchronisation at each). `HAGrid.h:76-93`: the reducer's three now grow with
   `resize(n, thrust::no_init)` (trivially constructible elements, and every reader fills the data first, `FillArray`): no launch, no
   synchronisation within the reserved capacity. The all-tiles list keeps its synchronisation: `HATileInfo` has a user-provided default
   constructor, so `no_init` cannot skip it (`static_assert`), and changing the type touches every Cirrus user of `dAllTiles`. **The
   bound:** after this change a pass synchronises at most 1 + (its synchronisations whose dirty upload grows the all-tiles list) ≤ 3 times
   (the review's 5-sync passes, 30 of 167, become 3-sync passes); the growths are now counted (`mAllTilesGrowths`, `HAGrid.h:363-367`,
   `:816`) and `test_air_adapt_pool` prints them: 36 of the 127 dirty uploads on v6b's 20 steps.
3. **M-2** — `air_test_hooks.h:318-332` / `.cu:1046-1088` (`RingUploadCounts`, `DirtyUploadEqualsFull`) and `HAGrid.h`'s
   `mLastUploadDirty` (`:729`, `:734`): after each step of (a) the newest grid's device tables, which its dirty upload wrote, are compared
   byte for byte with those a full upload of the same host tables writes (`syncHostAndDeviceFull` run by the hook, the grid's generation
   renewed after it); `test_air_adapt_pool.cu:24-41`, `:61-64`: every compared step equal, both paths ran ((a) dirty > 0, (b) full > 3).
4. **M-3** — `src/cirrus/src/FluidEuler.h:244-256`: the box scene's estimate (`pool_estimate`) and its first-slab formula deleted; the
   first slab is 4,096 tiles (it holds the first grid, about 1,200 tiles on v6b's air and E4); `:332-338`: the reserve's comment justifies
   4 x the ring (v6b's ring at its steady state 9,192 tiles against 13.9 k reserved, 1.5 x; 3 x would leave 1.14 x; each growth costs a
   full upload) and states its cost (12 first grids: 461 MB on v6b's air, 502 MB on E4, about 0.4 MB per first-grid tile). Not tightened.
5. **M-4** — `src/air/air_ledger.h:53-56`, `:114` (`growth_calls`, the 51st column: the allocation calls of the air's noted growths since
   the previous row), `air_solver.cu:305`, `:796-801`, `air_solver.h:402`; `test_air_probe.cu:35`, `:269`, `:275` (51 columns);
   `test_air_growth_tally.cu:75` asserts the column equals the tally's calls at every step of (a).
6. **M-5** — `test/test_air_growth_tally.cu:59-90`: (a) forces a growth (the arena's raw slot 4, the reseeding's selection, released
   before step 9: its regrowth is noted, its calls equal the tally's and the CUPTI count's, asserted `>= 1`); the site-size rule is per grid:
   the upload staging's growth notes name their grid (`HAGrid.h:889-892`).
7. **M-6** — `src/air/README.md`: the ledger table gains `cg_graph`, A15's five, `adapt_passes`, `growth_calls`, and the probe test's
   column count reads 51 (the labelling's paragraph describes A10); `src/air/air_tile_pool.h:49-57`: the reserve's unconditional stderr line
   removed (the growth note logs it under `AIR_DEBUG_LOG=1`; the growth line stays, the spec's). `uploadDirty`'s second sort of the dirty
   slots is kept (cheap, and its correctness does not depend on a compress having sorted them).

## 6. The runs of 2026-10-23 17:41–19:08 (after Smart App Control was lifted)

The 11:21 build of `de3d0d5`'s sources (only documents were committed after it); `aero_run.exe` and `air_run.exe` started once without
arguments at 17:40 (exit 2, the usage).

1. **The whole ctest set under `HOLD.t9`** (taken 17:41:09, the GPU free of simulation, canary and test processes and no marker on two
   looks 30 s apart at 17:41:40, released 17:47:12): `ctest --test-dir build/win-release-double -C Release -E test_air_open_sides
   --output-on-failure -j 1 -V`, exit 0, **`100% tests passed, 0 tests failed out of 74`, 331.61 s**. The lines that matter:

   ```
   test_air_reseed_label: (a, b) 20 steps: 40 comparisons, 0 mismatches; passes at the last step 15
   test_air_reseed_label: (c) air components: the component labelling did not settle in 3 passes (1108 leaf tiles)
   test_air_reseed_label: OK
   test_air_components: (e) a group of two components and one alone: 1854944 cells against the host's group means, 0 differ
   test_air_components: OK (labelling passes: (a) 14, (b) 45 in 7.8 ms with the table, (c) 45; (d) ... 19 with)
   test_air_adapt_pool: (a) v6b's air, 20 steps: 9203 comparisons, 0 mismatches; pool growths 0
   test_air_adapt_pool: (a) ... the ring's uploads 3 full, 127 dirty (36 of them growing the all-tiles list: a synchronisation each);
                        the newest grid's dirty upload against a full one at 20 steps: 20 equal
   test_air_adapt_pool: (b) a pool of 64 tiles: 11 growths, 2797 comparisons, 0 mismatches; (b) the ring's uploads 10 full, 28 dirty
   test_air_growth_tally: (a) v6b's air, steps 3-15: 1 allocation calls, the tally's 1, in 1 sites; the forced regrowth at step 9: 1 call(s)
   test_air_growth_tally: (b) 3 arrays freed, one step: 3 allocation calls, the tally's 3, 3 notes: ...
   test_air_cg_gap: solve/graph: the flat graph's period over this WHILE period (flat / this) 1.042
   test_air_probe: OK (...)        test_couple_sweeps: PASS        test_air_snapshot: OK        test_air_box_scene: OK
   ```

   I-1's scan adds 1,120 checks to (a)'s 8,083 (9,203, 0 mismatches); M-1's count on v6b's 20 steps: 36 of the 127 dirty uploads grew
   the all-tiles list (each one synchronisation more), the reducer's growths none; M-2: the dirty upload equals a full one at all 20
   steps, and the pool's growths in (b) make 10 full uploads; M-5's (a) is no longer vacuous (the forced regrowth's 1 call).
2. **The window `p1/t9/e4_40f`** (`aero_s7.py run p1/t9/e4_40f --scene app/config/aero/launch_e4.json --frames 40`, no hold of mine),
   17:47–19:08: **not started** — the canary before the run stayed 6.5–9.1 % above its idle launch time (8.2–8.4 against 7.7 µs) in
   26 tries (exit 6 twice, then stopped by me at the controller's word); the owner's desktop was up (Parsec, Wallpaper Engine, Chrome,
   Steam). No bypass, no new idle values (the controller's ruling). The controller froze my runner as
   `build/win-release-double/Release/aero_run_t9.exe`; its night queue runs `p1/t9/e4_40f` with it and writes the row's times.
3. **The counting run `p1/t9/e4_2f_counts`** (`--frames 2 --api-counts --untimed`), 18:16:52–18:17:12, exit 0, 78 steps; against
   `p1/t8/e4_2f_counts` (the mean a step after the 10th): **api_syncs 606.84 → 564.16** (the labelling's two synchronising calls a pass,
   42 at 21 passes), api_launches 2,704.15 → 2,686.49, api_graph_launches 5.72 → 6.72 (the labelling's graph, one a step), api_allocs
   55.68 → 55.68 (the air's 6 calls in steps 11–78 all noted growths: `growth_calls`); the air ledger's `n_particles`, `n_leaf_cells`,
   `n_components` and `labelling_passes` equal Task 8's counting run step for step; `graphs` 3 at every step. The untimed runs' stage
   times, indicative only: reseeding_ms 3.13 → 1.79, components_ms 2.60 → 1.71 a step.
4. **The row** is in `doc/aero-s7-measurements.md` §2.2 with the counts and its time cells "window pending (the night queue)"; `items
   --task 9 --run p1/t9/e4_40f --counts p1/t9/e4_2f_counts --before p1/t8/e4_40f` prints the full row once the window exists.

## 7. Rulings

- Ruling 1: the merged build's six tests were run from copies of its binaries (taken 23:55) at 02:41, not before my first edit — why: the
  night's legacy glide held the GPU until 02:27 and a hold across an edit is forbidden; the copies are the same bytes — cost if wrong:
  none for the verification, only its order against Step 1.
- Ruling 2: my GPU tests ran at 02:41 under `HOLD.t9` while queue 2's `TIMED_RUN_IN_PROGRESS` stood for B1, whose run waited on the holds
  — why: the controller's order of 02:28 put the t9 hold before B1, the queue raises the marker before B1 waits, and a waiting run measures
  nothing (my script checked no simulation, canary or test process ran); a first version of the script, which waited for the marker under
  its hold, would have deadlocked with B1 and was stopped before it held — cost if wrong: none measured (B1 started at 02:47, after my
  release).
- Ruling 3: the labelling graph is rebuilt on an exact key — the label, keys, leaf tiles, links, loop state and record pointers, the leaf
  tiles' count and the cap — with the generation a hash of it — why: the plan's `gen` omits the links and the loop state (a regrowth of
  either would replay a stale pointer) and its XOR is symmetric (label and keys exchanging addresses would replay with swapped buffers) —
  cost if wrong: none (one more comparison per labelling).
- Ruling 4: one pass body (`LabelPass`) for the host-checked kernel and the parity kernel — why: the crosscheck then compares one set of
  statements, and the two cannot drift — cost if wrong: none (the same integer minima; the host-checked counts equal the merged build's).
- Ruling 5: the `graphs` bit 2 is set from `StepInfo::labelling_graph`, which the real air sets when its labelling ran the graph (a grid
  with leaf tiles), not on "every step with walls" — why: the mock air of `test_couple_sweeps` reports walls (and one component) but labels
  nothing, and its rows assert `graphs == 0` (P-R5); the flag adds one field to `air::StepInfo` and `couple::StepInfo` and its copy in
  `facade_air.cu` — cost if wrong: a field to remove if Task 16's packed readback carries the bit otherwise.
- Ruling 6: the selection's readback copies at most `n_cells` entries — why: the plan's first copy of `cap + 1` ints would read past
  `sel` on a grid of fewer than 1,024 cells — cost if wrong: none.
- Ruling 7: the arena's slot 4 serves the reseeding's selection (`air_arena.h`'s assignment); the labelling's only new device buffer is the
  five-word loop state, a kept array sized before the capture (a noted growth, once) — why: the brief's "labelling buffers from slot 4"
  read against the arena's slot table and the plan's code — cost if wrong: none (no allocation in the step or the capture either way).
- Ruling 8: one crosscheck comparison per reseeding (the whole particle list) and per labelling (all keys and the pass count) — why: the
  test's ">= 40" over 20 steps, and a mismatch then names its step's list — cost if wrong: none.
- Ruling 9: the per-item window waits for the folds to be built — why: a window of the pre-fold binary would not be the committed tree's
  (M-1 removes synchronisations in the adaptation) — cost if wrong: the window ran later than it could have (then Smart App Control
  blocked it).
- Ruling 10: Task 8's M-1 is fixed for the reducer and bounded for the all-tiles list (counted, ≤ 3 synchronisations a pass) — why:
  `no_init` needs a trivially constructible element and `HATileInfo` is not; changing its constructor or the vector's type reaches every
  Cirrus user of `dAllTiles` — cost if wrong: about one synchronisation per growing upload, the review's 1.8 a step at most.
- Ruling 11: M-3's first slab is a constant 4,096 tiles and the reserve is kept at 4 x the ring — why: the reserve sizes the pool on every
  scene measured, and tightening it would trade memory for full uploads without a measurement — cost if wrong: about 0.4 GB a solver more
  than needed on the demos.

## 8. Concerns

1. **The timed window is pending** (section 6): the canary refused it while the owner's desktop was up; the controller's night queue
   runs it with the frozen `aero_run_t9.exe` and writes the row's times. Until then A9's and A10's gains rest on the untimed counting
   runs (reseeding 3.13 → 1.79 ms, components 2.60 → 1.71 ms a step, indicative) and the counts (syncs −42.7 a step).
2. **The ledger's `growth_calls` column changes the air ledger's width** (51): readers by name are unaffected (`tool/*.py`), any reader
   by position is not; `test_air_probe` counts 51.
3. The labelling's graph is rebuilt (by `cudaGraphExecUpdate`) at nearly every step, because the leaf tiles' count is a launch width
   that changes with the adaptation; its cost is inside the counting run's `components_ms` (1.71 ms a step with the table and the solids' flux).
4. The reseeding still synchronises on its `thrust::fill` (the counts) and its readback, and copies the particles host to device
   (`particles.insert`): A9 removes the 10 MB readback only; the plan's 1–1.5 ms expectation is the window's to confirm.
