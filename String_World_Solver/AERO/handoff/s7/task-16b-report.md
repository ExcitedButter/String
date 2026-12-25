# Task 16b report: the friction snapshot's per-step allocations (the allocation gate on the floor)

Implementer: a fresh agent (opus), 2026-10-25/26, in the worktree `.worktrees/s7-t16b` (branch `s7-t16b` from 8548d65; its own build
directory, `CMAKE_CUDA_ARCHITECTURES:STRING=89`). Brief `output/s7/briefs/task-16b.md`; the defect is Task 18's review I-3, the
controller's diagnosis. Commits: **d932151** (the code, verified), **088c2ca** (a merge of `s7-perf` at cf6b036 into the branch, so that
the doc row is written on the current §2.6; no conflict), and the commit after it (this report and the row). Hand-back:
**DONE_WITH_CONCERNS** — the change is bitwise neutral on every check and the floor's per-step allocations are gone; the concerns are
not the change's: E4's first contact came 47 ms earlier than the gate's run (the coupled run's own spread, section 7), and the branch
carries the merge 088c2ca (the verification ran on d932151 alone).

## 1. The state in seven lines

- `ContactSystem::friction_snapshot`'s four `DeviceArray` temporaries (`keep`, `force`, `weight` sized n_pairs, `basis` 2 n_pairs) are
  the members `snap_keep_`, `snap_force_`, `snap_weight_`, `snap_basis_`, `loose_resize`d at each call: a growth at a new high water only.
- The kernel writes every element the compaction later reads: the contents a growth leaves unspecified are never read (section 3).
- **ctest 80 of 80** (the heavy test skipped, as the gate), **485 of 485** and **the six demos' 7,006 of 7,006 identical**.
- **The coupled V4 σ_s 55 k8 s7 run byte for byte** p1/t16's surfaces and stats and 1f38d69's own run (surfaces, stats, `sheet.csv`,
  every non-clock ledger column).
- **E4 to frame 250 (past the landing): the floor's steps with growth calls 390 of 390 → 2 of 390**; from the first contact pair
  843 of 843 → 11 of 1,213; every remaining call a logged high-water growth; `api_allocs` = the two ledgers' `growth_calls` at every step.
- No other instance of the pattern on the per-step path (section 5).

## 2. What changed

`src/contact/contact_system.cu` (+17/−4; the same lines in d932151 and after the merge):

- `:950-956` — the members `DeviceArray<int> snap_keep_; DeviceArray<real> snap_force_; DeviceArray<real4> snap_weight_;
  DeviceArray<real3> snap_basis_;` beside the snapshot's other arrays, with their comment.
- `:1659-1669` — `friction_snapshot` binds `keep`, `force`, `weight`, `basis` to the members (references, so the launch and the
  compaction's arguments are unchanged) and sizes them with `loose_resize(n_pairs)` and `loose_resize(2 * n_pairs)`.

`DeviceArray::resize` and `loose_resize` (`src/core/device_buffer.cuh:132-147`) reallocate only when n exceeds the capacity and never
shrink it, so no new capacity path was needed. Nothing else changed: no kernel, no arithmetic, no scene or parameter, no header, no
`src/cirrus/` file.

## 3. The kernel writes everything it reads

- `grid_for(n)` = max(1, ceil(n / 256)) (`contact_system.cu:33`): the launch covers [0, n_pairs).
- `k_friction_snapshot` (`:403`): the only exit before the writes is `if (i >= n) return;` (`:414`); then unconditionally
  `keep[i]` (`:450`), `force[i]` (`:451`), `weight[i]` (`:452`), `basis[2 * i + 0]` (`:458`), `basis[2 * i + 1]` (`:459`). No branch
  skips a write; no output array is read by the kernel.
- The consumers: `compact_friction` (`src/contact/active_set.cu:188`) reads `keep` over [0, n_pairs) only (`select_indices`' copy_if,
  `:104`, `:193`); `k_gather_friction` (`:80-92`) reads `weight[s]`, `basis[2s]`, `basis[2s + 1]`, `force[s]` (`:88-91`) with
  s = sel[i] < n_pairs. Nothing else reads the four arrays (they were locals; `friction_snapshot_view`, `:1829`, reads the compacted
  `fr_*` only).
- The reuse across steps: the next step's `k_friction_snapshot` and this step's readers are all on the legacy default stream, in issue
  order.

## 4. Why the dropped synchronisation cannot reorder the air's work against the shell's

The old destructors' `cudaFree` synchronised the device implicitly on every step with pairs. That was a host wait, never the order
between the streams:

- One host thread issues all the work (no `std::thread`, `std::async` or OpenMP in `src/couple`, `src/air`, `src/solver`, `src/contact`).
- The shell is on the legacy default stream: `cs_device` and `aero_couple` refuse to compile for the per-thread stream (`#error` at
  `src/linsys/pcg.cu:26-27`, `src/couple/aero_simulator.cu:35-36`, `src/couple/admm_device.cu:9-10`); the snapshot's kernel has no stream
  argument (`contact_system.cu:1670`) and the compaction's thrust policy no `.on()` (`active_set.cu:193`).
- The Newton step's stream is created `cudaStreamDefault` (`src/linsys/pcg.cu:348`): blocking, ordered with the legacy stream both ways
  (`src/linsys/pcg.cuh:134-139`).
- The air and Cirrus compile with `--default-stream=per-thread` (`src/air/CMakeLists.txt:54-57`, `src/cirrus/IMPORT.md:17`) and use
  `cudaStreamPerThread` explicitly (`src/air/air_graph.h:17` for its graph launches, `src/air/air_solver.cu:468` and on); Cirrus's
  `HADeviceGrid` streams are plain `cudaStreamCreate` (`src/cirrus/src/HAGrid.h:443`, `:452`). All of them are blocking streams.
- CUDA's rule: an operation on the legacy stream waits for all earlier work on every blocking stream and later blocking-stream work
  waits for it. So between the air's operations and the shell's the device order is the host's issue order whatever the host waits;
  removing a host wait moves when work is issued, not its order on the device.
- The air's data reach the shell through legacy-stream operations (`k_to_real3` and `set_impulse`, `aero_simulator.cu:912-914`,
  `:1215-1217`; `set_walls` / `set_targets`, `:951`, `:954`, `:1264`; the argument at `src/solver/stepper.cu:800-810`), and the
  reverse by the same rule. The host's own reads of device results go through their synchronising calls (e.g. `stepper.cu:810`); that
  part is argued, not audited call by call — the coupled V4 run (section 6) is its check.

## 5. The same pattern elsewhere (`src/contact`, `src/solver`, `src/couple`, `src/fem`, `src/linsys`)

None on the per-step path. Every `DeviceArray`/`DeviceVar` declaration in those directories was listed (131): all are members except
the four fixed here and `partials` in `bsr_max_diagonal_entry` (`src/linsys/bsr.cu:386`), which only tests call. `status{kStatusWords}`
(`contact_system.cu:969`) is a member initializer, built once with the `ContactSystem`, which the stepper builds once
(`src/solver/stepper.cu:310`). `adm.attempt_J0` (`aero_simulator.cu:1204-1205`) and `AirModel::walls_device`'s raw `cudaMalloc`
(`src/couple/air_model.cu:28`) grow at a high water only. The arenas' overflow blocks are the separate, noted mechanism.

## 6. Verification (the worktree's build of d932151's source; `output/s7/scripts/t16b/t16b_stage2.sh`, its logs `t16b_stage2_run1.log`
and `t16b_stage2.log`)

- Configure (the main build's fetched sources, as the other worktrees): `CMAKE_CUDA_ARCHITECTURES:STRING=89`,
  `CUDA_ARCHS:STRING=--generate-code=arch=compute_89,code=sm_89`. Build of everything at `-m:8`: exit 0, 0 error lines (the only
  `contact_system.cu` warning is the old `:41` `key_type` one). `aero_run.exe` f53c8897…, `cs_run.exe` 3b2abf35… (`p1/t16b/binaries.txt`);
  both first launches exit 2.
- ctest whole under `HOLD.t16b` (20:34–20:39, after Task 18's aero_run ended): `100% tests passed, 0 tests failed out of 80`,
  `25 - test_air_open_sides (Skipped)`; among them `test_friction`, `test_contact_integration`, `test_active_set_union`,
  `test_couple_sweeps`, `test_couple_redo`, `test_stepper_device_newton`, `test_device_buffer`, `test_device_arena` passed.
- `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells differ`.
- The demos (the queue stopped by the controller at 21:17 for the owner; the partial directory moved to `p1/t16b/demos_stopped1`; rerun
  03:18–04:18 whole): `TOTAL 7006 reference bgeo files: 7006 identical, 0 differ, 0 missing; stats.csv: 0 cells differ` (teaser 801,
  the three glides' shell-only 2,001 each, plane_freefall and its clip 101 each).
- The coupled V4 σ_s 55 k8, 3 frames, s7 (`p1/t16b/v4_55_k8_s7`; `t16b_v4_compare.py`, the plan's Task 14 Step 6 form):
  `(A) against …/p1/t16/v4_55_k8_s7: {'ref_files': 4, 'identical': 4, 'differ': 0, 'missing': 0, 'stats_cells_differ': 0}`;
  `(B) against …/p1/t17f1/v4_55_k8_s7: {… 'identical': 4, 'differ': 0, 'missing': 0, 'stats_cells_differ': 0}; sheet.csv identical: True`;
  the coupled ledger against (B): 30 and 30 rows, no non-clock column differs. `V4 VERDICT: IDENTICAL`.
- The counting run: `aero_run.exe app/config/aero/launch_e4.json --output s7/p1/t16b/e4_250f_counts --quiet --frames 250 --api-counts`,
  untimed, `CS_GROWTH_LOG=1`, the s7 profile, exit 0, 3,769 s (9,750 steps).

## 7. The ledgers before and after (E4; `t16b_ledgers.py`, `p1/t16b/ledgers.txt` and `.json`)

The phases from `stats.csv`'s pairs: startup (steps 0–9), the flight (no pair), the touchdown (the first contact pair to 1.2 s), the floor
(t ≥ 1.2 s). E4 has no contact pair before its landing, so no launch contact phase. Before = the gate's `launch_e4` (a2747c7), over the
same steps 0–9,749 and over its whole run; after = `p1/t16b/e4_250f_counts`.

| `growth_calls` | startup | flight | touchdown | floor |
| --- | --- | --- | --- | --- |
| before, steps 0–9,749: steps with calls / steps (calls; a step) | 4/10 (369) | 2/8,897 (6) | **453/453** (2,041; 4.51) | **390/390** (1,756; 4.50) |
| before, whole run | 4/10 (369) | 2/8,897 (6) | 453/453 (2,041) | 1,551/1,551 (6,486; 4.18) |
| after | 4/10 (369) | 2/8,527 (6) | **9/823** (423; 0.51) | **2/390** (94; 0.24) |

- Before: 4 calls a step on 445 of the touchdown's and 382 of the floor's steps — the four temporaries' `cudaMalloc`s — plus the
  high-water growths on top on 8 + 8 steps.
- After: the calls on 13 of the 9,740 steps after the 10th; `CS_GROWTH_LOG` 576 lines whose calls equal the ledger's 892. Steps 165–166:
  a `cs::DeviceArena` overflow (two 1,024 B blocks, freed the next step) and one `DeviceArray` grown to 28,160 B — the same 6 calls at
  the same steps as the gate's (so not `friction_snapshot`'s; §2.6 attributed them to it, corrected there). From the first contact
  (8,537, 1.0945 s): the first sizing of the pair and friction buffers and of the snapshot arrays (1 call each, 8,537–8,538, with the
  arena's overflow blocks), then reallocations to a larger capacity (2 calls each) at each new maximum of the pair count — 1, 2, 4, 11
  and 20 pairs at 8,537, 8,538, 8,557, 9,238, 9,721 — and at 8,539, 8,558, 9,198, 9,239, 9,245, 9,722 (four of them the step after a new
  maximum, when the next step's snapshot takes the new count). The floor's two steps are the 20-pair maximum at 1.2463 s.
- `api_allocs` equals the coupled ledger's `growth_calls` plus the air ledger's at all 35 steps after the 10th with an allocation (the
  air's 67 calls on 22 flight steps; its join on t without a mismatch).
- **The run's first contact pair is at 1.0945 s, the gate's at 1.1419 s** (47 ms, 370 steps). The change is inert before the first
  pair (`friction_snapshot` returns at n_pairs = 0 before any allocation, as before), so the spread is the coupled run's own: the gate's
  `launch_e4` and `e4_counts` (the same binary) already differ at step 1 (the fourth line of `sheet.csv`), and this run differs from
  both there too. It is
  recorded for the controller: no E4 repeat spread is on record on this machine to hold it against (the glide's tolerance is 60 ms).

## 8. Rulings

- Ruling: `loose_resize`, not `resize` — the header's convention for pair buffers (`device_buffer.cuh:5`), `resize_pair_scratch`'s and
  the compaction's `fr_*`'s; fewer growths while the pair count climbs — cost if wrong: up to 1.5 × 92 B a high-water pair held (E4 peaks
  at 20 pairs; 1.7 M pairs would hold about 235 MB against 156 MB); `resize` is a one-word change.
- Ruling: the V4 check against two references — the controller's `p1/t16/v4_55_k8_s7` for the surfaces and the stats (its `sheet.csv`
  is pre-d2ed736: Task 17's device sheet record changes the last bits past the first row, checked: t16 against t17f1 4 of 4, 0 cells,
  `sheet.csv` different) and 1f38d69's own `p1/t17f1/v4_55_k8_s7` for the surfaces, the stats and `sheet.csv` (this branch's source
  base: `git diff 1f38d69 8548d65 -- src app` is empty) — cost if wrong: none for the verdict, both identical.
- Ruling: the merge 088c2ca of `s7-perf` (cf6b036) into the branch before the doc commit — the §2.6 row the brief asks to restate
  exists only after Task 18's fix round (eef37ef) and `s7-perf` has since taken fix rounds A and B (27 source files, among them
  `contact_system.cu:1683-1684`, auto-merged beside this change); written on 8548d65's row the doc would conflict at the merge — cost if
  wrong: the controller cherry-picks d932151 and the last commit's two files instead; the merged source is not verified by this task.
- Ruling: the phases split at t = 1.2 s (the brief's floor) with the touchdown from the first contact pair — cost if wrong: the
  numbers by phase move, the totals do not.
- Ruling: the queue ran the worktree's `tool/aero_s7.py` (its root the worktree, `output/` the junction) with the main checkout's
  `tool/plane` environment, and configured with the main build's fetched dependency sources — cost if wrong: none seen (the scenes and
  binaries resolved to the worktree's, the outputs to the main `output/`).

## 9. Notes

- The brief's "456 steps with calls before 0.2 s" in `launch_e4`: the calls before 0.2 s are steps 0–3 (369, the start) and 165–166
  (6); the other 453 are the touchdown, 1.142–1.2 s (stage 1's report).
- The queue's first log is kept as `output/s7/scripts/t16b/t16b_stage2_run1.log` (the build, ctest, the 485 files, the stopped demos);
  the relaunch's is `t16b_stage2.log`.
- Files: `src/contact/contact_system.cu`; `doc/aero-s7-measurements.md` §2.6 (the allocation row); this report. Outputs:
  `output/s7/p1/t16b/` (`build.log`, `ctest.log`, `uncoupled.txt`, `demos.txt`, `e4_250f_counts/`, `v4_55_k8_s7/`, `v4_compare.txt`,
  `ledgers.txt`/`.json`); scripts `output/s7/scripts/t16b/`.
