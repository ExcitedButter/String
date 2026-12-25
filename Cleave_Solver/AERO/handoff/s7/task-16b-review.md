# Task 16b review: the friction snapshot's four per-step temporaries made persistent

Reviewer: a fresh agent, 2026-10-26, in the worktree `.worktrees/s7-r16b` (detached at 75625d1). Read-only: git, file reads and two small
CSV/log scripts (in the session scratchpad); no build, no GPU run, no ctest.

**Spec: ✅**
**Quality: Approved**

## Findings

No Critical and no Important finding. Four Minor ones, none needing code.

1. **Minor** — `handoff/s7/task-16b-report.md` section 4, first bullet: "One host thread issues all the work (no `std::thread`, ... in
   `src/couple`, `src/air`, `src/solver`, `src/contact`)". The audit left out `src/cirrus/src`, which has output threads
   (`FluidEuler.h:399`, `:414`: `std::thread` running `IOFunc::OutputPoissonGridAsStructuredVTI` and `air::WriteDumpNoThrow` on a host tile
   holder). They write host data and issue no CUDA call that I found (`air_dump.h` is host IO), so the argument stands; the wording should
   say "one host thread issues the CUDA work; Cirrus's output threads only write host copies".
2. **Minor** — the report's line numbers are slightly stale after the merge: section 8 names fix round B's lines as
   `contact_system.cu:1683-1684`; in the merged file they are `:1685-1686` (the two `loose_resize` lines under their two comment lines).
   `src/air/CMakeLists.txt:54-57` is `:51-58` for the whole `target_compile_options` (the flag itself at `:57`). The row in section 2.6
   cites `:953-956` and `:1662-1669`, which are right.
3. **Minor** — the section 2.6 row says every remaining call is "a growth to a new high water that `CS_GROWTH_LOG=1` names". The log's
   lines name the element class and the byte count only (`DeviceArray (structs): 960 bytes, 2 calls`), not the allocation site. The
   attribution to the snapshot and pair buffers is by the sizes and by the pair maxima in `stats.csv` (I confirmed the maxima 1, 2, 4,
   11, 20 at steps 8537, 8538, 8557, 9238, 9721 and the first pair at 8537), which is sound but is an inference. "that the log's sizes
   and the pair maxima account for" would be exact.
4. **Minor** — the section 2.6 row keeps the earlier text's missing full stop ("most in the first 0.2 s The counting runs' calls ...");
   it is not this task's edit (it was in the row before), but the row is rewritten here.

Recorded, not findings: the heavy `test_air_open_sides` is skipped in the ctest (as the gate's, the change is shell-only); E4's first
contact 47 ms earlier than the gate's run is a coupled-run spread the report records honestly (no repeat spread on record; the change is
inert before the first pair, and the V4 byte checks cover the coupled arithmetic).

## 1. The code

- (a) `loose_resize` and `resize` (`src/core/device_buffer.cuh:132-147`): both reallocate only under `n > cap_`; `loose_resize` grows to
  `max(1.5 * cap + 1, n)`, keeps the contents (a D2D copy of the old `size_` elements, only at a growth, harmless), never shrinks. Confirmed.
- (b) `k_friction_snapshot` (`contact_system.cu:403-460`): the only early exit is `if (i >= n) return;` (`:414`). After it, with no
  branch, `keep[i]`, `force[i]`, `weight[i]`, `basis[2i]`, `basis[2i+1]` are written. The launch is `grid_for(n_pairs)` blocks, covering
  [0, n_pairs). The kernel reads none of the four arrays. Confirmed.
- (c) Readers: `compact_friction` (`active_set.cu:188-203`) reads `keep` only in `select_indices`' `copy_if` over [0, n_pairs)
  (`:100-105`), `k_gather_friction` (`:80-92`) reads `weight[s]`, `basis[2s]`, `basis[2s+1]`, `force[s]` at `s = sel[i]`, `s < n_pairs`.
  The four arrays are used nowhere else (`grep snap_`: members `:953-956`, the bindings `:1662-1665`, the resizes `:1666-1669`). All
  four are rewritten in full at each call before any read, so a stale tail from an earlier, larger `n_pairs` is never read. Confirmed.
- (d) The dropped `cudaFree` synchronisation: see "The stream argument".
- (e) Lifetime: the arrays are `Impl` members; `ContactSystem` is non-copyable (`contact_system.cuh:63-64`) and holds `impl_` by pointer
  (`:1765-1767`), so no move or copy of the arrays exists. They are released with the `Impl`. The "no allocation inside a captured region"
  guard (`device_buffer.cuh:240`) is no new exposure: the call was allocating before.
- (f) Fix round B: `fr_h2.loose_resize(3 * n_fr)` and `fr_scalar.loose_resize(n_fr)` at `:1685-1686`, present once each (`grep` shows no
  other `fr_h2`/`fr_scalar` resize); the merge 088c2ca changes `contact_system.cu` by 4 insertions and 2 deletions, those two lines and
  their comment, the four `snap_` members and the reference block of d932151 are untouched (`git diff d932151 088c2ca` on the file shows
  only the round B hunk). No overlap, no duplicate.

## The evidence

- Byte checks, from the files and the queue logs. `uncoupled.txt`: 21 + 61 + 151 + 151 + 101 = **485 identical, 0 differ, 0 missing,
  stats.csv 0 cells**. `demos.txt` / `t16b_stage2.log`: 801 + 3 x 2,001 + 2 x 101 = **7,006 identical, 0 differ, 0 missing, 0 cells**.
  `v4_compare.txt`: (A) against `p1/t16`, 4 of 4 identical, 0 stats cells (sheet.csv differs, labelled information, d2ed736); (B) against
  `p1/t17f1`, 4 of 4 identical, 0 cells, **sheet.csv identical: True**; the coupled ledger against (B): 30 and 30 rows, no non-clock
  column differing; `V4 VERDICT: IDENTICAL`. No difference to name.
- ctest (`ctest.log`): `100% tests passed, 0 tests failed out of 80`; `25 - test_air_open_sides (Skipped)`; 292.5 s, matching the queue
  log's 20:34:17-20:39:09 (4 min 52 s) in `t16b_stage2_run1.log`.
- The counting run `e4_250f_counts`, recomputed from `ledger.csv` (9,750 rows, steps 0-9749, t to 1.24987) and the gate's
  `launch_e4/ledger.csv` (10,911 rows; the gate has no `api_allocs`, it holds -1, so the "before" is `growth_calls` only):
  - `growth_calls` total 892 = the sum of the `[cs growth]` lines' calls (576 lines, 892 calls). After the 10th step: 523 calls.
  - Steps >= 10 with a shell growth: **13**, none other: 165 (2), 166 (4) — before any pair; 8537 (21), 8538 (76), 8539 (40), 8557 (71),
    8558 (55), 9198 (10), 9238 (96), 9239 (38), 9245 (16) — the touchdown, 9 steps; **9721 (56), 9722 (38) — the floor, 2 of 390**
    (t >= 1.2 s; 94 calls). The table of the report (flight 2, touchdown 9, floor 2) agrees.
  - Gate over the same 390 floor steps: **390 of 390 with calls, 1,756 calls**; 4 calls on 382 steps and 5, 7, 12, 26, 28, 34, 48, 68 on
    one each. Touchdown 453 of 453 (2,041). From the first contact (the gate's 8907, the run's 8537) 843 of 843 (3,797 calls) before
    against 11 of 1,213 after. Numbers in the doc row and the report agree.
  - Pair maxima from `stats.csv` (pairs_pt + pairs_ee + pairs_ph): 1, 2, 4, 11, 20 at steps 8537, 8538, 8557, 9238, 9721. The growth
    steps 8539, 8558, 9239, 9722 are the step after a maximum (the snapshot takes the previous step's carried pair count); 9198 and 9245
    are the other two. The two floor steps' lines (9721: 27 lines, 9722: 18 lines) are all two-call reallocations of at most 1,920 B, the
    sizes of 20-pair arrays (80 B ints, 160 B reals, 640 B real4, 960 B basis...). Not a per-step allocation: after step 9722 there is no
    growth to step 9749.
  - `api_allocs`: 35 steps >= 10 with an allocation (13 shell-growth steps and 22 air steps with 67 air calls); on those steps `api_allocs`
    equals the coupled `growth_calls` plus the air ledger's, joined on t (the steps 0-1 differ in my crude join only, outside the claim).
    The floor has no per-step call of any kind.
- Times: E4 counting run exit 0, 3,768.7 s (report 3,769 s); V4 6.9 s; demos 929, 860, 900, 842, 34, 32 s, exit 0 each; first launches of
  `aero_run` and `cs_run` exit 2; build exit 0, 0 error lines. All as the report states.
- Commit hygiene: d932151 touches `src/contact/contact_system.cu` only (+17/-4); 75625d1 touches `doc/aero-s7-measurements.md` (1 row)
  and the report; nothing under `output/` in `git diff 8548d65 75625d1 --name-only` (0 entries); every commit ends with
  `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` (the project's rule).

## The stream argument

**Complete**, with one wording gap (finding 1). Claim by claim:

- The shell is on the legacy default stream: `src/linsys/pcg.cu:26-27`, `src/couple/aero_simulator.cu:35-36` and
  `src/couple/admm_device.cu:9-10` refuse to compile with the per-thread flag; the snapshot's launch has no stream argument
  (`contact_system.cu:1670`) and the thrust policy no `.on()` (`active_set.cu:193`); `--default-stream=per-thread` is set only in
  `src/air/CMakeLists.txt:57` (grep over every `CMakeLists.txt`).
- The PCG stream is `cudaStreamCreateWithFlags(..., cudaStreamDefault)` (`src/linsys/pcg.cu:348`), blocking; `pcg.cuh:134-139` says so and
  forbids `cudaStreamNonBlocking`.
- The air: per-thread default stream (`air_graph.h:17`, `air_solver.cu` passim, `air_scratch.cuh:63`, `air_stage_events.h`), a blocking
  stream that orders with the legacy stream both ways; Cirrus's `HADeviceGrid` streams are plain `cudaStreamCreate` (`HAGrid.h:443`,
  `:452`), blocking. The shell-to-air and air-to-shell data hops are legacy-stream operations (`aero_simulator.cu:907-915` `k_to_real3`,
  the argument at `stepper.cu:802-810` with its `cudaStreamSynchronize(s)`).
- `grep -rnE "cudaStreamNonBlocking|cudaStreamCreate|cudaStreamCreateWithFlags|cudaStreamCreateWithPriority" src test tool`: the only
  stream creations are `pcg.cu:348` (default flag), `HAGrid.h:443`, `:452` (default), and `test/test_pcg_fused_capture.cu:145` (default);
  `cudaStreamNonBlocking` appears only in the comment `pcg.cuh:139`. No `cudaMallocAsync`/`cudaFreeAsync`/`cudaMemPool` anywhere in `src`.
  Graph captures are all thread-local mode on blocking streams.
- What the old `cudaFree` gave was a host wait, never a device order between blocking streams; its removal moves when the host issues
  later work, not the order on the device. Every host read of a device result in `src/couple`, `src/solver` goes through its own
  synchronising call or an event (`stepper.cu:810`, `aero_simulator.cu:1098/1336` followed by the step readback), and `n_fr` is read back
  by the `copy_if`'s synchronous result. I did not audit every host read call by call (the report says the same); the V4 byte check
  and the 485 + 7,006 files are the check, and a missing wait would have shown as a nondeterministic difference there.
- Residual: the Cirrus output threads (finding 1) write host copies only.

## The rulings

- `loose_resize`, not `resize`: **sound**. It is the header's convention for pair buffers and what `compact_friction`'s `fr_*` and fix round
  B's `fr_h2`/`fr_scalar` use; fewer growths while the pair count climbs (E4: reallocation 2 calls at each maximum). The memory ruling
  (92 B a held pair at 1.5x) is cheap against the allocation gate; one-word change if the owner wants exact sizing.
- The E4 pre-landing 6 calls (steps 165-166): **sound**. They are in the gate's run too, at the same steps with the same calls, before any
  pair (`friction_snapshot` returns at `n_pairs == 0` before any allocation); reattributing them from the friction snapshot (Task 18's
  text) to an arena overflow plus one `DeviceArray` is correct, and the row says so.
- The V4 check against two references: **sound** (t16 for surfaces and stats; t17f1 for sheet.csv, d2ed736 explains the difference in
  t16's sheet).
- The merge 088c2ca before the doc row: **sound**, no conflict, round B's two lines and the four members both present (confirmed above).
- The phase split at t = 1.2 s with the touchdown from the first pair: **sound** (totals unchanged).
- The 47 ms earlier first contact: **accepted as recorded**; not caused by the change (inert before the first pair; byte-identical
  coupled V4). The controller may want a repeat of E4 when the GPU is free, to put a number on the spread.

## The document

The §2.6 allocation row (`doc/aero-s7-measurements.md`, the only line changed): numbers (13 of 9,740 steps, 523 calls, 2 in the flight, 9
touchdown, 2 of 390 floor with 94 calls, 843 of 843 with 3,797 calls before, the maxima and steps, 576 lines / 892 calls, 35 steps / 67
air calls, 47 ms against 1.1419 s) all agree with my recomputation and with the report. The reading cell, "met on E4 after Task 16b ...
the glide and the teaser not re-run ... the merged tree's re-measurement is the controller's", is accurate and does not overclaim. Findings
3 and 4 are its only blemishes. The README/MIGRATION sentences are not in this diff, as the brief says.

## Boundaries and quality

No scene or parameter change; no arithmetic change (byte checks above); no header or `src/cirrus/` change, so the C++17/C++20 boundary is
untouched; no `IMPORT.md` row needed; nothing under `output/` committed; trailer correct; the commit messages' file lists match their
diffs (the code commit says what it verified on d932151's own build; the merged tree was not rebuilt by the task, which the report flags
and the controller's final checks cover, the merge being one disjoint hunk).

## What I ran

`git show/diff/log/status` in the worktree; reads of the sources, logs and CSVs named above; three small Python scripts over `ledger.csv`,
`air_ledger.csv`, `stats.csv` and `aero_run.log` of the counting run and the gate's `ledger.csv` (each file read once), run with
`uv run python -I`. No build, no GPU work, no process but those.

C/I/M = 0/0/4
