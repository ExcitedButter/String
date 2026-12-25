# S7 phase 2, Task 11 — review (the shell's remaining host round trips; folds of Tasks 2 and 9)

Reviewer: sonnet, worktree `.worktrees/s7-r-p2t11` detached at 466675a (start 556c0b7; commits 82206dc, 466675a), 2026-10-28.

**Spec: ✅**
**Quality: Approved**

Findings: **Critical 0, Important 0, Minor 4.** No permission was refused to this reviewer.

## Findings

### Minor
1. **§3.2's M3 paragraph quotes only Task 2's window** (`doc/aero-s7-measurements.md`, the "A hypothesis, not measured" bullet). The script
   that produced it (`output/s7/scripts/p2/t11/m3_newton.txt`) also prints Task 11's own window, the same Anderson configuration on the
   current tree: Newton steps a shell solve 3.1684 (below the plain window's 3.3588), and at equal K the mixed solves −0.74 / +0.08 / −0.72,
   −0.33 weighted. I recomputed both sets and they are right. The rise the paragraph explains (3.3588 → 3.4730) therefore belongs to Task 2's
   tree and is absent after Task 9; "biased upward" is that tree's reading only. The label "a hypothesis, not measured" is honest; one
   sentence saying the later window shows no rise (and that Task 9's factor path is the likelier cause of the change) would complete it.
2. **Two tests discriminate less than their comments say.** `test_lbvh_device_box` (a): both Morton launches follow the same device box,
   so codes read from a stale box would not differ here, and a one-ulp box error is caught by the `==` on the box, not by the codes
   (1024 cells hide it). (c): the pair set does not depend on the Morton order, so a wrong scene box passes; (c) pins the sort/id pairing
   and the query path. (b) does discriminate (without `root_box_on_device`, `bounds()` returns the unmoved `rootBounds` and the 0.25 shift
   fails the `==`). `test_debug_sweep_async` (f) fails if the pack kernel ignores `rider` (0 against 3.25), but no case asserts
   `r.rider == 0.0` for the default null rider. Fix: assert it in (a)–(e); optional.
3. **`LBVHStacklessLite::bounds()`** (`src/libculbvh/stacklessbvh_lite.cu:747`) ignores the `cudaMemcpy` return. Only the self-check and
   the test call it; a failure would return a default box. Fix: check it (the file checks `cpy_err` elsewhere).
4. **The report's "the pinned host copy" of the status does not exist** (`contact_system.cu:1512` is a local array of `kStatusWords`; the
   device array and that local are the only two). Nothing to fix in the code: `kStatusWords` 10 is used everywhere the status is held.

## 1. Bitwise neutrality by code (all confirmed)
- **(a) `k_ccd_start`** (`contact_system.cu:383`, launched `:1458`): writes `cand_count` 0, `alpha_bits` = `d2bits(alpha_cap)` and `pres_count` 0
  only when `!sink_filtered` (null otherwise), the values and the condition of the three `set` calls it replaces; launched on the legacy
  stream before `k_fill_bits` and the CCD kernels. Every pass (the repeated filtered pass too) goes through it.
- **(b) The scene box.** `sceneBoxKernel` (one block of 256) folds with `Bound::absorb`, which is `std::min`/`std::max` per component:
  associative and commutative for non-NaN input, so the result is the thrust fold's whatever the order; the only difference is the sign of
  a zero, which `normCoord` (`(p - min) / (max - min)`, then `int` truncation and clamp) does not see. NaN boxes would be order-dependent;
  none occur (the debug-sweep and V4 checks are identical). `mortonKernelDeviceBox` and `mortonKernel` share `mortonOf`, the old
  statements; the host form passed the box by value, the device form reads global memory: the same float operations (test (a) asserts
  100,000 codes bit for bit, and it passed here). `refit_structure` and `prepare_other` read nothing back; both kernels run on the legacy
  stream (the library is not compiled per-thread; `--default-stream=per-thread` is `src/air` only), as the thrust calls do. `bounds()` is
  called only by `bvhSelfCheck` (not by the solver) and the test: grep of `src/`. `compute()` keeps its host reduce (once per run, from
  `build_trees` when `!trees_built`); the solver never calls `query()` (its reduce and counter read stay): `contact_system.cu` uses only
  `query_other_range_async`, `query_range_async`, `prepare_other`, `compute`, `refit`, `refit_structure`. So no round trip remains
  from the BVH on a step but the per-pass counter reads (out of scope).
- **(c) The RMS sum.** `reduce_sum_sq_to` and `reduce_sum_sq` are `reduce_impl_to` / `reduce_impl` with the same `LoadSumSq`, the same
  `reduce_layout`, `k_reduce_level1` and `k_reduce_level2`; only the final copy differs (`reduce.cu:180–192`): the same bits. It is launched
  on stream 0 after the guard and before `ccd_and_update`; `k_pack_status` (legacy) reads `*rider` after it; every pass of
  `candidates_and_hits` reaches `read_status` before it returns, so `rider_bits_` is never stale; the redone status read re-reads the same
  word. `st[9]` carries the double's bits; `rms_wanted` is exactly the moving test's last clauses (`vtol > 0`, `nf > 0`,
  `outer_continued < K_min`; `outer_continued` changes only after the test); `alpha > lower bound` is still tested at the use. The
  elastic-only path (no contact) keeps `reduce_sum_sq`. `d_outer_rms_` is sized with `d_sum_`.
- **(d) The asynchronous forms.** CUDA's API-synchronisation rules: a memset of device memory and a device-to-device `cudaMemcpy` return
  without a host wait, and are issued on the calling unit's default stream; `cudaMemsetAsync`/`cudaMemcpyAsync` with stream `0` are the
  same operations in the same stream (the per-thread default stream synchronises with the legacy one both ways). In a TU compiled
  per-thread the runtime macro maps both forms alike; no `src/air` file calls these methods (grep). Consumers on non-blocking streams
  (`cudaStreamNonBlocking` in `src/`: the probe's stream, `air_solver.cu:1686`, air buffers only; the shell's upload stream,
  `shell_factor.cpp:668`) touch none of the buffers: the upload writes `SupernodalDevice::values(b)`, zeroed in the constructor, which
  ends with `cudaDeviceSynchronize` (as do the `FactorDevice` constructors around their `y_*.zero()`); the PCG's stream is
  `cudaStreamDefault` (blocking, ordered with the legacy stream). The `zero()` / `copy_from` call sites (grep, 32 and 8) are the
  constructors, `contact_system` (kernels on the legacy stream), `bsr`, `wall_ops`, `wall_term`, `active_set` and the stepper
  (legacy and the blocking PCG stream). `n_degenerate.zero()` → `k_linearize` → `n_degenerate.get()` (a synchronous copy on the legacy
  stream) keeps the order. `reallocate`'s copy stays synchronous because the old block is freed right after (`cudaFree` also
  synchronises), so it gains nothing.
- **(e) Anything else.** The stepper moves `k_displacement` before the CCD (ruling 2, below); nothing else changes a stream or an order.
  The residual risk is a host consumer that had relied on the removed `cudaMemcpy`/`cudaMemset` implicitly waiting; none found by
  reading, and the byte checks below are identical.

## 2. Ruling 2's deviation (the guard's `k_displacement` launched only when `vtol` is 0)
`stepper.cu:1356–1379`: the displacement is formed once, right after `update_multipliers` (which takes `const real3*`), and the guard
follows with nothing between that writes `x_anchor`, `x_hat` or `dx` (`dx` is touched only at `:242`, `:322`, `:1366/1374/1377/1379/1444`).
The old code formed it inside the guard at the same point with the same inputs; with `vtol > 0` it formed it again after the CCD, where
the CCD writes neither input. So `dx` is the same array of the same values wherever it is read. **A scene with the guard on and
`vtol > 0`:** the 68 aero configs (`v4_sigma_*`, `v5_card_*`, `sheet_in_box`; default `inversion_free` "auto", `increment_velocity_tol`
3e-6, scan of `app/config`). The V4 scene (800 cloth tets, `cloth_stvk`) takes the combined branch, so the dx identity is exercised
through the moving test (V4 IDENTICAL); but `k_inversion_toi` never guards a cloth tet, so the guard's consumption of `dx` is trivial
there. No config in `app/config` has a guarded (NH or "on") body with `vtol > 0`: for that consumption the identity rests on this
reading alone, which holds. Not a finding.

## 3. The tests discriminate (see Minor 2)
Run here, under the hold, one at a time (build from this worktree, `--preset win-release-double`, arch 89, 0 error lines):
`test_lbvh_device_box: OK` ((a) 100000 boxes, (b), (c) 765 pairs), `test_debug_sweep_async: OK` ((f) rider 3.25), `test_couple_anderson: OK`
((b) M1: 7 sweeps bit for bit, 5 with a history of three), `test_supernodal_solve: OK` ((f) capped at 1, 2, 3, 7, 61 blocks, 6/5/5/4/1 of 7
levels wider), `test_shell_factor: OK` ((i)(1)–(6) as the report quotes, including `cudaErrorMemoryAllocation` propagating). ctest
`-R "test_(lbvh|debug_sweep|couple_anderson|shell_factor|supernodal)"` 7/7; ctest `-E test_air_open_sides -j 1` after a whole-tree build:
**91/91 passed, 0 failed, 401.7 s** (`test_air_nfm_trace` skipped), the implementer's figure.
- `host_gram` replays `k_aa_solve` exactly (stride `i = t, t+256, …`, accumulators `pos[a][b]` and `6+a`, columns oldest first, tree
  `s = 128 … 1`, `volatile` single roundings against `__dmul_rn`/`__dadd_rn`); the memcmp covers all nine words. The mutation log
  (`tests/m1_mutated.log`) shows `Assertion failed: bits … line 301`; the restored file's SHA-256 begins `51d0af42b10ec18a`, equal to this
  worktree's `src/couple/anderson_device.cu`. I did not rerun the mutation (it needs an edit in a tree I leave untouched).
- (f) of `test_supernodal_solve`: `y` and `x` are zeroed before each solve and compared bitwise with the per-level form, so a skipped
  node leaves zeros and fails; the assertions require the grid below the widest level and `wider > 0`.
- `test_shell_factor` (i): each path is asserted from the report's fields and the logged warning text (the fallbacks' reason strings are
  asserted for 3 and 4; 5 asserts no warning and the exception type).

## 4. The folds
T9-M1: `m_max` is gone (only `m_max_unsplit` and a comment remain). T9-M2: the comment above `supernodal_forward` states 32-column tiles by
inverses staged in shared memory and the off-diagonal rows from global memory, as the code does. T9-M3: `SupernodalUnsupported`
(a `runtime_error`) for the shared-memory, cooperative-launch (attribute queried) and co-residency refusals; `shell_factor.cpp:629` catches
it alone, so a `cuda_error` propagates (what T9-M3 asked; the demotion of other failures is gone, including a plain `runtime_error` from the
layout build, which now propagates too). The hook `SupernodalDevice::debug_fail_next` is a static atomic consumed once; grep: referenced only
from `supernodal_solve.cu/.cuh` and the tests (the other `debug_fail_next` hits are `ShellFactor`'s own). `debug_cap_grid` only narrows
(`min`). T9-M4 (i) and (ii): above. T9-M5: both comments say what T9-M5 asked. Task 2 M1: above. M3: recomputed by my own script: 3,216
candidate mixes (sum of max(K−2,0) over 1,560 steps of `sweeps.csv`) equal 3,216 accepted; +0.184 / +0.861 / −0.096 at K = 3, 4, 5, +0.416
weighted; 3.4730 and 3.3588 as quoted; see Minor 1. M4: the pointer paragraph (report only) gives the option, the residual risk and what the
measurement needs (a per-sweep θ record, the matrix and V4 `tol` cells re-run, a byte check and a new reference): within the controller's ruling.

## 5. The evidence (recomputed by scripts of my own, under `scratchpad/rp2t11/`)
- Counting runs, from the 10th step (`nums.py`): `api_syncs` 217.647 → 122.162, 189.368 → 117.353, 176.167 → 115.867; `api_launches`
  −3.000 on each; graph launches and allocations equal; outer iterations 8.618 / 6.382 / 5.267, solves and Newton steps equal on both sides.
  6 K + 6 = 57.71 against the classes' round-trip fall 57.70.
- Windows: step 111.296 → 109.535, 93.769 → 92.446, 84.142 → 83.357 ms; shell 26.791 → 25.433, 24.007 → 22.685, 29.576 → 28.384 (all steps
  of the ledgers). E4 window counts: sweeps 4.0545 → 4.0513, Newton steps a solve 3.1670 → 3.1684, PCG a Newton step 2.861 → 2.857.
  `run.json` of the three windows: head 82206dc, status clean, the binary `a3d78d9d…`; canaries as the report says.
- Classes: `api_classes` on both stored nsys traces (`prof/p2/t11/sync_before_e4_graph.sqlite`, `sync_e4_graph.sqlite`, 68 steps) reproduces
  the stored JSON exactly: 217.63 → 122.15 counted, 38.78 → 1.00 not waits, 178.85 → 121.15 round trips, 37.21 → 36.43 blocking; the
  shell's solves 115.12 → 21.63 counted, 77.34 → 21.63 round trips (the CCD 8.62, Newton 12.01, μ 1.00); the air's begin_step 94.21 /
  93.21. The tool's "round trip" is a counted synchronisation (`cudaDeviceSynchronize`, stream/event synchronise, synchronous memcpy
  and memset) whose operand is host memory or that waits: not a D2D copy or a device memset.
- Byte checks: `checks_uncoupled.log` 485 identical, `checks_demos.log` 7,006 identical, 0 cells; the three V4 pairs' bgeo files `cmp`
  equal here and their `stats.csv` differ only in the clock columns (`ms_*`, `time_ms`), as the tool's non-clock verdict says.
- Binary of Step 0's reference: `1610732f…2918e5` is the line in `p2_merge_t10b.log:11`. 40-frame E4 windows are not expected bitwise (the
  air's P2G float atomics); the shell's bits are pinned by the 485 files (shell only) and the V4 scene (coupled, 3 frames, repeatable).
- **The gate's reading:** ≤ 70 a step on phase 2's tree is **missed on the counted calls (122.15) and the round trips (121.15), met on the
  blocking calls (36.43)**; the shell's own round trips are 21.63, the rest 99.52 (the air's begin_step 93.21): phase 3a's. §3.2, §3.3
  and §3.6 agree with the report and the files.

## 6. The rulings
The report's 13: sound. (1) the vexing parses; (2) above; (3) `bvhSelfCheck` through `bounds()`; (4) `--clean-first` (cost only time); (5)
commit after the checks (the windows ran on a clean committed tree; the demos are the report's); (6) launches −3: `k_ccd_start` +1 per
CCD call against one scene-box kernel replacing thrust's two, the refits and the debug sweep −1 each (matches the counts); (7), (8) the
hash binds the reference; (9), (10) the hooks are test-only and production never sets them; (11) M3 as hypothesis: see Minor 1; (12), (13)
fine. The controller's 8: sound; (7) is stated above.
Concern 2 (ctest rewrites `output/test/` in the main checkout): seen again, from my ctest runs too (`s7_graph_feasibility.json`,
`s7_pcg_capture.json`, fixtures); not fixed, as asked. Concern 3 (the refusal): not repeated here.

## 7. Boundaries and process
No change under `app/config`, `output/`, `build/`, `src/cirrus/`; both commits carry the trailer; the file list is the plan's Step 10 plus the
folds' files and the report; no Cirrus header in the touched units; `src/libculbvh` is vendored without an IMPORT.md row. The removed
`device_ptr` local and the old post-CCD `k_displacement` are gone; the comments of `bounds()` and the debug sweep are current. Process: the
first GPU work at 15:11:47, after Task 10b's queue DONE at 15:06:09; nine hold periods (15:11–16:57), each released right after; the marker
only during the three windows; the owner idle at each reading.

## What I ran
Build of the five test targets (two passes) and then the whole tree in my worktree; the five tests directly under `HOLD.rp2t11`
17:16:01–17:16:32 (`CS_TEST_OUTPUT_DIR` = `output/s7/p2/t11/review`); ctest subset and whole set under `HOLD.rp2t11` 17:22:34–17:31:23
(an earlier try at 17:16:43–17:17:40 ran the subset before the whole tree was built: 5 of 7 ran, two targets not built; I stopped it). The owner
was idle (44,061 s, 44,313 s, 44,706 s; `Style3D.exe` absent), `TIMED_RUN_IN_PROGRESS` absent, no `aero_run` / `cs_run` process. No timed
run, no edit, no commit; the owner-state reader was the Python one.

C/I/M = 0/0/4

## Re-check of ad059f0
Worktree `.worktrees/s7-r-p2t11` detached at ad059f0 (on 466675a); diff 466675a..ad059f0 read.
- **Files:** five only (`doc/aero-s7-measurements.md`, `handoff/s7/p2-task-11-report.md`, `src/libculbvh/stacklessbvh_lite.cu`, `test/test_debug_sweep_async.cu`, `test/test_lbvh_device_box.cu`); nothing under `output/`, `build/`, `app/config`; trailer present. The only source change is `bounds()`'s readback check (self-check and test path; no solver path calls it).
- **Minor 1 fixed.** §3.2 and the report now state Task 11's window shows no rise (3.1684 against 3.3588; −0.74 / +0.08 / −0.72, −0.33 weighted; 11.855/12.592, 16.051/15.895, 18.712/20.859 with 179/130, 1,110/389, 267/832 steps): all equal my recomputation (−0.738, +0.078, −0.716, −0.326). The causal attribution to Task 9's factor path is worded as "likelier", not claimed.
- **Minor 2 fixed.** (a) adds a host Morton computation from the host box (`host_morton`, all 100,000 equal); (f) asserts the default null rider is 0 before and after the rider call; comments say what (a), (b), (c) pin. No assertion removed or weakened (additions only).
- **Minor 3 fixed.** `bounds()` checks `cudaMemcpy`, prints and throws on failure.
- **Minor 4 fixed.** The report names the status's two holders (`:983`, `:1512`) and says there is no pinned copy.
- **New findings:** none.
- **Ran:** rebuilt `test_lbvh_device_box`, `test_debug_sweep_async` (0 error lines); under `HOLD.rp2t11` 17:39–17:40:17 (owner idle 45,766 s, no marker, no `aero_run`): `(a) 100000 boxes: the box equal, the Morton codes bit for bit (both device forms and the host's computation from the host box)` / `test_lbvh_device_box: OK`; `(f) the CCD's status rider: 3.25; the default null rider 0 before it and 0 after it` / `test_debug_sweep_async: OK`. No timed run, no commit.

C/I/M = 0/0/0
