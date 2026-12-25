# Task 15 review (S7 phase 1): the pipelined fused CG (S3) — built, measured, not adopted

Reviewer (sonnet), worktree `.worktrees/s7-r15` (detached at fa53814 = e03e463 + 8f085c5 + 25f1c22 + fa53814 on top of f95a979), written
2026-10-23 19:55 MDT. Configured (`CMAKE_CUDA_ARCHITECTURES:STRING=89` checked) and built here (the seven targets, exit 0, 19:38-19:44, no
warning in a file the task touched but `stepper.cu(48)`, which is Task 5's); the GPU rounds under `HOLD.r15` (19:45:37-19:47:27, two clear
looks 35 s apart, no marker, no coupled run) and, after the release, untimed runs through `aero_s7.py run` (it waits for a free GPU
itself). The task's timed window `p1/t15/e4_40f` has not run (the night queue, `queue6.sh`, on the frozen `aero_run_t15.exe` = e03e463's
build, the pipelined default): **the time row is pending** and is not judged here.

Spec: ✅ (against §3.4's S3 row as the controller amended it on 2026-10-23; the row as originally written fails by the measured data and the ruling stands; the item's gain target — `pcg_ms` down 15–25 % — is not met: the item is closed as "built, measured, not adopted"; see I-1 for the row's wording)
Quality: Approved (one Important, a wording fix of the amended spec row; no code change is needed; nothing blocks the merge of `s7-shell`)

## What I verified, and how

By running (all on the review tree's own build):
- `ctest -R "test_bsr_pcg|test_stepper_device_newton|test_pcg_fused_capture|test_scene_config|test_aero_run_options" -j 1`: `100% tests passed,
  0 tests failed out of 5` (test_aero_run_options 1.41 s, test_bsr_pcg 2.09 s, test_pcg_fused_capture 0.81 s, test_scene_config 0.48 s,
  test_stepper_device_newton 10.20 s). The two big tests re-run directly for their lines: `(p1) 500 rows: classic 9 iterations, pipelined 9 (0
  replacements); error vs exact 2.899e-09, 2.899e-09`; `(p1) 1800 rows: classic 9, pipelined 9; 1.735e-09, 1.735e-09`; `(p3) lattice 2744 rows:
  classic 74, pipelined 74, 1 replacements, |x_p - x_c| / |x_c| = 2.067e-15`; `test_bsr_pcg: OK`. `test_stepper_device_newton`: (a)-(d) as Task 14
  (1 direct, 119 captured, 118 updated, 119 replayed; the RMS 4.6563422704817443e-09 on both paths in (b)), **(c) 28 host-driven fallback trials,
  0 after a graph launch**, 248 halvings (7 replays of 4 captures), **(d2) 112 trials, 84 after a graph launch**, (e) and (f) the pipelined kernel
  in the captured cooperative node bit for bit, **(g) 1 growth, 1 re-capture on the device path**, **(h) 1 refused capture, 57 direct runs, bit
  for bit**; `test_stepper_device_newton: OK`. The full ctest set was not re-run (the brief names the five and the 485 check).
- `aero_s7.py uncoupled --tag p1/t15_review --cs-run <the review tree's cs_run.exe>`: `TOTAL 485 reference bgeo files: 485 identical, 0
  differ, 0 missing; stats.csv: 0 cells differ` (21/61/151/151/101).
- The coupled V4 σ_s 55 k8 scene, 3 frames, s7, untimed (`p1/t15_review/v4_pipelined`, `--set acceleration.cg=pipelined`): **byte for byte the
  report's `p1/t15/v4_55_k8_r1` and `_r2`** (4 of 4 reference files, `sheet.csv` identical, `stats_cells_differ` 0, the ledger's 53 non-timing columns
  equal in all 30 rows, 2,019 fused solves, 0 unfused). With the fix round's default (`p1/t15_review/v4_classic`): **byte for byte Task 14's
  device-path run `p1/t14/v4_55_k8_device`** (4/4, sheet, 0 ledger cells differ, 2,019 / 0): the s7 default is Task 14's state again.
- Registers (`cuobjdump --dump-resource-usage test_bsr_pcg.exe`): `k_pcg_fused<false/true>` 106 / 106, `k_pcg_fused_pipelined<false/true>` 110 / 112,
  stack 0, local 0, shared 2,048 B: as reported.
- The M-2 guards: `nvcc --default-stream per-thread --dryrun` defines `CUDA_API_PER_THREAD_DEFAULT_STREAM=1` (also in the `=` form, which
  `src/air/CMakeLists.txt:57` uses) and the legacy default does not: the two `#error`s fire for the configuration they exist for.
- M-3 on the s7 default path (`p1/t15_review/m3_default_path`: `CS_PCG_CROSSCHECK=1`, E4 1 frame, no `--set`): the warn line "the Newton steps take
  the host decisions" once, 830 crosschecked solves (the glide runs of the report used `newton_on_device=false`, so they did not show it).
- A paired control the report lacks (`p1/t15_review/glide_paired`, `CS_PCG_VERIFY=1 CS_PCG_CROSSCHECK=1`, the glide's 2 frames, the classic the run's x, so
  that both comparisons are made on the **same 1,103 solves in one process**): see I-1.
- An order control for the timing (`p1/t15_review/e4_xcheck_classic_first`: E4 2 frames, `CS_PCG_CROSSCHECK=1`, `newton_on_device=false`, the classic
  launched first): see M-2.

By recomputing from the kept CSVs and logs (a script over the ledgers and the logs of `p1/t15/*`): `e4_2f_counts` steps 10-77 (68 rows): syncs **758.87**,
launch calls **13,695.10**, graph launches **22.91**, allocations **75.76** a step: equal to `p1/t14/e4_2f_counts` to the hundredth (the same 9.18 outer
iterations and 22.94 Newton steps a step; PCG iterations 5,115.46 against 5,122.93, the air's float atomics); `graphs` 4, `pcg_unfused_solves` 0 and
`pcg_fused_solves` 1,750 = `shell_newton` 1,750 on all 78 rows. The crosscheck summaries of `glide_xcheck`, `e4_xcheck`, the three controls and the plain-loop
control recompute to the report's and the doc's numbers (1,104 solves, 814 equal, 1,063 within ±2, largest 30, x median 7.57e-5, p90 9.91e-4, max 1.37e-2, 486 above
1e-4; E4 1,750 / 1,205 / 1,711 / 21 / 7.03e-2; the plain loop 1,103 / 828 / 1,068 / 19 / 2.09e-2; the tolerance controls 1e-5, 1e-6 as the table). `pcg_ms`: 9,305.3 ms /
78 steps = 119.3 and 9,574.4 / 78 = 122.7 ms a step (+2.9 %), 24.08 and 24.78 µs an iteration; the equal-count solves alone +3.1 %, first and second half of the run
+2.8 % and +2.9 %.

Not run: the whole ctest set, the window `p1/t15/e4_40f` and `aero_s7.py report p1/t14/e4_40f p1/t15/e4_40f` (no run to report; the queue prints it), a sanitizer run
of the fused kernels, the M-5 skip path (read, not run).

## 1. Spec compliance (S3, §3.4, §3.3, §9.3, §9.4, P-R10, P-R11)

- ✅ **The pipelined kernel** `k_pcg_fused_pipelined<W>` (`src/linsys/pcg_fused.cu:279-444`): Chronopoulos-Gear's recurrence, w = A z, γ, δ and rr reduced in
  one phase (`:331-345`), α = γ / (δ − β γ / α_old) (`:366`), s = w + β s carried (`:378`), the residual replacement every 50 (`:381-388`, `kReplaceEvery`
  `:39`), three grid barriers an iteration (`:348`, `:367`, `:426`), five at a replacement (`:402`, `:405`). I walked the hazards: the three partial arrays are
  written after barrier 1 and read after barrier 2, and every block has finished the previous reads before it passes barrier 3 (so the first iteration needs no
  closing barrier after phase 0, `:339-340`); the replacement's first extra barrier is for p complete (bsr_rows reads other rows of p) and its second for the
  pair-side arrays rewritten from p, which every block has finished reading by barrier 2; `bsr_rows` writes row g from the 16-lane group's thread while the gathers,
  the p/s update and the x/r/z update visit row i from thread i, and a barrier separates the two mappings wherever both touch s or w; held rows end with r = z = 0 and
  x untouched as in the classic. No race found. Every branch around a barrier is on folded doubles or on `iter` (`replace`), so uniform.
- ✅ **The classic's bits cannot move.** `bsr_rows`, `pair_side_passes`, `vertex_gathers`, `axpy3` (`:69-132`) are the classic's statements verbatim (checked against
  f95a979's kernel line by line; the r update `ri - alpha*api` becomes `axpy3(ri, -alpha, api)` = `ri + (-alpha)*api`, the same fused operation); evidence: `test_bsr_pcg`'s
  existing cases, `test_stepper_device_newton` (a)-(d) with Task 14's numbers unchanged, **485 of 485 with the review tree's `cs_run`**, and the V4 classic run equal to Task 14's.
- ✅ **The choice in `launch_fused`** (`:549-587`) for both paths: `solve_fused` and `solve_async` call it; `fused_blocks(V, pipelined)` queries the chosen variant (the cache of four,
  `2 * pipelined + has_wall`, `:498-528`); `prepare_async` passes `opt.pipelined`; `newton_generation` hashes `cg_pipelined_` (`stepper.cu:572`). The argument list matches the
  kernel's signature (checked position by position).
- ✅ **The stop on γ** one operator application after the classic (`:378-379`, `iter > 0` as the classic's first test after an update), `rz = gamma` before the test so that a breakdown or a
  cap reports the current (r, z) (ruled); the start tests (`bb`, `rz0`) and the breakdown tests are the classic's.
- ✅ **The in-process crosscheck** (`CS_PCG_CROSSCHECK=1`, `pcg_fused.cu:447-483`, `:589-682`): both kernels per host-path solve, the tally and summary, `pcg_crosscheck_summary()` from `aero_run`'s
  exit (also after a fatal exception), events on `stream_` around each launch (the host launch latency is in both intervals and is ≈ 0.3 % of a solve). It is inert when the variable is unset (one
  function-local static); it does not touch the measured path.
- ✅ **The path count from the kernel's own word** (`newton_device.cu:112-119`, `stepper.cu:626-628`, `:845-846`): fused and intended path when `st.pipelined == opt.pipelined`; a solve meant for the fused
  kernel that ran another (or the graph path) counts `pcg_unfused_solves`. The not-co-resident case: `fused_blocks` returns 0, `solve_fused` returns false, the host path runs the graph or plain loop and counts
  the solve unfused; on the device path `prepare_async` returns false and the Newton step takes the host decisions, which count it: not silent.
- ✅ **`acceleration.cg`** through scene, stepper, driver and the two option tests (`scene_desc.cpp:859-862`, `:1287`, `acceleration.cpp:43-48`, `:67`, `:82`, `stepper.cu:525`, `aero_simulator.cu:263`); the key is refused naming the two
  values; "classic" under both profiles by the ruling (`acceleration.cpp:48`, the only executable change of the fix round besides comments: `git diff 25f1c22..fa53814 -- src`).
- ✅ **P-R10's ±2 measurement** was made in process on 1,104 glide and 1,750 E4 systems (≥ 200), with the controls; its outcome is the ruling's subject (I-1).
- ✅ §3.3: `pcg_unfused_solves` 0 on every row of the counting run and the V4 pairs; §9.3's key exists with the ruled default; §9.4's columns unchanged; the nsys/legacy arithmetic unmoved.
- ❌ (not a defect of the task) the item's gain: §6.2 S3 expects 15-25 % of the PCG's time [E]; measured **+2.2 to +2.9 %**.

## 2. The acceptance

All items of the brief's list passed here: `test_bsr_pcg` (p1)/(p3); `test_stepper_device_newton` (a)-(h) bit for bit with the counters asserted (0 / > 0 / 1 re-capture / 1 refusal); the glide crosscheck over ≥ 200
solves ran (the bounds as written fail: 30 > 2 and 1.37e-2 > 1e-4 on the report's run, 15 and 4.4e-2 on mine); the two s7 V4 runs bitwise identical (and my third equal to both); 485 of 485;
`pcg_unfused_solves` 0 on every row I read.

## 3. Correctness

Kernel, barriers, uniformity, registers and occupancy: as section 1 (110 / 112 registers against the 128 the `(256, 2)` bound allows; two blocks an SM: 256 co-resident blocks on the 4090 against E4's 186;
a scene above 256 blocks leaves the fused path under either kernel, counted). The exceptions: none new on the hot path; M-6's `try/catch` in `NewtonSequence::run` (`newton_device.cu:154-181`) is reached only at a
capture; `record()` restores the stream, the depth and the partial graph before it rethrows.

*The one-iteration lag and x.* The stop on (r, z) ≤ rel_tol (r₀, z₀) bounds the preconditioned residual's norm ratio by √rel_tol = 1e-2, not x by rel_tol: the explanation in the doc is right, and the tolerance sweep
(median |Δx|/|x| 7.57e-5 → 3.45e-5 → 1.21e-5 at 1e-4, 1e-5, 1e-6, recomputed) shows it. **A 1e-4 bound on x is not the spec's**: the spec's original S3 row (ef0bbe5^, line 426) has the dense-reference 1e-6, the ±2 iterations
and the bitwise run to run, and no bound on x; the 1e-4 came from the plan's Step 6 "expected" line.

*The crosscheck's timing* is on `stream_` and does not disturb the measured path (above); its order is fixed (the run's own kernel first), see M-2.

*The sharing-crash analysis* (report, "What I considered about the sharing crash") is sound for the mechanisms it names — a cooperative launch is refused rather than partly launched, `fused_blocks` sizes the grid by the
chosen kernel's own occupancy, every barrier is reached by every thread, a solve is ≪ the 2 s watchdog, a TDR resets every context whatever the kernel — and it leaves the rule as it stands. It does not explain the
recorded signature (`cudaErrorIllegalAddress` at the readback with event 153, not a timeout), and no sanitizer run is offered; see M-5.

## 4. The numbers

Recomputed above. Syncs 758.87, launches 13,695.10, graph launches 22.91, allocations 75.76 a step after step 10: Task 14's to the hundredth, as the report and doc §2.2 say. The shell's ms a step against Task 14's
183.1: **pending** (the night queue; expected ≈ +3.5 ms for e03e463's pipelined default). `pcg_ms` 119.3 → 122.7 ms a step (+2.9 %) from the crosscheck, **+2.2 % with the order swapped** (M-2); the plan's
expectation (down 15-25 %) is missed in both. The report's diagnosis (the classic already folds its three reductions; one barrier saved against two more vector streams, the replacements and one more operator application a solve)
is plausible; no profile attributes it (Nsight Compute cannot read this user's counters).

## 5. Boundaries and quality

`acceleration.*`, `scene_desc.*`, the option tests and `aero_simulator.cu`: small additions beside the existing keys (the merge into `s7-perf` meets `air_cg_graph` and `newton_on_device`: additive, as Tasks 7 and 14 resolved). No TU mixes a
contact_solver and a Cirrus header (`pcg_crosscheck.h` includes `<string>` only); no committed scene or parameter changed (`git diff f95a979..fa53814 -- app/config` empty); nothing under `output/` or `build/`; `git diff --check` clean;
no `src/cirrus` change (no IMPORT.md row due); all four commits carry the Fable trailer; the file list is the plan's Step 7 less `newton_device.cuh` and `test_stepper_device_newton.cu` (named, with reasons, in the report) and plus the report.
Style and duplication as P-R11 asks; the pipelined kernel and its tests are about 600 lines of dormant code by the ruling (its removal is left to the phase's final review, which is the right place).

## Findings

**Critical: none.**

**I-1 (Important). The amended S3 row (spec §3.4 line 426; doc §2.3; ledger ruling 2 of 19:25) cannot be evaluated as worded and is not literally met by the numbers that cite it.** The row reads "the pipelined kernel's spread
against the classic, in iterations and in x, does not exceed the classic's against the plain loop, both measured in process on the same solves", and the doc concludes "met in substance (30 against 19 iterations, 1.4e-2 against 2.1e-2)".
(a) On the cited maxima the iteration spread **does** exceed (30 > 19). (b) The two spreads were not measured "on the same solves": the control (`glide_verify_classic`) and the pipelined comparison (`glide_xcheck`) are different
processes on different trajectories (the run's x is the pipelined kernel's in one and the classic's in the other). (c) Taken as the row says — one process, the same solves (my `glide_paired`, `CS_PCG_VERIFY=1 CS_PCG_CROSSCHECK=1`, the two flags
work together, 1,103 solves, pairing checked on the classic iteration count and n of every pair) — the reading is right in substance: classic against pipelined **equal 814 (73.8 %), within ±2 1,064 (96.5 %), largest 15, above 2 on 39,
|Δx|/|x| median 7.50e-5, p90 1.02e-3, p99 5.03e-3, above 1e-4 on 478**; classic against the plain loop **810 (73.4 %), 1,059 (96.0 %), largest 15, 44, 7.54e-5, 1.04e-3, 5.44e-3, 479**; per solve the pipelined iteration difference is
larger on 127 solves and smaller on 141. But the largest |Δx|/|x| is 4.37e-2 against 2.11e-2 in the same run, and the largest iteration difference of the same kernel pair is 15 here and 30 in the report's run: the maxima of a heavy-tailed
quantity are noise, and a row that says "does not exceed" invites a dispute that either run can win. Fix (wording only; the code and the ruling stand): state the row on quantiles taken from a paired three-way run — the fraction within ±2 and the median, p90
and p99 of |Δx|/|x| of the pipelined kernel not above the plain loop's by more than the sampling noise (say 10 %) — and cite `CS_PCG_VERIFY=1 CS_PCG_CROSSCHECK=1` as the way to take it; say that the bound on x (1e-4) was the plan's Step 6, not the spec's.

**M-1 (Minor). The spec still carries S3's expectation in places the ruling did not reach.** §9.3's table (spec line 1557) lists `cg` s7 "pipelined"; §6.2 S3's gain line (`:985`), the phase-1 estimate (`:279`, the PCG time × 0.75-0.85 "the pipelined CG") and phase 2's
PCG figure (`:288`, "pipelined CG ... 19.4-21.9 µs") assume it. The doc says "§9.3's default is superseded by the ruling", but the spec was amended at §3.4 only. Task 19's cost table and the phase-1 shortfall arithmetic must drop the S3 factor (the PCG is
106 ms of the 347 ms baseline step: 0.15-0.25 of it is 16-27 ms of the projection). Fix: a one-line amendment in §9.3 (default "classic", "pipelined" by the key) and a note under §6.2 S3 and the two estimate lines.

**M-2 (Minor). The headline +2.9 % carries a launch-order bias of ≈ 0.7 point.** The crosscheck always times the run's own kernel first and the other second (`pcg_fused.cu:589-617`). With the order swapped (`p1/t15_review/e4_xcheck_classic_first`: the same
scene and frames, 1,750 solves, classic first) the totals are classic 9,336.6 ms (24.12 µs an iteration), pipelined 9,540.7 ms (24.65 µs): **+2.2 %**; each kernel gains ≈ 0.3 % from running second. The ruling is unaffected (slower in both orders; the window will give the
shell figure); the doc (§2.2 row and paragraph, §2.3) should say "+2.2 to +2.9 % by launch order" or alternate the order per solve.

**M-3 (Minor). The skip of M-5 makes I-1's discriminating cases vanish silently on a fresh checkout.** `test_stepper_device_newton.cu:76-96`, `:191`: the cases that assert the host-driven fallback counter — (c) `:163-168` and (d2) `:171-174` — and (a), (d), (e) read the gitignored twisting-cloth keyframes;
without them the test prints "OK (N case(s) SKIPPED)", exits 0 and ctest reports a pass with Task 14's I-1 uncovered. The V4 sheet's shell (which hosts (g) and (h)) can host (c)/(d2) with `debug_poison_energy` and `inner_max_iters` 2. Fix: move the two poison cases to the V4 scene,
or make the skip visible to ctest (exit 77 with `SKIP_RETURN_CODE`).

**M-4 (Minor). What the acceptance does not show about the pipelined kernel.** (i) `test_pipelined` uses plain `BsrOperator` systems; the held rows, the wall term and the contact, friction and bending pair-side passes are exercised only by (e)/(f) (the same kernel on the host
and the device paths: they cannot show a disagreement with the classic) and by the crosscheck's 2,854 real solves, where they agree in distribution. If the kernel is kept, a `test_held_rows`-style case with `pipelined = true` is cheap. (ii) Neither the row nor the crosscheck compares a **true residual**
(b − A x) of the two kernels' iterates, which is the quantity the pipelined variants' known failure (the carried residual drifting from the true one) degrades; the symmetric count differences (−1: 103 solves, +1: 112) and the lattice's 2.1e-15 are indirect evidence. (iii) `PcgDeviceState::gamma` and `delta` are written and never read.

**M-5 (Minor). The sharing-crash analysis explains the hang and the watchdog, not the recorded fault.** The 2026-10-17 crashes were `cudaErrorIllegalAddress` at the readback with nvlddmkm event 153; a barrier hang or a TDR is not by itself an illegal address. The analysis is a sound argument that
the pipelined kernel adds no new way to hang; it does not rule out a kernel-side fault that only a changed timing exposes. I traced the new kernel's hazards (section 1) and found none. If the kernel is kept, one `compute-sanitizer --tool memcheck`/`synccheck` pass over the (p) cases is cheap; for the classic kernel
MIGRATION.md §6 rule 7 stands.

**M-6 (Minor, the controller's). The implementer's stale window attempt still polls and shares the item's name.** PIDs 520 / 23516 / 12876 (observed read-only at 19:53) run `aero_s7.py run p1/t15/e4_40f` with the shell worktree's `aero_run.exe`, rebuilt at 19:21 from fa53814 — the **classic** default —
and `aero_s7.py` keeps an existing idle or untimed `run.json` unless `--force` (module docstring). If its canary passes before queue 6, the name `p1/t15/e4_40f` holds a classic run and queue 6's pipelined window (`queue6.sh:25`) is kept-away or skipped, and the item row then
measures the wrong kernel under the right name; the ledger's note of 19:45 anticipates the classic case but not the collision. I did not touch the processes (not mine).

**M-7 (Minor). Cosmetics.** `pcg_fused.cu:10-12` and `stepper.h:207-210` carry a comment re-wrapped mid-sentence by the fix round (a short first line, then a sentence continuing on the next); `PcgDeviceState::gamma` and `delta` (M-4 iii) are the only unread state. Neither affects behaviour.

## The folded items (Task 14's review): 7 of 7 addressed

- **I-1 (the WHILE node against the host-driven fallback): addressed.** `NewtonSequence::count_host_trial` and the two getters (`newton_device.cuh:121-126`, counters `:145`), called at each host-driven trial (`stepper.cu:814`), printed with the run-end line (`:1343-1344`); `test_stepper_device_newton`
  (c) runs with `inner_max_iters` 2 (`:165`) and asserts none after a graph launch and replays > captures (`:137-140`), (d2) asserts > 0 after (`:173`, `:141`). Run here: (c) 28 trials / 0 after a graph launch, 7 replays of 4 captures; (d2) 112 / 84. A dead WHILE node would fail (c).
- **M-1 (coverage): addressed** for the growth half: (g) (`:181-183`, `:142-147`; `Stepper::debug_grow_between_replays` `stepper.h:217`, `stepper.cu:877-887`; `Pcg::debug_grow_partials` `pcg_fused.cu:545`) re-captures once where a replay would have run, bit for bit (run: 1 growth, 1 re-capture); the header states what is and is not covered
  (`test_stepper_device_newton.cu:10-23`); the friction-pairs half is stated as not asserted, not done.
- **M-2 (air-to-PCG ordering): addressed.** The argument at the wait (`stepper.cu:802-809`), the load-bearing notes (`pcg.cuh:136-138`, `aero_simulator.cu:646-648`), and the guards (`pcg.cu:26-28`, `aero_simulator.cu:28-30`), which fire for `--default-stream per-thread` (nvcc dry run, above). No runtime test, ruled.
- **M-3 (`CS_PCG_VERIFY` inert on the device path): addressed.** `Pcg::prepare_async` returns false while `CS_PCG_VERIFY` or `CS_PCG_CROSSCHECK` is set, said once (`pcg_fused.cu:684-702`; `pcg.cuh:141-143`, `stepper.cu:723-724`). Run here on the s7 default path: the warn line once, 830 crosschecked solves.
- **M-4 (counts in comments): addressed.** `acceleration.h:64`, `acceleration.cpp:62`, `test_aero_run_options.cpp:162` carry no count.
- **M-5 (gitignored keyframes): addressed** in the form the review asked (`test_stepper_device_newton.cu:76-96`: the skip names the file and the generator, the V4 cases run, `:191` ends "OK (N SKIPPED)"); read, not run; but see M-3 above for what the skip hides.
- **M-6 (a refused capture aborts the run): addressed.** `NewtonSequence::run` catches, logs once, counts, turns the graph off and runs directly (`newton_device.cu:154-181`; `newton_device.cuh:127-131`); (h) forces it (`:184-185`, `:132-136`); run: 1 refusal, 57 direct, bit for bit.

C/I/M = 0/1/7
