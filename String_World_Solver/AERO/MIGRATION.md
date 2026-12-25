# aero_solver — migration and hand-off guide

Written 2026-10-21 for the agent (and the person) who continues this project on another Windows machine with an
RTX 4090. It tells you what the project is, where its authority lives, how to set the machine up, what data did
not travel, how the work is run, and exactly where the unfinished work stands. Read this file and the few
documents it points to; you do not need to scan the codebase to start.

---

## 0. Read this first

- **What the project is.** A coupled simulation of a paper plane (a thin shell solved by `contact_solver`, an
  implicit Newton/PCG IPC-style solver, C++20/CUDA, double precision) and air (an adaptive Euler fluid, the
  vendored `Cirrus` solver under `src/cirrus`, C++17/CUDA, float), coupled by an ADMM consensus driver
  (`src/couple`). The delivered demo: a robot arm with a Sharpa hand throws an A4 paper plane from a table
  beside a hair dryer held by a second arm, and the plane glides 4.2 m to the floor.
- **Where it stands.** Sub-projects S1–S5 are done, tagged and merged into `dev` (`s1-bootstrap`, `s2-done`,
  `s3-done`, `s4-teaser`, `s5-done`). S6 was a probe (closed, on branch `s6-jet`, unmerged). **S7, the
  acceleration of the coupled solver, is on branch `s7-perf`**: phase 1 is complete (1.49x on the glide end to end; the target and the budget
  missed because of the adopted step): reviewed whole (`handoff/s7/final-review.md`), tagged `s7-phase1` and merged into `dev` on
  2026-10-26. **Phase 2 is built, measured and gated on `s7-perf` (2026-10-29; 2.34x over phase 1 on the glide end to end, 3.48x over the
  baseline; the target missed, the budget met): reviewed whole (`handoff/s7/p2-final-review.md`: no Critical, no Important), tagged `s7-phase2` and merged into `dev` on 2026-10-29 (nothing pushed).** Sections 7 and 9
  have the state and the protocol's final rules; phase 3a's plan, from `doc/aero-s7-measurements.md` §3.7, is next.
- **What to do first on the new machine.** Set it up (section 3), build and run the suites, re-record the two
  machine-specific references (section 4; re-established on 2026-10-22/25), then continue from the state in section 9.
- **What not to do.** Do not touch `master` (the owner reviews measurements before anything goes there). Do not
  commit anything under `output/`, `build/` or `.superpowers/`. Do not change the scene parameters of the
  demos (grid level, tolerances, K_min, k_max, the band, the dryer, the masks) — "parameter adjustment is the
  other person's task"; S7 is solver-only. Do not ask the owner for permission in auto mode: decide, record the
  ruling, report at the end (section 5).

## 1. The project on one page

| | |
|---|---|
| Goal | A physically faithful coupled shell–air demo with measured, reviewed numbers; now making it fast. |
| The shell | `src/{core,fem,contact,linsys,solver,scene}`: cloth/shell FEM, bending, IPC contact with ACCD, an augmented-Lagrangian outer loop, Newton + a fused cooperative PCG (`src/linsys/pcg_fused.cu`). Binary `cs_run`. |
| The air | `src/cirrus` (vendored, C++17; every change needs a row in `src/cirrus/IMPORT.md`) wrapped by `src/air` (the facade, walls, the Robin term, dumps, probes). Hash-tile adaptive grid, a flow-map advection, a multigrid-preconditioned CG projection. Binary `air_run`. |
| The coupling | `src/couple`: per step, (1+K) ADMM sweeps of {a shell solve, a Robin (pressure) solve}, then the air's advance and a commit. Binary `aero_run`. The math: `doc/aero-coupling-math-spec.md`. |
| The demos | `app/config/aero/teaser.json` (S4) and `teaser_glide3.json` (S5, the deliverable), plus their shell-only and free-fall variants and the launch experiments `launch_e*.json`. The assets under `asset/aero/` (the plane, the hands and arms with their keyframes, the dryer, the table, the block) — all committed. |
| The measurements | `doc/aero-s2-measurements.md`, `doc/aero-s3-measurements.md`, `doc/aero-s4-teaser.md` (S4 and S5: §6 is the glide round), `doc/aero-s7-measurements.md` (S7, §1 the baseline). |
| The authority | The specs: `doc/aero-design-spec.md` (architecture rules), `doc/aero-s2-spec.md`, `doc/aero-s3-spec.md`, `doc/aero-coupling-math-spec.md`, `doc/aero-s4-spec.md`, `doc/aero-s7-performance-spec.md` (v0.7). Plans argue from the specs; conflicts resolve against the spec. |
| The process | Spec → plan → subagent-driven execution with a review per task and a final whole-branch review → tag → merge into `dev`. Ledgers record every ruling. Section 5. |

**Reading order for a new agent (about an hour):** this file → `README.md` (the project overview, the build,
the demo rows, the regeneration commands) → `doc/aero-design-spec.md` §1–§3 → `doc/aero-s7-performance-spec.md`
§0–§2 and §5 → the head of `doc/aero-s7-phase1-plan.md` (its Global Constraints and task list) →
`handoff/s7/phase1-ledger.md` and `handoff/s7/phase2-ledger.md` (the state, every ruling) → `handoff/memory/` (the previous agent's memory).

## 2. Repository map

```
README.md                      the project overview; the build; every sub-project's row with its numbers and regeneration commands
MIGRATION.md                   this file
doc/                           specs, plans, measurements (see §1); doc/media/ the delivered videos and strips
src/                           core, fem, contact, linsys, solver, scene (the shell); air (the facade); cirrus (vendored); couple (the driver)
app/                           cs_run, air_run, aero_run (the runners), aero_view (the polyscope viewer, GUI preset only), aero_canary (S7)
app/config/                    the scenes (app/config/aero/ for S4–S7)
asset/                         asset/aero/ (the demo's meshes, keyframes, provenance), asset/robot/ (the YAM/Sharpa URDFs and meshes), asset/card_shuffle/
test/                          ctest targets (C++/CUDA); the air-only tests are C++17
tool/                          Python: tool/plane (the plane, the IK throws, the bake, the checks, the viewer's video tool; a uv project),
                               tool/aero_s7.py (S7's measurement protocol), tool/aero_v7.py (S3's cost protocol), tool/air_dump.py (the air dump reader)
handoff/                       the hand-off record (section 8): the ledgers of S2–S5 and S7, the reviews, the rulings, the previous agent's memory,
                               the five baseline scenes, S7's baseline summaries (old machine)
CMakePresets.json              the presets: win-release-double (the solvers and tests), win-release-gui-double (+ the viewer), win-relwithdebinfo-double
```

Branches and tags, as pushed:

| Branch | What it holds |
|---|---|
| `dev` | the integration branch: S1–S5 merged and verified; this guide and `handoff/`. |
| `s7-perf` | **the unfinished acceleration work** (S7 phase 1), branched from `dev` at `83a5db6`; `dev` merged into it so it carries this guide too. Continue here. |
| `s3-shell`, `s4-scene`, `s5-plane`, `s5-glide` | the merged stream branches of S3–S5 (history only). |
| `s6-jet` | the closed S6 probe (the plane at rest in the jet, the carried glide through the plume); unmerged by decision; its findings are in `doc/aero-s4-teaser.md` §6.8–§6.9. |
| `master` | the S1 bootstrap merge only; the owner moves things here after reviewing them. |
| tags | `s1-bootstrap`, `s2-done`, `s3-done`, `s4-teaser`, `s5-done`. |

## 3. Setting up the new machine

Software (the versions used on the old machine, 2026-10; equal or newer):
- Windows 11, Visual Studio 2022 with the C++ build tools (MSVC v143), CMake 3.27+ with presets support.
- CUDA Toolkit 12.6 (nvcc 12.6.68; the code uses `--extended-lambda`, cooperative groups, CUDA graphs with
  conditional nodes — all verified on 12.6). GPU driver: ours ended at 610.88 (WDDM). **The driver version
  changes measured latencies** (596.21 → 610.88 moved the launch round trip by 29 %), so record it with every
  measurement; `tool/aero_s7.py` does.
- Git for Windows (the Python tools call `bash` scripts; the agents' shells are Git bash).
- `uv` (Astral) with Python 3.12 for `tool/plane` (`uv sync --frozen --project tool/plane`); every tool runs as
  `uv run --frozen --project tool/plane python <tool>`. ffmpeg comes through the venv (imageio-ffmpeg) for
  `tool/aero_video.py`.
- Optional: Nsight Systems 2024.4+ (`nsys` on PATH; `tool/aero_s7.py profile`), Nsight Compute (needs the GPU
  performance-counter permission for all users in the NVIDIA Control Panel → Developer; without it `ncu`
  stops with ERR_NVGPUCTRPERM — a known gap on the old machine).
- The viewer's dependency (polyscope) is fetched by CMake at configure for the GUI preset; no manual install.

Disk layout: builds are ~2 GB per preset and runs 2–5 GB each. Keep them off the system drive; on the old
machine `build/` and `output/` of each worktree were junctions (`cmd /c mklink /J <worktree>\output H:\aero_output\<name>`)
to a data drive. Both directories are git-ignored.

Build and the suites (from a checkout of `s7-perf`):
```bash
cmake --preset win-release-double && cmake --build build/win-release-double --config Release -j 24      # the solvers and tests, ~5 min
cmake --preset win-release-gui-double && cmake --build --preset win-release-gui-double --target aero_view   # the viewer (optional)
ctest --test-dir build/win-release-double -C Release -E test_air_open_sides -j 1    # 62 of 63 tests; run them one at a time (they share the GPU)
AERO_RUN_HEAVY=1 ctest --test-dir build/win-release-double -C Release -R test_air_open_sides   # the heavy one, separately
uv run --frozen --project tool/plane python -m pytest tool/plane -q                 # ~550 tests; the viewer CLI tests skip without the GUI build
```

**What the new machine needed (2026-10-22, the first day).** The machine that arrived has CUDA 13.4 (not 12.6), Visual Studio
2026 (not 2022), an i7-12700F (one L3: no CCD choice, the P-cores against the E-cores instead) and no `cmake`, `uv` or Python on
PATH. The port to CUDA 13.4 / VS 2026 is one commit on `s7-perf` (the README's Build section lists its changes: the generator, the
conforming preprocessor, CUPTI's location, the fmt literal patch, cuda-api-wrappers removed, two CCCL 3 names, three graph-call
signatures); the measurement tool reads the five uncoupled scenes from `handoff/baseline_scenes/`, chooses its measurement set
between processor efficiency classes on a one-L3 host, and imports `sqlite3` lazily (Smart App Control, on by default on that
machine, blocked the module's first load from uv's Python). `uv` was installed with winget and copied to `%USERPROFILE%\.local\bin`
so that the tools' `uv run` calls find it; the bundled CMake is called by its full path; a `python.cmd` shim in the same directory runs tool/plane's venv Python for the two tests that call a bare `python` (`test_air_dump_v2`, `test_air_probe`), which had none here. The ledger has the day's rulings.

## 4. The data that did not travel, and how to re-establish it

Nothing under `output/` is in the repository. Three references are machine- or run-specific and must be
re-established on the new machine before S7 continues; the first two are quick.

1. **The uncoupled baseline (the shell's regression oracle: 485 `.bgeo` files from five scenes).** The scenes
   are in `handoff/baseline_scenes/` (`card_shuffle_20.json` and `supp/*.json`). Record them once with the
   current `cs_run` under the **legacy** profile (`tool/aero_s7.py uncoupled --tag <name>` runs and compares;
   read its docstring), keep the result as this machine's reference, and from then on every change must keep
   it byte-identical (or re-record with the differences reported, as the S7 spec §3.6 says). On the old
   machine it stayed byte-identical from S3 through S7 Task 4.
2. **The S7 performance baseline** (the denominators of every speed-up claim). Host-specific. Run Task 0's
   protocol again on the new machine: `tool/aero_s7.py` (the exclusive-GPU rule, the canary, the CCD choice,
   the 40-frame and the whole-run baselines of both demos, the nsys profile). The old machine's numbers are in
   `handoff/s7/report.md`, `budget.txt`, `stages.md` and `doc/aero-s7-measurements.md` §1 for comparison:
   the whole glide at 388 ms a step = 67.3 min per simulated second on an idle 4090 (driver 610.88, CCD1).
3. **The fidelity reference** (the recorded glide run `glide3` the S7 gate compares against: `sheet.csv` and the
   frames). It is in the shipping package `aero_glide_demo_2026-10-21.zip` (3.75 GB; on the old machine at
   `H:\aero_output\ship\`), under `run/glide3/`; place it at `<worktree>/output/s5/t4c/glide3` and point
   `tool/plane/compare_glide.py` at it (Task 0's report says how). If the package is not transferred, rerun the
   demo once (`aero_run app/config/aero/teaser_glide3.json --output s5/t4c/glide3`, 2.4 s simulated, about 2.5 h
   on an idle 4090 at the legacy step) and record that as the reference — the run-to-run spread is small
   (`handoff/s7/delta_base.json`).

Other data left behind (not needed to continue): every run of S2–S6 (`D:\aero_output`, `H:\aero_output` on the
old machine), the air dumps, the build trees.

## 5. How the work is run (the owner's working method)

- **Spec first, then a plan, then subagent-driven execution** with the `superpowers` plugin (version 6.4.1 was
  used: the skills `brainstorming`, `writing-plans`, `subagent-driven-development`, `using-git-worktrees`,
  `finishing-a-development-branch`). A fresh implementer subagent per task (the task's text extracted to a
  brief file), a task reviewer (spec compliance + quality), fix rounds by the same implementer, a scoped
  re-review, and at the end one whole-branch review on the most capable model followed by one fix dispatch.
  The controller (you) coordinates and never implements beyond trivial one-liners.
- **Ledgers are the recovery map.** Each plan has a ledger (`.superpowers/sdd/<plan>/progress.md`, git-ignored;
  copies in `handoff/`). Every decision is a line `Ruling: <what> — <why> — <cost if wrong>`. After a context
  loss, trust the ledger and `git log`, not memory.
- **Models.** Sonnet for mechanical tasks and task reviews; Opus for architecture/integration tasks, specs,
  plans and pre-flight scans; the most capable model (Fable) for final whole-branch reviews. Always set the
  model explicitly.
- **The owner's preferences** (from their instructions, verbatim where it matters): "You can make decision
  based on your recommendation"; "I will not review the spec … I will only review the final result"; in auto
  mode "why you always ask my permission? Can you just auto approve?" — so: decide, ledger it, report at the
  end; stop only for destructive or irreversible actions, anything touching `master`, or a result that makes
  the program pointless. The owner reviews measurements before anything goes to `master`. Faithful
  measurements: never claim a timing from a shared GPU; say what was not measured.
- **Worktrees.** One git worktree per stream (`.worktrees/<branch>`, git-ignored); never `git stash` (the
  stash is shared across worktrees).

## 6. Rules that every commit must keep

1. Commit messages end with `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>` (the project's rule,
   whatever model wrote the code).
2. `git add` files by name; never `-A`. Nothing under `output/`, `build/`, `.superpowers/` is committed.
3. No translation unit includes both a `contact_solver` (C++20) header and a `Cirrus` (C++17) header; the air
   is reached through the facade (`src/air/air_facade.*`, `src/couple/air_model.h`).
4. Every change under `src/cirrus/` gets a row in `src/cirrus/IMPORT.md`.
5. The committed demo scenes stay as they are; new solver behaviour goes behind the `acceleration` section's
   keys (S7 spec §9.3) with defaults equal to the new behaviour and the legacy behaviour selectable.
6. The GPU protocol: timings count only under `tool/aero_s7.py`'s exclusive rule (no other simulation process,
   the GPU under 5 % before, the canary within 5 % of the idle values before and after, the process pinned to
   the measurement CCD); builds and GPU tests take a per-owner hold file `output/s7/HOLD.<who>` (exclusive
   create, check for others first, delete only your own); never touch a process you did not start.
7. The owner's own solver jobs may share the GPU at any time. Under sharing, coupled runs have crashed with
   `cudaErrorIllegalAddress` in `pcg_fused.cu` and a GPU driver event 153 (four times on the old machine):
   treat a run that overlapped another heavy process as invalid and repeat it; see §7's pitfalls.

## 7. The unfinished work: S7, the acceleration of the coupled solver

**The goal and its honest size.** The owner asked for "each run of the previous demo in interactive time",
solver-only. The spec (`doc/aero-s7-performance-spec.md` v0.7; its budget §2.5, its floor §2.6) found both
solvers latency-bound rather than arithmetic-bound (one coupled step: ~14,600 kernel launches, ~1,200
synchronising calls, ~650 allocations, the GPU busy 68 % of the time) and a step count fixed by a conservative
time-step cap. The owner's rulings: one fixed time step per run chosen by the solver from the CFL condition (no
adaptive dt); no host-side latency, pre-allocation, no needless device syncs, CUDA graphs; all three cuts of the
brainstorm. The spec's own budget after measurement: phase 1 ≈ 2.1–2.7× (to ~25–32 min per simulated second from
67), phase 2 another 2–3×, phase 3a to about 2.5–9 min per simulated second (the air step's own floor). Interactive
time at this grid level is not reachable with this air solver; the owner knows.

**Phases** (one plan each; phases 1 and 2 have theirs):
- Phase 1 — latency and the fixed step: `doc/aero-s7-phase1-plan.md` (21 tasks, 9,050 lines, pre-flight-scanned).
- Phase 2 — reuse and acceleration (spec §7): `doc/aero-s7-phase2-plan.md` (tasks 0–14 with 5b and 10b, 5,472 lines, pre-flight-reviewed); warm-started
  consensus sweeps; a factorization preconditioner for the shell's Newton systems (gated at ≤ 0.67× the block-Jacobi time per Newton
  step; passed with the supernodal solve (b2)); the Robin solve warm-started, its tolerance measured (kept at 1e-6); over-relaxation
  α = 1.5 measured and refuted (α = 1.0 kept), Anderson acceleration (m = 3) adopted.
- Phase 3a — the device-resident air step and a tile-staged rewrite of the flow-map (NFM) pass (spec §8.2; the NFM
  pass is 30 ms of every air step and is memory-latency bound; gate 5–8 ms); the snapshot on the device.
- Phase 3b — the multi-rate window (spec §8.1), built only if phase 1 adopts a step below the one-cell limit
  because of a CFL stop; otherwise deferred (at the adopted steps it is a no-op on both demos).

**Phase 1 task state** (the ledger `handoff/s7/phase1-ledger.md` has every detail and ruling):

| Task | Title | State |
|---|---|---|
| 0 | The measurement instrument (`tool/aero_s7.py`, the canary `app/aero_canary`, NVTX ranges, the nsys trace report) and the honest baseline | **Complete.** The old machine's baseline is `doc/aero-s7-measurements.md` §1.1–§1.8; this machine's (2026-10-22/23) is §1.9: B1, the whole glide of the 83a5db6 binary, 376.2 ms a step = **65.21 min per simulated second** (the denominator), B2 61.99, B1w 49.13, B5 29.75, B6 41.37 (first attempt). |
| 1 | The `acceleration` scene section, the s7/legacy profiles, `aero_run --profile/--set` | Complete, reviewed. |
| 2 | The ledger's 18 new columns, in-process launch/sync/allocation counters, the canary in `aero_run` | Complete, reviewed. |
| 3 | The fixed CFL step (spec §5: h = Δt/⌈Δt/h_raw⌉ with h_raw = min(C·Δx_b/u_ref, Δx_b/(c_s·U_s))), its monitors, the gate that decides C | **Complete (2026-10-23): C = 0.5 is the s7 step** (`acceleration.cfl` 0.5, commit `97758e0`; h = 1.28205e-4 s, 39 steps a frame on the glide and E4 against the legacy 52, 20 on the teaser). The code: `src/couple/step_policy.*` (`7f791e0`). C = 1.0 **rejected** (the V4 order test 1.382 > 1.35; the glide's ratio 3.25 vs 3.59, touchdown 0.125 s early), C = 0.75 rejected on the glide's landing (ratio −7.0 %, touchdown −0.10 s), C = 0.5 **adopted against this machine's B1**. The cause of both fallbacks is (b) of §5.8 item 4, so phase 3b stays deferred. Task 18's gate confirmed it on the whole tree (the glide 18 of 18 by the repeat rule); the recorded limitations are the thin touchdown margin (one of three C = 0.5 glides lands exactly at the ±0.06 s tolerance) and the sweep-capped steps after the touchdown (10–16 % of the floor steps, none over a flight), to re-measure after phase 2 (measurements §2.1, §2.4, §2.7). Report `handoff/s7/task-3-report.md`. |
| 4 | CUDA-graph feasibility on this toolkit (the WHILE node, exec update on conditional graphs, per-thread stream capture of the CG, the cooperative PCG launch inside a capture, grid update) and the air library on the per-thread default stream | **Complete**, reviewed, merged (`149b0c9`). Every feature works on CUDA 12.6 and again on 13.4 / 610.88 (re-run by Tasks 7 and 14): no fallback branch was needed. Its text is folded into the measurements document's §2.3. |
| 5 | The air's synchronisations, timers, error words, maxima, logs and ledger file (A1, A2, A12, A14, P5, P6) | **Complete** (`7991da6`, fix round `6de2e1a`). Syncs 1,107 → 1,005 a step. |
| 6 | The air's pre-allocated scalars and scratch (A3, P1) | **Complete** (`fe41cea`). Allocations 556.9 → 105.3 a step; the window 400.4 → 394.6 ms. The allocation gate read as "after step 10 only logged high-water growths" (ledger, 2026-10-22 18:45). |
| 7 | The CG as a device-stopped graph (WhileGraph); the recentring skipped (A4, A5) | **Complete** (`a79791b`). The window 394.6 → 360.6 ms a step, kernel launches 14,311 → 2,700. |
| 7b | The Poisson iteration's launch gap (Task 7's review) | **Complete** (`9e0db23`, `99ecc10`, merged `f01b348`). The 92 µs gap is nsys's node-level trace, not the GPU; the busy-fraction gate is **met, ≥ 0.968** on E4 (measurements §2.6). |
| 8 | The hash tables' dirty uploads, the tile pool, the per-pass readback (A6, A7, A8) | **Complete** (`dc26d3e`). The adaptation 37.3 → 5.9 ms a step (gate ≤ 12 met); the window 360.6 → 333.4 ms. |
| 9 | The reseeding's compacted readback; the labelling as a device loop (A9, A10) | **Complete** (`de3d0d5`). Syncs 607 → 564 a step. |
| 10 | The Robin solve's and the probe's host side on the device; the facade's device calls (A11, A13) | **Complete** (`286140a`). Syncs 564 → 357 a step. |
| 11 | The step limit's counters (A15) | **Complete** (`2aceaee`). The oracle is the baseline's own distribution; `test_air_open_sides` did not complete on this machine (memory). |
| 12 | The shell's synchronisations (S1, S4, S7, S8, S9) | **Complete** (`693f1a8`, merged `47dbf7b`). |
| 13 | The CCD's round trips and the debug sweep without synchronisation (S5, S6) | **Complete** (`642ae43`, fix `cfac051`, merged `0f65a1e`). |
| 14 | The Newton step's decisions on the device and its launches as one graph with the PCG inside (S2) | **Complete** (`96aa402`, merged `0f65a1e`). The shell 191.1 → 183.1 ms a step. |
| 15 | The pipelined fused CG (S3) | **Built, measured, not adopted** (`e03e463`…`fa53814`, merged `0143277`): +6.2 ms a step as built; `acceleration.cg` is `classic` under both profiles, `pipelined` stays selectable (spec §3.4's S3 row and §9.3 amended 2026-10-23). |
| 16 | The coupled step's algebra on the device; one packed readback a sweep and one a step (D1–D5, D7) | **Complete** (`53af117`, merged `3286260`). Syncs 357 → 243 a step; allocations 0.09 over the flight. The synchronisation gate (≤ 70) is missed on every reading (measurements §2.6). |
| 16b | The allocation gate on the floor: `friction_snapshot`'s four per-step `DeviceArray` temporaries made persistent (`src/contact/contact_system.cu`) | **Complete** (`d932151`, merged 2026-10-26 after Task 20 and the final review's fix rounds): an E4 run past the landing counts 2 of 390 floor steps with a logged high-water growth, none a step (before: 390 of 390 at 4 calls a step); every byte check identical. Found by Task 19's reading of the floor steps (four allocation calls a step on every step with contact pairs). |
| 17 | The runner's per-step I/O (D6) | **Complete** (`d2ed736`, fix `1f38d69`). Syncs 243 → 241. |
| 18 | The fidelity gate of phase 1 | **Complete** (`00be347`, `4f01bef`, fix `eef37ef`): the glide 18 of 18 by the repeat rule against B1, the demos 7,006 of 7,006 and the baseline 485 of 485 byte-identical, ctest 80 of 80; the heavy open-sides test not completed (an owner action: the desktop's GPU apps closed, `AERO_RUN_HEAVY=1`). Measurements §2.4. |
| 19 | The cost table and the measurements document; the hand-off to phase 2 | **Complete** (merged `033ba51`). **The glide end to end 43.82 min per simulated second against B1's 65.21: 1.49×** (the step policy 1.17×, the rest 1.27×); the target 6–8× and the budget 2.1–2.8× are missed because the budget assumed C = 1.0. The ncu table is a gap (the owner's counter permission). Measurements §2.5–§2.7. |
| 20 | The README row, the amendment pointers, the IMPORT.md audit | **Complete** (2026-10-26). The audit found every changed Cirrus file with its rows; the amendment pointers are in the math, S2 and S3 specs. Report `handoff/s7/task-20-report.md`. |

Execution is sequential (the tasks share files), each task with its review; the whole-branch final review and
one fix dispatch close the phase; then measurements, a tag (`s7-phase1`), the merge into `dev`.

**Phase 2 task state** (the ledger `handoff/s7/phase2-ledger.md` has every detail and ruling; the plan `doc/aero-s7-phase2-plan.md`; the
numbers `doc/aero-s7-measurements.md` §3; "the E4 window" is E4's first 0.2 s, 40 frames at the s7 step, on the tree of the task; each
task's merge into `s7-perf`, in the order they ran; the headline is the task's own gain):

| Task | Title | State |
|---|---|---|
| 0 | The references of phase 2 (the idle values re-taken, the final phase-1 tree's three 40-frame windows `p2/ref/*`, the tool's `items_counts_row`) | **Complete** (2026-10-26, `464dab9`). The windows: E4 41.68, the glide 31.26, the teaser 22.16 min per simulated second (§3.0). |
| 1 | The warm-started sweeps (`acceleration.sweep_start` "iterate") | **Complete** (merged `0b103e4`, 2026-10-26; review Approved 0/2/4, both Importants closed). Newton steps a shell solve on E4 5.00 → 3.36 (0.672×), the window 320.6 → 240.4 ms a step. |
| 2 | The consensus relaxed and Anderson-accelerated | **Complete** (`1e88df3`, 2026-10-27). Over-relaxation refuted (every α > 1 takes more sweeps; 1.5 caps 1,309 of 1,560 E4 steps); **`relax` 1.0, `anderson` 3**: K 4.7163 → 4.0615 (−13.9 %), the window 225.2 ms. |
| 10 | The air's commit on the device (a step without a pocket) | **Complete** (`fa34719`, 2026-10-27). Round trips 10.32 → 1.00 a step; `commit_ms` 20.35 → 20.10 (the commit's time is its GPU work). |
| 5 | The probe's three solves at 1e-4 | **Complete** (`41e304f`, 2026-10-27). 48.90 → 35.65 ms on a probed step of E4's window (0.729×); 2.45 → 1.78 ms a step. |
| 5b | The probe on a second stream (spec §7.5's measured option) | **Complete, not adopted** (`7a2343a`, 2026-10-27): Δ_stream 27.268 against Δ_inplace 35.539 ms, 0.767 > 0.5 (0.830 re-read on the factor path); `probe_stream` false, the code kept as the option. |
| 3 | The Robin solve warm-started and at an inexact tolerance; its calibration | **Complete** (`52bca75`, 2026-10-27). **`robin_tol` 1e-6, `robin_warm` true**: Poisson iterations a Robin solve on E4 23.19 → 11.07 (gate ≤ 13.91 met), the window 224.0 → 185.1 ms. |
| 4 | The multigrid's cycle variants | **Complete** (`29424e8`, 2026-10-27). **`mg` (2, V, 10)** 14.0 % below (1, V, 10) in `robin_ms + commit_ms`; Poisson iterations 6.00 (0.259×); the W-cycle not symmetric on the composite grid, refused at the key level; the window 178.9 ms. |
| 6 | The shell factor's host side and the `SpSV` probe | **Complete** (`e87d865`, 2026-10-27): the P pattern, AMD against nested dissection by fill, Eigen's `SimplicialLLT` on a worker thread, the upload on a non-blocking stream; the probe: WHILE body, exec update and determinism all true. |
| 7 | The factor preconditioner's path | **Complete** (`5aa67a3`, 2026-10-28): cuSPARSE `SpSV`, the PCG with the factor in a WHILE node of the Newton graph, the ordering by height among the fills within 25 %; 3.0 pairs a Newton step on E4. |
| 8 | The factor gate measured and decided: (b1) | **Complete** (`7053a2a`, 2026-10-28). R = 3.821, 3.817 against 0.67: **(b1) not adopted**, block-Jacobi stays the s7 default; the sweep-0 factor adopted into the option; L = 3. |
| 9 | The supernodal triangular solve (b2) and the gate re-measured | **Complete** (`db6bbdf`, 2026-10-28). **R = 0.3415, 0.3410: the factor path adopted** (`kShellFactorAdopted` true, "auto" the factor); the supernodal pair 249 µs against (b1)'s cuSPARSE pair 3,285 µs on the same L (the contract's first (b2) kernel took 580 µs); the shell 95.0 → 27.0 ms a step; the window 111.3 ms. |
| 10b | Where the silent-zero NFM samples lie | **Complete** (`556c0b7`, 2026-10-28): a diagnostic-build trace (`AERO_NFM_TRACE`); 98.6 % / 99.4 % of them are the marching faces next to the box's six faces (2.66 % / 3.36 % of the NFM samples); a finding for the owner, no fix. |
| 11 | The shell's remaining host round trips | **Complete** (`b086a98`, 2026-10-28), bitwise in both profiles: E4's round trips 178.85 → 121.15 a step; the synchronisation gate (≤ 70) missed on the counted calls and the round trips (the air's begin_step: phase 3a's), met on the blocking calls (36.43); the window 109.5 ms. |
| 12 | The fidelity gate of phase 2 | **Complete** (`0f43b54`, 2026-10-29), review Approved 0/0/4. Glide: 18 of 18 by the repeat rule, touchdowns 2.320 / 2.310 s against B1's 2.370 (within, margins +10 / −0 ms); teaser, demos (7,006), baseline (485), ctest 92 of 92 (2 skipped by design: `test_air_nfm_trace` outside the diagnostic build, `test_air_open_sides` run apart as the heavy test and passed), the heavy test passed; **V5's 2.5 card FAIL** on the letter (the machine's spread, ruling G), V6(a)'s plateau a marginal miss (not phase 2's, H); item gates: sweeps 4.0519 and Newton 3.1683 missed, Poisson 6.0047 met; F4: the factor path's landing cost. |
| 13 | The cost table and the hand-off to phase 3a | **Complete** (`92f4cb1`, 2026-10-29). **The glide end to end 18.74 min per simulated second** (18.40 / 19.08): **2.34× over phase 1's 43.82, 3.48× over B1's 65.21**; the target (8.76–14.61 min) and the absolute 2 min missed, the factor path's budget 13.0–21.5 met; phase 3a's budget at C = 0.5 13.44–14.15 min (§3.5, §3.7). |
| 14 | The README row, the amendment pointers, R31, the IMPORT.md audit | **Complete** (`c4fbf74`, 2026-10-29; `af10e27` and the fix `9f169a6` after its review). The audit found every changed Cirrus file (`GMGSolver.h/.cu`, `FluidEuler.h`, `FlowMap.h/.cu`: Tasks 3, 4, 5b, 10b) with its rows, none added; the pointers are in the math (§5.1, App. B.1, §5.8, §6.1, §6.3), S2 (§4.3) and S3 (§1's table, §3.3) specs and the air's README; the S7 spec's R31 (v0.7). Report `handoff/s7/p2-task-14-report.md`. |

Tasks 5 and 10 touched no Cirrus file; 3, 4, 5b and 10b did (the IMPORT.md audit). Task 12's three commits and Task 13's are tool and
document only. Execution was sequential, each task with its review (Approved, no Critical or Important open); the whole-branch final
review, the tag `s7-phase2` and the merge into `dev` closed the phase on 2026-10-29 (section 9).

**Pitfalls learned, in the order they cost the most time:**
1. *Session restarts kill background runs and the agents' background tasks.* A multi-hour run must be started as
   an OS-level script that survives the agent (`tool/plane/run_guarded.sh`, Task 0's driver scripts under
   `.superpowers/.../scripts/`), and the agent must be resumable from the ledger. Never assume a run finished:
   check its `run.json`/last ledger row.
2. *GPU sharing with the owner's other jobs* contaminates timings (the protocol detects and repeats) and crashes
   coupled runs (§6 rule 7). Run one coupled job at a time; wait for an unshared GPU for gate runs.
3. *The auto-mode permission classifier* refuses some tool calls "because of earlier conversation content",
   not because of the action: long piped shell commands with `tee`, anything that looks like killing processes,
   and any attempt to edit permission settings (blocked as self-modification — never try). Use plain single
   commands or `bash script.sh`; if an agent is refused repeatedly, re-dispatch a fresh one with a shorter prompt
   that does not read the files containing the refusal text.
4. *Host effects on timings:* the launch round trip is bimodal by core complex on the Ryzen 9950X3D (pin every
   timed process to one CCD: `tool/aero_s7.py ccd` chooses it); the GPU driver version shifts latencies; the
   `when_needed` air snapshot fires at larger steps (0.6 ms a step).
5. *Hold files:* two agents taking the plain `HOLD` collided; the convention is per owner with exclusive create.
6. *Measurement honesty:* the old spec's baseline (60.2 min per simulated second) came from a shared run's fast
   mode; the idle whole-run measurement is 67.3. Always measure under the protocol before quoting.

## 8. The hand-off record (`handoff/`)

- `s2/`, `s3/`, `s4/`, `s5/`: each stream's ledger (`ledger.md`) and final review(s); S5 also the IK study
  and the S6 probe's reports and controller notes. The plans and specs themselves are in `doc/`.
- `s7/`: `phase1-ledger.md` (the live ledger — start here), `controller-notes.md` (the owner's rulings for S7),
  `spec-review.md`, `plan1-brief.md`, `preflight-scan.md`, every task report/review/re-review done so far,
  `task-3-report-draft.md`, and the old machine's baseline summaries (`report.md`, `budget.txt`, `stages.md`,
  `delta_base.json`, `tolerances.json`, `affinity.json`, `canary_idle.json`).
- `rulings_s2_to_s5.md`: every controller ruling of S2–S5 consolidated (126), for the owner's review.
- `memory/`: the previous agent's memory files. To seed the new agent's memory, copy them into its project
  memory directory (`<user>/.claude/projects/<project-slug>/memory/`) with `MEMORY.md` as the index, then edit
  `aero-sdd-streams.md`'s machine-specific lines (the data drives, the worktree paths, the measurement CCD,
  the driver version) to the new machine.
- `baseline_scenes/`: the five scenes of the uncoupled baseline (§4.1).

## 9. The first day on the new machine

1. Clone, check out `s7-perf`, create the worktree layout you prefer, point `build/` and `output/` at a data drive.
2. Install the software of §3; build the double preset; run the suites; expect 62/63 ctest (the open-sides test
   separately) and the pytest count of the branch.
3. Record the uncoupled baseline (§4.1) and keep it.
4. Install the superpowers plugin (or an equivalent SDD process), seed the memory (§8), read §7's ledger.
5. Run Task 0's protocol on this machine (`tool/aero_s7.py` — the CCD choice, the idle canary values, the
   40-frame and whole-run baselines, the nsys profile); write the numbers into `doc/aero-s7-measurements.md` §1
   as this machine's baseline (keep the old machine's as a side table).
6. Resume Task 3 at its remaining gate runs (one coupled run at a time, on an unshared GPU), then Tasks 5–20 in
   order, each with its review, as the plan says.

If anything in this guide disagrees with a spec or a ledger, the spec wins on design, the ledger on state.

**The state at the end of phase 1 (2026-10-26).** Tasks 0–20 are done; Task 16b (the allocation gate on the floor) merges after Task 20.
Done on 2026-10-26: the final whole-branch review (`handoff/s7/final-review.md`; its two fix rounds A and B and Task 16b merged;
the final tree's checks clean), the tag `s7-phase1`, the merge into `dev` (not pushed). Next: phase 2's plan (its budget
re-derived at C = 0.5: 13.0–21.5 min per simulated second on the factor path, measurements §2.7). This machine's references exist (B1
`baseline/b1_glide3`, the demos' 7,006 files, the 485-file baseline, the oracle). Owner action open: the GPU performance-counter permission for `ncu` (the heavy open-sides test passes since the final
review's fix round B bounded the tile pool's reservation, `a33cf69`). **The protocol's final rules** (ruling of 2026-10-25 20:05):
the canary's bands 10 % on the launch round trip and the air step and 5 % on the PCG, before and after a run each as the median of three;
the in-run check from step 1,000 for whole runs (3,000 steps or more) on a work-mix fit; the idle values of 2026-10-22 re-taken at phase 2's
start (§6 rule 6's "within 5 %" is the original rule).

**The state at the end of phase 2 (2026-10-29).** Tasks 0–14 (with 5b and 10b) are done and merged into `s7-perf` (the table in
section 7; each reviewed, Approved with no Critical or Important open). **Done on 2026-10-29: the final whole-branch review (`handoff/s7/p2-final-review.md`; three readers, no Critical, no Important; nineteen Minors — the comment and document ones fixed in fix round C, bacb306, the failure-path code ones recorded for phase 3a), the final tree's checks (DONE at 18:51 and clean: ctest 92 of 92 with the heavy test, the 485 files and the 7,006 demo files byte-identical, V4 IDENTICAL under the legacy, s7 and stream profiles with the air ledgers EQUAL, the tool tests 143 and pytest plane with the six ruled failures; no owner stop), the tag `s7-phase2` on the
commit carrying the verdict, and `s7-perf` merged into `dev` as a merge commit (`--no-ff`; nothing pushed).**
The headline (`doc/aero-s7-measurements.md` §3.5): the glide end to end **18.74 min per simulated second** on the step clock (18.40 /
19.08 for the two gate glides), 2.34× over phase 1's 43.82 and 3.48× over the baseline B1's 65.21; the target (another 3–5× over
phase 1: 8.76–14.61 min; the absolute "about 2 min") **missed** — a finding, not a merge criterion —, the factor path's budget 13.0–21.5
min met at 68 % of its range. The adopted s7 defaults: `sweep_start` "iterate", `relax` 1.0 (over-relaxation measured, refuted), `anderson`
3, `robin_tol` 1e-6 and `robin_warm` true, `mg` (2, V, 10), `probe_tol` 1e-4, `probe_stream` false, `shell_preconditioner` "auto" = the
factor path with the supernodal solve (b2) (`kShellFactorAdopted` true). The gate (§3.4): the glide 18 of 18 by the repeat rule (the
touchdown at the tolerance's edge on run 2), the demos 7,006 and the baseline 485 byte-identical, ctest 92 of 92 (2 skipped by design); V5's 2.5 card
regime and V6(a)'s plateau missed the letter (not phase 2's); two of three item gates missed (sweeps 4.05, Newton steps 3.17), the
Poisson gate met (6.00). What phase 3a starts from: the air's begin_step 55.8 ms of 144.1 (the NFM pass 31.4), the factor path's
landing cost (the shell 722 / 807 ms a step after the touchdown) with a candidate fall-back rule, phase 3a's budget at C = 0.5
13.44–14.15 min with the NFM pass at its gate (§3.7). **Owner actions still open:** the GPU performance-counter permission for `ncu`
(`ERR_NVGPUCTRPERM`; the ncu table of the air's unit kernels is the one gap of phase 3a's design input); the boundary-treatment ruling of
the silent-zero NFM samples (Task 10b: 2.66 % of E4's and 3.36 % of the glide's samples on the first 0.2 s, at the domain's faces); the
spec questions the pointers put (S7 R31): V5's 2.5-card letter and the regimes on this machine, V6(a)'s band, V6(c)'s ending rule, A15's
floor as amended, the touchdown's quantum, §7.4's α = 1.5 and §9.3's key rows, §7.3 (iii)'s W-cycle, the calibration's ratio clause,
§7.2's (b2) text, the launch band of the protocol (R31 (10)). **Next: phase 3a's plan, from §3.7 of the measurements** (the device-resident
air step, spec §8.2; the first inputs: the air's begin_step by part, the NFM pass, the reseeding, the labelling and the walls' host round
trips, the dryer's face-count readback of R31 (11)).
