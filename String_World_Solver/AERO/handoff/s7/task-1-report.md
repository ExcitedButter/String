# S7 phase 1 Task 1 — report (implementer)

**Status:** DONE_WITH_CONCERNS. The code, the tests and the 485-file check are all as the brief asks. The concerns cover the HOLD
window, a possible overlap with one canary repeat, and three design points for the controller to rule on. None of them needs a code
change in this task.

**Commit:** `eef7cb4` on `s7-perf`, on top of `1cd716d`. The controller's tool commits (b18d643, 1cd716d etc.) landed while the task
was running; none of them touches a file of this task. 13 files, +463 / −15, exactly the brief's `git add` list. Trailer
`Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>`. Nothing under `output/`, `build/` or `.superpowers/` is committed. The
controller also changed `tool/aero_s7.py` in the working tree during the task; I did not touch or stage it.

## What was built

- `src/scene/scene_desc.h/.cpp`:
  - `AccelerationDesc` (after `CouplingDesc`) and `SceneDesc::acceleration`.
  - `parse_acceleration`: the brief's code verbatim. It reads the five keys and calls `Reader::finish` before the range checks, so a
    phase-2 key is an unknown key.
  - `apply_overrides` (P-R15) and the `load_scene_desc(path, overrides)` overload (the brief's body).
  - `scene_desc_to_json` writes the section as given, and only when it is present. Every uncoupled scene's `resolved_config.json`
    is therefore unchanged.
- `src/scene/acceleration.h/.cpp` (cs_host, C++20, no Cirrus header): the brief's code verbatim.
  - `Profile`, `StepPolicyKind` (codes 0/1/2) and `AccelerationSettings`.
  - `profile_from_name`, `profile_name`, `step_policy_name`, `resolve_acceleration`, `acceleration_to_json` and `acceleration_banner`.
  - The header documents §9.3's defaults table for phase 1.
- `src/couple/coupled_run.h/.cu`:
  - `CoupledRunOptions::profile` (default `S7`) and `CoupledRunOptions::overrides`.
  - `parse_run_args` takes `--profile s7|legacy`, appended as `acceleration.profile=P`, and `--set k=v`, in order. Bad values get the
    brief's two error messages.
  - `run_coupled` resolves the settings after the frames and output overrides. It writes `rc["acceleration"] =
    acceleration_to_json(acc)` into `resolved_config.json`, builds `AeroSimulator(desc, air, acc)` and logs the banner after the scene
    summary.
- `src/couple/aero_simulator.h/.cu`:
  - The three-argument constructor, `acceleration()`, and `Impl::acc`, which is set first.
  - The two-argument constructor delegates with `resolve_acceleration(desc, Profile::Legacy)`.
  - The step itself is unchanged; Task 3 reads `acc`.
- `app/aero_run/main.cpp`: `load_scene_desc(argv[1], coupled.overrides)`, plus the usage lines and the header comment.
- `app/cs_run/main.cpp`: `CoupledRunOptions c; c.profile = Legacy;` for a coupled scene (§3.6).
- `test/CMakeLists.txt`: the test pattern is now `^test_couple_|^test_aero_` (P-R16), and both comments are updated.
- Tests: `test/test_aero_run_options.cpp` (the brief's text verbatim) and the new `test_scene_config.cpp` block (verbatim, before the
  final `if (g_failures)`).

## Commands and outputs

All builds and tests ran with `TEMP`/`TMP` = `output/s7/tmp` (the data drive). My helper files are under `output/s7/tmp/t1/`.

1. **Red (Step 1).** `cmake --build --preset win-release-double --target test_scene_config test_aero_run_options -- -m:8` exited 1:
   - `test_scene_config.cpp(465,9): error C2039: 'acceleration': is not a member of 'cs::SceneDesc'`
   - the new target alone: `test_aero_run_options.cpp(7,10): error C1083: Cannot open include file: 'scene/acceleration.h'`

   Both failures were expected.
2. **Green.**
   - `--target test_scene_config test_aero_run_options aero_run cs_run` exited 0 (1 min 23 s).
   - The whole tree, `cmake --build --preset win-release-double -- -m:8`, exited 0 (1 min 31 s). This rebuilt every `test_couple_*`
     binary against the new `aero_couple`.
   - No new warnings, only the existing ones: fmt/cuda-api-wrappers, contact_system.cu:47, fem.cu:80/84 and
     test_scene_config.cpp:76's C4477.
3. **ctest.** `ctest --test-dir build/win-release-double -C Release -R "test_scene_config|test_aero_run_options|test_couple"
   --output-on-failure -j 1` gave **8/8 passed** in 14.9 s: test_aero_run_options 0.32 s, test_couple_facade_smoke 6.77 s, _operators,
   _oracles, _redo 4.30 s, _scalar, _sweeps 2.79 s, test_scene_config 0.09 s.
   - `test_scene_config`, run directly, printed `test_scene_config: OK` and its seven refusal lines:
     - `acceleration.profile: invalid value 'fast' (expected one of: 's7' 'legacy')`
     - `acceleration.step_policy: invalid value 'adaptive' ...`
     - `acceleration.cfl: must be in (0, 1]` (twice)
     - `acceleration.overshoot: must be finite and > 0`
     - `acceleration.substeps: must be 1 (the multi-rate window, phase 3b of S7, is not built)`
     - `acceleration.relax: unknown key 'relax'`
   - `test_aero_run_options`, run directly, printed `test_aero_run_options: OK`. Its 0-frame run logged:
     `acceleration: profile s7, step_policy cfl, cfl 0.75, overshoot 1.25, substeps 1; superseded: coupling.h0, air.driver.cfl (as the
     step's CFL number); --set acceleration.cfl=0.75`
   - and wrote this block: `{"cfl": 0.75, "overrides": [["acceleration.cfl", "0.75"]], "overshoot": 1.25, "profile": "s7",
     "step_policy": "cfl", "substeps": 1, "superseded": [...]}`.
4. **aero_run's refusals, by hand.** These exit before any CUDA call.
   - `--profile fast`: exit 2, `--profile: expected s7 or legacy, got fast`
   - `--set nokey`: exit 2
   - `--set acceleration.typo=1`: exit 1, `fatal: acceleration.typo: unknown key 'typo'`
   - `--set coupling.h0=abc`: exit 1, `fatal: coupling.h0: expected a number`
   - `--set acceleration.step_policy=adaptive`: exit 1, with the enum message
   - no argument: the usage, with the new options
5. **The uncoupled baseline (Step 6): 485 of 485 identical against both references.**
   - `uv run --frozen --project tool/plane python -B tool/aero_s7.py uncoupled --tag p1/t1`, against the default reference
     `output/s7/baseline/uncoupled` (Task 0's B4), gave `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing;
     stats.csv: 0 cells differ`. Every scene exited 0.
   - The same run against the S3 baseline's own files (`E:\Github\aero_solver\.worktrees\s3-shell\output\output\s3\baseline`) gave
     the same `TOTAL` line. That directory keeps `card_shuffle_20` at its top and the four other scenes under `supp/`, which the
     tool's `--ref` layout does not fit. I compared it with `aero_s7.compare_run_dirs`, called from `output/s7/tmp/t1/cmp_s3.py`.
6. **The committed configs.** `git status` shows no changed file under `app/config`.

## Deviations from the brief

- **`apply_overrides` (scene_desc.cpp)** has three small hardenings of the brief's code, each documented in the header comment. The
  tests' cases are unaffected.
  - (a) The value's `json::parse` catches `json::exception`, not only `parse_error`. A number like `1e400` throws `out_of_range`;
    it now becomes a string, and the parser says "expected a number" instead of letting an nlohmann exception escape.
  - (b) The key `air.scene` set to a string is taken as a new path and inlines nothing. With the brief's code,
    `--set air.scene=other.json` on a `{"scene": path}` air would first inline the old file, then fail with "the form
    {"scene": path} takes no other key".
  - (c) A parse error in the inlined air file is reported as `air.scene: <file>: <what>`, the way `parse_air` reports it. A scene
    root that is not an object is refused, with the `--set` key named.
- **The build in Step 5.** The brief builds four targets and then runs `test_couple_*`. I built the whole tree so those binaries
  were current.
- **The `load_scene_desc` overload** stays as the brief gives it, a full copy of the one-argument loader. I tried making the
  one-argument form delegate to it, then reverted that change without building it. Rebuilding would have meant another HOLD window
  while the timed queue was measuring its canary. The committed code is the code that was built and tested.

## Concerns

1. **The HOLD window was long: 20:28:02 to 21:29:01 (61 min).**
   - The ctest batch itself ran from 20:28:09 to 20:28:24. Its completion notice reached me about an hour later, and the uncoupled
     check and the direct test runs only followed it.
   - The timed queue (driver5, started 20:30:00) logged `canary --write-idle: held` throughout, so it was delayed by that hour. Time
     under HOLD does not count toward its 12 h.
   - My four builds (about 20:19 to 20:28) ran without HOLD, because the controller's note that builds also need it came later. No
     driver was running then: driver4 had stopped at 20:15:59 ("no idle values: stopping") and driver5 started at 20:30:00. No
     measurement overlapped those builds.
2. **A possible overlap with canary repeat 1 of driver5's `canary --write-idle`.**
   - I released HOLD at 21:29:01 and ran the six aero_run refusal checks of item 4 at 21:29:30. They do no GPU work and take about
     50 ms each.
   - The queue's repeat 1 ran in the minute after 21:29:01.
   - Its values (launch 9.3 µs, PCG 21.68 µs/iter, air 57.98 ms) are in line with repeats 2–5 (9.1–9.2 µs, 21.95–21.98 µs/iter,
     56.3–60.5 ms). I see no visible effect, but the controller may want to know.
3. **Three design points for the controller to rule on.** These are design questions, not code of this task.
   - **The runner's `resolved_config.json` no longer parses as a scene with the strict parser.** Before this task the file
     round-tripped.
     - Cause: its `acceleration` block carries `superseded` and `overrides`, which `parse_acceleration` refuses as unknown keys.
     - The brief's format and its test (f) (`r["acceleration"]["overrides"][0][0]`) fix those names.
     - If re-running a resolved config matters, two options: write the two keys as comment keys (`_superseded`, `_overrides`, which
       every Reader skips), or have the parser accept and ignore them.
   - **The superseded keys are listed only under `step_policy cfl`**, as the brief's code does. Under `"h0"` the fixed step
     (h = Δt/⌈Δt/h0⌉, §5.6) also stops using `air.driver.cfl` as the step's CFL number. Task 3 may want to name it there.
   - **Until Task 3, the banner and the driver disagree.**
     - aero_run's default banner and `resolved_config.json` say `step_policy cfl`, while the driver still takes S3's legacy step.
       This task adds only the keys and the plumbing, as instructed.
     - `aero_run --check` builds its simulator with the two-argument constructor, so it resolves the legacy profile. Task 3 may want
       it to use the runner's profile when it computes the first h.

## Fix round 1 (review `task-1-review.md`: spec ✅, quality Needs fixes; 0 Critical, 1 Important, 5 Minor)

**Commit:** `9109e18` on top of `eef7cb4`. 5 files, +51 / −21: `src/scene/acceleration.cpp`, `src/scene/acceleration.h`,
`src/scene/scene_desc.cpp`, `src/couple/coupled_run.h`, `test/test_aero_run_options.cpp`, all staged by name. Trailer
`Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>`. `tool/aero_s7.py`'s working-tree change (the controller's) is still
unstaged.

**The findings, one by one.**
- **I-1 (fixed): `resolved_config.json` re-parses as a scene again.**
  - `acceleration_to_json` now writes its two bookkeeping keys as `_superseded` and `_overrides`. Every `Reader` skips keys that
    start with `_` as comments.
  - `acceleration.h` and `coupled_run.h` document the names, and the rule that any later key in the block is either a section key
    as the parser reads it or starts with `_`.
  - Test (f) now reads `r["acceleration"]["_overrides"][0][0]` and checks `_superseded` == `["coupling.h0", "air.driver.cfl"]`.
  - The new re-parse check runs the written file through `cs::load_scene_desc`. It checks three things:
    - the acceleration section comes back as its five values (profile s7, step_policy cfl, cfl 0.75, overshoot 1.25, substeps 1);
    - `resolve_acceleration(again, Legacy)` gives profile S7, Cfl and 0.75, because the profile written into the file wins;
    - `scene_desc_to_json(again)` equals the written file once the two `_` keys are removed.
- **M-1 (fixed): tests for the two hardening cases.**
  - (c) `{"coupling.h0", "1e400"}` is refused with `coupling.h0` and "expected a number".
  - (d) `{"air.scene", <air2.json>}` on the `{"scene": path}` scene gives `d.air->scene_file` equivalent to `air2.json`, and the air
    is that file's content (its `ledger` is false where `air.json`'s is true).
- **M-2 (fixed):** the one-argument `load_scene_desc` now calls `load_scene_desc(json_path, {})`; the 12 duplicated lines are gone.
- **M-3 (fixed):** `superseded` now holds only key names: `"coupling.h0"`, `"air.driver.cfl"`.
  - The banner adds air.driver.cfl's qualifier (`superseded_text`), so it still reads `superseded: coupling.h0, air.driver.cfl (as
    the step's CFL number)`.
  - Test (e)'s check, that every key appears in the banner, still holds.
- **M-4 (left for Task 3, as ruled):** the superseded list under `h0`, and the R5 selectors.
- **M-5 (left for Task 3, as ruled):** `aero_run --check` passing `acc`, and the banner agreeing with the step.

**Commands and outputs.**
- **HOLD:** created at 21:51:11 and deleted at 21:53:11, two minutes. No `aero_run_83a5db6*.exe` was running. A `cs_run.exe` that
  this work did not start (PID 52064, the user's) was running throughout; I did not touch it. It is why the tests took longer than
  in the first round.
- **Build:** `cmake --build --preset win-release-double -- -m:8` exited 0 in 67 s. It compiled acceleration.cpp, scene_desc.cpp,
  aero_simulator.cu, coupled_run.cu, the apps' main.cpp, test_aero_run_options.cpp and the five test_couple_*.cu. No new warning.
- **ctest:** `-R "test_scene_config|test_aero_run_options|test_couple" -j 1` passed **8/8** in 36.6 s.
  - Run directly, both print OK: `test_aero_run_options: OK` and `test_scene_config: OK`.
  - The banner reads `acceleration: profile s7, step_policy cfl, cfl 0.75, overshoot 1.25, substeps 1; superseded: coupling.h0,
    air.driver.cfl (as the step's CFL number); --set acceleration.cfl=0.75`.
- **Uncoupled check:** `aero_s7.py uncoupled --tag p1/t1_fix1` (src/scene changed) gave `TOTAL 485 reference bgeo files: 485
  identical, 0 differ, 0 missing; stats.csv: 0 cells differ`.
