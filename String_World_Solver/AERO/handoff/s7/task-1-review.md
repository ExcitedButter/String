# Task 1 review (eef7cb4 on 1cd716d): the `acceleration` section, the profiles, `--profile` and `--set`

Verdicts: **A. Spec compliance: ✅.** **B. Quality: Needs fixes** (0 Critical, 1 Important, 5 Minor).

## Findings

### Important

**I-1. `resolved_config.json` no longer re-parses as a scene (violates the controller's ruling).**
`src/scene/acceleration.cpp:527-533` (`acceleration_to_json`) writes the keys `superseded` and `overrides`. `parse_acceleration`
(`src/scene/scene_desc.cpp:~850`) calls `r.finish()`, which refuses them as `unknown key`. Only keys starting with `_` are skipped
(`Reader::finish`, `scene_desc.cpp:171-178`).
Nothing else in the written config breaks re-parsing:
- The five other keys (`profile`, `step_policy`, `cfl`, `overshoot`, `substeps`) are all valid and in range.
- The `air` block is inlined JSON.
- The rest is `scene_desc_to_json`'s existing round trip.

Two behavioural notes on a re-run of a resolved config:
- `profile` is written explicitly, so the re-run keeps it. Under `cs_run` that means `s7`, not legacy.
- Any `--set` is already baked into the file, so the recorded `overrides` list is purely informational.

Fix:
- Write the two keys as `_superseded` and `_overrides` in `acceleration_to_json`.
- Update the spec's wording where it names them: the `acceleration.h:605-607` comment and the `coupled_run.h` comment.
- Update test (f): `r["acceleration"]["_overrides"][0][0]`. The brief fixes the name `overrides` there, so this is a deliberate brief change.
- Add a re-parse check to `test_aero_run_options` (f): `cs::parse_scene_desc(r, dir)` on the written file must not throw.

### Minor

**M-1. Missing tests for the two hardening cases.**
`scene_desc.cpp:~885-905` (`json::exception` catch, `new_air_path`). The `1e400` case and `--set air.scene=other.json` on a
`{"scene": path}` air are not in `test_aero_run_options.cpp`.
I verified from the code that they work:
- nlohmann throws `out_of_range` 406 on `1e400`. The catch makes the value a string, and the parser then says "expected a number".
- `air.scene=<string>` skips the inlining.

Fix: add both cases to (c) and (d). For example, `{"coupling.h0", "1e400"}` expects "expected a number", and `{"air.scene", other_path}` expects `d.air->scene_file` to be that path.

**M-2. The `load_scene_desc` overload is a full copy of the one-argument loader (`scene_desc.cpp:1078-1108`).**
The plan's Step 2 gives exactly this body, so it is allowed, not a defect against the plan. It is still 12 duplicated lines.
Delegating is behaviour-identical: the one-argument form calls `load_scene_desc(p, {})`, since `apply_overrides` with an empty list does nothing, including its `root.is_object()` check, which sits inside the loop.
The implementer reverted this to avoid another HOLD and rebuild. That is a reasonable reason.
Fix (optional, a later small commit that does not need the GPU timing window): delegate.

**M-3. The `superseded` entries mix key names and prose.**
`acceleration.cpp:523`: `"air.driver.cfl (as the step's CFL number)"`. The JSON array in `resolved_config.json` should hold keys only.
Fix: keep `"air.driver.cfl"` in the array and add the qualifier in the banner. Task 3's banner (§5.7's sentence with values) replaces it anyway.

**M-4. The superseded list is under `cfl` only (design point 2).**
It is correct for phase 1. §9.3 also lists the R5 selectors (`linear_solver.graph`, `fused`, `check_interval`, `fused_max_rows`, `preconditioner`, `coupling.resolve_from_iterate`) as superseded under s7. They are not superseded until their phases build the replacement, so listing them now would be false.
- Task 2/Task 3 must append each key in the phase that supersedes it.
- Under `h0` Task 3 should name `air.driver.cfl` (§5.6). Do not name `coupling.h0`: under `h0` it is the step.
- `--set acceleration.step_policy=h0` currently reports nothing superseded. That is acceptable until Task 3.

**M-5. The banner and `resolved_config.json` say `step_policy cfl` while the driver still steps by the legacy rule until Task 3 (design point 3).**
Any aero_run output between Task 1 and Task 3 is mislabelled.
- `aero_run --check` (`app/aero_run/main.cpp` `check_scene`) builds `AeroSimulator` with the two-argument constructor, so it resolves legacy.
- Fix: Task 3 must pass `acc` there. Do not use an s7 run's ledger or resolved config as a measurement before Task 3 lands.
- Optional: have Task 3 add a test that the banner's `step_policy` equals the ledger's `step_policy` column.

## Verified

**Spec §9.3, §3.6, §5.7**
- The keys, their defaults and their refusals match §9.3 for phase 1: `profile`, `step_policy`, `overshoot`, `cfl`, `substeps`.
- `relax` and the other later-phase keys are unknown keys, so the strict parser refuses them (`acceleration.relax: unknown key 'relax'`).
- `cfl` must be in (0, 1], `overshoot` finite and > 0, and `substeps` must be 1.
- aero_run defaults to `Profile::S7` and cs_run passes `Legacy`, as §3.6 requires.
- A scene's or `--profile`'s own profile wins over the runner's. That is tested in test (e).

**Overrides**
- `--set` values are read as JSON, else as a string.
- The `air.` key inlines a `{"scene": path}` air first.
- `air.scene=<string>` is a new path.
- Unknown keys are refused, and the empty, leading-dot, trailing-dot and double-dot key forms are refused with `--set <key>: expected <section.key>=<value>`.
- Descent into a non-object is refused.
- `scene_file` is used only inside `parse_air`, so losing it when inlining is harmless.

**Tests**
- Red first: `output/s7/tmp/t1/build_red.log` and `build_red2.log` show `C2039: 'acceleration' is not a member of 'cs::SceneDesc'` and `C1083: scene/acceleration.h` not found.
- Green: `ctest_t1.log` shows 8/8 passed, and `test_aero_run_options.txt` ends with `test_aero_run_options: OK`.
- I re-ran `ctest -R test_scene_config` (CPU only: no CUDA in its source). It passed, and the recorded output shows the seven acceleration refusal lines.
- I did not run `test_aero_run_options`. Its part (f) calls `run_coupled`, which builds the GPU air facade, so I relied on the recorded output.

**485-file uncoupled check**
- `output/s7/tmp/t1/uncoupled_p1_t1.txt` ends with `TOTAL 485 reference bgeo files: 485 identical, 0 differ, 0 missing; stats.csv: 0 cells differ`. Each scene has 61, 151, 151 or 101 files, and `card_shuffle_20` (which makes up the rest of the 485) is also identical.
- `uncoupled_vs_s3.txt` gives the same total against the s3-shell baseline.
- `output/s7/p1/t1/uncoupled` exists.
- `src/scene` changes cannot touch the legacy arithmetic; the check confirms it.

**Commit rules**
- One commit, 13 files, exactly the brief's `git add` list.
- Trailer `Co-Authored-By: Claude Fable 5.1 <noreply@anthropic.com>`, as the brief specifies.
- Nothing under `output/`, `build/` or `.superpowers/` is in the commit.
- `tool/aero_s7.py` stays unstaged (the controller's change).

**Header and source consistency**
- `AccelerationDesc` and `SceneDesc::acceleration` match the Interfaces block.
- The header comment for `scene_desc_to_json` says the section is written only when present, so every uncoupled `resolved_config.json` is unchanged.
- `acceleration.h` is host-only and includes no Cirrus header.
- The `test/CMakeLists.txt` regex is `^test_couple_|^test_aero_` (P-R16).

## Consequences of the three design points

1. **Re-parse (I-1).** Apply the fix above in Task 1's follow-up. Tasks 2 and 3 only add keys to the block, and they must keep the bookkeeping keys underscore-prefixed.
2. **Superseded under `h0` (M-4).** Task 3 owns the §5.7 banner sentence with values.
3. **Banner versus driver (M-5).** Task 3 must (a) consume `acceleration()` in the driver and (b) pass `acc` to `check_scene`'s simulator.
