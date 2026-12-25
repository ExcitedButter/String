# Task 1 re-review (fix round 1, eef7cb4..9109e18)

Scope: I-1, M-1, M-2, M-3 of task-1-review.md (M-4/M-5 ruled Task 3's). Read-only; read the diff and the code, ran nothing.

| Finding | Status | Evidence |
|---|---|---|
| I-1 resolved_config.json re-parses | Addressed | acceleration.cpp:+46..+53 of the diff (`_superseded`, `_overrides`); `Reader::finish`, scene_desc.cpp:171-178, skips any key starting with `_`; `parse_acceleration` (scene_desc.cpp:849-865) reads the five keys through a Reader and ends with `r.finish()`, so both `_` keys fall under the rule. Header comments updated (acceleration.h, coupled_run.h). Test (f) reads `_overrides[0][0]`, asserts `_superseded == ["coupling.h0","air.driver.cfl"]`, re-loads the written file with `load_scene_desc`, asserts profile/step_policy/cfl 0.75/overshoot 1.25/substeps 1 on `again.acceleration`, `resolve_acceleration(again, Legacy)` gives S7/Cfl/0.75, and `scene_desc_to_json(again) == written` minus the two `_` keys. All real assertions (`#undef NDEBUG` at top). |
| M-1 1e400 and air.scene tests | Addressed | test_aero_run_options.cpp (c): `{"coupling.h0","1e400"}` asserts message has `coupling.h0` and "expected a number" (catch at scene_desc.cpp:886). (d): `{"air.scene", air2}` asserts `fs::equivalent(d2.air->scene_file, air2)` and the air's `ledger` is false (air.json's is true), so the new-path branch (scene_desc.cpp:889) is distinguished from the inlining one. |
| M-2 one-arg load_scene_desc delegates | Addressed | scene_desc.cpp:1078-1081 `return load_scene_desc(json_path, {});` the overload (1083-) holds the single copy; empty list is a no-op in apply_overrides. |
| M-3 superseded holds names only | Addressed | acceleration.cpp: `{"coupling.h0","air.driver.cfl"}`; qualifier moved to `superseded_text` used by the banner; test (e) still checks each key appears in the banner. |

## New findings (2, both Minor, no action required)

- N-1 Minor. acceleration.cpp (`superseded_text`): the banner qualifier is keyed on the literal string "air.driver.cfl", so a future superseded key needing prose must be added there. Task 3 replaces the banner sentence (spec 5.7) anyway; fold in then.
- N-2 Minor (observation). test_aero_run_options.cpp (f): the re-parse test depends on `run_coupled` (GPU facade); it was green per the report (8/8 ctest, OK output) but I did not re-run it (CPU-only constraint). The report's uncoupled 485/485 check after the src/scene change is consistent with delegation being behaviour-neutral.

No behavioural defect introduced by the fix.

**Verdict: All findings addressed** (new findings: 2, both Minor)
