# Stage evidence and dependencies

The pipeline lives in `task.pipeline` in `research/state.json`. Initialize it from `task.json` and update it with `steer`, retaining the user's wording. See [joint robot search](FIT_GATE.md#joint-robot-search) for the exploration route and parameter candidates. Observation acceptance can precede the physical parameters. New searches, all fit adoptions including `working`, and freezing require accepted joint 4D evidence.

## Receipts

Store receipts in `research/prerequisites`. Each includes `kind`, `status=PASS`, `task_revision`, `pipeline_digest`, `assessment`, `checks` and `evidence`. Use `harness.io.digest(task.pipeline)` and `harness.io.file_record`. The check sets are in `harness.transfer_gate.CHECKS`. Profiles without human hands omit `HUMAN_4D_CHECKS`. Support each Boolean with actual evidence.

| Kind | Additional bindings and content |
| --- | --- |
| `calibration` | `datasets` covers target and fitting captures. Check intrinsics, extrinsics, scale, timing, RGB/IR alignment and applicability. |
| `target_4d` | `calibration_sha256`, target `dataset` and `window_s` where configured, and `hand_model=MANO` and `hand_count` for human hands. Include hands, object, interaction and reviewed `fit_observations` in one version. |
| `mano_replay` | Compatibility name for complete physical MANO interaction review. Bind `target_4d_sha256`, `physics_version`, `discretization_digest`, `mano_plan`, `mano_result` and physical execution declarations. |
| `robot_setup` | Match the task's `setup_kind`. Bind the actual assembly and registration with `robot_setup_digest`. |

Keep older standalone `hand_object_relations` or `fit_observations` receipts as history only. They cannot authorize a stage. Each `fit_observations` entry inside `target_4d` includes `dataset`, `window_s`, `status=PASS`, `assessment`, `calibration_sha256`, `checks` from `FIT_OBSERVATION_CHECKS` and `evidence`. Cover all configured fitting datasets. Use the same version for images, geometry and relationships.

Include the [geometry and replay checklist](OBJECT_GEOMETRY.md#joint-4d-and-geometric-replay) in `target_4d` evidence. Hand those assets to physics candidates. Inspect actual content, coverage and identity. The CLI checks receipt fields and hashes. Reviewers still need to inspect mesh geometry and video coverage.

Apply [joint 4D quality requirements](JOINT_4D.md#quality-requirements) separately to an interaction reference and an identification input. Keep the stage dependencies and evidence requirements for both.

## Three fitting entry points

For a target interval, include a structured `temporal_review` file record in `target_4d`. See [temporal quality](TEMPORAL_QUALITY.md). Launch, adoption and freezing verify scope, conclusion, sampling and the identities of final trajectories, movies, metrics and visual records. A legacy `temporal_continuity=true` cannot replace a missing review or resolve jitter. These checks do not interpret video automatically.

1. **Run.** For `physics_fit` and `physics_validation`, supply calibration and joint 4D receipts. The spec needs a nonempty `source_datasets` subset of approved fitting data and `validation_scope=object_fit`. Register acceptance thresholds before fitting.
2. **Adopt.** All `physics_fit` levels, including `working`, require the current revision and the same receipts.
3. **Freeze.** `freeze-physics` rechecks receipts and source evidence. Candidate and fit acceptance `prerequisites` must bind identical hashes. The freeze record preserves `observation_prerequisites` and protects the observation files in `files`.

In a run or candidate, `prerequisites` maps `calibration` and `target_4d` to their receipt SHA-256 values. Add `robot_setup` in the robot stage. Add `mano_replay` for human-hand profiles with `require_mano_physics=true`. Turning off the physical prerequisite retains the full human-hand 4D check. Use `required_receipts(pipeline, phase)` for the exact set. Include `prerequisites` in the fit acceptance file too. See the [fit gate](FIT_GATE.md) for physical thresholds and mesh fields.

After changing observations, reopen or reassess explicitly. Check whether the same parameter values remain applicable and release a version bound to the new evidence. A complete parameter search may be unnecessary. Frozen records without observation bindings require review.

## MANO and robot entry

A MANO launch requires one frozen model, joint 4D, a hashed `mano_plan` and the [finite-drive declarations](MANO_OPTIMIZATION.md). Local experiments are allowed. Formal MANO adoption and robot entry under a MANO-first profile require a complete `mano_result` pass. The default robot route can omit that receipt and leaves the skipped stage unverified.

Check the plan, baseline and correction logs, actual controls and trajectories, execution declarations before and after, original target coverage and errors. Recheck dependencies at launch, during execution and at final adoption. Worker declarations rely on accurate adapter readback. Arbitrary code cannot establish physical validity solely through self-reported labels. Preserve the checks in all execution routes.
