# Optimize and reproduce a physical MANO interaction

Run dynamics for the object and hands. Initialize from joint 4D, then use executed results to adjust wrists, fingers, timing and control through grasping, lifting, handoff, the target action and release. The phase, mode and final receipt retain the compatibility name `mano_replay` for this physical optimization and reproduction stage.

## What the reference constrains

Use human 4D as a demonstration and initializer. The [intent transcript](PIPELINE.md#task-intent) defines the goal, necessary relations and freedom of action. Hand roles and specific material points remain adjustable unless the task requires them. Numerical differences from the demonstration can be diagnostic. Register quantitative replication metrics when explicitly required.

Choose an executable grasp, change grip locations, retime the motion or use real contact to arrange the object. The first baseline can adapt the demonstrated intent to the current state directly. Evaluate completion of the current action and the suitability of the resulting state for later actions. A local pose loss cannot substitute for that assessment. Reference hashes establish provenance.

These freedoms apply to manipulation. Preserve calibration and geometry requirements, the designated fitting observations, frozen object, physical joints and collisions, finite drives, stability, state continuity and full-sequence checks. Registered plan metrics remain binding. For a change, create a new plan and retain the old results.

## Contact model and stage transition

Remove ideal fitting grips. The MANO hand acts through human-hand collision geometry, joints and finite drives. Actual contact must produce grasp, slip, regrasp and release. Exclude attachments, attraction to observations and dynamic state overrides. Model the surface pair between skin and the current object. Establish its parameters independently of the table or ideal grip. In the robot stage, review [actual contact surfaces](YAM_BOX_SETUP.md#contact-parts-and-surface-materials).

Document each material pair, observations and public sources. Use supported engineering assumptions where measurements are missing. Separate hand fitting is optional. Read back compiled settings and verify what takes effect during contact. Version, justify and test changes to response or indentation tolerances.

Keep the object mesh and intrinsic parameters frozen. Follow the [fit gate](FIT_GATE.md#what-to-freeze) for contact scope and version changes. A hand model or force-limit change needs a new plan and review. The task adapter implements contact checks. Declarations and hashes verify identity and leave physical reasonableness to the reviewer.

### Soft contact indentation and penetration

MANO and robot models can allow controlled, recoverable indentation in compliant contact. Negative distance alone or a universal millimeter limit is insufficient to diagnose penetration. Inspect parts, materials, collision representation, local dimensions, magnitude, duration, recovery and actual force transmission. Distinguish pad compression, pad–object contact and crossing a rigid structure. A geometric gap cannot measure compressible layer thickness. Preserve unknowns.

Distinguish diagnostic warnings, immediate geometric or numerical stop conditions and final task acceptance. A conservative probe limit applies to its specified trial. New plans may set different justified limits. Keep bound and active runs unchanged, preserving file identities, thresholds and actual failures. Version and recheck new settings.

Repair crossings through rigid parts or material layers, topology changes, anomalous sticking and instability. Do not manufacture success by inflating tolerances, modifying a frozen object or overwriting state. Assess retention, sliding, lifting, release and full task outcomes. A reasonable amount of recoverable indentation can be acceptable.

## Drive authority and task purpose

Finite drives have explicit force or torque bounds. They may be strong when the goal is stable completion under simulated physics. Enforce measured human strength limits when the task explicitly requires biomechanical realism. Simulation alone cannot establish that a human or robot could deliver the same forces.

Transmit force through hand dynamics and native contacts. Check the required grasp, lift, handoff, action and release. Inspect unintended ejection, abnormal speed and kinetic energy spikes, clear penetration and instability. Record quantities, windows, units and decision criteria in `task_checks` and `metrics` as relevant. Consider intended motion when judging ejection. Lifting, swinging and release can be fast. Treat force limits as simulation settings.

Within the authorized scope, change gains or force limits in response to results. For a new limit, create a new `mano_plan` and execution record. Keep the declarations consistent within that plan and validate the complete selected run. A clarification of drive goals alone leaves calibration, joint 4D, fit and object acceptance intact.

## Approximate arm constraints

Use a rough shoulder–elbow–wrist model with fixed segment lengths, hand scale and current scene shoulder and wrist bindings. Check position and orientation reach, joint ranges, elbow path continuity and occupied volume on both targets and executed tracks. Strong drives leave these constraints unchanged. Label assumed body geometry. Full human dynamics and strength identification are optional for the default use. A kinematic proxy serves as a check and must not apply undeclared forces via collision.

The task adapter supplies the checker. Report missing implementation or execution evidence. When upstream relationships are uncertain, recover observations in the affected windows only if they matter to the current action. Untracked hidden points alone do not require repeating all 4D work.

## Action stages and progress

A stage corresponds to an operation in the demonstration. Determine whether it succeeded and whether the executed terminal state supports the next action. Accept slip, pose differences and force fluctuations within the task's needs. Support, sliding, lifting and release can be tested in the action without standalone diagnostic gates.

Constrain hand identity, acting region and event order only when required by the user or intrinsic to the task. A local grasp, strong force or longer simulation leaves the remaining action and final release to be checked.

## Local corrections and later actions

Continue from the executed state to test what follows. The lead agent can change grasps or controls or return to an earlier real state. An action prefix remains adjustable unless the user has fixed it.

Preserve complete physics and controller state at checkpoints. Revalidate affected execution after upstream changes. Keep the frozen object, hard user constraints and history intact. Avoid repositioning the object or rewriting dynamic state to repair a failure. Report actual coverage and remaining unknowns at adoption.

## Timing, diagnosis and full reproduction

Before execution, declare a monotone mapping from simulation time to reference events or time. If needed, record separate hand waits or advances while preserving dependencies for handoff, support and release. Report differences on both original and retimed clocks. Keep the mapping fixed during evaluation. Fitting uses measured observation time.

Observe actual parts involved in the action. A smooth centerline can hide jitter in end caps or fingers. Record sampling instants and sources for trajectories and native contact caches. A later geometric distance query cannot recover a historical contact force. See [simulator queries](SIMULATOR.md) and [temporal review](TEMPORAL_QUALITY.md).

Check state, controls, clocks and model identity before reusing a prefix, including controller and plugin state. Label segment sources and model changes in a stitched preview. Render each segment with its actual model and calibrated cameras. A smooth seam cannot establish continuous execution. For final validation, hold the hand model, selected control and frozen object fixed and execute the complete sequence from one consistent initial state. Task adapters must supply checks such as passage or slip.

## Launch interface

In addition to frozen-model and `prerequisites` fields, include a `mano_plan` file record and the exact `harness.mano.EXECUTION` declarations in the run spec.

```json
{
  "hand_model": "MANO", "physics_enabled": true,
  "execution_mode": "native_contact", "hand_actuation": "finite_force",
  "hand_state_overwrite": false, "object_state_overwrite": false,
  "object_attachments": false, "object_tracking_forces": false,
  "robot_model_absent": true
}
```

| Field in `mano_plan` | Content |
| --- | --- |
| `schema_version` | 1 |
| `task_revision`, `physics_version`, `discretization_digest`, `target_4d_sha256` | Identity of task, frozen object and joint 4D |
| `source_window_s` | Full original target interval |
| `reference_trajectory`, `interaction_constraints` | File records already listed in `target_4d.evidence` |
| `hand_model`, `actuation_limits` | File records for the hand configuration and limits, including dependencies |
| `adjustable_controls` | Nonempty subset of `wrist_targets`, `finger_targets`, `timing` and `control_gains` |
| `task_success_definition` | Required outcome of the complete task |
| `task_checks` | Unique nonempty list of task-specific checks such as `stable_grasp`, `lift` and `target_action` |
| `metrics` | Preregistered `{name: {maximum, unit, rationale}}`. An empty object is valid. Numerical deviation limits are optional. |

The `actuation_limits` JSON contains a nonempty `actuators` list. Give each actuator a unique `name` and finite `force_range` of `[min,max]`. Cover all controlled wrist and joint drives, including any that would otherwise be unbounded. Derive limits and tolerances from the current model and task.

The runner binds the plan and dependencies by file identity and exposes them through `H4D_MANO_LOCK`. Before the first step and at the end, the worker reads effective execution settings and limits from the compiled model and controller.

```python
from harness.mano import record_mano_usage
record_mano_usage(actual_execution, actual_actuation_limits, 'initial')
# Integrate the dynamics and retain both object checks via record_physics_usage.
record_mano_usage(actual_execution, actual_actuation_limits, 'final')
```

`actual_execution` contains all declarations above. `actual_actuation_limits` uses the plan's structure. Report effective settings, including overrides. The function records usage. It cannot parse arbitrary MANO implementations or run optimization.

## Outputs and adoption

Each worker writes `mano_usage.json` and `mano_result.json`. The result contains `schema_version=1`, the four identity fields above, `plan_sha256`, `attempt_kind` (`optimization` or `validation`), `status` (`PASS`, `FAIL` or `INCOMPLETE`), `assessment`, `source_window_s`, `metrics`, `checks` and file records for `controls`, `rollout`, `time_mapping`, `optimization_log` and `execution_usage`.

The selected outputs belong to the current attempt directory. Map optimized time to original time over the complete target window. `execution_usage` points to that attempt's `mano_usage.json`.

Use `{trials: [...], selected_trial: ID}` for `optimization_log`. The first trial has `kind=baseline`. Each trial carries a unique `id`, `change`, `observed_outcome`, control and rollout file records and the four result identities. Document subsequent corrections with evidence. Match the selected control and rollout hashes to the final result. Reference prior trials by hash without copying video.

Keep partial trials as `optimization` with `FAIL` or `INCOMPLETE`. Command completion is a process status. Formal MANO adoption and transfer that requires MANO demand `validation` and `PASS` over every target event. Meet all registered metrics and `harness.mano.FINAL_CHECKS` covering stable dynamics, native contact, a free object, finite drives, state continuity, interaction relationships, complete action and release or final state. The compatibility field `reference_deviation_acceptable` checks demonstrated intent. Enforce an explicit `reference_deviation` maximum if registered. Verify each `task_checks` entry individually.

The MANO candidate includes `mano_plan`, `mano_result` and the launch declarations. Include `mano_result` in candidate artifacts. The final `prerequisites/mano_replay.json` carries both file records, the same declarations and the common receipt fields. The gate reads the actual records.

The task adapter supplies the simulated hand, controller and optimizer. Synthetic regressions cover the interface. A physical object needs its own grasp evidence.
