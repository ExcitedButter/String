# Joint 4D hand and object geometry

Stage two of the [pipeline](PIPELINE.md) starts from calibrated cameras, RGB and IR imagery, valid depth or point clouds, native timestamps and traceable observations. Hand networks provide initialization and priors. Fit the hand and object together across views.

This stage reconstructs geometry and kinematics over time. Keep dynamics rollouts, force balance, dynamic residuals and elastic or frictional constitutive losses out of the trajectory fit. Leave forces, pressure, Young's modulus, stiffness, friction and damping to later physical identification on the selected data. Projection, rendering, distance and penetration queries, temporal smoothing and approximate human arm IK remain geometric or kinematic tools even when supplied by a simulator.

## Start with a clear stationary view

Follow the [object geometry guide](OBJECT_GEOMETRY.md) to locate an unobstructed stationary view and build or check the reference surface from multiple point clouds and images. Dynamic observations may help refine the same object's geometry and motion. The guide covers initial geometry, surface assets, full replay without dynamics or collision response and the handoff to fitting.

## Shared state

- Give each hand a shared shape, world and joint poses at each instant, and a consistent identity across time and cameras.
- Track the object's world geometry, topology and section over time. Record correspondence and uncertainty when supported. A material identity tracks the same physical point across frames. Material properties belong to a later model.
- Include supported local hypotheses about contact, sliding, changes of grasp and release. Hidden relationships can remain unknown.

A possible objective is `L_image + L_valid_depth + L_temporal + L_hand_prior + L_object_geometry`. Add geometric `L_contact` only for supported times and regions. It measures agreement in distance or contact area. Exclude forces, friction cones and force balance. Each camera observes the same world state through its own calibration. Normalize terms by observation uncertainty and also report residuals in original units. Keep invalid depth and occlusion unknown. Neither an uncertain hand nor an uncertain object should dictate the other.

Alternate hand, object and supported relation updates under the same objective as needed. Simply joining independent fits does not produce a joint optimum. Where multiview geometry constrains position, extra contact and material tracking can be optional. Disable unreliable occluded constraints and preserve alternative explanations. Sliding can occur during contact. Avoid forcing hidden material matches. Provide a mapping and its error if the geometric representation differs from the later physics discretization.

Use a rough shoulder–elbow–wrist model with fixed segment lengths and hand scale for reach and joint-range checks. Muscle reconstruction and full human dynamics are outside this stage. Label assumed shoulder and elbow positions when hidden. Give reliable observations priority over uncertain anatomical priors. Bind the shoulder position and wrist transform for this scene independently of previous tasks.

## One coherent delivery

Export both hands and the object over the full target interval. Include visibility, settings, per-term residuals, multiview comparisons and the known, assumed and unknown portions of correspondence and contact. Complete coverage in time can include uncertain hidden states. For windowed fits, check seams and topology between frames. Reference relation files through the same `target_4d` acceptance, with no separate relationship stage.

Identify supporting cameras and original frame mappings at each reference time. Mark interpolation in hidden intervals as inference. Register the reference surface, dynamic meshes, MANO and full geometric replay against the [geometry checklist](OBJECT_GEOMETRY.md). See the [transfer gate](TRANSFER_GATE.md) for binding files and hashes.

If `fit_datasets` are explicit, register their events under `fit_observations` in the same review. In `joint_robot`, select identification windows from the target video if appropriate. A separate capture is optional. Follow the [receipt fields](TRANSFER_GATE.md#receipts). Check geometry, actual time, hand or grip boundary motion, uncertainty, material correspondence and each event's purpose. Verify extrinsic applicability per capture.

A formal fit requires accepted target coverage and fitting observations. No prior physical parameters are needed for this review. Derive the ideal local fixture's position and motion from the approved observations.

## Quality requirements

Follow the [quality targets](QUALITY_TARGETS.md) for acceptance and stopping. Check initial geometry and dynamic stability even for an approximate reference. Review tracks and final playback under [temporal quality](TEMPORAL_QUALITY.md) and submit `temporal_review` with sampling, visual coverage and jitter evidence.

The reference should preserve the interaction structure needed for physical action optimization. The robot or optional MANO stage may alter wrists, fingers, timing and control. Use the [intent transcript](PIPELINE.md#task-intent) to distinguish robot goals from observed human motion. Local finger pose, occluded shape and minor surface detail may be approximate. Dynamically successful grasping and task completion require separate evidence.

Check the full interval by event. Identify the acting hand and region, relative position and depth order, crossing and threading topology and sequence, regrasp, release and continuity of trajectories and window seams. Check supported relationships that actually occur in the task. Resolve misalignment, identity errors, spurious crossings and missing actions that change the meaning. For a minor gap, penetration or silhouette deviation, record the location, size and downstream correction. Keep `INCOMPLETE` when the evidence cannot resolve a critical action.

Report pixel, depth and time residuals and reliability by hand or object, view, event and occlusion level. Local model thresholds apply to the named diagnostic. Inspect whether an exceedance changes the interaction or reflects invalid depth or annotation. A low mean can mask a wrong event. One small fingertip error need not block a whole candidate. Preserve failed diagnostics and uncertainty during provisional generation, optimization and review. A candidate still needs formal acceptance.

Review grip boundary tracks, initial geometry and free response again for identification. Determine whether observation error could be mistaken for the response being fitted. Refine the relevant regions as needed before fitting. Fitting material properties to compensate for known observation errors invalidates the comparison.

For a changed intended use, record and reassess it under the [error budget](QUALITY_TARGETS.md#error-budget-and-stopping). Action-reference acceptance covers that use only. The complete reference and fitting observations still need their respective checks.
