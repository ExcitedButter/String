# Temporal quality of 4D geometry and physical execution

Evaluate a stable interaction reference for its [intended use](QUALITY_TARGETS.md). Geometric review requires no dynamical feasibility test and adds no stiffness, friction, damping or mechanical loss.

## Distinguish trajectory and playback issues

Inspect native timestamps, reconstructed state rate, interval distribution, gaps and output mapping first. A movie can have a higher nominal rate than its source states. Nearest-neighbor repetition at low state rates can create pauses followed by jumps. Caching a repeated state is valid in itself.

Inspect each hand, the object, individual events, quiet regions, rapid movement and occlusions. For points with reliable identity, compute displacement, velocity, acceleration and deviation from the time-weighted interpolation of adjacent samples using actual time intervals. Retain percentiles, extrema and locations. These quantities include real acceleration. They indicate where to look, without measuring absolute reconstruction error. Verify actual behavior after smoothing. Mask missing points and failed matches. An index in a remeshed frame may refer to a different point.

Run the numerical diagnostic from `String_Agent/`.

```bash
python -B -m harness.temporal GEOMETRY.npz --positions POINTS_KEY --out METRICS.json
```

By default, time is `relative_time_s` and positions are in meters with shape `(T,...,3)`. Use `--times` for a different clock and `--valid` for a per-point mask. For nearest-neighbor playback, `--frame-map MAP.json` accepts `frames` containing `output_target_time_s` and `reference_index`. For interpolation, store both source states, weights and output time. Mark interpolated frames as estimates. The tool returns `MEASURED_NOT_ACCEPTED`. Compare with source footage before acceptance.

## Repair and final review

Correct correspondence, bad depth, synchronization or geometric regularization according to the evidence. To increase playback rate, interpolate hands and object on a shared clock using operations appropriate to their representations. Use manifold-aware rotation interpolation. Shape-constrained interpolation or projection can help object geometry. Leave dynamics rollouts and video-only frame filters out of the 3D correction.

Compare the same observations and events before and after. Preserve real rapid motion, passage, crossings, regrasp and release times. Check relative positions, length, shape, penetration, visible surface errors and unknown intervals on both stored and interpolated states. Keep the reference mesh, physics parameters and collision representation intact during a playback fix.

Inspect the final full multiview export. Combine continuous playback with frame-by-frame checks of critical windows when available. With stills alone, combine a full per-sample numerical and frame-map audit, time plots for the entire interval and dense consecutive images around extrema, rapid movement, grip, release, occlusion recovery and seams. The reviewer can make this judgment without requiring a continuous player or user sign-off. Record `review_method`, actual frame or time coverage, anomaly review and blind spots. State what was viewed. Sampled images, extrema or successful decoding in isolation cannot exclude jitter over the whole sequence.

Declare scales and limits in advance from object size, measurement noise and action purpose. Follow the [quality targets](QUALITY_TARGETS.md) to assess residuals. Record accepted local deviations in `limitations`. Keep `FAIL` or `INCOMPLETE` for unresolved issues that affect a key event, fit boundary or control.

Apply the same timing checks to grip boundaries, initial geometry and fitting response under identification tolerances. Use the designated fitting set for `source_datasets`. A downstream tying or folding reference under repair cannot silently replace that set.

## Physical inputs and numerical chatter

Inspect fit, MANO and robot execution as well as target 4D. Record command targets, actual hand or gripper, held material and free object trajectories separately. Distinguish relative grip error from world motion and position bias from jitter amplitude. Match time, sampling and coordinate systems to the nearest valid version. Identify which of boundary, geometry, solver or rendering changed.

For an ideal gripper, declare the bound region, degrees of freedom, translation and rotation residuals and activation method. Isolate input noise, abrupt activation, tracking error, nearby free motion and playback artifacts. In an authorized physics stage, use a minimal control such as a fixed target if needed. Interpolation can preserve noise and soft welds can move. Correct control errors before changing damping and preserve genuine free vibration. Hold materials fixed in time-step and constraint checks. Follow the reopening and review rules for changes to frozen models.

## Acceptance interface

Tasks with `task.pipeline.target` must include `temporal_review: file_record(REVIEW.json)` in `target_4d`. The report contains the following.

- `schema_version: 1`, `status: PASS` and a nonempty `assessment`. Match `task_revision`, `pipeline_digest`, `dataset` and `window_s` exactly to the receipt.
- `geometry` and `replay` are file records for the final trajectory and full movie. Include both in receipt `evidence`. Use nonempty lists of file records for `metrics` and `visual_evidence` containing measurements, mappings, source comparisons and visual review.
- `sampling` contains `state_count`, `output_frames`, `mean_state_rate_hz`, `mean_output_rate_hz`, `maximum_gap_s`, `repeated_frame_fraction` and `interpolation`. Define the repeat fraction. Natural stillness can be legitimate.
- `checks` contains `native_time_and_sampling`, `trajectory_jitter`, `replay_resampling`, `source_motion_comparison`, `event_timing_preserved`, `geometry_preserved`, `final_full_replay` and `residual_jitter_acceptable`. Support every true value with the cited evidence. A pass needs all eight.
- `unresolved_issues: []` is required for a pass. Keep assessed acceptable residuals in `limitations` and unresolved faults in the issue list.

`final_full_replay=true` means that the complete final export received the combined review and meets the declared engineering use. Record `review_method`, `checked_windows` or `frame_indices`, anomaly review, coverage gaps and limits. The schema has no `continuous_playback_watched=true` requirement.

Formal launch, adoption and freezing check the report, scope and file hashes through the existing dependency chain. Missing reviews, open issues, expired scope or replaced trajectories and movies block the affected decision. Code verifies evidence identity and structure. Reviewers must assess the real output.

When the reference or review version changes, revalidate affected bindings and retain the old evidence and conclusions in their original scope. Reuse valid calibration, unaffected observations and still-applicable physical results.
