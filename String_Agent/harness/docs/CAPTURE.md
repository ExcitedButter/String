# Reuse the capture rig across objects

The default input is multiview footage of human manipulation. Each camera role (`cam1`, `cam2` and `head`) supplies RGB, left IR, right IR, metadata and native timing. See the [capture configuration](../config/three_view_rgb_ir.json). Match each role to its device in the input audit. Filenames alone establish neither device identity nor synchronization.

Keep clear, stationary views for [reference geometry](OBJECT_GEOMETRY.md#default-inputs-and-order), including the setup period before the action.

## What the rig can share

Reuse verified intrinsics, distortion and within-device IR-to-IR and IR-to-RGB transforms for the same device, resolution and imaging mode. Record the source, settings and validation. The static robot, two-arm assembly and end effectors can also be shared.

Check cross-camera extrinsics for each capture. Recalibrate after changes to position, mounting or frame definitions, or when independent reprojection or depth consistency fails. Reuse validated intrinsics while their conditions hold. Record the calibration geometry, valid time range, scale, transform direction and uncertainty.

Store new calibration in the current task. For reused calibration, add its source and applicability evidence to the input inventory. Exclude previous objects' masks, centerlines, MANO estimates, materials, motions and model selections.

## Align RGB, IR and depth

Record actual frame rates, timestamps, drops, crop and scale transforms, and stream mappings. Equal RGB and IR frame indices can have different exposure times and pixel coordinates. IR here means near-infrared imagery. It carries no thermal measurement.

Use calibrated left and right IR for stereo geometry, depth and correspondence. For supplied depth, keep the generation method, units, confidence, occlusion and validity masks. Label inferred depth distinctly from device measurements. Check ambiguities caused by weak or repeated texture, reflections and occlusions. Validate the input domain before passing IR to an RGB hand estimator.

Each view uses its own intrinsics, extrinsics and actual time to observe a [shared world state](JOINT_4D.md#shared-state). Check object dimensions, reference configuration and material correspondence separately.

## Acceptance evidence

The `calibration` review includes `capture_configuration_review`, `ir_geometry_review` and `rgb_ir_alignment_review`. Inspect coverage and invalid regions. Partial IR validity is expected. The `target_4d` review includes `hand_model_selection_review` and `multiview_joint_optimization`. Report missing depth, models or adapters explicitly.

This contract describes inputs and checks. Some stereo matchers, calibration tools and MANO optimizers require external implementations. Reuse available tools and [integrate and test missing adapters](../../.agents/skills/agent-tool-interface-adaptation/SKILL.md).
