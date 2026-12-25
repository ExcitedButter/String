---
name: interaction-transfer
description: Transfer task intent and 4D hand–object geometry to a robot. Fit candidates against observations and test execution with native contacts. The default YAM setup permits engineering servos.
---

# Transfer an interaction

Check the selected profile against the [transfer gate](../../../harness/docs/TRANSFER_GATE.md). New tasks start from joint geometric 4D reconstruction and task intent. A completed physical MANO sequence is optional. Verify executed MANO results if the chosen route requires them. Follow the [joint robot search](../../../harness/docs/FIT_GATE.md#joint-robot-search) for candidate exploration and final parameter freezing.

Verify the [robot setup](../../../harness/docs/YAM_BOX_SETUP.md), kinematic tree, base relation and tool adapters. Keep fixed bases in place. Plan using the actual pads, joints and finite cross-section of the object. A MANO world pose and a small trust region are optional starting points.

Check IK, joint limits, continuous paths and collisions under the [motion and drive rules](../../../harness/docs/YAM_BOX_SETUP.md#motion-and-drive-limits). The default simulation allows strong, numerically stable engineering servos. Hardware torque and power verification is separate. Keep the workstation geometry intact. Declare and synchronize the drive limits that actually take effect.

Use the [contact parts and surface materials](../../../harness/docs/YAM_BOX_SETUP.md#contact-parts-and-surface-materials) for engineering approximations. Evaluate actual execution with the [indentation and penetration guide](../../../harness/docs/MANO_OPTIMIZATION.md#soft-contact-indentation-and-penetration).

1. View the selected source video or 4D window and the [intent transcript](../../../harness/docs/PIPELINE.md#task-intent) in the current TASK. State the action and expected object change in the existing plan.
2. Choose hand roles, grasp locations, aperture, posture, paths and timing for the robot. An infeasible reference baseline need not run. Check contact at the current event and [feasibility of later actions](../../../harness/docs/MANO_OPTIMIZATION.md#local-corrections-and-later-actions). Check IK, grasp and full task success independently.
3. Declare actual drives and boundaries. Distinguish finite-drive native contact from object attachment, unlimited drives and prescribed hand or object motion. Before reusing or splicing an accepted prefix, verify state, time and model identity with [`compare_prefix`](../../../harness/docs/SIMULATOR.md) where appropriate.
4. Test a short window. Check that the object follows, stays held and forms the intended relation. Revise or roll back an empty grasp or incorrect action before extending the run. Read the existing `diagnostic_summary` and evidence references on a new failure. Use cases and queries as needed. AL statistics alone cannot establish retention. Reuse unchanged context during local sampling.

Deliver the complete controls and executed trace. Verify target events and release. Report kinematics, collision checks, dynamics coverage and remaining limitations separately.
