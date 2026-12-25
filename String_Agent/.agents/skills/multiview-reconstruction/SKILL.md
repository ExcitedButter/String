---
name: multiview-reconstruction
description: Build or repair time-consistent 4D hand and deformable object geometry from calibrated footage. Deliver reference geometry, dynamic meshes and full geometric replay. Review observations for fitting.
---

# Reconstruct multiview observations

Use the [joint 4D guide](../../../harness/docs/JOINT_4D.md) for methods and acceptance and the [geometry guide](../../../harness/docs/OBJECT_GEOMETRY.md) for the reference object and deliverables. This stage uses geometry and kinematics. Keep object dynamics and material fitting out of trajectory correction.

1. Follow the [capture guide](../../../harness/docs/CAPTURE.md) to inventory cameras, native timestamps, cropping, scaling, units and extrinsic direction. Check synchronization independently of frame numbers. Preserve source-frame mappings and depth validity masks.
2. Find unobstructed stationary views in the permitted footage. Combine priors for the current object with valid point clouds and images to build or verify a reference surface. Refine it with dynamic observations where useful. Compare the complete 3D structure with the source views before delivery. Silhouette error, connectivity and opening counts give partial evidence. A depth surface differs from a centerline. A shape resting on a table may still be stressed.
3. Use an appropriate existing hand method if needed. See [hand model selection](../hand-model-selection/SKILL.md) to choose one or improve a weak result. Constrain a shared world state with every camera at each instant. Jointly optimize the complete window.
4. Separate visible geometry, reliable material correspondence, geometric matches and hidden-state inference. A track ID, nearest point or normalized arc length needs additional evidence to identify material. Use auxiliary constraints such as contact only when supported. Prioritize identity, relative position and event errors that change the interaction.
5. Check tracks and final replay against [temporal quality](../../../harness/docs/TEMPORAL_QUALITY.md) and assess use against [quality targets](../../../harness/docs/QUALITY_TARGETS.md). Record noncritical residuals and continue to a complete candidate.
6. Use the [intent transcript](../../../harness/docs/PIPELINE.md#task-intent) to distinguish the observed action from the robot's required result in the existing task description. Keep the geometry and dynamics constraints unchanged.
7. Export a complete MANO and object mesh replay with dynamics and collision response disabled. Document uncertainty in the initial state, excitation and boundaries for fitting events. See the [transfer gate](../../../harness/docs/TRANSFER_GATE.md) for receipts as needed.

Use permitted vision tools and record their identities. This skill supplies no model adapter. After an upstream change, recheck the evidence that depends on it.
