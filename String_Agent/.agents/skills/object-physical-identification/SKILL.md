---
name: object-physical-identification
description: Research product and material priors, initialize a MuJoCo model from reviewed geometry and simple excitations, identify parameters and freeze an acceptable object. Separate ideal-fixture fitting from finger grasp tests.
---

# Initialize physics and identify parameters

For a new task, use this skill to initialize physical parameters and inform robot experiments. A separate fitting film or stage is optional. Fit observed responses. Robot success alone cannot establish material properties. The independent fitting and freezing steps below also apply to final model review. They do not gate initial `joint_robot` exploration.

Follow the [identification methods](../../../harness/docs/PHYSICAL_IDENTIFICATION.md) and [fit gate](../../../harness/docs/FIT_GATE.md). Formal physical experiments, adoption and freezing require current accepted joint 4D evidence. Product research can start earlier. A separate fit is optional for `joint_robot` initialization.

1. Follow the [research guide](../../../harness/docs/OBJECT_RESEARCH.md). Use clear source images to investigate products, manufacturers and materials. Record match quality, sources, ranges and conversions. On resumption, fill gaps before the next material decision without rewriting history.
2. Check the compiled shape, dimensions, topology and solver mapping against the 4D reference surface and observations. Hold geometry fixed during each search. Identify the observed shape, initial state and assumed stress-free reference.
3. Where the gate calls for a local ideal gripper, apply observed motion only at its patch and let the rest evolve freely. Review active contact pairs. Use [temporal quality checks](../../../harness/docs/TEMPORAL_QUALITY.md) on input, actual boundary, held region and free material separately. Correct faulty boundaries and numerical chatter first.
4. Verify effective parameters and excitation before analyzing identifiability. Use a bounded search. Fix unobservable quantities to sourced priors, limit the variables that can move together and budget for dimensionality and cost. The [recommended search](../../../harness/docs/PHYSICAL_IDENTIFICATION.md#recommended-search) uses a Python loss loop with independent candidates or events in parallel when appropriate. Optimizer and worker count depend on the task.
5. Stop using the preregistered range and [quality targets](../../../harness/docs/QUALITY_TARGETS.md). Report training improvement, numerical convergence, identifiability and independent validation separately. Adjacent frames of one event are correlated. Move a holdout used for tuning into development.
6. At `FIT_ACCEPTABLE`, freeze one parameter set, reference mesh, solver discretization, collisions and numerical settings. Report observation–simulation comparisons and limits. Keep the frozen object unchanged through later control failures unless a new version is explicitly opened.

Engineering utility leaves parameter uniqueness and broader scientific checks open. Preserve steering and prior check status if the user narrows delivery.
