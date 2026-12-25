---
name: hand-model-selection
description: Choose a MANO estimator or optimizer for multiview hand–object reconstruction. Compare candidates when selecting a method or diagnosing a weak result.
---

# Choose and fit a hand model

MANO represents the hand. WiLoR and HaMeR provide initialization. Dyn-HaMR also offers temporal optimization. Choose a method suitable for the intended use. Where comparison is useful, compare actual combinations of detector, initializer and optimization settings. Set the number of candidates according to the question and available resources.

Read the relevant [protocol](references/protocol.md) sections on coordinate conversion and shared variables. The comparison procedure applies when running a comparison. See [models](references/models.md) and [pinned sources](references/sources.json) for capabilities and upstream references. Record the actual code, weights, MANO assets and adapter used.

Reuse authorized dependencies and fetch only what is needed. Keep shared environments unchanged. Skip unrelated SLAM packages and training data. Use the current task's trajectories and calibration. Keep valid calibration when using Dyn-HaMR. Check the native sequence length before enabling HMP.

Fit the full window jointly with the object using the [joint 4D guide](../../../harness/docs/JOINT_4D.md). Save the method, asset identities, tracks and quality evidence in `target_4d` through its existing interface. Use `hand_model_selection_review` to review the method and scope even for a single candidate. Report only comparisons actually performed.

Evaluate eligibility for local diagnostics separately from suitability as a full interaction reference. Stop once remaining fingertip residuals are immaterial to that use. This skill supplies neither installed weights nor a common adapter. It grants no permission to change a frozen object.
