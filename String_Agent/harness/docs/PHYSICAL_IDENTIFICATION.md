# Identify physical parameters from 4D observations

A separate capture or independent fit stage is optional. In the default [joint robot search](FIT_GATE.md#joint-robot-search), initialize from geometry and product or material information, then refine using informative interactions in the task video. Alternate updates to documented uncertainties as appropriate. Preserve the measured hand motion, timing, boundaries and object response used for identification. Report observation agreement and robot success separately.

Reuse valid evidence under the current task profile. Working models still need the applicable stage checks.

## Data and object

Follow [object research](OBJECT_RESEARCH.md) to investigate priors from imagery. Apply the [fit gate](FIT_GATE.md) for engineering adoption and freezing. Use the following principles to bound scientific claims.

- Inventory eligible cameras and events. Two views and two simple actions are common starting conditions. They may leave parameters unidentifiable. Split training, development and held-out sets by complete event or independent capture. Adjacent frames share information. Reclassify a holdout as development if it influenced tuning.
- Fit on the observation clock. Document retimed controls as a separate downstream task. Bind calibration to device, imaging settings, mounting and valid interval. Mark inferred hidden geometry, material correspondence and boundary conditions. They cannot independently validate themselves.
- Compare observations and the compiled model in the same state and world frame with fixed cameras. Review shape, arc length or dimensions, mass, ends, topology and collisions. Quantify size changes introduced by meshing or export separately from observation uncertainty. Distinguish a rest metric from a shape at one time.
- A relaxed, low-preload state can be a working hypothesis. Revisit it when release produces recoil or there is visible tension or compression. Avoid fitting the current frame with an unconstrained hidden prestress field.

## Model boundaries and search

Use the [same reviewed geometry](OBJECT_GEOMETRY.md#fit-the-same-object) and [freeze the model, mesh and parameters](FIT_GATE.md#what-to-freeze). Events may have distinct measured starting states and boundaries. Keep lengths, friction, material and discretization consistent when testing generalization. Record numerical mesh comparisons separately. Attribute geometry changes separately from material effects.

For simple identification events, an ideal grip can impose observed motion on an explicit material region. The remaining object evolves dynamically. Replacing free geometry each frame or attracting it to observations changes the prediction task. A fitting fixture gives no permission to attach an object to a simulated hand during manipulation.

Prefer sample measurements, followed by sourced product or material priors. Record physical meaning, units, range, source, conversion to solver parameters and assumptions. Distinguish Young's modulus, hardness, flexural rigidity `EI`, rod section properties and contact `solref` or stiffness.

Verify that the code actually applies a parameter and that its variation produces the expected response. Then assess excitation and identifiability. Compare against a valid baseline. Consider log parameters for positive variables spanning orders of magnitude. Choose optimization or sampling according to dimension, nonsmoothness and cost.

Calibration, geometry, initial state, grip location and timing can confound materials. Isolate them with small discriminating tests or sensitivity comparisons. Avoid fitting all unknowns simultaneously. Native stress and other internal diagnostics can explain a candidate. Evaluate predictions against physical observations.

## Recommended search

Research priors, fix supported quantities and ranges, run a bounded loss optimization and choose concurrency from measured throughput. This is a recommendation. Low-cost controls, local diagnostics and sequential adaptive methods remain available. Choose the optimizer, batch size, worker count and review cadence per task.

1. Use [sample and product evidence](OBJECT_RESEARCH.md) to distinguish fixed inputs, fitted parameters and sensitivity assumptions. Cite each fixed value and the source and uncertainty of each range. Label engineering assumptions.
2. Fix the model, observation clock, initial states and boundary definitions for the search. Declare valid regions, unit normalization and loss weights before comparing candidates. Use one parameter vector across related development events. Keep holdouts out of selection. Failed or missing runs must never earn a low loss. Preserve numerical, validation and freeze requirements.
3. Use Python and existing optimization libraries for proposals, actual simulation and loss evaluation. Reuse outputs after checking identity. The lead chooses scope and methods and handles exceptions and scientific decisions. At the budget or review point, inspect plateaus, bound hits, noise and model or boundary limitations before considering wider ranges.
4. Batch independent candidates or events in a bounded queue when worthwhile. A proposal that depends on the previous loss must wait for that result. Compare [throughput, total cost and memory](EFFICIENCY.md#measure-costs-and-choose-experiments) at different concurrency levels. Test independent state and compatibility for same-GPU processes or native batching. Preserve input identity, runner, failure behavior and acceptance. Use serial evaluation when dependencies, resources or throughput favor it.

## Evidence to report separately

| Claim | Required support |
| --- | --- |
| Implementation and numerical validity | Compilation, finite state, advancing time, boundary force transmission, effective parameters and geometric invariants |
| Improved fit | A valid baseline under identical observations, masks, time and normalization. Reject invalid low losses. |
| Numerical convergence | Keep dimensions, mass, rest metric and boundaries consistent. Check response under time-step and mesh changes, and refit stability where needed. |
| Local identifiability | Valid perturbations, excitation and distinct parameter responses. Failed differences are inconclusive. Full rank alone cannot prove global uniqueness. |
| Independent validation | Predict unseen events with a single frozen model. Keep initial states and parameters independent of validation residuals. |
| Native hand–object success | Actual hands, finite drives, real collision and friction response, complete interaction and release. Ideal gripper tests have a different scope. |
| Robot feasibility | Check IK, joints and collisions separately from any full dynamics claim. State which scope was tested. |

Record missing evidence as `INCOMPLETE` and counterexamples as `FAIL`. See [FIT_ACCEPTABLE](FIT_GATE.md#when-to-proceed) for engineering progress and [quality targets](QUALITY_TARGETS.md#error-budget-and-stopping) for stopping and changes of use. Provide one canonical model entry point, event initial states and boundaries, observation comparisons, validation scope and limits.
