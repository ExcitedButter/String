# Quality targets and stopping criteria

Aim for reusable object models and action references. Requests for an approximate result or “95% accuracy” generally ask for correct critical behavior and acceptable residuals. A numerical accuracy claim requires a defined error, scale, coverage and independent reference. P95 is a percentile of a distribution.

## Three kinds of evidence

| Area | Verify | Decision |
| --- | --- | --- |
| Initial geometry | Metric scale, principal dimensions and sections, topology, ends, visible surfaces and correspondence between the exported surface and solver discretization | Inspect clear stationary views. Correct geometry before fitting materials. Keep hidden undersides and interiors as explicit assumptions. |
| Stability and interaction | Timing, acting regions, event order, numerical stability and actual contact supporting the action | Evaluate residuals for the intended use. Interpret real vibration, rapid motion and release in the task context. |
| Physical fit | Dominant deformation, direction, magnitude, response timing and post-release trends on the designated fitting set | Prioritize geometry and stability first. Refine local shape where it provides useful information. |

## Error budget and stopping

Declare engineering ranges before evaluation. Use measurement noise, object scale and downstream requirements. Evaluate overall shape and local contact separately. The total length of a long object can hide a large relative error at a small grip patch. Report units, normalization scale, percentiles or maxima, event scope and observation source. Keep local point spacing, silhouette width and total length distinct. A reconstructed reference is an estimate.

Engineering acceptance is possible when geometry and stability meet requirements, the critical response or interaction is correct and remaining deviations leave the intended use unchanged. Register required criteria separately from explanatory diagnostics. Retain raw values and failures in the latter. Engineering acceptance alone establishes neither unique material identification, exact frame agreement nor independent scientific validation.

Set a bounded fitting or improvement plan. Stop when the result is usable and gains are smaller than measurement uncertainty or task value, or when additional trials yield no consistent improvement. Keep the best qualifying candidate. If a required condition is unmet at budget exhaustion, report it as incomplete. A plateau cannot justify a pass.

If the user changes the intended use or accepts a local deviation, record the wording, object, interval, aspect and new rationale. A new engineering decision can coexist with an earlier `FAIL`. Keep existing thresholds and reports intact. To change a registered fit policy, follow the [fit gate](FIT_GATE.md) to archive or reopen explicitly and register the new policy. Reuse still-valid observations and models where possible. Never relax a criterion retrospectively to pass a candidate.

## Agent review

The agent combines numerical and visual evidence for engineering decisions. Routine review does not require the user to watch every object. Follow [temporal quality](TEMPORAL_QUALITY.md) for viewing methods, coverage, denser sampling around anomalies and blind spots. If continuous playback is unavailable, use the combined review and describe the actual method.

Reassess user-reported issues in their affected scope. Prior sampling cannot dismiss a new counterexample.

## Existing candidates

A policy update leaves old results unchanged until review. Check geometry and stability, reassess residuals for the new purpose and refresh only affected bindings. Preserve [stage order and dependencies](PIPELINE.md).
