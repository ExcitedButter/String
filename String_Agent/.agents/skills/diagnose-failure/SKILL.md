---
name: diagnose-failure
description: Diagnose failed or stalled reconstruction, physics fitting or manipulation, separating observations, hypotheses and unknowns.
---

# Diagnose a failure

Select the relevant source evidence, failure record or physics query. To search history when useful, run `bash harness.sh context research --purpose diagnose --candidate <id> --terms <symptoms-or-tags>`. Check the applicability and counterexamples for each case. Treat matches as leads. Record unavailable tools as missing. See [evidence on demand](../../../harness/docs/STATE_CONTRACT.md#evidence-on-demand).

1. **Check execution.** Confirm the code and model identity, advancing simulation time, effective parameters and controls, and complete outputs. Consider infrastructure, calibration, observations, geometry, material correspondence, initial and boundary conditions, numerical behavior, material response and control. Drive strength is one possible cause.
2. **Locate slowdowns.** If the simulation advances slowly, use [comparable timing measurements](../../../harness/docs/EFFICIENCY.md). Separate solving, repeated native calls, diagnostics, I/O and resource contention before extending timeouts or increasing GPU allocation.
3. **Find the first deviation.** Compare with the nearest valid parent. Trace the first anomaly upstream and inspect the surrounding source window. Check explanations supplied by the lead agent as hypotheses.
4. **Separate motion signals.** Use the [temporal review](../../../harness/docs/TEMPORAL_QUALITY.md) for controls, actual grasp patches, free object motion and rendered samples. Match windows and time intervals. Tracking error measures something different from jitter. Local projected spacing cannot represent total length. Correct known input and numerical faults before fitting materials. Apply the [quality targets](../../../harness/docs/QUALITY_TARGETS.md) to residuals and stopping.
5. **Test explanations.** Match inputs, seeds and models for response comparisons. Check whether a proposed intervention also changes another causal path. The lead agent may change the strategy, including parameters held constant in a previous run. Check [advanced observations](../../../harness/docs/SIMULATOR.md) and identify any missing native hook.

Report observations, plausible causes and remaining unknowns. Recommend the next useful action. A separate attribution study is optional.
