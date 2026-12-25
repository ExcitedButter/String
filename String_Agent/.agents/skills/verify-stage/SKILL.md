---
name: verify-stage
description: Check the final evidence for a specified candidate and claim. Report PASS, FAIL, INCOMPLETE or NOT_APPLICABLE with explicit scope and coverage.
---

# Verify a scoped claim

Bind `task_revision`, `candidate_id`, `artifact_digest`, the claim and the exact final artifact using the [state contract](../../../harness/docs/STATE_CONTRACT.md). Inspect the evidence directly. Recheck the final output after any projection, stitching or resampling that changes it.

| Claim | Evidence to check |
| --- | --- |
| Joint 4D | [Reference surface and complete geometric replay](../../../harness/docs/OBJECT_GEOMETRY.md), then [shared state, geometric boundaries, intended use and fitting observations](../../../harness/docs/JOINT_4D.md) |
| Physical fit | [Consistent geometry, discretization, effective boundaries and freeze criteria](../../../harness/docs/FIT_GATE.md). Report [numerics, identifiability and independent validation](../../../harness/docs/PHYSICAL_IDENTIFICATION.md) separately. |
| MANO interaction | [Actual drives, stage events, complete execution and release](../../../harness/docs/MANO_OPTIMIZATION.md). A local hold or longer simulated duration covers only part of the task. |
| Robot transfer | [Dependencies, actual assembly and execution](../../../harness/docs/TRANSFER_GATE.md). Separate kinematic reachability from dynamic success. |

Apply [quality targets](../../../harness/docs/QUALITY_TARGETS.md) for acceptance and stopping and [temporal review](../../../harness/docs/TEMPORAL_QUALITY.md) for motion. Inspect original views, physical clocks, final replay and coverage. Record how you viewed the material and what remained hidden. Hashes and Boolean receipts establish identity and structure only.

Use `FAIL` for a clear counterexample and `INCOMPLETE` when essential evidence is missing. Explain `NOT_APPLICABLE`. Retain previous diagnostics and failures. Evaluate a new intended use as a new claim, keeping prior thresholds intact. A user's acceptance of a local result covers only that scope.

Return `task_revision`, `candidate_id`, `artifact_digest`, `claim`, `status`, `checked`, `evidence` and `unknown`. Bound every conclusion by the inspected object, mode, aspect and time interval. The lead agent decides adoption and overall goal completion.
