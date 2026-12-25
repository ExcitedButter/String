# Saved application contract

Use the accompanying [JSON Schema](output.schema.json) for a standalone application. This is an account of using experience in one situation, not a new physical law.

- `schema_assessments`: schema ID, physical applicability, role bindings, matched/unresolved physical conditions, cited evidence and current fact IDs. `applicable` means a supported physical match for considering the experience, not validated transfer, sufficient measurements or permission to execute. `conditional` means a material physical condition remains conditional; `unknown` means fit cannot be assessed; `not_applicable` requires a physical mismatch, not merely a missing diagnostic channel.
- Each assessment also has `scope_comparison`: `status` (`within_observed_scope`, `transfer_hypothesis`, or `unknown`) and `reason`. Compare current facts to `boundaries.observed_scope` independently from physical fit. Even within-scope use does not guarantee the outcome; beyond-scope use remains tentative. Empty physical conditions do not establish unrestricted validity.
- `observations_to_check`: quantities needed for the selected diagnostic purpose, reasons, sources and availability. Use the Schema's `diagnostic_requirements`; distinguish unavailable channels from unmeasured physical conditions. Missing measurements restrict a diagnosis, not the existence of the physical relation. Requirements for another, unused diagnostic purpose need not block the selected step.
- `next_step`: one observation or proposed action, objective, procedure, parameters with origins (`recorded`, `derived`, `proposed`), controls, observations and stop conditions. Explain expected information and remaining uncertainty.
- `alternatives`: why another plausible step is not selected now.

For an offline-only request, `execution_status` must be `proposed_not_executed` unless an offline check was actually run and its result is cited. A quoted parameter is not derived merely because the Schema once mentioned it. Predictions may appear in the next-step rationale; they are not mandatory. Assessment should be useful even when all schemas are inapplicable or important conditions remain unknown.
