# Saved experience contract

Use the accompanying [JSON Schema](output.schema.json) for a new standalone record. It defines structure, not scientific acceptance. Do not make the number or subject of schemas a target.

- `physical_context`: interaction, physical role meanings and concrete bindings, and `physical_conditions`. Conditions describe candidate physical restrictions, not measurement availability, source-file identity, experimental controls or procedures. Do not infer necessary/sufficient conditions from settings merely held fixed. An empty list means no additional physical restriction was established, not unlimited applicability; explain this in the shared method note. Role meanings should not embed logging capabilities.
- `diagnostic_requirements`: `quantity`, `why_it_matters`, and `evidence_ids`. State which data or definitions are needed for which diagnosis, including coordinate/time/coverage requirements where material. This replaces `relevant_quantities`; preserve useful prior quantities and references. The list is purpose-specific, not a demand for all measurements before any use. Missing inputs limit diagnosis, not necessarily the physical relevance of the experience. Do not repeat arrays or full channel definitions.
- `experience`: the central recorded relation or explicitly tentative explanation. Numerical results and trial chronology belong in evidence; do not retell every supporting event here.
- `use_guidance`: what to observe, diagnose or consider changing; include when this guidance is insufficient. Add a practical use rather than paraphrasing the experience.
- `evidence`: support, counterexample or boundary. Numeric citations name an unchanged Event, channel, inclusive sample indices, statistic and value. Scalar statistics use the channel's native unit; `delta` is last minus first. Missing values cannot be silently discarded. Fact references resolve in the supplied experiment metadata.
- `boundaries.observed_scope`: actual objects, initial-state groups, settings, windows and comparison limits supported by the evidence. Observing a relation in that scope does not establish a complete domain of validity or a causal mechanism. Keep confounded interventions explicit; cite full setup metadata via existing evidence rather than repeating long vectors.
- `boundaries.transfer_hypothesis`: proposed extension beyond observed scope, explicitly unverified unless supported by new evidence. Abstract role names alone do not expand observed scope.
- `boundaries.unknowns`: schema-specific unresolved mechanisms, confounds and limits. Preserve existing unknowns; keep diagnostic input requirements in their own field and shared caveats in root metadata.

`updates` identifies a supplied prior Schema and the reason for revision; leave it empty for a fresh induction. `unassigned_events` provides short, evidence-specific reasons for material not used, without treating absence of a causal explanation as absence of diagnostic value. Do not force every event into a schema. Empty schemas are valid when no candidate has both sufficient support and a concrete later use. Real or potentially useful observations may remain unselected; omission does not assert they are false or information-free. Event transitions and numerical action predictions are deliberately not required.


Harness asset persistence: `schema-save` stores one candidate per
`experience/schemas/<id>.json`. It does not write an aggregate or index
`schemas.json`. Shared `method_note`, `updates` and `unassigned_events` live in
`experience/schema-notes.json`. A batch model response is an input, not the
persisted asset format. `schema-input --prior` accepts the Schema directory or
one Schema JSON, as well as historical batch responses.
