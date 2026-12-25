---
name: use-physical-schema
description: Apply physical experience Schemas to a current task and state by checking applicability, binding roles, and proposing grounded observations or actions. Use when deciding the next step from learned physical experience; does not infer new Schemas or assume permission to execute experiments.
---

# Use physical experience

A Schema supplies experience, not an automatic state-transition function. The current task, physical state, robot capabilities and constraints determine its application. Read [the output contract](references/output-contract.md) before saving an application record.

## Application

- Select relevant schemas from the available collection by interaction and physical conditions. Read their evidence and boundaries as needed. A similar object name or shared robot is not sufficient.
- For each considered schema, assess physical fit as applicable, conditional, not applicable or unknown against `physical_context.physical_conditions` and the interaction/roles. Bind roles to current entities. Missing evidence about a physical condition leaves it unknown; lack of a diagnostic channel alone is not physical inapplicability. An empty conditions list is not a universal match. If no schema fits, say so.
- Separately record `scope_comparison`: whether the present objects/settings/state are within the observed evidence scope, a proposed transfer beyond it, or unknown, with a reason. Similarity and a physical match do not prove transfer; merely checking a field does not validate a new object or action.
- Use `diagnostic_requirements` to identify which inputs are needed for the selected purpose, which current observations exist and which must be queried or derived. Record availability in `observations_to_check`, not in physical conditions. Trace important readings to supplied facts or logs. Preserve time/frame differences and proxy definitions. When required data are missing, limit the conclusion or choose an attainable observation; do not invent data or automatically reject all other uses of the Schema.
- Translate experience into an observation, diagnosis or class of intervention. Derive numerical parameters and axes from the current geometry/controller when possible. Otherwise label them proposed and explain their local rationale; never turn one historical angle or threshold into a universal rule.
- Compare feasible alternatives and choose the cheapest step that addresses the present objective or a material uncertainty. Avoid recommending an already completed identical check unless new information makes repetition useful. If a required measurement is unavailable, name the missing capability rather than inventing it.
- Check the actual robot and environment constraints for the proposed action. Commands held fixed do not guarantee outcomes held fixed. Consider all affected contacts; improving one quantity alone does not prove task success.
- Put any task-specific predictions, operational thresholds, controlled variables and stop conditions in this application/experiment record, not back into the Schema as established experience. Distinguish a model-based expectation from observed evidence. No prediction is required for a purely diagnostic step.

## Deliver and execution boundary

Return physical applicability, a separate comparison with observed scope, role bindings, purpose-specific data availability, relevant evidence and one concrete next step with alternatives and the reason for selection. Keep experimental controls in the proposed comparison, not as physical preconditions. State what the step could resolve and what it would not establish. Use the task's existing runner and observation interfaces when describing execution; do not build another planner or runner.

Producing a plan is not executing or validating it. Honor the user's current execution scope; offline-only requests must not start simulation. If execution is authorized separately, preserve pre-action predictions, run through the existing harness, log outcomes as Events, and submit that evidence for Schema revision. Do not revise Event records or silently promote a hypothesis after issuing a plan.
