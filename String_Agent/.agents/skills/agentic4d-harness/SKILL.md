---
name: agentic4d-harness
description: Find stages, tools and scientific acceptance criteria for 4D reconstruction and physical interaction research.
---

# Research entry points

The lead agent plans the work around the current user goal. See [the pipeline](../../../harness/docs/PIPELINE.md) for stages and tools and [the repository contract](../../../AGENTS.md) for scientific boundaries. Context search, a research ledger and prior plans are optional.

Use the [state contract](../../../harness/docs/STATE_CONTRACT.md) to identify evidence, verify a claim, freeze physics or adopt a candidate. Keep the original runner, failed results and restart state. Look up previous records and cases as needed. Choices from a previous experiment have no authority over a new one.

At an analysis point, inspect the available output and use `propose-physical-events` to select zero or more meaningful sequences. Use `event-input` and `event-log` to retain observations and provenance. After exploration, use `induce-physical-schema` to propose lessons, `schema-input` and `schema-save` to validate them, and `use-physical-schema` to apply them. Keep generated files under the object's `experience/` directory. Run this analysis at decision points, outside the integration loop. A log entry or numerical check alone cannot establish scientific acceptance.
