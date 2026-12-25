# Event proposal contract

The input is one explicit observation packet, not an old Event collection. `object_id`, `run_id` and a `participants` dictionary identify the current scene. `action` contains supplied commands/settings, not observed success. `physics` contains inclusive sample indices, force and state time arrays, and scalar/null `channels`; every channel retains its definition, unit, participants, meaning, scope, frame and force/state clock. A null frame or unit means unknown, not a guessed convention. `provenance.sources` contains actual file records with path, bytes and SHA256; provenance also identifies data kind and epistemic status. `missing_data` and `coverage` describe the supplied view and archived quantities not included. A scene-specific adapter creates this packet from existing logs; the generic skill never invents unavailable channels.

Prepare with the existing Harness interpreter:

```bash
bash /path/to/harness/harness.sh event-input observation.json /task/event_analysis/attempt_01
```

Read the generated `model_input.json` and this skill. The model input pools identical sequences and encodes constants without rounding or subsampling; definitions, clocks and actions remain. Archived source paths are withheld from the model view, but preserved in `observation.json`. Only quantities actually provided to the model can support the proposal. Large raw arrays remain available through the task's existing observation/query interfaces when explicitly supplied; availability is not a claim that they were read.

Write `proposal.json` matching [proposal.schema.json](proposal.schema.json):

- `events`: list of `title`, factual `observation`, `why_record`, `why_window`, inclusive `start_index`/`end_index`, `participants`, and `evidence` channel/index ranges.
- `coverage_note`: what this review could and could not see.
- `omitted`: substantial unselected index ranges and brief selection reasons. Lower-priority but real observations may be omitted; do not claim complete information preservation. This is not a fabricated Event for each unused sample.

All proposal indices refer to the same native sample indices in the packet. Time arrays can differ by clock. Evidence must lie inside its proposed window and contain non-null samples. There is no target count. `events: []` is valid; it is distinct from a failed call or invalid proposal.

Materialize and register only in the workspace belonging to this object:

```bash
bash /path/to/harness/harness.sh event-log /task/event_analysis/attempt_01 proposal.json \
  --workspace /task/research --task-revision 1
```

Omit the last two arguments to write logs without registration. `receipt.json` distinguishes `reviewed_no_events`, `materialized` and `registered`. Invalid proposals fail and never produce a successful empty extraction. The original attempt/run remains regardless of the Event count. Pure Event files retain the current physical-log fields, plus `log_version` and `object_id`; the proposal explanation stays in `proposal.json`. Current channel samples, not selected evidence anchors, determine the materialized physical content.

Registration checks the expected workspace revision and object, validates all Events before one atomic batch append, and permits recovery only for byte-equivalent existing records. Conflicting IDs fail. Use returned Event IDs in a candidate's existing `event_ids` when registering that new candidate; also preserve its `run_directory` and real parent relationship. Do not invent a successful report or an experiment lineage merely to attach Events. Legacy Event registration remains supported. The bounded `context` view links back to full pure logs rather than copying their sample arrays into every prompt.
