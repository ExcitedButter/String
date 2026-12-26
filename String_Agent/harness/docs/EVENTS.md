# Propose events and preserve observations

After inspecting a physical run, the lead agent uses [propose-physical-events](../../.agents/skills/propose-physical-events/SKILL.md) to select worthwhile windows. See the [command contract](../../.agents/skills/propose-physical-events/references/contract.md) for inputs and outputs. This interface leaves simulation, scheduling, the runner and acceptance criteria unchanged.

A run can yield zero or more events. Examples include contact, load bearing, deformation, a response to an intervention or a sustained relation. Retain all raw samples, including unselected windows. Induce schemas later, after comparing successes, failures and differing configurations during exploration of the object.

## Record an event

1. Run `event-input observation.json analysis_directory` to freeze an observation bundle for one explicit object and generate losslessly deduplicated sequence input. An existing backend or external adapter supplies the available observations. Geometry can vary by object. The model selects windows and references. The tool retrieves the numerical arrays directly.
2. Run `event-log analysis_directory proposal.json --workspace research --task-revision N` to verify proposals and sources, write observation logs and register them atomically through `Workspace.register_events`. Omit both registration arguments for file output only. Supplying just one is an error. Repeat registration requires identical records. Create a new analysis directory when changing a proposal. `receipt.json` distinguishes zero selections, files only and registered results. Errors return a nonzero status.
3. When registering a new candidate, supply `event_ids` explicitly and keep the actual `run_directory`. Keep old candidates immutable. Event registration leaves each run's `PASS`, `FAIL` or `INCOMPLETE` scope intact. A terminated attempt can supply a valid prefix with explicit coverage and omissions.

Each log retains `id`, `run_id`, `time_window_s`, `relative_time_window_s`, `participants`, `action`, `physics`, `provenance`, `missing_data` and `coverage`, plus a format marker and `object_id`. The selected window retains every supplied channel in `physics.channels`, including units, coordinates, force and state clocks, nulls and provenance. Proposal commentary such as `observation` and `why` stays outside the log. Integrity checks identify source records. The lead still reviews correctness and meaning.

Synthetic tests cover unknown physical quantities, overlapping windows, empty proposals, corrupted sources, backward compatibility, object and revision errors, atomic registration and recovery. A new object's transfer needs separate evidence. Keep routine data and receipts in the external task workspace. The seven curated object assets and histories under [tasks](../../../tasks/) require an explicit applicability review for new work.

## From observations to object-specific schemas

After exploring an object, run `schema-input analysis_dir event1.json event2.json --facts facts.json`. The command freezes existing events and experimental facts. Use `--prior` for relevant history of that object. Read the frozen input and use [induce-physical-schema](../../.agents/skills/induce-physical-schema/SKILL.md) to produce a candidate `response.json`. Run `schema-save analysis_dir response.json asset_directory` to validate and store the result. The tools require no model key and initiate no model calls or physics reruns.

`schema-save` checks structure, frozen inputs, event identities, sample ranges, nulls, numerical summaries and fact references. Invalid structure or citations prevent a write. Saving the same content again is safe. Different content requires a new asset version. The lead reviews meaning, causal strength, independence and applicability before any adoption.

Each object's `experience/` contains the following.

- `events/`, `event-index.json`, `facts.json` and reference validation receipts.
- `schemas/<schema_id>.json` for each individual candidate. Use as many as distinct supported uses require. The writer does not generate a combined `schemas.json`.
- `schema-notes.json` for shared method notes, updates and `unassigned_events`. This file contains neither schema bodies nor a schema index.
- A self-contained `index.html` with observation windows, full channel plots, selection rationales, candidate schemas and direct links to their records. The two recording commands save data only. To build a view separately, run `experience-report path/to/experience`. Display bins preserve extrema. Source JSON retains full resolution, missing values and units. Keep interpretation out of the immutable records.

`schema-input --prior` accepts a `schemas/` directory, a single schema or a historical batch. A directory freezes all member files and shared notes. `schema-save` splits a batch `response.json` into individual records.

For each of the seven curated cases, `../../tasks/daily_life/<case>/asset.json` describes the replay and its validation status. The model, trajectories and `experience/` belong to the same object. Overlay separately distributed large trajectories at the matching paths. Path descriptions alone cannot verify replay. Use [use-physical-schema](../../.agents/skills/use-physical-schema/SKILL.md) to assess transfer to the current task.
