# State, evidence and bounded experiments

This contract covers scientific review, freezing, adoption and execution. The lead agent chooses routine methods, scheduling and recovery. Recording every idea, querying Context and maintaining a next-step plan are optional. The identity, evidence and error rules apply whenever the scientific interfaces are used.

JSON rejects NaN and infinity. Writers use a temporary file in the same directory, `fsync`, atomic replacement and advisory `flock`. Each transaction updates one canonical state file so that task, decision and pointer changes stay together. Locks coordinate cooperating API clients. Direct writes can break the contract. Network filesystems depend on server-side locking and durability.

## Scope and revisions

`scope = {object_id, mode, aspect, time_window_s}`. Modes are `reconstruction_4d`, `physics_fit`, `mano_replay`, `manipulation` and `interaction_transfer`. Use `[start,end]` for a timed claim and `null` otherwise. Scope matches exactly. Partial windows and related aspects cannot imply wider coverage automatically.

A task supplies at least `objective`, `object_id`, `mode` and `deliverable_claims`. Claims can be empty at initialization while scope is being clarified. A final result needs at least one claim. It binds one candidate in the current mode, potentially with several outputs and aspects. Retain parent lineage between modes. Register actual execution in the new mode before making a dynamics claim.

Use `steer` for a change to registered goals, constraints or scientific bindings. It records the user's wording, interpretation, scope, kind and `supersedes` and increments the revision. Routine method choices need no entry. A goal change uses `goal_change`, a `local_acceptance` needs an explicit window and a `branch_stop` needs `branch_id`. A `task_patch` replaces only fields explicitly supplied among `objective`, `mode`, `object_id`, `deliverable_claims`, `constraints` and `pipeline`. Include still-active entries when replacing constraints or the pipeline. No automatic authorization is inferred from prose.

[The steering example](../examples/steering.json) records local acceptance. It leaves the primary objective and attachment permissions unchanged. Preserve review history. A new revision clears the final pointer and requires rechecking before adoption.

## Candidates and reports

```json
{
  "id": "candidate_003",
  "parent": "candidate_002",
  "task_revision": 4,
  "mode": "interaction_transfer",
  "question": "Does changing pad orientation preserve the material handoff?",
  "identity": {"model": "hash or immutable version", "inputs": "input manifest identity", "code": "source identity", "config": "configuration identity"},
  "artifacts": [{"path": "/actual/path/final_trajectory.npz", "role": "final_trajectory"}]
}
```

Registration records absolute paths, file sizes and SHA-256 values in place. Verify joint 4D before any `physics_fit` adoption. Formal MANO adoption also requires [complete physical results](MANO_OPTIMIZATION.md). Candidate IDs are immutable. Register changed files as a new candidate and recheck artifacts before adoption. The lead defines identity coverage. Explicitly include textures, includes and controller code because the API cannot discover every omission.

```json
{
  "id": "verification_003_geometry",
  "candidate_id": "candidate_003",
  "task_revision": 4,
  "artifact_digest": "read from the registered candidate",
  "claim": {"object_id": "specimen", "mode": "interaction_transfer", "aspect": "passage_geometry", "time_window_s": [12, 13]},
  "status": "PASS",
  "checked": ["List the cameras, times, regions, measurements and criteria actually inspected."],
  "evidence": [{"path": "/actual/path/independent_check.json", "role": "raw_check"}],
  "unknown": ["Native dynamics remain unverified."]
}
```

Report `PASS`, `FAIL`, `INCOMPLETE` or `NOT_APPLICABLE`. Earlier revisions can enter history. For a pass to count it must match the current revision, candidate, artifact and mode. A `working` result needs no pass, `accepted` covers only the reported claims and `final` needs exact coverage of all `task.deliverable_claims`. The ledger checks explicit identities and scope. The lead assesses scientific validity and rules out degenerate solutions.

Events can overlap. Record `id`, `time_window_s`, `participants`, `material_regions`, `relations`, `source` and `epistemic`. Choose `observed`, `user_confirmed`, `inferred` or `model_predicted`. No implicit counter infers state transitions.

For `pure_physical_event/v1` use `event-input` and `event-log`. Preserve all raw channels and keep the rationale separate. Link runs through `candidate.event_ids` explicitly. Equal timestamps do not establish identity. Use `schema-input` and `schema-save` to check evidence before storing schemas in the object's `experience/`. See [events](EVENTS.md).

`data-role` keeps event training, development and holdout history. Training and development data cannot become independent holdouts. The lead tracks entire captures and events because different IDs can refer to the same data and informal review can affect independence.

## Evidence on demand

Use `bash harness.sh context research --purpose resume --candidate <id>` for optional read-only retrieval. Substitute `diagnose`, `plan` or `verify` as needed. This reads canonical state without creating a ledger or persistent cache. Default limits are five records per class and 16,384 UTF-8 bytes of JSON. Adjust `--limit` and `--max-bytes`. Follow file references and state JSON Pointers for more detail. `omitted` records truncation. Omitted evidence gives no acceptance. Returned plans, controls and hypotheses remain historical.

| Purpose | Contents and limits |
| --- | --- |
| `resume` | Task, working and final pointers, relevant candidates, reports, adoption scopes and explicitly linked runs and progress. |
| `diagnose` | Selected candidate, bounded parent chain and reports. Within the report limit, include up to two related failures that match model, mode and freeze bindings, share a parent or explicit inputs, and overlap the claim time for the same object and mode. Use claim windows or `event_ids` for events. These relations suggest hypotheses. Check physical comparability separately. |
| `plan` | History, costs and physical identity comparison with `--spec proposed.json`. Different code, models, parameters, initial state, controls or seeds preclude result reuse. Missing identity stays unknown. |
| `verify` | Current passes for the selection and deliverable claims lacking complete returned evidence. Run the full adoption, freeze and runner checks separately. |

For diagnosis, `--terms slip geometry` ranks existing cases by keyword matches. Quoted English phrases are tokenized. A case can match a subset. Verify applicability, competing explanations and actual availability via `queries.resolve_query`. The interface also needs compatible inputs and models.

For planning, **Identical Experiment** means the complete declared identity agrees. Check actual files, environment and gates before reuse. **Comparable Experiment** lists shared quantities and differences. **Related Failure** is a diagnostic lead. All classifications permit replication, controls and revalidation.

- `current_valid` covers only the selected evidence files and declared candidate, report and current freeze bindings. It cannot establish scientific correctness or complete stage acceptance.
- `historical_only` preserves history without granting reuse. Older failures can inform diagnosis. A former pass needs current review. Older geometry candidates can receive new reports. Fit, frozen versions and meshes retain their own acceptance rules.
- `unverified` indicates missing identity or insufficient verification budget. `unavailable` indicates missing, damaged or mismatched material.

Event sources lack a general file-identity guarantee. Preserve epistemic labels. Time overlap cannot turn inference into observation. Report enforcement of an existing `physics_policy` according to the implemented gate. The retrieval layer adds no revision rules.

By default, verify selected files within a cumulative `--verify-bytes` budget of 64 MiB. Check that the whole group fits first. Hash an identical file only once per request. Mark oversized groups unverified. Runs are associated explicitly. A candidate may include `run_directory` as an absolute path inside this task and `event_ids`. These fields aid discovery only. Read `run.json` and `spec.json` for status, times and output cost. Unlinked runs, interventions and results remain unknown. A live process alone cannot establish numerical progress.

For physical comparisons, include `initial_state`, `controller`, `seed`, `parameters`, `numerics`, `backend` and `environment` in `identity` where relevant. Store actual SHA-256 and byte counts in `files`. Keep historical gaps visible. Use material regions recorded in events. Planning compares explicit inputs, frozen model, mesh, parameters and real prerequisites. Generated locks are represented by their complete gate definitions. Include any unknown additional files.

Truncation prioritizes selected reports, related failures and one relevant case. Long `checked` and `unknown` excerpts carry `summary_only` and link to the originals. Partial passes do not count toward complete coverage. Very small budgets can omit even these records. Check `omitted` and the original references.

`evidence_key` covers relevant content and verification results. Adding a relevant report can change it within one revision. Before reusing a summary, check the question, candidate and evidence again. Adoption always revalidates. No model or Context call is needed on every rollout or new report.

`harness/start_codex.sh TASK --prompt TEXT -- <codex exec flags>` forwards the goal to one lead agent. It preserves the model, permissions, environment and CLI exit status. It does not query Context, read the workspace or attach history and plans. Absent or damaged history leaves launch available. Formal experiments still need their scientific gates. Existing sessions, writers, terminal interfaces, schedulers and custom recovery loops remain independent. Context retrieval requests no GPU, runs no experiment or physics query, changes no state and adopts no checkpoint.

## Runner

Follow the [physics gate](FIT_GATE.md). Declare `phase` in every spec and bind workspace and revision for research. In [joint robot search](FIT_GATE.md#joint-robot-search), bind the explicit `physics_fit` candidate and `physics_model`. The legacy route and final adoption require one `FIT_ACCEPTABLE` version. Verify actual parameters, mesh, code and observations on every run.

Generate a synthetic native spec with `python -B scripts/native_spec.py --out /external/path/spec.json`. Required fields include `question`, `argv`, `cwd`, `phase`, `task_revision`, `identity`, `files` and `expected_outputs`. Research adds `workspace` and the [profile dependencies](TRANSFER_GATE.md). Include applicable code, inputs and configuration in `files` for checks before and after execution.

Outputs must be nonempty and live under the new run directory. Reject symlinks to older files. JSON can specify keys and `required_values`. NPY and NPZ exclude pickles, empty arrays and nonfinite values. After completion, `inspect-run` rechecks output hashes. Missing or damaged artifacts yield `artifact_integrity_failed` and preserve the original `recorded_status`.

Workers use `H4D_RUN_DIR`. For progress, write `progress.json` atomically with an advancing `step` and optional `sim_time_s`, `iteration` or `objective`. Active stdout cannot substitute for progress. Setting `stall_timeout_s` requires `progress_file`. Experiments choose their timeouts. `wall_timeout_s` and `min_progress_step` are optional.

The runner retains stdout, stderr, timestamps, actual exit status, input and output hashes, host, boot, PID and `start_ticks`. Even a normal exit can be invalid after missing or corrupt output or a changed input. Preserve failed artifacts as failure evidence. Termination targets only the process group created for the run.

After a supervisor is killed or disconnected, its exit code can be unknowable. Read-only `inspect-run` can return `running`, `orphan_running`, `interrupted_unknown_exit` or `remote_state_unknown`. It never takes over or automatically reruns a process. Inspect the original node, scheduler and files and create a new attempt for recovery. Detached remote jobs, MPI or Slurm processes outside the group and cross-node controllers need an appropriate job adapter.

| Exit code | Meaning |
| --- | --- |
| 0 | Successful command |
| 1 | Failed experiment or comparison |
| 2 | Invalid input or invocation |
| 3 | Query unavailable |

A successful summary can contain unavailable fields. For example, forces may support a load moment while pressure lacks area evidence.
