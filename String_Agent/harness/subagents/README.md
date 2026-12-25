# Optional efficiency and physics reviews

The lead agent handles research, diagnosis, implementation, scientific review and adoption. Two optional roles, `efficiency_auditor` and `physical_auditor`, provide advice with evidence. They do not create goals, delegate work or start another research or recovery path.

## Entry points and cadence

When the user enables a review and an existing task monitor supports it, invoke each enabled role at most once per 30 minutes. Run the two commands in sequence within that monitor.

```bash
python -B harness/subagents/efficiency_audit.py --task /absolute/task --once
python -B harness/subagents/efficiency_audit.py --task /absolute/task --once --kind physical
```

The script selects the role with `--kind` and defaults to efficiency. The current launcher requests a separate Codex worker with `gpt-6.1-sol`, `xhigh` reasoning and `ultrafast` service. This path runs outside the native collaboration interface. `start_codex.sh` leaves periodic monitoring disabled for new tasks. A role file or CLI test gives no evidence that a monitor ran or the lead read a report.

Each role has its own lock, a 30-minute throttle and an execution timeout. Record failures and wait for the next cycle. Skip catch-up runs. Since the locks are independent, the existing monitor handles ordering across roles. Skip paused, completed and hard-budget-exhausted tasks. A usage limit on the lead leaves the goal intact and need not block an independently authorized review. An unchanged startup pointer can coexist with new logs, movies or code. Reuse prior findings only while their evidence applies.

## Review scope

The efficiency reviewer examines repeated work, I/O, initialization, diagnostics and waiting. The physics reviewer checks the intent of the current event against source video or 4D evidence. It considers whether extra actions address a real obstacle and whether proposed tests respond to contact, load, slip, drive or upstream-state evidence. Follow the [MANO contract](../docs/MANO_OPTIMIZATION.md) and [robot constraints](../docs/YAM_BOX_SETUP.md). These reviews add no frame matching requirement, force threshold, hardware limit or stage gate. A matching citation verifies the text alone. Check visual and causal interpretations separately.

The startup snapshot identifies a run and summarizes its state. Reviewers may inspect the current task, explicitly referenced scratch outputs and shared code. The physics reviewer may additionally inspect individual video and metadata files registered under `inputs.json.datasets`. Permission covers those files only. Use the evidence needed without an arbitrary log or finding count.

Exclude other objects, answer keys and credentials. Reviewers must leave processes, experiments, artifacts, code, candidates, controls, physics, solvers, frozen state and acceptance unchanged. The existing Slurm entry point inherits authorized execution permissions. Its read-only role is an instruction. A role's `sandbox_mode` field alone cannot guarantee OS-level isolation at runtime.

## Read a report

The two roles use the same report format under `runtime/efficiency_audit/latest.json` and `runtime/physical_audit/latest.json`. Each directory has its own `state.json` for scheduling and failures. No extra candidate or experiment ledger is needed.

Reports are optional advice. Check `completed` status, timestamp, fingerprint, source, window and the identities of the current event, input and controls before using one. A failed cycle can leave an older report in place. The lead chooses what to use. Automatic injection, per-item replies and adoption tables are unnecessary.

A review cannot block or adopt an experiment. Cite only inspected material and mark unmeasured costs and unresolved causes as unknown. Keep the required numerical checks, complete evidence, recovery mechanisms and research capabilities.
